# 10 — Engine de Scripts, Máquina Virtual e Gerenciamento de Recursos

Em um jogo de mundo aberto com centenas de missões, eventos aleatórios, minigames e sistemas de interface rodando simultaneamente, a lógica de alto nível não pode ser compilada diretamente no executável C++ do motor — isso tornaria a iteração lenta, arriscada para estabilidade e inviável para hot-streaming sob demanda. A solução é uma **máquina virtual (VM) embarcada orientada a pilha, multitarefa cooperativa, paginada em memória e acoplada a um gerenciador determinístico de posse e limpeza de recursos**.

Este módulo documenta a arquitetura completa da VM de scripts, seu compilador, a ponte de chamadas nativas (*Native Bridge*), o modelo de posse de entidades e o sistema de *Script Brains*.

---

## 1. Arquitetura da Máquina Virtual e Layout de Memória

### 1.1 Palavra da VM (`ScriptValue`) e Alinhamento 64-bit
Toda variável na pilha, nos estáticos e nos blocos globais ocupa uma única palavra de tamanho uniforme (`ScriptValue`):
```cpp
union ScriptValue {
    int32_t      Int;
    uint32_t     Uns;
    float        Float;
    const char*  String;
    ScriptValue* Reference;
    size_t       Any;
};
// Em arquiteturas 64-bit: sizeof(ScriptValue) == 8 bytes (alinhamento uniforme de 8B).
// Strings fixas (TextLabel 3/7/15/23/31/63) ocupam múltiplos de 8B (até 64 bytes máx.).
```
Em 64 bits, todas as palavras (inteiros, floats, ponteiros e referências) compartilham o mesmo *stride* de **8 bytes**, simplificando o endereçamento de structs, arrays e parâmetros sem tags de tipo em runtime.

### 1.2 Layout do Programa Compilado (`ScriptProgram`)
Um programa compilado é um recurso *streamável* paginado (`pgBase`, versão de recurso `12`) organizado em **5 segmentos independentes**:

| Segmento | Organização em Memória | Limite / Granularidade | Papel Técnico |
| :--- | :--- | :--- | :--- |
| **Código (Bytecode)** | Array de ponteiros de página `uint8_t** codePages` | Páginas de **`16 KiB`** (`pc >> 14`, `pc & 0x3FFF`), máx. **`11 MiB`** | Elimina necessidade de alocação contígua gigante e permite desfragmentação de código |
| **Heap de Strings** | Array de páginas `const char** stringPages` | Páginas de **`16 KiB`** (travadas contra desfragmentação!) | Garante que ponteiros `const char*` vivos na pilha das threads nunca fiquem inválidos |
| **Estáticos (*Statics*)** | Array inicializador copiado na base da pilha da thread | `stack[0 .. staticSize - 1]`; args no final (`staticSize - argSize`) | Estado privado de cada instância da thread + struct de argumentos de entrada |
| **Globais (*Globals*)** | Até **`64` blocos independentes** (`block = imm24 >> 18`) | Até **`262.144` palavras** (`1 << 18`, 2 MiB) por bloco, paginados em 16K no disco | Compartilhamento persistente entre todos os scripts + verificação de `globalsHash` no boot |
| **Tabela de Nativas** | Array `uint64_t* natives` (hashes 64-bit em disco) | Patcheada *in-place* para ponteiros de função `ScriptNativeFn` no load | Execução de chamadas nativas em $O(1)$ sem cálculo de hash em runtime |

- **Registro Global de Programas**: tabela hash encadeada de tamanho fixo (`32` *buckets*, até **`176` programas simultâneos** carregados, com contador de referências `refCount`). Quando o último programa ativo no motor libera sua referência (`allRefCounts == 0`), todos os 64 blocos de globais são desalocados e zerados.
- **Proteção de Borda de Página**: nenhuma instrução pode cruzar o limite de uma página de `16 KiB`. O compilador garante alinhamento emitindo `OP_J` + padding de `OP_NOP` antes da borda; apenas instruções de controle de fluxo ou `NOP` terminam exatamente no último byte de uma página.

### 1.3 Estrutura da Thread (`ScriptThread`) e Quadro de Pilha (*Stack Frame*)
O estado de execução de cada thread é separado em um bloco **100% serializável** (sem ponteiros brutos, permitindo *save/load*):
```cpp
enum class ThreadState : uint32_t {
    Running = 0, // Executando instruções neste frame
    Blocked = 1, // Suspensa em WAIT() ou nativa bloqueante
    Aborted = 2, // Finalizada ou sofreu falha (Fault); aguardando coleta no fim do frame
    Halted  = 3  // Pausada em breakpoint / step do depurador
};

struct ScriptThreadState {
    uint32_t    threadId;        // Monotônico (0 = inválido)
    uint32_t    programHash;     // Hash do nome do programa
    ThreadState state;
    uint32_t    pc, fp, sp;      // Program Counter, Frame Pointer, Stack Pointer (em words)
    float       timerA, timerB;  // Cronômetros internos da thread (ms)
    float       waitSeconds;     // Tempo restante de WAIT() (s)
    ScriptValue tls[4];          // 4 slots de armazenamento local para nativas bloqueantes
    uint32_t    stackSize;       // Tamanho da pilha em ScriptValue words
    uint32_t    catchPC, catchFP, catchSP; // Estado salvo por CATCH/THROW
    int32_t     priority;        // 0 = Highest, 1 = Normal, 2 = Lowest, 100 = Manual
    int8_t      callDepth;
    uint32_t    callStack[16];
};
```

**Anatomia da Pilha (`stack[0 .. stackSize - 1]`):**
```mermaid
flowchart TB
    A["[0 .. StaticSize - ArgSize - 1]  Variáveis Estáticas da Thread"] --> B["[StaticSize - ArgSize .. StaticSize - 1]  Struct de Argumentos (SCRIPT args)"]
    B --> C["[StaticSize]  PC de Retorno = 0 (sentinela de encerramento)"]
    C --> D["[FP + 0 .. FP + paramCount - 1]  Parâmetros da Função Atual"]
    D --> E["[FP + paramCount]  PC de Retorno  |  [FP + paramCount + 1]  FP Anterior"]
    E --> F["[FP + paramCount + 2 .. SP - 1]  Locais Zeradas + Pilha de Avaliação"]
```
*(Nota arquitetural: ao executar `OP_ENTER(paramCount, localCount)`, a VM empilha o `FP` antigo, define `FP = SP - paramCount - 2` e zera todas as variáveis locais. No `OP_LEAVE(paramCount, returnSize)`, salva os `returnSize` valores do topo, restaura `SP = FP + paramCount + 2`, desempilha `FP` e `PC`, descarta os argumentos do chamador e copia o retorno para o novo topo. Se o `PC` desempilhado for `0`, a thread encerra normalmente com `state = Aborted`.)*

---

## 2. Conjunto de Instruções (131 Opcodes) e Loop de Interpretação

O conjunto de instruções possui **131 opcodes compactos** projetados para minimizar fetches de memória através de instruções fundidas (*peephole fusion*):

| Categoria | Opcodes Principais | Comportamento / Otimização |
| :--- | :--- | :--- |
| **Aritmética Inteira / Bitwise** | `IADD, ISUB, IMUL, IDIV, IMOD, INOT, INEG`, `IEQ..ILE`, `IAND, IOR, IXOR`, `IS_BIT_SET` | `IDIV`/`IMOD` ignoram divisão por zero sem travar; versões imediatas fundidas `IADD_U8`, `IMUL_U8`, `IADD_S16`, `IMUL_S16` |
| **Float e Vetor 3D** | `FADD..FLE`, `I2F, F2I, F2V`, **`VADD, VSUB, VMUL, VDIV, VNEG`** | Operações vetoriais operam diretamente sobre 3 slots `float` contíguos `(x, y, z)` na pilha |
| **Constantes Compactas** | `PUSH_CONST_M1`, `PUSH_CONST_0..7`, `PUSH_CONST_FM1`, `PUSH_CONST_F0..F7`, `PUSH_CONST_U8[_U8[_U8]]`, `S16`, `U24`, `U32`, `F` | Empilha constantes frequentes em 1 byte; combina até 3 bytes consecutivos em 1 único opcode (`U8_U8_U8`) |
| **Endereçamento Fundido** | `LOCAL_U8/U16[_LOAD\|_STORE]`, `STATIC_U8/U16/U24[_LOAD\|_STORE]`, `GLOBAL_U16/U24[_LOAD\|_STORE]`, `IOFFSET_U8/S16[_LOAD\|_STORE]` | Funde cálculo de endereço + leitura/escrita em 1 instrução; `GLOBAL_U16` acessa o bloco 0 diretamente |
| **Arrays com Verificação** | `ARRAY_U8[_LOAD\|_STORE]`, `ARRAY_U16[_LOAD\|_STORE]` | **Palavra 0 de todo array guarda seu comprimento**; verifica `idx >= len` em runtime (gera `Fault` seguro em *overflow*) e indexa `base + 1 + idx * elemSize` |
| **Controle de Fluxo** | `J`, `JZ`, `IEQ_JZ..ILE_JZ`, `SWITCH` (pares `s32 match, s16 relOffset`), `CALL` (24-bit), `CALLINDIRECT`, `ENTER`, `LEAVE`, `CATCH`, `THROW` | Comparações fundidas com salto condicional (`IEQ_JZ`) reduzem drasticamente o tamanho do bytecode; `CALLINDIRECT` suporta ponteiros de função (`TYPEDEF PROC/FUNC`) |
| **Strings e Nativas** | `STRING`, `STRINGHASH`, `TEXT_LABEL_ASSIGN/APPEND/COPY`, **`NATIVE`** (4 bytes: `[op][paramCount:6\|retSize:2][idxHi][idxLo]`) | `STRING` resolve índice de página na *StringHeap*; `NATIVE` chama o ponteiro já resolvido em `natives[idx16]` |

### 2.1 Dois Núcleos de Execução e *Watchdog*
1. **Núcleo de Debug/Profiling**: decrementa um contador de instruções por tick (**`13.000.000` instruções padrão**), checa *breakpoints* / *step range* (`minPC..maxPC`), contabiliza ticks por função e aciona `Fault(INSTRUCTION_COUNT_OVERFLOW)` se o script entrar em loop infinito sem chamar `WAIT()`.
2. **Núcleo Rápido (*Fast Core*)**: usa despacho por *computed goto* (*direct-threaded interpreter*, quando suportado pelo compilador) ou `switch` compacto mantendo o ponteiro direto `uint8_t* pc` dentro da página atual de `16 KiB` — recalculando a base da página apenas em desvios (`J`, `CALL`, `SWITCH`, `LEAVE`) e em `OP_NOP` de borda de página.

---

## 3. Multitarefa Cooperativa, `WAIT()` e `ForceCleanup`

### 3.1 Escalonador Cooperativo (`UpdateAll`)
Não existe preempção por hardware nem *threads* do SO por script — todas as threads rodam cooperativamente na *Update Thread* em ordem de prioridade (`Highest = 0` $\to$ `Normal = 1` $\to$ `Lowest = 2`; `Manual = 100` é atualizado explicitamente). Em cada frame:
1. Avança `timerA` e `timerB` por `dt * 1000 ms` (respeitando pausa global).
2. Executa instruções da thread até que ela execute `WAIT()`, finalize ou atinja o *watchdog*.

### 3.2 O Truque do Rollback de `PC` para `WAIT()` e Nativas Bloqueantes
`WAIT(ms)` não é um opcode especial — é uma **chamada nativa bloqueante comum** (`OP_NATIVE`, 4 bytes):
```cpp
// Na execução de OP_NATIVE (comprimento fixo = 4 bytes):
void ExecuteNativeOp(ScriptThread& thread, ScriptProgram& prog, uint8_t paramCount, uint8_t retSize, uint16_t nativeIdx) {
    NativeCallInfo info;
    info.paramCount = paramCount;
    info.params     = &thread.stack[thread.sp - paramCount];
    info.resultPtr  = (retSize > 0) ? info.params : nullptr;

    ScriptNativeFn fn = prog.resolvedNatives[nativeIdx];
    fn(info); // Pode alterar thread.state para Blocked (ex: WAIT, START_NEW_SCRIPT)

    if (thread.state != ThreadState::Running) {
        // ROLLBACK: recua o PC 4 bytes para re-executar esta mesma instrução no próximo frame!
        // Os parâmetros permanecem intactos na pilha.
        thread.pc -= 4;
        return; // Cede a CPU imediatamente para a próxima thread
    }

    info.CopyReferencedVectorsOut();
    thread.sp -= (paramCount - retSize);
}

// Implementação da nativa WAIT(int ms):
void Native_Wait(NativeCallInfo& info) {
    ScriptThread& t = *GetActiveThread();
    if (t.state == ThreadState::Running) {
        t.waitSeconds = info.GetInt(0) * 0.001f;
        t.state       = ThreadState::Blocked;
    } else { // Re-entrada nos frames seguintes enquanto Blocked
        t.waitSeconds -= GetScriptTimeStep();
        if (t.waitSeconds <= 0.0f) {
            t.waitSeconds = 0.0f;
            t.state       = ThreadState::Running; // Destrava: OP_NATIVE avança o PC!
        }
    }
}
```
O mesmo padrão permite que comandos como `START_NEW_SCRIPT` tentem alocar uma thread e, se o pool estiver cheio momentaneamente, mudem o estado para `Blocked` para tentar novamente no frame seguinte sem exigir código de *retry* no script.

### 3.3 `ForceCleanup` (Interrupção Limpa via Rebobinamento de Pilha)
Quando o jogador morre, é preso ou muda de Singleplayer para Multiplayer no meio de uma missão profundamente aninhada em sub-funções, matar a thread abruptamente deixaria o estado do fluxo inconsistente. O mecanismo de **`ForceCleanup`** resolve isso de forma elegante:
1. No início do `SCRIPT`, a missão chama `IF HAS_FORCE_CLEANUP_OCCURRED(flags)` — na primeira chamada, o runtime grava um *checkpoint* de execução (`forceCleanupPC = pc + 4`, `forceCleanupFP = fp`, `forceCleanupSP = sp`) e retorna `false`.
2. Antes de cada tick da thread, o motor avalia os gatilhos registrados (`PLAYER_KILLED_OR_ARRESTED`, `SP_TO_MP`, `PAUSE_MENU_TERMINATED`, `RANDOM_EVENTS`).
3. Se um gatilho disparar, o motor **rebobina `pc`, `fp` e `sp`** diretamente para o ponto salvo, empilha `true`, desbloqueia a thread e limpa `forceCleanupPC` — executando o bloco de limpeza customizado do script como se fosse uma exceção controlada!

---

## 4. Compilador de Scripts e Otimização

A linguagem de script (estilo Pascal/imperativo estruturado, *case-insensitive*) é compilada em um pipeline de 5 estágios:

```mermaid
flowchart LR
    A["Código .sc / .sch\n(USING, #IF, STRUCT, GLOBALS)"] --> B["Lexer + Pré-processador\n(Dedup USING, macros de build)"]
    B --> C["Parser LALR (AST)\n(Arena linear 256 MiB)"]
    C --> D["Emissão + Dead-Code Stripping\n(Emite apenas PROCs alcançáveis)"]
    D --> E["Peephole + Padding 16 KiB\n(Fusão de opcodes + alinhamento)"]
    E --> F["Pacote .sco (zlib + AES)\n+ Debug .scd (linha->PC)"]
    F --> G["Resource Compiler\n(Swap Endian + Rotate Natives -> .ysc)"]
```

- **Recursos da Linguagem**:
  - `USING "arquivo.sch"` com deduplicação global por hash (limite ~1.374 arquivos inclusos, profundidade 256) e diretivas condicionais (`#IF IS_FINAL_BUILD`, `IS_DEBUG_BUILD`, flags de plataforma).
  - Tipagem forte para handles nativos com herança opaca (`NATIVE PED_INDEX : ENTITY_INDEX`), enums estritos e *hash enums* (`HASH("nome")` resolvido em tempo de compilação), `STRUCT`, arrays fixos/variáveis e ponteiros de função (`TYPEDEF PROC`).
  - `TWEAK_INT` / `TWEAK_FLOAT`: compilados como variáveis editáveis em tempo real (via RAG) em builds de desenvolvimento, e dobrados em constantes literais em builds finais (`-final`).
  - `DEBUGONLY PROC`: removidos automaticamente em builds finais.
  - **`GLOBALS [0..63] TRUE`**: declara qual script mestre é proprietário de um bloco global específico e emite seus inicializadores e `globalsHash`.
- **Dead-Code Stripping por Alcance**: o emissor gera o corpo do `SCRIPT` primeiro e depois drena uma fila de funções efetivamente chamadas (`accumulatedCalls`). Qualquer função de biblioteca incluída via `USING` que não seja alcançável a partir do `SCRIPT` é completamente descartada — mantendo scripts de missão enxutos mesmo importando centenas de headers compartilhados.
- **Embaralhamento de Nativas**: ao salvar `.sco`, a tabela de hashes nativos é embaralhada e os índices em `OP_NATIVE` são remapeados; ao empacotar o recurso final, cada hash 64-bit sofre rotação de bits (`RotateRightN(hash, opcodeSize + i)`) revertida no carregamento.

---

## 5. Ponte Nativa (*Native Bridge*) e Marshaling SIMD

O motor expõe milhares de funções C++ organizadas em ~80 módulos temáticos (`commands_entity`, `commands_ped`, `commands_task`, `commands_vehicle`, `commands_camera`, `commands_hud`, etc.):

1. **Registro por Hash de 64 Bits**: macros geram *wrappers* tipados (`0` a `17` argumentos, retorno `void` ou valor) que registram cada função em uma tabela hash de 256 buckets (`7` entradas por nó encadeado) indexada pelo hash 64-bit da nativa.
2. **Resolução em *Load-Time***: assim que um `ScriptProgram` é carregado na memória, `Validate()` percorre `natives[0..N-1]`, resolve cada hash 64-bit na tabela e **sobrescreve o slot com o ponteiro de função C++ real**. Em runtime, `OP_NATIVE` faz uma chamada indireta em $O(1)$ sem nenhum lookup.
3. **Marshaling de Vetores (`ScriptVector` 24B vs `Vec3` SIMD 16B)**:
   - Na pilha 64-bit da VM, um vetor ocupa **3 slots `ScriptValue` consecutivos (`24 bytes`: `float x, pad, y, pad, z, pad`)**.
   - Já o tipo `Vector3` do motor C++ exige **alinhamento SIMD de 16 bytes** (`x, y, z, w` contíguos).
   - Para passagem **por valor**, o *wrapper* desempacota `params[N+0..2].Float` para um `Vector3` local.
   - Para passagem **por referência** (`Vector3&`), `NativeCallInfo` mantém um pequeno buffer alinhado de 4 `Vector3` + 4 ponteiros de origem (`orig[4]`): antes da chamada C++, copia os 3 floats da pilha para o buffer alinhado; após o retorno (se não bloqueou), `CopyReferencedVectorsOut()` grava `x, y, z` de volta nos slots espaçados de 8 bytes da pilha!

---

## 6. Runtime de Scripts, Posse de Recursos e Limpeza Automática

### 6.1 Orçamento de Memória e Pilhas Tipadas
O runtime aloca um *heap* dedicado de scripts (**~6,5 MiB** em release + **~2,4 MiB** de debug) e pools fixos de pilhas pré-dimensionadas em *words* de 8 bytes (configurados via arquivo externo de configuração):

| Perfil de Pilha | Tamanho (Words) | Bytes (x64) | Quantidade Típica | Uso |
| :--- | :---: | :---: | :---: | :--- |
| `MICRO` / `MINI` | `128` / `512` | `1 KB` / `4 KB` | `20` / `20` | Controllers mínimos e utilitários |
| `DEFAULT` | `1.424` | `11,4 KB` | `68` | *Script Brains*, eventos aleatórios, lojas |
| `SHOP` / `CELLPHONE` / `HUD` | `2.324` – `4.600` | `18` – `36 KB` | `1` – `6` | UI, celular, oficinas, menus |
| `MP_MISSION` / `TRANSITION` | `5.050` – `8.032` | `40` – `64 KB` | `19` / `1` | Missões e transições multiplayer |
| `FMMC_LAUNCHER` / `FREEMODE` | `24.000` / `33.750` | `192` / `270 KB` | `1` / `1` | Orquestrador do modo livre online |
| **`MISSION_STACK`** | **`53.000`** | **`424 KB`** | **`1`** | **Missão principal de história (Singleplayer)** |
| **`MP_CONTROLLER_STACK`** | **`70.500`** | **`564 KB`** | **`1`** | **Controlador de missões orientadas a dados (MP)** |

### 6.2 `ScriptHandler`, 45 Tipos de Recursos e Entidades de Missão vs. Ambiente
Cada thread ativa possui um **`ScriptHandler`** (pool de **83 handlers** ativos; em MP, até **50 componentes de rede** com máquina de estados `JOIN -> HANDSHAKING -> PLAYING -> LEAVE -> FINISHED` e migração de host após `60 s` / tentativas a cada `10 s`) que rastreia duas listas ligadas:
1. **Recursos (`ScriptResource`, 45 tipos)**:
   - *Recursos de Streaming* (`Model`, `AnimDict`, `TextureDict`, `ClipSet`, `CutFile`, `VehicleRecording`, `WeaponAsset`, `PTFXAsset`, `ScaleformMovie`, `StreamedScript`, etc.): requisitam o asset com `STRFLAG_MISSION_REQUIRED` e implementam **`LeaveForOtherScripts() == true`**.
   - *Recursos de Gameplay* (`RadarBlip`, `Camera`, `Checkpoint`, `CoverPoint`, `SequenceTask`, `Rope`, `Volume`, `SpeedZone`, `ScenarioBlockingArea`, `PatrolRoute`, `SyncedScene`, `Cutscene`, `Fire` com **`DetachOnCleanup() == true`** para o fogo apagar naturalmente em vez de sumir de repente).
2. **Entidades (`ScriptEntityExtension`, pool de ~700 entidades de script)**:
   - Ao criar uma entidade em script ou chamar `SET_ENTITY_AS_MISSION_ENTITY`:
     - Troca `populationType` de `AMBIENT` para **`MISSION`** (imune ao *despawn* do gerenciador de população).
     - Ativa rastreador de portais de interiores (`CPortalTracker`) para impedir que o interior onde o NPC de missão está seja descarregado.
     - Aplica padrões de IA de missão (ex.: nunca desistir do alvo, desabilitar roubo aleatório de veículo).
   - Ao chamar **`SET_ENTITY_AS_NO_LONGER_NEEDED(&handle)`**:
     - Reverte `populationType` para `AMBIENT`, destrava física congelada (`SetFixedPhysics(false)`), restaura colisão/visibilidade, desprotege o arquétipo no streaming, remove a `ScriptEntityExtension` e **zera a variável de handle no script** (evitando *use-after-release*).

### 6.3 Algoritmo Exato de Limpeza Automática ao Encerrar uma Thread
Ao final de cada frame do motor de scripts, `KillAllAbortedScriptThreads()` executa uma limpeza determinística em **4 passos** garantindo zero vazamentos de memória, blips órfãos ou overrides globais travados:

```mermaid
flowchart TD
    S1["1. Encerramento da Thread\n(Fim do SCRIPT / TERMINATE / Fault)"] --> S2["2. Reset de Overrides Globais\n(Se era Missão ou Evento Aleatório:\nrestaura densidade de tráfego, clima, max wanted,\ncontrole do jogador, bloqueios de cobertura/cenário, despacho)"]
    S2 --> S3["3. Desanexação de Entidades (m_ObjectList)\nSingleplayer: reverte todas para AMBIENT e limpa extensão.\nMultiplayer: se host saiu mas há participantes, migra posse;\ncaso contrário marca NoLongerNeeded."]
    S3 --> S4["4. Liberação de Recursos (m_ResourceList)\nSe DetachOnCleanup (ex: Fire): apenas desvincula.\nSe LeaveForOtherScripts (Streaming): consulta todos os outros\nScriptHandlers; só remove STRFLAG_MISSION_REQUIRED\nse NENHUM outro script ainda referenciar aquele asset!"]
    S4 --> S5["5. Reciclagem da Thread\nLibera refCount do ScriptProgram, devolve pilha ao pool,\nreseta status de ScriptBrain se aplicável."]
```

---

## 7. *Script Brains* (Scripts Orientados a Proximidade de Entidades e Pontos do Mundo)

Para evitar que scripts gigantes fiquem rodando o tempo todo checando distâncias para caixas eletrônicos, televisores, bancos, NPCs ambientais interativos ou pontos de interesse espalhados pelo mapa, o motor oferece o subsistema de **`ScriptBrains`** (até **`150` definições** e **`150` entidades na fila simultaneamente**, agrupadas por uma *bitmask* de 32 bits `setsEnabled` que separa Singleplayer de Multiplayer):

- **4 Gatilhos Suportados**:
  1. `PED_STREAMED` — dispara ao nascer um pedestre de determinado modelo (suporta chance percentual `1..100%`).
  2. `OBJECT_STREAMED` — dispara quando o jogador entra no raio de ativação (padrão **`5,0 m`**) de um prop/objeto específico (ex.: caixa eletrônico, cama, telescópio).
  3. `WORLD_POINT` — pontos estáticos de mapa (testam apenas distância 2D em XY, ignorando Z para prédios altos).
  4. `SCENARIO_PED` — dispara quando um NPC assume um cenário específico.
- **Máquina de Estados com Histerese (Evita Re-Disparo Imediato)**:
  ```mermaid
  stateDiagram-v2
      [*] --> WaitingInRange
      WaitingInRange --> LoadingScript: Jogador entra no raio\n(requisita .ysc com PRIORITY_LOAD)
      LoadingScript --> RunningBrain: Script carregado\n(inicia thread passando handle da entidade)
      RunningBrain --> WaitingOutOfRange: Thread encerra / aborta
      WaitingOutOfRange --> WaitingInRange: Jogador se afasta além do raio
  ```
  Assim, quando o jogador termina de usar um objeto e o script encerra, o *brain* só pode disparar novamente depois que o jogador se afastar do raio de ativação.
