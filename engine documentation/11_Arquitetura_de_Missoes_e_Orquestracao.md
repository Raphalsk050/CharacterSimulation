# 11 — Arquitetura de Missões, Orquestração de Campanha e Missões Orientadas a Dados

Construir uma campanha de mundo aberto com dezenas de missões interligadas, múltiplos protagonistas, transições sem tela de carregamento, checkpoints confiáveis e modos multiplayer exige muito mais do que "escrever scripts isolados". A arquitetura divide o problema em **6 camadas especializadas**:
1. **Controlador de Fluxo em *Strands* Paralelas** — uma VM de campanha orientada a dados com save mínimo e reparável.
2. **Sistema de Candidatos (*Mutex* Global)** — arbitragem de exclusividade e prioridades entre missões, eventos aleatórios e minigames.
3. **Gatilhos de Missão e *Lead-In* Sem Cortes** — pré-streaming de cena/mocap e passagem de bastão de entidades no frame 1.
4. **Anatomia Padrão de Script de Missão** — FSM hierárquica, contrato de falha sem *popping* e reconstrução unificada de estágios.
5. **Checkpoints, Snapshots, *Skip Stage* e Medalhas Passivas** — restauração integral de estado e rastreamento automático de objetivos.
6. **Missões Orientadas a Dados (Multiplayer e Criador de Missões)** — payloads JSON executados por um único controlador genérico em rede.

---

## 1. Controlador de Fluxo de Campanha (VM de *Strands* Paralelas)

Em vez de codificar a progressão da história em uma máquina de estados monolítica cheia de `if/else`, toda a campanha é modelada como **32 linhas de história paralelas (*Strands*)** — por exemplo: Prólogo, linha principal de cada protagonista, arcos de golpes (*Heists*), missões secundárias e final.

### 1.1 Tabela Plana de Bytecode + Pools Tipados Separados
No boot (ou ao carregar um save), inicializadores populam uma tabela global plana em RAM de até **`1.900` instruções de fluxo**, onde cada *Strand* ocupa uma fatia contígua `[lower, upper]`:
```cpp
struct FlowCommand {
    uint32_t        commandHash; // HASH_ENUM do opcode (estável entre patches!)
    FlowStorageType storageType; // Direct, Core(4 ints), CoreSmall(2 ints), Text, TextLarge, Comms, Script, Misc
    int32_t         poolIndex;   // Índice no pool tipado correspondente
};
```
- **Por que pools tipados separados?** Em arquiteturas antigas, usar uma única `struct` gigante para todos os comandos desperdiçava megabytes de memória global (pois comandos simples de 1 inteiro pagavam o tamanho de comandos com textos/ligações). Separar os operandos em pools específicos (`870` slots Core de 4 ints, `280` slots CoreSmall de 2 ints, `169` slots Comms, `53` TextLarge) reduz drasticamente o consumo de RAM.

### 1.2 Estado Persistente Mínimo e Auto-Reparo de Saves
Como o programa de fluxo é reconstruído deterministicamente no boot, o arquivo de save armazena **apenas os ponteiros de execução e registradores compartilhados**:
- **Por *Strand* (`32` entradas)**: `savedBitflags` (`Activated`, `Terminated`), `commandPos` (PC atual na fatia da strand) e **`commandHashID`** (hash único da instrução atual — se um patch inserir comandos no meio de uma strand, o motor detecta a divergência de hash e reposiciona o PC automaticamente!).
- **Registradores Globais Compartilhados**: arrays de `bool syncIDs[]` (barreiras entre strands), `bool flagIDs[]`, `int intIDs[]`, `int bitsetIDs[]`.
- **Histórico de Missões**: `completed`, `missionFailsNoProgress`, `missionFailsTotal`, `completionOrder`, `score`, `statCompletion`.

### 1.3 Escalonador com Orçamento de Frame e Opcodes de Fluxo
O `FlowController` executa em *time-slicing* processando apenas **`2` *strands* ativas por frame** em *round-robin*, com três regras especiais:
- **Lock-In de Missão**: enquanto uma missão está ativa, o controlador trava exclusivamente naquela *strand* até `MISSION_PROCESSING_MISSION_OVER`.
- **Fast-Track**: permite avançar múltiplos comandos não-bloqueantes no mesmo frame até encontrar um comando que retorne `STAY_ON_THIS_COMMAND`.
- **Pausa Automática**: congela durante autosaves ou reconstrução de fluxo de debug.

| Categoria de Opcode de Fluxo | Exemplos de Comandos | Comportamento |
| :--- | :--- | :--- |
| **Sincronização entre Strands** | `AWAIT_ACTIVATION`, `ACTIVATE_STRAND`, `KILL_STRAND`, `SEND_SYNCHRONISATION`, `AWAIT_SYNCHRONISATION` | Permite que duas histórias avancem em paralelo e se encontrem em pontos exatos de convergência |
| **Controle e Saltos** | `LABEL`, `GOTO`, `STRAND_GOTO`, `DO_FLAG_JUMPS`, `DO_INT_JUMPS`, `DO_BITSET_JUMPS`, `DO_CUSTOM_CHECK_JUMPS` | Bifurcações narrativas (ex.: escolha da abordagem silenciosa vs. agressiva de um golpe) |
| **Missões e Código** | `DO_MISSION_AT_BLIP(id, passLbl, failLbl)`, `DO_MISSION_NOW`, `DO_MISSION_AT_SWITCH`, `LAUNCH_SCRIPT_AND_FORGET`, `RUN_CODE_ID` | Dispara gatilhos no mapa, missões imediatas, trocas de personagem ou callbacks específicos |
| **Estado do Mundo** | `SET_BUILDING_STATE` (troca de IPL), `SET_DOOR_STATE`, `SET_WEAPON_LOCK_STATE`, `SET_SAVEHOUSE_STATE`, `SET_SHOP_STATE`, `SET_CHAR_HOTSWAP_AVAILABILITY`, `DO_BOARD_INTERACTION` | Mantém o mundo aberto coerente com o ponto exato da narrativa (prédios destruídos, lojas abertas, quadros de planejamento) |
| **Tempo e Comunicações** | `WAIT_IN_REAL_TIME`, `WAIT_IN_GAME_TIME`, `WAIT_UNTIL_GAME_HOUR`, `TEXT_PLAYER`, `PHONE_PLAYER`, `EMAIL_PLAYER`, `DISPLAY_HELP_TEXT` | Ritmo orgânico entre missões (ligações e SMS que chegam minutos depois de encerrar uma missão) |

---

## 2. Sistema de Candidatos (*Mutex* Global de Exclusividade)

Em um mundo aberto vivo, o jogador pode estar recebendo uma ligação, dirigindo em direção a um marcador de história e passando por um evento aleatório no exato mesmo frame. O **`CandidateController`** arbitra um **mutex global único** (`onMissionState`, `runningCandidateID`, `runningCandidateThread`).

### 2.1 Hierarquia de Prioridades (8 Níveis) e Matriz de Preempção
1. **`MUST_LAUNCH` (0)** — *fast-track* síncrono imediato (ignora a fila de arbitragem; usado para missões encadeadas sem retorno ao mundo aberto).
2. **`MEET_CHARACTER` (1)** — cena de *lead-in* já instanciada no mundo.
3. **`SELECTED_BY_PLAYER` (2)** — escolha explícita em menu/e-mail/botão.
4. **`REPLAY` (3)** — jogador aceitou reiniciar do checkpoint.
5. **`PLAYER_MADE_PHONECALL` (4)** $\to$ **`PHONECALL_TO_PLAYER` (5)** $\to$ **`CONTACT_POINT` (6)** (marcador de mapa) $\to$ **`RETRACTED` (7)**.

Além da prioridade, uma **matriz de compatibilidade entre ~19 tipos de atividade** (`STORY`, `STORY_PREP`, `STORY_FRIENDS`, `RANDOM_CHAR`, `RANDOM_EVENT`, `FRIEND_ACTIVITY`, `MINIGAME`, `RAMPAGE`, `SWITCH`, `DIRECTOR`, etc.) define regras de preempção:
- `OFF_MISSION` aceita qualquer atividade.
- `STORY` pode interromper `RANDOM_EVENT` e `SWITCH`, mas **não** interrompe um `MINIGAME` ou `FRIEND_ACTIVITY` já em andamento.
- `STORY_PREP` e `STORY_FRIENDS` podem preemptar `FRIEND_ACTIVITY` (absorvendo os amigos na missão).
- `RANDOM_EVENT` nunca preempta nada; e sempre que qualquer missão vence, o controlador dispara `FORCE_CLEANUP(RANDOM_EVENTS)` para encerrar eventos ambientais silenciosamente.

### 2.2 Protocolo de Estabilização em 2 Frames e *Watchdog*
Qualquer lançador chama `RequestMissionLaunch(id, priority, missionType)` a cada frame, entrando em uma fila de até **`8` candidatos simultâneos**:
1. O controlador aguarda **1 frame estável** (`currentCount == previousCount`) para garantir que múltiplos gatilhos disparados no mesmo frame tenham se registrado.
2. Filtra candidatos incompatíveis com o estado atual ou retratados, seleciona o sobrevivente de **menor valor de prioridade**, publica o vencedor e retorna `ACCEPTED` (e `DENIED` aos demais).
3. **Watchdog de Segurança**: se a thread vencedora (`runningCandidateThread`) deixar de existir sem chamar `MissionOver()`, o controlador detecta `!IsThreadActive()`, libera automaticamente o mutex global, restaura blips e desbloqueia convites de rede.

---

## 3. Gatilhos de Missão (*Mission Triggerer*) e *Lead-In* Sem Cortes

Um dos diferenciais técnicos de mundos abertos modernos é eliminar a "tela preta" ao iniciar uma missão: os personagens já estão na calçada/escritório conversando, a câmera desliza organicamente para a *cutscene* de captura de movimento (*mocap*) e o controle volta ao jogador sem nenhum corte brusco.

### 3.1 Particionamento de Bytecode e *Plugin VTable* de 12 Callbacks
Para não estourar o limite de tamanho de bytecode nem manter lógica de toda a campanha residente na RAM, os gatilhos são divididos em **4 scripts de gatilho por capítulo** (`Triggerer_A` .. `Triggerer_D`), descarregados permanentemente assim que seus arcos terminam.

Cada missão registra uma *vtable* de **12 ponteiros de função** (`RESET`, `REQUEST_ASSETS`, `RELEASE_ASSETS`, `HAVE_ASSETS_LOADED`, `CREATE`, `RELEASE`, `DELETE`, `UPDATE`, `AMBIENT_UPDATE`, `HAS_BEEN_TRIGGERED`, `HAS_BEEN_DISRUPTED`, `IS_BLOCKED`) operando sobre um **pool global compartilhado de entidades de gatilho** (`8` veículos, `18` NPCs, `8` props, `4` cordas, fila de carregamento e struct de diálogo). Quando a missão inicia, ela **herda instantaneamente a posse dessas entidades já vivas no mundo** no frame 1!

### 3.2 Ciclo de Vida de Aproximação, Disrupção e Passagem de Bastão
```mermaid
stateDiagram-v2
    [*] --> Far: Blip no mapa\n(se personagem errado < 8m: aviso + trava troca)
    Far --> SceneLoading: Jogador entra no raio de carga (ex: 150m)\nRequisita modelos, anims e fila de assets
    SceneLoading --> TimeOfDayGate: Assets carregados\n(se fora da janela de horário: corona de timelapse)
    TimeOfDayGate --> SceneCreated: Spawna NPCs/carros no pool compartilhado\n+ pré-carrega cutscene mocap!
    SceneCreated --> Far: Jogador se afasta (> 160m)\nDeleta entidades e descarrega assets
    SceneCreated --> Disrupted: Tiro, explosão ou dano nos NPCs/carros\n(NPCs fogem, exige afastar-se para rearmar)
    SceneCreated --> LeadInLocked: Jogador entra na zona de gatilho\n(trava celular/troca, reduz passo, timeout 12s,\npré-carrega .ysc da missão e stat_watcher)
    LeadInLocked --> HandOff: Synced scene de introdução conclui (> 0.99)\n+ SafetyGate OK + Candidate ACCEPTED
    HandOff --> [*]: Inicia thread da missão (53k words)\n+ entrega cutscene pré-carregada (CanStartCutscene)
```

- **Gate de Segurança (`IsItSafeToTrigger`)**: impede o disparo caso o jogador esteja caindo, em *ragdoll*, no ar, escalando, entrando em veículo, em combate ativo, trocando de personagem, em loja ou em chamada prioritária.
- **Passagem de Bastão da Cutscene**: o *triggerer* já iniciou o streaming da *mocap* dezenas de metros antes; ao lançar a thread da missão, invoca `SET_SCRIPT_CAN_START_CUTSCENE(missionThread)` transferindo a posse da *cutscene* pronta sem recarregar nada!

---

## 4. Anatomia de um Script de Missão Singleplayer

Scripts de missão típicos têm entre 10.000 e 18.000 linhas e seguem uma arquitetura disciplinada de **máquina de estados hierárquica**:

```cpp
// Estrutura canônica de um script de missão Singleplayer
void MissionScriptMain() {
    if (HasForceCleanupOccurred(FORCE_CLEANUP_DEATH | FORCE_CLEANUP_ARREST | FORCE_CLEANUP_SP_TO_MP)) {
        NotifyFlowForceCleanup();
        MissionCleanup(); // Execução obrigatória em 1 único frame!
        TerminateThisThread();
    }

    SetMissionFlag(true);

    while (true) {
        #ifdef DEBUG_BUILD
            UpdateDebugSkipMenu(); // Z-Menu (estágios), S (Pass), F (Fail), J/P (Avançar/Voltar)
        #endif

        switch (missionStage) {
            case STAGE_INIT:        UpdateInitOrReplayFastForward(); break;
            case STAGE_INTRO_CUT:   UpdateIntroCutscene();           break;
            case STAGE_TRAVEL:      UpdateTravelAndDialogue();       break;
            case STAGE_COMBAT:      UpdateCombatAndObjectives();     break;
            case STAGE_ESCAPE:      UpdateEscapeAndPass();           break;
        }

        EvaluateFailConditions(); // Checagem contínua de falha (aliado morto, carro destruído, abandono >200m)
        Wait(0);                  // Cede 1 frame à VM cooperativa
    }
}
```

### Contratos Críticos de Engenharia de Missão
1. **Regra do Hold de Falha (`SafeToCleanup`)**: ao falhar uma missão, o script notifica `MissionFailed(failReasonLabel)` e entra em `while (!GetMissionFlowSafeToCleanup()) Wait(0);` **antes** de rodar `MissionCleanup()`. Isso mantém atores, destroços e veículos vivos na cena durante todo o efeito de câmera lenta (`0,2x` $\to$ `0,075x`) e o *fade-out*, evitando que objetos desapareçam na frente da câmera antes da tela escurecer.
2. **Limpeza em 1 Frame (`MissionCleanup`)**: nunca pode conter `Wait()`. Restaura nível máximo de procurado, clima, *timecycle*, bloqueios de loja, músicas (`*_FAIL`) e libera entidades — **deletando imediatamente** se a tela estiver preta (`IsScreenFadedOut()`) ou marcando `NoLongerNeeded` se ainda visível.
3. **Unificação entre *Z-Menu* (Debug) e *Checkpoint Replay***: os designers escrevem **uma única função `ManageSkip(targetStage)`** por missão que desmonta o estado atual, teletransporta o jogador/aliados/veículos e carrega exatamente os assets daquele estágio. Em desenvolvimento ela serve para testar qualquer trecho via tecla `Z`; no jogo final, é exatamente a mesma rotina invocada pelo sistema de Checkpoints!
4. **Streaming por Estágio + Diálogo + *Synced Scenes***: cada estágio encapsula triplas `RequestAssets` / `HaveAssetsLoaded` / `ReleaseAssets`; diálogos registram atores por slot (`AddPedForDialogue`) e disparam conversas pré-carregadas (`CreateConversation`) com prioridade e *ducking* automático; interações coreografadas no motor (ex.: abrir porta, briga em cima de veículo em movimento) usam `CreateSynchronizedScene` sincronizando múltiplas entidades e câmeras em um relógio único (`phase ∈ [0, 1]`).

---

## 5. Checkpoints, Snapshots, *Skip Stage* e Medalhas Passivas

### 5.1 Snapshots Duplos e Restauração Sem Artefatos
O sistema mantém dois snapshots completos (`SnapshotStruct`):
- **`startSnapshot`**: capturado no instante em que a missão começa (usado para reinício completo ou quando o jogador rejeita o replay e retorna ao mundo aberto).
- **`stageSnapshot`**: atualizado sempre que a missão chama `SetReplayMidMissionStage(stageInt, "Nome", isFinalCheckpoint)` (estritamente monotônico).

Cada snapshot grava: protagonista ativo, hora do dia, clima e fator de interpolação, posição/rumo/procurado/paraquedas do jogador, veículo atual (posição, velocidade e todas as modificações visuais/mecânicas), estado de companheiros e, **para todos os 3 protagonistas**, dinheiro, colete, roupas/variações, tatuagens, arsenal completo com acessórios e barra de habilidade especial (garantindo vida mínima **`150`** na restauração).

### 5.2 Máquina de Estados do `ReplayController` e Regra das 3 Falhas (*Skip Stage*)
```mermaid
stateDiagram-v2
    [*] --> SlowMoBlur: Falha detectada\n(2s em 0.2x -> 4s em 0.075x + UI de Falha)
    SlowMoBlur --> FailScreen: Exibe opções\n(Tentar Novamente / Sair / Pular Estágio se >= 3 falhas)
    FailScreen --> Accepting: Jogador aceita Replay ou Skip\n(libera SafeToCleanup -> missão encerra)
    FailScreen --> Rejecting: Jogador recusa\n(libera SafeToCleanup -> restaura startSnapshot)
    Accepting --> WarpAndLoad: Restaura stageSnapshot + teleporte em 7 fases\n(LoadScene em esfera no destino)
    WarpAndLoad --> Relaunch: FlowController relança o .ysc da missão do zero\n(STAGE_INIT detecta IsReplayInProgress -> ManageSkip)
```
- **Regra das 3 Falhas Consecutivas (`SHITSKIP_MAX = 2`)**: na 1ª falha no estágio $S$, o controlador registra $S$ como estágio observado sem incrementar o contador (`failsNoProgress = 0`); na 2ª falha no mesmo estágio, incrementa para `1`; na 3ª falha, atinge `2 >= SHITSKIP_MAX` e oferece o botão **"Pular Estágio"**. Se o jogador aceitar, `ManageSkip` avança diretamente para `stage + 1` (ou conclui a missão se era o checkpoint final), limitando a nota final da missão a 50% (Bronze).

### 5.3 Rastreamento Passivo de Medalhas de Ouro (`MissionStatWatcher`)
Um script observador paralelo roda junto com a missão, alimentado por protótipos de métricas (`17` tipos: **passivos** como tempo total, precisão de tiros por protagonista, *headshots* em uma lista de até `64` inimigos observados, dano sofrido em veículo, velocidade máxima, inocentes mortos, uso de habilidade especial; e **ativos** via flags booleanas ou contadores reportados pelo script).

- **Invalidação Automática**: usar checkpoint invalida objetivos de tempo/precisão/dano; usar táxi, *cheats* ou *skip* aplica penalidades específicas.
- **Fórmula de Pontuação e Medalha**:
  $$\text{Porcentagem} = \begin{cases} 50\% & \text{se usou Skip Stage} \\ 100\% & \text{se todos os objetivos visíveis foram cumpridos} \\ \left\lceil 50 + 50 \cdot \frac{\text{objetivos cumpridos}}{\text{objetivos totais}} \right\rceil & \text{caso contrário} \end{cases}$$
  - **`100%`** $\implies$ **Ouro (3)** | **`> 50%`** $\implies$ **Prata (2)** | **`≤ 50%`** $\implies$ **Bronze (1)**.

---

## 6. Missões Orientadas a Dados (Multiplayer e Criador de Missões)

Enquanto missões de história Singleplayer são scripts artesanais sob medida (10k–18k linhas cada), escalar para centenas de missões cooperativas, golpes online, modos adversários e conteúdo criado por jogadores (UGC) exige uma **arquitetura 100% orientada a dados**.

| Aspecto | Missões Singleplayer (Script Sob Medida) | Missões Multiplayer / UGC (Orientadas a Dados) |
| :--- | :--- | :--- |
| **Definição da Missão** | Código compilado `.sc` $\to$ `.ysc` específico por missão | **Payload JSON na nuvem** desserializado em runtime (`DATAFILE_*`) |
| **Armazenamento em RAM** | Estáticos da pilha (`53.000` words) | **2 blocos globais dedicados**: `MissionRulesStruct` + `MissionEntitiesStruct` |
| **Execução** | FSM escrita à mão para cada missão | **1 único controlador genérico** (`70.500` words) com **37 tipos de objetivos** |
| **Autoria e Teste** | Editor de texto + compilador + *Z-Menu* | **Criador In-Game** (câmera livre posiciona entidades/regras e testa na hora) |

### 6.1 Estrutura do Payload e Controlador Host-Autoritativo
1. **Payload em 2 Blocos Globais**:
   - **Bloco de Regras**: tipo/subtipo da missão, mais de 30 *bitsets* de opções, até **`4` equipes**, vidas, clima/hora, regras de furtividade/aggro, variações, e tabela de condições por equipe (até **`17` regras priorizadas por equipe** e até `4` checkpoints de reinício).
   - **Bloco de Entidades**: todas as entidades colocadas no mundo — até **`80` NPCs** (teto simultâneo de 50), **`32` veículos**, props estáticos/dinâmicos, pickups, objetos interativos, portas, pontos de cobertura, trens, **`60` pontos de spawn** e **`32` zonas espaciais**.
2. **Execução Distribuída (Host vs. Clientes)**:
   - Todos os jogadores executam `ProcessClient()` a cada frame; apenas o **Host do script** executa `ProcessServer()`, replicando a progressão por meio de blocos de *Broadcast Data* (`serverBD` para estado global/regras e `playerBD[]` por participante).
   - **Ciclo de Estados**: `INIT` (host sorteia variações, carrega IPLs/interiores e cria entidades sincronizadas) $\to$ `INTRO_CUTSCENE` $\to$ `RUNNING` $\to$ `MISSION_OVER` $\to$ `LEAVE` $\to$ `END`.
3. **Motor de Objetivos Genéricos (37 Regras)**:
   - Cada equipe avança por `currentHighestPriority[team]` executando lógicas componíveis (`GET_AND_DELIVER`, `KILL`, `PROTECT`, `GO_TO`, `CAPTURE`, `KILL_PLAYERS`, `GET_AND_HOLD`, `PHOTO`, `MINIGAME`, `CROWD_CONTROL`, `DESTROY`, `LEAVE_LOCATION`, `LOOT_THRESHOLD`, `POINTS_THRESHOLD`, `SCRIPTED_CUTSCENE`, etc.) combinadas com gatilhos de diálogo, *aggro* e ondas de perseguição.
4. **Ciclo Fechado de Autoria (*In-Game Mission Creator*)**:
   - Designers (em modo de desenvolvimento) e jogadores (nos criadores públicos de Corrida, Mata-Mata, Captura e *Last Team Standing*) posicionam entidades, câmeras, rotas de patrulha e regras ao vivo no mapa, preenchendo os dois blocos globais diretamente na RAM, **testam imediatamente** lançando o controlador genérico em modo de teste e serializam o resultado de volta para JSON na nuvem sem recompilar nenhum binário.
