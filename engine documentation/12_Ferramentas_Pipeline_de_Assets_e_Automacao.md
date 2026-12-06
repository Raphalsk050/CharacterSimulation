# 12 — Ferramentas de Produção, Pipeline de Assets, Edição em Tempo Real e Automação

Construir e manter um mundo aberto com dezenas de milhares de arquivos de geometria, texturas, animações, colisões, diálogos e arquivos de calibragem exige um ecossistema de ferramentas tão sofisticado quanto o próprio motor de jogo. A engenharia de ferramentas organiza-se em **6 pilares integrados**:
1. **Asset Pipeline Orientado a Grafo (DAG)** — declaração de dependências, *dirty-checking* incremental e execução distribuída.
2. **Exportadores DCC e Representação Intermediária (`SceneXml`)** — desacoplamento total entre ferramentas de arte (3ds Max / MotionBuilder) e plataformas-alvo.
3. **Compilador de Recursos Binários e Empacotamento RPF** — alocação em heaps fixos, cabeçalho `RSC7` e ordenação física de disco (LSN).
4. **Reflexão e Metadados (`.psc` $\to$ `.meta` / `.pso`)** — carregamento *zero-copy* com mini-VM de *fixup* e tolerância a evolução de schema.
5. **Geradores Offline de Mundo (*Headless Bakers*)** — NavMesh, grafo viário, mapa de alturas e malha acústica extraídos direto da física real do motor.
6. **Edição em Tempo Real (*Live Editing*), Autoria Especializada e Fazenda de Automação** — protocolo binário de widgets (RAG), servidor HTTP REST embarcado, editores visuais (Diálogo/Animação/Streaming) e build farm acionada por controle de versão.

---

## 1. Asset Pipeline Orientado a DAG (Content Tree & Motor N-Pass)

### 1.1 Grafo de Conteúdo (`ContentTree`) e Separação Nó vs. Processo
Todo o fluxo de conversão do estúdio é declarado em um **Grafo Acíclico Dirigido (DAG)** modularizado em arquivos GraphML compostos via `XInclude` (permitindo que DLCs herdem e fundam o grafo base do jogo principal):
- **Nós (`ContentNode`) são puramente passivos**: representam `File`, `Asset` (tipado por plataforma), `Directory`, `RegexDirectory` ou `ArchiveFile`.
- **Arestas (`Process`) concentram toda a inteligência**: vinculam `Inputs`, `Outputs`, `AdditionalDependentContent` (arquivos que não entram na conversão direta, mas disparam sincronização e *dirty-check*, como catálogos de tipos usados para ordenar um pacote), `ProcessorClassName`, estado (`Initialised` $\to$ `Prebuilding` $\to$ `Prebuilt` $\to$ `Built` / `Discard`) e parâmetros chave-valor.
- **Descoberta por Plugins (MEF)**: processadores concretos (`Map`, `Bounds`, `Texture`, `Animation`, `Cutscene`, `Vehicle`, `Character`, `Platform/Resource`) são carregados dinamicamente como plugins e podem declarar `[SeparatePass]` para forçar sincronização entre estágios.

### 1.2 Ciclo de Execução em 3 Fases (Motor Padrão e Motor N-Pass)
```mermaid
flowchart LR
    P1["1. Prebuild (Expansão DAG)\nProcessadores expandem arestas de alto nível\nem cadeias concretas + sincronizam dependências no SCM"]
    P2["2. Dirty-Check & Cache\nVerifica existência, mtime de Inputs e\nAdditionalDependentContent + propagação no DAG"]
    P3["3. Prepare & Build Distribuído\nGera tarefas XGE/IncrediBuild com dependências\n+ Parse de Logs + Touch mtime (+1ms)"]
    P1 --> P2 --> P3
    P3 -->|"Motor N-Pass (SeparatePass):\ninspeciona outputs recém-gerados"| P1
```
- **Proteção contra Concorrência**: o conversor adquire um *mutex* nomeado global (`timeout 1500 ms`) para impedir corrupção de cache por duas conversões locais simultâneas.
- **Dirty-Checking Baseado em Timestamp + Grafo**: um processo só é reconstruído se (a) *force rebuild* estiver ativo, (b) algum output não existir ou diretório estiver vazio, (c) qualquer input ou dependência auxiliar tiver `mtime` mais recente que o output (com tabela de cache em memória para não saturar o sistema de arquivos), ou (d) um processo ancestral estiver sujo.
- **Proteção contra *Clock Skew* Distribuído**: após a execução em máquinas remotas na rede (XGE/IncrediBuild), o motor ordena topologicamente os processos concluídos e ajusta o `mtime` de cada output para `maxInputMtime + 1 ms`, impedindo falsos rebuilds em cascata no próximo disparo.

### 1.3 Cadeias Especializadas de Processadores
- **Mapas**: Extração paralela de zips $\to$ **Asset Combine** (funde malhas/texturas LOD por distrito em dicionários compartilhados) $\to$ **Metadata** (gera `.ityp`/`.imap`) $\to$ **BoundsProcessor** (constrói BVHs e colisores compostos `.ibn`) $\to$ **Occlusion** (caixas e malhas de oclusão Hi-Z) $\to$ **Instance Placement** (espalha vegetação/props proceduralmente a partir de máscaras de imagem) $\to$ conversão de plataforma.
- **Animação e Cutscenes**:
  - *In-Game*: `Coalesce` (agrupa clipes) $\to$ `Compress` $\to$ `PostProcess` $\to$ metadados de dicionário.
  - *Cutscenes*: cadeia de **14 estágios** (`Preprocess`, `SliceDice`, `Section` — fatiando animações por corte de câmera para streaming contínuo —, `MergeFacial`, `MergeLights`, `MergeSubtitles`, `InjectDof`, `Concatenation`, `Finalise`).
- **Conversão de Plataforma**: agrupa arquivos independentes em lotes de até **`8 MB`** ou **`10` arquivos** por tarefa remota do *Resource Builder*, seguido pelo gerador de manifesto (`_manifest`) e empacotamento final em RPF.

---

## 2. Exportadores DCC e Representação Intermediária (`SceneXml`)

Para que artistas trabalhem no 3ds Max / MotionBuilder sem depender de hardware de console nem reexportar a cena inteira ao mudar um shader de plataforma, a exportação produz sempre um **par independente de plataforma**: um **`.zip` de assets brutos** + um **`SceneXml` (`.xml`)**.

### 2.1 Arquitetura Modular de 4 Estágios do Exportador (REX)
1. **Filter**: seleciona subárvores da cena (`MeshHierarchy`, `BoneRoot`, `BoundHierarchy`, `Locator`, `Particle`, `Cloth`).
2. **Converter**: traduz objetos do DCC para representações genéricas (`Drawable`, `Bound`, `Skeleton`, `Animation`, `Fragment`, `Cloth`).
3. **Processor**: otimizações intermediárias (fusão de malhas e combinação de colisores).
4. **Serializer**: grava arquivos independentes (`.mesh`, `.bnd`, `.skel`, `.anim`, `entity.type`).

### 2.2 O Contrato `SceneXml` e Serialização de Mapa
Cada `<object>` no `SceneXml` preserva:
- **GUID persistente** (mantém vínculos estáveis entre reexportações mesmo quando objetos são renomeados), transformações locais/mundiais, AABBs, referências externas (*XRefs*) e overrides por plataforma.
- **Hierarquias de LOD**: cadeia completa `HD -> LOD -> SLOD1 -> SLOD2 -> SLOD3 -> SLOD4` + links de proxies de sombra.
- **Interiores (MILOs)**: estrutura `Interior -> Room` (AABB, hash de *timecycle*, sala `0` implícita de limbo) e `Portal` (4 vértices expandidos em `10 cm`, salas conectadas `A/B`, até 4 portas/janelas anexadas, distância de fade).
- **Luzes e Oclusores**: propriedades de luzes locais, *coronas*, planos de corte e caixas/malhas de oclusão particionadas espacialmente.

A partir desse único `SceneXml`, serializadores produzem os arquivos `.ityp` (definições de arquétipos, interiores e extensões) e `.imap` (instâncias posicionadas particionadas em contêineres estáticos, *streamados*, longos, críticos e oclusão).

---

## 3. Compilador de Recursos Binários (`RSC7`) e Empacotamento RPF7

### 3.1 Compilação de Recursos em Heaps Sintéticos Fixos
O *Resource Builder* (controlável por scripts Lua/CLI) transforma arquivos independentes (`i*`, como `.idr`, `.itd`, `.ibn`, `.imap`) em binários nativos prontos para *streaming* (substituindo o prefixo pela letra da plataforma, ex.: `.ydr`, `.ytd`, `.ybn`, `.ymap` em Win64):

1. **Redirecionamento de Alocador**: ativa dois heaps sintéticos em endereços fixos:
   - **Heap Virtual (CPU — structs, ossos, tabelas)**: base `0x50000000`.
   - **Heap Físico (GPU/VRAM — texturas, vértices, índices)**: base `0x60000000`.
   - Folhas do *Buddy Allocator*: `8192 B` (Virtual e Físico em PC/Gen8; `4096 B` / `5504 B` em consoles antigos).
2. **Passada de Serialização (`DeclareStruct`)**: cada classe C++ declara todos os seus ponteiros internos e aplica *endian-swap* para a plataforma-alvo.
3. **Cabeçalho `RSC7` (16 bytes)**: grava assinatura `'RSC7'`, versão e dois campos de 32 bits `datResourceInfo` (Virtual e Físico) codificando `LeafShift` e contagens de blocos de até **`128` chunks** (`Head16..Head2`, `BaseCount`, `Tail2..Tail16`).
4. **Carregamento em Runtime (*Placement*)**: o motor lê os chunks direto nas páginas alocadas pelo *Buddy Allocator* (Módulo 08) e o construtor `T(datResource&)` soma o deslocamento real de cada página aos ponteiros que estavam em `0x50000000`/`0x60000000` — resultando em instâncias C++ nativas prontas para uso quase instantaneamente!

### 3.2 Formato de Arquivo RPF7 e Ordenação Física LSN
O empacotador RPF7 combina busca rápida em RAM com leitura sequencial contínua em disco:
- **Cabeçalho (`16 B`)**: magic `'RPF7'`, contagem de entradas, tamanho do *Name Heap* (com shift configurável suportando de `64 KB` a `512 KB`) e ID da chave de criptografia.
- **Tabela de Entradas (`16 B` cada)**: offset do nome, tamanho consumido (`24 bits`, até `16 MB`; arquivos maiores escondem o tamanho real de 32 bits em offsets embaralhados no início do payload), **`fileOffset` alinhado em setores de `512 bytes`** (`<< 9`, endereçando até `4 GB`), bit `isResource`, e união com metadados de diretório, arquivo normal ou `datResourceInfo` (no caso de recursos `RSC7`, o cabeçalho de 16 bytes do arquivo é movido para a entrada da tabela).
- **Compressão e Criptografia**: arquivos normais (exceto vídeos/áudio/RPF aninhado) usam *raw deflate* (`zlib`) ou LZX; tabela de entradas, nomes e arquivos são cifrados com AES (e seleção de chave *TransformIT* derivada de `(hash(nome) + tamanho) % numKeys` em x64/Gen8).
- **O Segredo da Ordenação Física (Busca Alfabética vs. Disco em LSN)**:
  - A **tabela de entradas em RAM** é ordenada **alfabeticamente por diretório** para busca binária $O(\log n)$.
  - Os **payloads no disco**, porém, são gravados na **ordem de inserção** produzida pelo `RpfSort` guiado pelo ITYP:
    1. `_manifest` $\to$ 2. `ITYP` $\to$ 3. `IMAP` $\to$ 4. `BoundsDict` $\to$ 5. `Bounds` $\to$ 6. `ClipDict` $\to$ 7. **Clusters por arquétipo: `TXD` $\to$ `Drawable` $\to$ `Fragment` $\to$ `DrawableDict`** $\to$ 8. Restante.
  - Isso garante exatamente a propriedade `depLSN <= masterLSN` explorada pelo algoritmo de elevador C-SCAN do Módulo 08!

---

## 4. Reflexão e Metadados (`.psc` $\to$ C++ $\to$ `.meta` / `.pso`)

Em vez de escrever parsers manuais para centenas de tabelas de calibragem (armas, veículos, física, clima, IA, população), todo dado estruturado usa um sistema unificado de reflexão:

1. **Schema `.psc` e Geração de Código (`parCodeGen`)**: structs e enums são declarados em XML (`.psc` ou comentários estruturados no header). O gerador emite `*_parser.h` com descritores estáticos de membros, offsets e hooks de auto-registro (`PAR_PARSABLE` / `PAR_SIMPLE_PARSABLE`). Em builds finais, strings de nomes são eliminadas em favor de hashes de 32 bits.
2. **Três Formatos Suportados**:
   - **XML (`.meta`)**: legível e versionável no controle de código durante o desenvolvimento.
   - **RBF (Binary XML)**: árvore binária compacta intermediária.
   - **PSO (*Parser Serialized Object*, `.ymt`/`.ymap`/`.ytyp`)**: formato binário de produção compilado offline pelo *Resource Builder* (com validação opcional de isomorfismo de layout via dump `.#esd`).
3. **Carregamento *Zero-Copy* com Mini-VM de *Fixup* (PSO)**:
   Um arquivo PSO embute tanto as instâncias (`PSIN`) quanto o catálogo exato do schema (`PSCH`) usado para gerá-lo:
   - **Caminho Rápido Isomórfico (*In-Place*)**: se o schema embutido `PSCH` coincide byte-a-byte com o layout C++ atual em runtime, o motor mapeia o buffer diretamente na memória **sem alocar objetos individuais** e executa um pequeno bytecode de *fixup* (`SET_U32`/`SET_U64` para restaurar *vptrs*, `ID_TO_POINTER` convertendo `psoStructId` de 32 bits `[12b arrayIdx | 20b offset]` em ponteiros nativos, `FIXUP_ATARRAY`, `FIXUP_ATSTRING`, `STARTLOOP`/`ENDLOOP` e `CALL_FN` para callbacks `onPostLoad`).
   - **Fallback Seguro (*Schema Mismatch*)**: se um programador adicionou ou reordenou campos na struct C++ e o PSO ainda é antigo, o loader detecta a divergência e desserializa campo a campo usando o schema embutido — evitando *crashes* silenciosos durante desenvolvimento paralelo.

---

## 5. Geradores Offline de Mundo (*Headless Engine Bakers*)

Uma decisão arquitetural brilhante para garantir consistência 100% entre o que o jogador pisa e o que a IA enxerga é **não reimplementar física nem carregamento de mapa em ferramentas separadas**. Os quatro grandes geradores offline linkam um **motor do jogo em modo *headless* (`LevelProcessTool`)** que inicializa streaming, colisores estáticos, portais e água, varre o mapa setor por setor e exporta a geometria exata de runtime:

| Gerador Offline | Entrada | Pipeline de Processamento | Saída Runtime |
| :--- | :--- | :--- | :--- |
| **NavMesh Generator** | Setores `.tri` (~`150 × 150 m`, ~3.600 tiles) com flags de calçada/escada/água/interior | **6 estágios**: (1) Exportação `.tri` $\to$ (2) Octree/Voxel RLE + amostragem multicamada de alturas (suporta pontes/andares) + triangulação + decimação $\to$ (3) Fusão em polígonos convexos (`.inv`) $\to$ (4) Costura de bordas entre tiles $\to$ (5) Análise de escaladas, quedas, ilhas isoladas e **cobertura tática de IA** $\to$ (6) **NavMesh Hierárquico** (blocos $N \times N$ para pathfinding de longa distância) | `.ynv` (NavMesh + Hierárquico) |
| **Road Paths Generator** | `paths.IPL` (até `100.000` nós e `100.000` links, `2.500` junções virtuais) | Insere nós de espaço aberto (`30 m`), funde nós próximos, detecta ruas sem saída e faixas de conversão, calcula grupos de conectividade (*flood-fill*), executa **raycast contra a física real** para ajustar altura `Z` e inclinação lateral (*camber/tilt*) das pistas, pré-processa cruzamentos e gera a rede de **luzes distantes de tráfego** | `.ynd` (regiões de grafo viário) |
| **HeightMap Generator** | Mesmos setores `.tri` + polígonos de água (`[-4000,-4000]` a `[+4500,+8000]`) | Classifica triângulos por flags (`Mover`, `Weapon`, `Vehicle`, `Road`, `Stairs`, `Water`, `Interior`), rasteriza camadas de altura mínima/máxima (e modo `-underwater` invertendo `Z` para batimetria do fundo do mar) | Mapas de altura e água (streaming, clima, helicópteros) |
| **Audio Occlusion Mesh** | Mesmos setores `.tri` | **Pipeline Recast customizado** para propagação sonora usando um "agente ultrafino" (**altura `0,1 m`**, **raio `0,1 m`**, célula `0,39 m`, inclinação `45°`, máx. 6 vértices/polígono): voxelização $\to$ campo de distância $\to$ regiões *watershed* $\to$ contornos $\to$ polígonos convexos (`.agi`) $\to$ costura de portais acústicos entre tiles | `.iam` $\to$ malha acústica de oclusão/propagação |

---

## 6. Edição em Tempo Real (*Live Editing*), Autoria e Automação

### 6.1 RAG (*Remote Agent GUI*) e Sistema de *Bank Widgets*
Para ajustar física, IA, câmeras, shaders ou depurar missões sem recompilar nem reiniciar o jogo (compilado sob `#if __BANK` e removido em `__FINAL`):
- **Árvore Intrusiva + Carregamento Preguiçoso**: `BankManager` mantém uma árvore de `Bank -> Group -> Widget` (sliders tipados, toggles, combos, vetores, matrizes, cores, curvas, controles VCR, injeção de gamepad). Bancos usam registro preguiçoso (`RegisterBank`), só instanciando filhos quando um desenvolvedor abre aquele painel.
- **Handshake e Multiplexação de Portas TCP**:
  1. O jogo conecta ao Proxy no PC na **porta `2000`** enviando versão de protocolo (`2.0`), plataforma e build.
  2. O Proxy aloca uma porta base e abre canais multiplexados dedicados: `+0` Widgets, `+1` Log/TTY, `+2` Eventos/Input, `+3` Profiler, `+4..+9` Canais de usuário (incluindo Console Remoto na porta fallback **`5050`**).
- **Framing Binário (12 bytes) + Coalescência em `8 KB` + Custo Zero em Bancos Fechados**:
  ```cpp
  struct WidgetPacketHeader {
      uint16_t length;   // Payload em bytes (máx. 500 B -> pacote máx. 512 B)
      uint16_t command;  // CREATE=0, DESTROY=1, CHANGED=2, FILL_COLOR=3, READ_ONLY=4, USER=5+
      int32_t  typeGuid; // FourCC de 4 bytes (ex: 'slfl' slider float, 'tgbo' toggle bool, 'vec3')
      uint32_t widgetId; // ID único em mapa intrusivo O(1)
  };
  ```
  - A cada frame no `BankManager::Update()`: (1) recebe e aplica pacotes entrantes (atualizando `prevValue` para evitar *echo loop* e disparando callbacks), (2) faz *dirty-check* **apenas em grupos com contador `openCount > 0`** (bancos fechados custam zero CPU/rede!), e (3) descarrega o buffer coalescido de **`8 KB`** comprimido via TCP.
- **Proxy Multi-Ferramenta (`ProxyHub`)**: desacopla o jogo dos clientes UI (serviço de descoberta JSON na **porta `10000`** + contratos WCF `IWidgetService`, `IConsoleService`, `IInputService`), permitindo que UIs, editores e scripts automatizados conectem e desconectem sem reiniciar o console. Os próprios scripts de missão criam widgets dinâmicos via nativas (`START_WIDGET_GROUP`, `ADD_WIDGET_FLOAT_SLIDER`).

### 6.2 Servidor HTTP REST Embarcado (`porta 7890`) e *Live Map/Metadata Editing*
Em builds de desenvolvimento, o próprio jogo hospeda um servidor HTTP REST embarcado (**CivetWeb na porta `7890`**, 4 worker threads):
- Subsystems expõem qualquer singleton reflexivo (`PAR_SIMPLE_PARSABLE`) via `parRestRegisterSingleton()` (Câmera, Veículos/Cores, Armas, VFX, População, Pedestres, Mapa).
- **`MapLiveEdit` Bidirecional (3ds Max $\leftrightarrow$ Jogo)**: mantém um mapa `guid -> Entity*` da seção carregada; mover, escalar, deletar ou ajustar distâncias de LOD no 3ds Max envia payloads XML via HTTP PUT/POST para o jogo instantaneamente — e ajustes feitos dentro do jogo retornam ao 3ds Max pelo endpoint `Scene/OutgoingChanges`.
- **`MetadataEditor`**: lê os mesmos schemas **`.psc`** para gerar automaticamente a interface de edição de qualquer arquivo `.meta` e sincroniza alterações ao vivo com o console via HTTP REST, sem reconstruir nenhum RPF.

### 6.3 Ferramentas Especializadas de Autoria e Diagnóstico
1. **DialogueStar (Narrativa e Voz)**:
   - Hierarquia `MissionDialogue -> Conversation -> Line` (salva em XML `.dstar`), com importação direta de roteiros Word (`[Mocap]`, `[Random]`, `[Phone]`).
   - Cada fala referencia o personagem por `CharacterGuid`, valida nomes de WAV, e empacota metadados críticos em strings compactas lidas pelos scripts (`SLLine`: falante/ouvinte/tipo de áudio; `LFLine`: bits de *interruptible*, *ducking* de rádio/trilha sonora, audibilidade `Normal/Clear/Critical/LeadIn/Ambient`, submix de headset e alto-falante do controle) gerando tabelas `.gxt2` e ganchos de áudio/legenda.
2. **MoVE (*Motion Visual Editor* — Máquinas de Estado de Animação)**:
   - Editor de grafos hierárquicos (`.mtf`) com máquinas de estado aninhadas, árvores de *blend* (`MotionTree`), condições de transição, sinais tipados, sub-redes (XRefs) e depuração ao vivo conectada via RAG.
   - Compila `.mtf -> .imvf` (XML) $\to$ **`makenetwork` $\to$ `.mrf`** (binário plano sem ponteiros, **31 tipos de nós** como `BlendN`, `Add`, `Merge`, `Clip`, `Expression`, `Filter`, `Mirror`, `IK`, `Ragdoll`, `SubNetwork`).
   - Em runtime, empacota até **`32` Requests** (auto-limpos a cada frame) e **`32` Flags** persistentes em duas *bitmasks* `uint32_t` com **buffers duplos de parâmetros** para troca *thread-safe* entre a thread de gameplay e as *worker threads* da árvore de movimento.
3. **StreamingVisualize (Profiler de Streaming Frame-a-Frame)**:
   - O jogo grava eventos de I/O, requisições, evicções, LODs, visibilidade, *stalls* (com *callstack* automático em `BLOCKED_FOR_STREAMING`) e caixas quantizadas em 12 bytes através de um anel *lock-free* de **`8` buffers de `32 KB`** (`256 KB` total) drenado por uma thread de prioridade mínima via TCP na **porta `8799`** (**51 opcodes binários** + 46 contextos).
   - O visualizador no PC reconstrói a cena frame a frame com linha do tempo interativa e **analisadores automáticos** de *Churn*, LODs quebrados, arquétipos não usados e falhas de alocação.
4. **Workbench & UniversalLog**:
   - **Workbench**: *hub* de produção extensível via MEF (~28 plugins: mapa 3D, RAG, REST, Perforce, Bugstar, estatísticas, metadados, automação).
   - **UniversalLog (`.ulog`)**: formato XML estruturado unificado para todas as ferramentas CLI/DCC/Workers (buffer de 1.000 mensagens, rotação automática em **`2 MB`**, blocos aninhados de *profiling* temporal renderizados em gráficos de desempenho).

### 6.4 Fazenda de Automação Distribuída (*Build & Asset Farm*)
Para que artistas nunca precisem compilar mapas gigantes localmente nem travar suas estações de trabalho, o estúdio opera uma fazenda distribuída em arquitetura **Hub-and-Spoke (WCF + REST/CORS + Perforce)**:

```mermaid
sequenceDiagram
    participant Artista as Artista (3ds Max / P4)
    participant P4 as Perforce (SCM)
    participant Server as Automation ServerHost
    participant Worker as ClientWorker (Headless)
    participant XGE as Fazenda XGE

    Artista->>P4: Submit de assets brutos (.max/.zip/.meta/.sc)
    loop A cada 30s (TaskUpdateThread)
        Server->>P4: Verifica head das configs + novos changelists
        Note over Server: Se config/content-tree mudou:\nreboot coordenado de sync em toda a fazenda!
        Server->>Server: ProjectBatcher (Core vs DLC) +\nJob Binding (funde jobs com mesmos outputs)
    end
    Server->>Worker: Despacha IJob compatível com CapabilityType (28 papéis)
    Worker->>P4: PreSync dependências + trava branch
    Worker->>XGE: Executa Asset Pipeline Engine distribuído
    XGE-->>Worker: Binários compilados (.ydr/.ymap/.rpf/.ysc)
    Worker->>P4: Checkout (S16w), RevertUnchanged, AutoResolve & Submit
    Worker->>Server: Upload de process_<id>.ulog + JobCompleted(result)
    Server->>Artista: E-mail / Dashboard (AutomationMonitor) / Ticket automático se erro
```

- **28 Papéis Especializados (`CapabilityType` bitmask)**: `AssetBuilder`, `MapExport`, `CutsceneExport`, `CutscenePackage`, `CodeBuilder`, `ScriptBuilder`, `NavMeshGenerator`, `SmokeTester` (testes automatizados em consoles reais com coleta de métricas), `Integrator`, `FrameCapture`, entre outros.
- ***Job Binding* (Deduplicação de Fila)**: se três artistas submetem alterações no mesmo distrito de mapa antes de um worker ficar livre, o servidor funde os jobs pendentes com saídas sobrepostas (`ConsumedByJobID`), evitando builds redundantes e mantendo a latência da fazenda mínima.
