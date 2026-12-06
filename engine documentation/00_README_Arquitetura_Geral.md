# Documentação Técnica de Arquitetura — Física Ativa (Euphoria), Mundo Aberto, Missões/Scripts e Ferramentas de Produção

Esta documentação modular foi projetada como um **manual de engenharia autossuficiente para implementação do zero**. Cada módulo explica a arquitetura, as equações matemáticas exatas, as estruturas de dados, as máquinas de estados, as constantes de calibragem (*tuning*) e trechos de código de referência limpos e desacoplados.

---

## Índice dos Módulos

### Parte I — Motor de Física Ativa (*Active Ragdoll* / Euphoria)
1. **[01 — Física de Corpos Articulados](01_Fisica_de_Corpos_Articulados.md)**
   - Álgebra espacial 6D, tensor de inércia $6 \times 6$ e inversão em blocos por complemento de Schur.
   - Algoritmo de Featherstone Bidirecional (ABA em $O(n)$), forças de Coriolis e propagação incremental preguiçosa (*lazy impulses*) em $O(\text{profundidade})$.
   - Juntas 1-DOF e 3-DOF (`lean1`, `lean2`, `twist`), limites cônicos elípticos e motores PD com estabilização semi-implícita.
2. **[02 — Efetores Musculares, Limites Suaves, Gravidade e Membros](02_Efetores_Musculares_e_Sistema_de_Membros.md)**
   - Camada de efetores anatômicos, limites suaves de cotovelos/joelhos (`SoftLimitController`), compensação de gravidade via ZMP (*PostureController*) com acumulação bidirecional de subárvores.
   - Sistema de 5 membros, máscaras de 32 bits, composição ponderada por prioridade (*Under Compositing*), atrito dinâmico e pipeline completo de 16 passos do frame.
3. **[03 — Equilíbrio Dinâmico Bípede (*Dynamic Balancer*)](03_Equilibrio_Dinamico_Dynamic_Balancer.md)**
   - Arquitetura paralelizável em 4 pacotes e 3 fases (`FootPlacement`, `PelvisControl`, `BalanceSolve`).
   - Polígono de suporte, escolha do pé, arco parabólico do passo, raycasts de terreno irregular, compensação de piso em movimento, PID estático, contra-rotação da pelve, métrica de instabilidade preditiva e critérios de falha.
4. **[04 — Cinemática Inversa (IK) Analítica e Agarre de Objetos](04_IK_Cinematica_Inversa_e_Interacao_com_Objetos.md)**
   - IK analítica de 2 ossos com 4 estágios de pré-condicionamento (*DragReduction*, auto-evitação de torso, *Advanced IK* linearizada, clamp de alcance), *Clavicle Matching*, `WristIK` e `HeadLook`.
   - Pipeline completo de **Agarre (`Grab`)**: sondagem do mundo (esfera e 4 cápsulas), projeção em ponto/linha/borda de superfície, elevação de palma, impulsos magnéticos (*Sticky Hands*), restrições esféricas quebráveis, *pull-up* e detecção de mãos cruzadas.
5. **[05 — Animação Ativa e Blend Exato entre Animação e Física](05_Animacao_e_Blend_com_Fisica.md)**
   - Pipeline de transforms de animação (*Incoming Transforms*), extração de ângulos e velocidades angulares alvo, `AnimPose`, `SoftKeyframe` e `HardKeyframe`.
   - O **frame exato** Animação $\to$ Física (herança de pose + velocidades de 2 frames com clamp relativo ao mover).
   - O **frame exato** Física $\to$ Animação (registro analítico por nuvem de pontos 3D, validação radial da cápsula, re-expressão *zero-pop* do esqueleto, crossfade via snapshot, *Root Slope IK* e modo híbrido *Split-Body*).
6. **[06 — Comportamentos Reativos e Orquestração](06_Comportamentos_Reativos_e_Orquestracao.md)**
   - Escalonador cooperativo multi-tick, ordem de execução vs. prioridade de mistura, mensagens e feedback.
   - `BodyBalance`, `StaggerFall`, `CatchFall`, reações balísticas (`Shot`), `BraceForImpact`, tabela de calibragem física e roadmap de 8 semanas para implementação do zero.

### Parte II — Sistemas de Engine de Mundo Aberto
7. **[07 — Pipeline de Renderização](07_Pipeline_de_Renderizacao.md)**
   - Desacoplamento *Update Thread* / *Render Thread* / *Sub-Render Threads* via *Draw Command Buffers* paginados e anel de fences.
   - Grafo completo de fases do frame, visibilidade em 2 estágios (*Frustum + Portais + Software Rasterizer Hi-Z 256×144*).
   - Layout exato do G-Buffer (4 MRTs + Stencil de 8 bits), CSM 4-cascatas com *texel snapping* e *Receiver Plane Depth Bias*, cache estático/ativo de sombras locais, iluminação diferida/forward, SSS de pele/folhagem e pós-processamento HDR completo.
8. **[08 — Streaming e Carregamento de Mundo Aberto](08_Streaming_e_Carregamento_de_Mundo_Aberto.md)**
   - Particionamento em blocos hierárquicos, grafo DAG de dependências e *packfiles* streamáveis.
   - Indexação espacial com BVH dupla, previsão de velocidade, sistema de 7 níveis de LOD com **troca atômica em 2 passagens** (zero buracos e zero *popping*).
   - Pontuação em *buckets*, ordenação de disco por elevador C-SCAN (LSN), descompressão *scatter-gather*, proteção contra *churn*, desfragmentação incremental *zero-stall*, streaming de interiores e `LoadScene`.
9. **[09 — IA Policial, Sistema de Procurado e Diretor de Despacho](09_IA_Policial_e_Sistema_de_Despacho.md)**
   - Crimes, testemunhas (audição/visão/chamadas telefônicas), evasão por linha de visão (LKP + deriva elástica), cones de visão, camuflagem em folhagem e troca de veículo despercebida.
   - Diretor de Despacho em 7 estágios, seleção radial de *spawn* em 16 raios fora do frustum, emboscadas à frente e atribuição dinâmica de ordens.
   - Combate tático coordenado, análise tática de NavMesh, equipes táticas em fila com varredura de esquinas, perseguição veicular multi-carro (PIT, *Ram*, *Blocking*, *J-turn*, *rubber-banding*), bloqueios dinâmicos com faixas de pregos e IA de helicópteros (órbita, *broadside*, holofote preditivo e rapel em 2 ondas).

### Parte III — Missões, Scripts e Ferramentas de Produção
10. **[10 — Engine de Scripts, Máquina Virtual e Gerenciamento de Recursos](10_Engine_de_Scripts_e_Maquina_Virtual.md)**
    - VM baseada em pilha (`ScriptValue` 64-bit, bytecode paginado em `16 KiB`, *string heap* travado contra desfragmentação, `64` blocos globais $\times$ `262.144` words) e conjunto de **131 opcodes** com fusão *peephole*.
    - Multitarefa cooperativa (`WAIT()` via rollback de 4 bytes em `OP_NATIVE`), `ForceCleanup` por rebobinamento de pilha, compilador com *dead-code stripping* por alcance e ponte nativa $O(1)$ com marshaling de vetores SIMD.
    - Pilhas tipadas (`128` até `70.500` words), `ScriptHandler` com 45 tipos de recursos, posse de entidades (missão vs. ambiente), algoritmo determinístico de limpeza automática (`LeaveForOtherScripts` / `DetachOnCleanup`) e *Script Brains* com histerese.
11. **[11 — Arquitetura de Missões, Orquestração de Campanha e Missões Orientadas a Dados](11_Arquitetura_de_Missoes_e_Orquestracao.md)**
    - VM de fluxo de campanha em **32 *Strands* paralelas** (`1.900` comandos em pools tipados, save mínimo auto-reparável por hash, *time-slicing* de 2 strands/frame).
    - Sistema de Candidatos / Mutex Global (8 prioridades, matriz de preempção entre 19 tipos, arbitragem estável em 2 frames e *watchdog*).
    - *Mission Triggerers* particionados (vtable de 12 callbacks, pool compartilhado de *lead-in* sem cortes, passagem de bastão da *cutscene*), anatomia de script SP (`SafeToCleanup` em câmera lenta, *Z-Menu* unificado com Replay), Checkpoints com snapshots duplos, *Skip Stage* após 3 falhas, Medalhas de Ouro passivas e **Missões Multiplayer orientadas a dados** (JSON na nuvem + controlador genérico com 37 regras + Criador In-Game).
12. **[12 — Ferramentas de Produção, Pipeline de Assets, Edição em Tempo Real e Automação](12_Ferramentas_Pipeline_de_Assets_e_Automacao.md)**
    - Asset Pipeline DAG (GraphML + plugins MEF + motor N-Pass `Prebuild -> Dirty-Check -> XGE`), exportadores DCC de 4 estágios (`SceneXml` + Independent Zip), compilador de recursos `RSC7` (heaps sintéticos `0x50000000`/`0x60000000`) e empacotamento RPF7 com índice alfabético separado da ordem física LSN guiada pelo ITYP.
    - Reflexão `.psc` $\to$ `.meta`/`.pso` com carregamento *zero-copy* via mini-VM de *fixup*, e **4 geradores offline baseados no motor *headless*** (NavMesh em 6 estágios + Hierárquico, Grafo Viário com raycast de terreno/camber, HeightMap e Malha Acústica Recast).
    - *Live Editing* via **RAG** (protocolo binário 12B, buffer coalescido `8 KB`, grupos abertos ref-counted) e **servidor HTTP REST embarcado (`porta 7890`)**, DialogueStar, MoVE (`.mtf -> .mrf`), StreamingVisualize (TCP `8799`, anel *lock-free*), Workbench/UniversalLog e **Fazenda de Automação Distribuída** com Perforce e *Job Binding*.

---

## Visão Arquitetural Integrada de um Frame

```mermaid
flowchart TB
    subgraph UPDATE ["UPDATE THREAD (Simulação, Scripts, IA, Streaming e Visibilidade)"]
        U0["0. Engine de Scripts & Missões\n(Flow Strands, Candidates, Triggerers, VM Cooperativa, Cleanup)"]
        U1["1. Streaming & BoxStreamer\n(BVH dupla, fila LSN, finalização 8ms)"]
        U2["2. IA Policial & Diretor de Despacho\n(Wanted, Percepção, Ordens, Perseguição)"]
        U3["3. Física Ativa — Fase 1 (Pre-Physics)\n(ITM Animação -> LimbManager -> Efetores -> SoftLimits)"]
        U4["4. Simulação Física Articulada\n(ABA Bidirecional, Motores PD, Solver LCP)"]
        U5["5. Física Ativa — Fase 2 (Post-Physics)\n(CoM -> DynamicBalancer & Comportamentos -> ZMP)"]
        U6["6. Scan de Visibilidade & PostScan\n(Frustum + Portais + SoftRaster Hi-Z -> Troca Atômica LOD)"]
        U0 --> U1 --> U2 --> U3 --> U4 --> U5 --> U6
    end

    SYNC["BARREIRA DE SINCRONIZAÇÃO (Double-Buffer Swap + Defrag + Fence Ring)"]

    subgraph RENDER ["RENDER THREAD + SUB-RENDER THREADS (DrawLists Paginadas)"]
        R1["7. Reflexos + G-Buffer (4 MRTs + Inverted-Z) + Tile Depth"]
        R2["8. Sombras Locais (Cache Estático+Dinâmico) + CSM 4-Cascatas + Reveal"]
        R3["9. SSAO + Iluminação Diferida (Dir + Locais + Folhagem + Pele SSS)"]
        R4["10. Água + Névoa + Céu + Forward Alpha + Volumétricos"]
        R5["11. Pós-Processamento HDR\n(Exposição 30f -> DOF -> Bloom -> MotionBlur -> Filmic Tonemap -> AA)"]
        R1 --> R2 --> R3 --> R4 --> R5
    end

    U6 --> SYNC
    SYNC --> R1
```

---

## Filosofia Comum Entre Todos os Subsistemas

Apesar de resolverem domínios muito diferentes (mecânica multicorpo, gráficos em tempo real, I/O assíncrono e inteligência artificial tática), todos os módulos compartilham **cinco princípios de engenharia** que explicam seu alto desempenho e robustez:

1. **Orçamentação e *Time-Slicing* Estritos**: nenhuma tarefa cara monopoliza um frame — testes de LOS de testemunhas, raios de spawn em 16 direções, pontuações de cobertura, descompressão/placement (`8 ms/frame`) e desfragmentação (`1 bloco virtual/frame`) são fatiados deterministicamente.
2. **Desacoplamento por Filas e Buffers Duplos/Triplos**: *LimbInputQueues* no Euphoria, *DrawCommandBuffers* na renderização, *double-buffering* de luzes/sombras e *WaitOneFrame* na desfragmentação eliminam travamentos entre threads.
3. **Resolução Analítica Antes de Iteração**: ABA bidirecional $O(n)$, IK analítica de 2 ossos, registro fechado de nuvem de pontos 3D no *get-up*, interseção analítica no *BrakeInFront* e complemento de Schur $6 \times 6$ garantem estabilidade numérica e baixo custo de CPU.
4. **Histerese e Degradação Graciosa**: histerese em raios de agarre (`+0.2 m`), em cones de visão traseira, em estados de interior (`15 frames`), em troca de modo de helicóptero (`1.0 s`) e proteção contra *churn* no streaming impedem oscilações (*thrashing*).
5. **Coordenação Centralizada com Execução Autônoma**: um diretor leve decide papéis globais (`LimbManager`, `DispatchManager`, `CombatDirector`, `VehicleChaseDirector`), enquanto agentes individuais executam física e navegação localmente sem conflitar entre si.
