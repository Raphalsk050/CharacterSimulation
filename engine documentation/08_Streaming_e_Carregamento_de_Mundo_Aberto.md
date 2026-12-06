# 08 — Streaming e Carregamento de Mundo Aberto de Alta Performance

Carregar um mapa contínuo de dezenas de quilômetros quadrados (com limites espaciais de até $\pm 16\text{ km}$ em $X, Y$ e representação em quadtree de $\pm 8192\text{ m}$) mantendo framerate estável e sem telas de carregamento exige uma arquitetura de **streaming assíncrono orientada a orçamento de memória, hierarquia de LODs com troca atômica, ordenação física de leitura em disco e desfragmentação incremental sem *stalls***.

Este módulo documenta toda a engenharia necessária para implementar esse sistema do zero.

---

## 1. Particionamento Espacial e Grafo de Dependências de Assets

### 1.1 Divisão do Mundo em Blocos Hierárquicos (`WorldChunk` e `ArchetypeTable`)
O mundo não é uma única cena monolítica — ele é particionado tanto **espacialmente** quanto por **camada de detalhe**:
- **Blocos de Mapa (`WorldChunk`)**: cada arquivo descreve um conjunto de entidades em uma região e nível de detalhe (`HD`, `LOD`, `SLOD`, `Interior`, `Occluders`, `LODLights`, `PhysicsBounds`), armazenando:
  - `entitiesBounds` (AABB física real das entidades).
  - `streamingBounds` (AABB inflada com a distância de pré-carregamento específica daquele bloco).
  - `parentChunkId` (link para o bloco de nível de detalhe imediatamente mais grosseiro, permitindo hierarquia de LOD entre arquivos diferentes).
- **Tabelas de Arquétipos (`ArchetypeTable`)**: descrevem metadados dos modelos, colisores e esquemas de salas/portais de interiores. Carregadas sob demanda como dependência dos blocos de mapa.
- **Arquivos Empacotados (`AssetArchive` / *Packfiles*)**: agrupam milhares de assets em grandes arquivos contíguos. Crucialmente, **os próprios cabeçalhos dos arquivos empacotados são recursos *streamáveis*** (com cache LRU, ex.: limite de ~100 arquivos montados), evitando consumir dezenas de MB de RAM com índices de regiões distantes.

### 1.2 Descritor Unificado (`AssetStreamRecord`) e Máquina de Estados
Todo asset do jogo (textura, malha, física estática, bloco de mapa, animação, áudio, arquivo empacotado) recebe um identificador global inteiro (`AssetID`, 32 bits) particionado em faixas contíguas por tipo de módulo (`StreamingModule`).

Cada asset ocupa apenas **8 bytes** em um array plano global:
```cpp
enum class StreamStatus : uint8_t {
    NotLoaded     = 0,
    Loaded        = 1,
    LoadRequested = 2,
    Loading       = 3
};

struct AssetStreamRecord {
    uint32_t archiveHandle;       // Identificador físico no packfile (LSN / offset)
    uint32_t status         : 2;  // StreamStatus
    uint32_t dependentCount : 14; // Quantos assets "pais" ativos dependem deste asset
    uint32_t flags          : 16; // Bits 0..7: políticas (DontDelete, Priority, Mission, Cutscene, Interior)
                                  // Bits 8..15: estado interno (Dummy, Compressed, Defragging, Placing)
};
```

### 1.3 Grafo de Dependências e Invariante de Carregamento
Todo módulo implementa `GetDependencies(id)` formando um DAG estrito:
```mermaid
graph LR
    MC["WorldChunk (HD)"] --> MCP["Parent WorldChunk (LOD)"]
    MC --> AT["ArchetypeTable"]
    MC --> PK["AssetArchive (Header)"]
    MI["ModelArchetype (Dummy)"] --> DR["Drawable / Mesh"]
    MI --> CL["ClipDict / Physics"]
    DR --> TXD["TextureDict"]
    TXD --> PTXD["Parent Shared TextureDict"]
```
- **Invariante fundamental**: Um asset **nunca** completa o *placement* (instanciação) enquanto todas as suas dependências e seu arquivo empacotado não estiverem no estado `Loaded`.
- Ao requisitar um asset, o gerenciador incrementa `dependentCount` em todas as suas dependências transitivas. Um asset com `dependentCount > 0` **nunca** pode ser desalocado pela coleta de lixo; ao remover o pai, decrementa `dependentCount` e desrequisita automaticamente dependências órfãs.
- **Assets "Dummy" (Arquétipos)**: Modelos/arquétipos não possuem payload próprio em disco; marcam a flag `Dummy` e completam sincronamente assim que suas dependências (malha + texturas + física) terminam de carregar.

---

## 2. Indexação Espacial (`SpatialBoxStreamer`), Ponto de Foco e Previsão de Velocidade

### 2.1 BVH Dupla (`ExactTree` vs. `InflatedTree`)
Para descobrir em microssegundos quais blocos de mapa e colisores estáticos entram ou saem do raio do jogador:
- Usa-se uma **Multi-Node BVH** construída sobre as AABBs dos blocos.
- Para blocos de mapa (`WorldChunk`), mantêm-se **duas BVHs**: uma com os limites físicos exatos (`ExactTree`) e outra com os limites já inflados pela distância individual de pré-streaming de cada bloco (`InflatedTree`). Assim, toda busca de pré-carregamento resolve em uma única travessia de árvore!
- Raios típicos de pré-streaming por camada:
  | Tipo de Asset | Raio de Pré-Stream | Carregamento Garantido (Bloqueante)? | Prioridade Automática? |
  | :--- | :---: | :---: | :---: |
  | Colisão de Movimento (*Mover Bounds*) | `150 m` (escalável) | **Sim** (esfera de segurança de `10 m`) | Dentro de `30 m` |
  | Colisão de Projéteis / Materiais | `80 m` / `50 m` | Não | Não |
  | Blocos de Mapa HD / Críticos | `50 m` | Não | Dentro de `30 m` |
  | Blocos de Mapa Médios (LOD/SLOD1) e Baixos | `50 m` | Não | **Sempre Prioritário** |

### 2.2 Algoritmo Delta Frame-a-Frame (Sem Realocações)
Em vez de re-requisitar tudo do zero a cada frame, mantém-se duas listas trocáveis (`oldRequiredList` / `newRequiredList`) e dois bits por slot (`REQ_CURR` e `REQ_PREV`):
1. Limpa `REQ_CURR` e liga `REQ_PREV` em todos os slots de `oldRequiredList`.
2. Reúne todas as buscas espaciais do frame:
   - **Foco primário** (jogador ou câmera cinemática) + **previsão de velocidade**:
     $$p_{\text{focus}} = p_{\text{camera}} + 0{,}5 \cdot \vec{v}_{\text{player}}$$
     *(Se o jogador estiver voando rápido olhando para trás, inverte o vetor de direção para continuar priorizando o que está à frente da trajetória.)*
   - Entidades de missão/script em movimento (esfera de `10 m` para garantir colisão).
   - Volumes de streaming ativos (esferas, frustums ou linhas para troca de câmera / cutscenes).
3. Executa as buscas na BVH marcando `REQ_CURR` e populando `newRequiredList`.
4. **Diferença (*Diff*)**:
   - Slots em `newRequiredList` ainda não carregados $\implies$ requisita com `DontDelete` (e `PriorityLoad` se aplicável).
   - Slots em `oldRequiredList` sem `REQ_CURR` $\implies$ remove a flag `DontDelete`, liberando-os para o LRU caso falte memória!
5. **Rede de Segurança Física (`EnsureLoadedAboutPos`)**: testa uma esfera de **`10 m`** para colisores de movimento (*Mover Bounds*). Se qualquer colisor imediato sob os pés do jogador ainda não estiver na RAM, eleva para prioridade máxima e bloqueia até concluir — garantindo que o jogador **nunca caia através do chão**.
6. **Supressão em Alta Velocidade**: em voo muito rápido ou queda livre em alta velocidade, desliga temporariamente o streaming de blocos `HD` para não saturar a largura de banda enquanto os blocos `LOD`/`SLOD` acompanham o movimento.

---

## 3. Sistema Hierárquico de LODs e Troca Atômica Sem *Popping* nem Buracos

O segredo visual para um mundo imenso parecer sólido de perto e no horizonte é uma **árvore hierárquica de 7 níveis de detalhe** acoplada a uma **troca atômica em duas passagens com *cross-fade* por dither**.

### 3.1 Os 7 Níveis de LOD
| Nível | Profundidade | Filho Direto | Papel Visual |
| :--- | :---: | :--- | :--- |
| `SLOD4` | 0 (mais distante) | `SLOD3` | Silhueta macro da ilha/montanhas inteiras |
| `SLOD3` | 1 | `SLOD2` | Grandes distritos / quarteirões fundidos |
| `SLOD2` | 2 | `SLOD1` | Grupos de edifícios |
| `SLOD1` | 3 | `LOD` | Quarteirão local / edifícios combinados |
| `LOD` | 4 | `HD` | Edifício individual simplificado |
| `HD` | 5 (mais próximo) | — | Geometria detalhada com texturas de alta resolução |
| `OrphanHD` | 5 | — | Objetos pequenos isolados sem pai LOD (postes, lixeiras, arbustos) |

**Pivô Coerente de Distância**: Todos os filhos irmãos de um mesmo pai LOD calculam sua distância à câmera usando a **posição mundial do pai LOD** (não a própria posição individual). Isso garante que todas as partes HD de um edifício comecem e terminem o *fade* no exato mesmo instante.

### 3.2 *Cross-Fade* por Dither (Sem Transparência Ordenada)
Em vez de usar *alpha blending* tradicional (que quebra o G-Buffer de renderização diferida), o `alpha` (`0..255`) de LOD controla um **padrão de *screen-door dither*** no pixel shader opaco:
- **Banda de transição padrão**: `20 m` (`5 m` para `OrphanHD` com distância de LOD $\le 20\text{ m}$).
- **Fade temporal suave**: quando uma malha nova termina de carregar já dentro do raio de visão, seu alpha inicia em `0` e sobe gradualmente em passos de **`32` por `33 ms`** (~`264 ms` para 0 $\to$ 255), eliminando o *pop-in* abrupto (desligado em cortes de câmera).

### 3.3 Algoritmo de Troca Atômica em 2 Passagens (Zero Buracos)
A lista de entidades visíveis (PVS) é ordenada por nível de LOD. Em cada frame executam-se duas passagens:

- **Passagem 1 (Pai $\to$ Filhos, `SLOD4` até `HD`)**:
  - Zera `maxChildAlpha` de cada entidade, calcula seu `alpha` de fade-up (forçando `0` no primeiro frame de um recém-carregado), registra se seu modelo está carregado (`isLoaded`), e propaga `parent.maxChildAlpha = max(parent.maxChildAlpha, alpha)`.
- **Passagem 2 (Sincronização e Guarda Atômica)**:
  1. **Sincronia entre irmãos**: filhos adotam o `maxChildAlpha` do pai para aparecer em uníssono.
  2. **Pai só some quando TODOS os filhos existem**: uma entidade pai só pode reduzir seu alpha (`FadeDownRelativeToChildren`) se `numAttachedChildren == numExpectedChildren` (isto é, o bloco filho já foi carregado e instanciado por completo).
  3. **Guarda de Prontidão (Forçar Pai Sólido)**: se qualquer filho visível **não estiver carregado** (`!isLoaded`) **ou** ainda estiver fazendo *fade-in* (`alpha < 255`), o algoritmo **força `parent.alpha = 255`** (e, se o próprio pai `LOD` também não estiver carregado em direção rápida, escala e força o avô `SLOD1` a `255`!). O mesmo vale para sombras em cascata (`forceParentInShadows`).
  4. **Descarte seguro**: ao final da Passagem 2, entidades com `!isLoaded` são removidas da PVS de desenho.

```cpp
// Núcleo da Passagem 2 da Troca Atômica de LOD (garante zero buracos no mundo)
void ResolveAtomicLodSwap(PvsEntry& entry, bool allowGrandparentFallback) {
    Entity* entity = entry.entity;
    LodData& lod   = entity->GetLodData();
    Entity* parent = lod.GetParentLod();

    // 1. Pai só inicia fade-down se TODOS os filhos já estão anexados
    if (lod.GetExpectedChildCount() > 0 && lod.AllChildrenAttached()) {
        UpdateParentFadeDown(entity, entry.distanceToParent);
    }

    // 2. Se este filho ainda não carregou ou ainda está no meio do fade-in, mantém o pai 100% sólido!
    if (lod.IsVisible() && parent != nullptr && lod.GetAlpha() > 0) {
        bool childNotReady = !lod.IsLoaded();
        bool childFadingIn = entry.shouldBeFullyVisible && (lod.GetAlpha() < 255);

        if (childNotReady || childFadingIn) {
            parent->GetLodData().SetAlpha(255);

            // Fallback de alta velocidade: se nem o pai LOD carregou, segura o avô SLOD!
            if (allowGrandparentFallback && childNotReady && !parent->GetLodData().IsLoaded()) {
                if (Entity* grandParent = parent->GetLodData().GetParentLod()) {
                    grandParent->GetLodData().SetAlpha(255);
                }
            }
        }
    }

    // 3. Nunca renderiza entidade sem malha carregada
    if (!lod.IsLoaded()) {
        entry.Invalidate();
    }
}
```

---

## 4. Pontuação de Prioridade, Ordenação em Disco (Elevador LSN) e I/O Assíncrono

### 4.1 Sistema de *Buckets* e Pontuação Contínua (`float` único)
Toda entidade visível ou próxima recebe uma pontuação positiva onde a **parte inteira é o *Bucket* (`0..9`)** e a **parte fracionária é a proximidade (`0.0 .. 0.95`)**:

| Bucket | Significado | Prioridade |
| :---: | :--- | :--- |
| `0` | Ativo, fora da PVS | Descarregar primeiro |
| `1..5` | Fora do frustum (longe, exterior estando em interior, outros cômodos, offscreen) | Baixa |
| `6` | Dentro do frustum, mas pequeno/periférico/distante | Média |
| `7` | Veículos e personagens (limiar padrão de *Priority Request*) | Alta |
| `8` | Dentro do frustum, central (cone de $10^\circ$) ou grande (diâmetro angular $> 5^\circ$ ou raio $> 35\text{ m}$) | **Crítica** |

$$\text{score} = \text{float}(\text{bucket}) + \min\!\left(\frac{1}{\text{dist} + 10^{-6}},\; 0{,}95\right) + \text{LodBoost}_{\text{dirigindo}}$$

Como o score é um float positivo IEEE-754, a ordenação em *worker thread* pode comparar os bits diretamente como `uint32_t`.

### 4.2 Ordenação Física por Setor (Algoritmo do Elevador / C-SCAN)
Em discos rígidos (HDD) e mídia óptica, o gargalo não é largura de banda — é **tempo de *seek* mecânico** (10–20 ms por salto aleatório). Mesmo em SSDs, agrupar leituras contíguas maximiza a vazão.

Cada requisição física entra em uma lista compacta de 8 bytes:
```cpp
struct DiskRequestEntry {
    uint32_t sectorLSN : 31; // Setor lógico físico no arquivo/disco (0x7FFFFFFF = removido)
    uint32_t priority  : 1;  // Flag de alta prioridade
    uint32_t assetId;
};
```
O agendador executa **C-SCAN (Elevador Circular)**:
1. Ordena a fila por `sectorLSN` crescente.
2. Posiciona o cursor no primeiro pedido com `sectorLSN >= ultimaPosicaoCabecaDisco` (voltando ao índice `0` ao atingir o fim).
3. Encadeia até $N$ pedidos contíguos cujas dependências já estão carregadas; se houver um salto maior que `seekTolerance`, **interrompe o encadeamento** para permitir que um pedido mais próximo que chegue no próximo frame aproveite o caminho.
4. Processa pedidos `priority == 1` primeiro e preenche o restante da cota com pedidos normais.
5. **Otimização de Empacotamento (Ferramenta de Build)**: ao construir os *packfiles*, o empacotador posiciona dependências em LSNs **menores ou iguais** aos seus dependentes (`depLSN <= masterLSN`), permitindo carregar texturas + malha em uma única passada contínua sem nunca voltar o cabeçote!

### 4.3 Pipeline Multi-Thread de Leitura, Descompressão *Scatter-Gather* e *Time-Slicing*
Cada dispositivo de armazenamento possui **2 threads dedicadas** + **1 thread de *Placement***:
1. **Thread Leitora de I/O**: lê blocos em *bounce buffers* alinhados de `512 KB` mantendo a fila de leitura sempre saturada.
2. **Thread de Descompressão (*Streamer*)**: drena uma `CriticalQueue` (áudio/crítico) antes da `NormalQueue`. Para arquivos comprimidos/criptografados, descriptografa no *bounce buffer* e aplica descompressão em fluxo (**streaming inflate**) **diretamente para as páginas finais alocadas (`scatter-gather chunks`, até 128 páginas)** — sem nunca alocar um buffer temporário do tamanho inteiro do arquivo!
3. **Thread de *Placement* Assíncrono**: executa fix-up de ponteiros e desserialização dos recursos fora da *main thread*.
4. **Finalização com *Time-Slicing* na Main Thread**: o registro final na cena e criação de objetos de GPU/física é limitado a um orçamento rígido de **`8 ms` por frame** em gameplay normal (elevado para **`20 ms`** em modo *Burst* durante telas pretas/loading).

---

## 5. Gestão de Memória, Proteção contra *Churn* e Desfragmentação Incremental

### 5.1 Alocador *Buddy* e Orçamentos Separados (RAM Virtual vs. VRAM Física)
- Usa-se um **Buddy Allocator** (páginas em potências de 2) complementado por sub-pools fixos de `16 MB` para blocos pequenos (1x e 2x folha), eliminando fragmentação de pequenos metadados.
- Cada página alocada armazena o `AssetID` do seu proprietário nos metadados do bloco, permitindo consulta reversa $O(1)$ (`GetHeapPageOwner(ptr)`) durante a desfragmentação.
- Mantém-se uma **margem de folga (*slosh margin*) de 4 MB** além do orçamento declarado para absorver cópias temporárias da desfragmentação e alocações externas transitórias.

### 5.2 Evicção Multi-Estágio e Proteção contra *Churn* (*Thrashing*)
Os assets carregados vivem em **dois contêineres separados**:
- **Lista Evictável (LRU FIFO)**: apenas assets com `flags & DontDeleteMask == 0` e `dependentCount == 0`.
- **Mapa Persistente**: assets travados por missão, cutscene, interior ou com dependentes ativos (evita varrer milhares de itens travados durante uma falta de memória).

Quando uma alocação falha por falta de espaço ou fragmentação, o `StreamingCleanup` escala por **5 estágios**:
1. **LRU sem referências** (até o marcador do frame anterior, evitando deletar o que acabou de carregar neste frame).
2. **Evicção por Score de Cena + Proteção contra *Churn***:
   - Remove as entidades ativas de **menor score** primeiro (`DeleteDrawable` + dependências órfãs).
   - **Proteção contra *Churn***: se durante a remoção o sistema descobrir que o asset que *pediu* memória tem score **menor** que as entidades já na cena, **aborta a limpeza**, eleva `masterCutoff = max(masterCutoff, score)` para que o streamer pare de pedir assets abaixo desse nível neste frame — eliminando completamente ciclos infinitos de carregar/descarregar o mesmo objeto!
3. **Evicção de cabeçalhos de *Packfiles* LRU**.
4. **Varredura LRU completa** (ignorando o marcador de frame).
5. **Redução de população dinâmica** (veículos e NPCs extras, mantendo um mínimo de segurança).

### 5.3 Desfragmentação Incremental *Zero-Stall*
Em um mundo aberto jogado por horas, alocações e desalocações de tamanhos variados fragmentam o *Buddy Allocator*. Pausar o jogo para desfragmentar causaria travamentos inaceitáveis. A solução é uma **máquina de estados incremental** (pool de ~16 sujeitos simultâneos, no máximo **1 relocação virtual por frame** em gameplay normal):

```mermaid
stateDiagram-v2
    [*] --> CopyPhysical: Buddy seleciona bloco fragmentado\n(trava Src/Dest + adiciona RefDefrag)
    CopyPhysical --> CopyVirtual: Copia blocos de VRAM (DMA/memcpy)
    CopyVirtual --> PlaceAndPatch: Copia blocos de RAM
    PlaceAndPatch --> WaitOneFrame: PatchAllReferences() + Fixup na nova addr\n(se houve movimento de RAM virtual)
    PlaceAndPatch --> Finalise: (se moveu apenas VRAM)
    WaitOneFrame --> Finalise: Aguarda 1 frame completo\n(Render Thread termina drawlists na SrcAddr)
    Finalise --> [*]: Libera SrcAddr, destrava blocos,\nremove RefDefrag
```

> **O truque do `WaitOneFrame`**: em vez de dar *flush* / travar a *Render Thread* para liberar a memória antiga (`SrcAddr`), a máquina de estados simplesmente atualiza todos os ponteiros registrados (`PatchAllReferences`) para o novo endereço (`DestAddr`), espera **1 frame completo** (garantindo que nenhum comando de renderização antigo ainda leia `SrcAddr`), e só então devolve `SrcAddr` ao alocador. Resultado: **zero stalls**.

---

## 6. Streaming de Interiores / Portais e *LoadScene* (Teleporte)

### 6.1 Divisão `InteriorProxy` vs. `InteriorInstance` e Máquina de 4 Estados
Para evitar manter centenas de interiores na memória:
- **`InteriorProxy`** (permanente, leve): guarda posição, bounding box, ID do bloco de mapa, ID da colisão estática e lista de entidades congeladas.
- **`InteriorInstance`** (transiente): só existe quando o interior está ativo; contém salas (até 32) e portais (incluindo portais de ligação entre túneis/metrôs).

Cada proxy evolui no máximo **$\pm 1$ estado por frame** (com *cooldown* de 15 frames contra oscilação na porta) escolhendo o maior estado pedido entre 8 módulos (câmera/frustum, proximidade de portal, grupo de túneis, script, cutscene, loadscene):
`NONE (0)` $\leftrightarrow$ `PARTIAL (1: apenas casca/Sala 0 visível pela janela)` $\leftrightarrow$ `FULL (2: todos os móveis/cômodos + oclusão de áudio)` $\leftrightarrow$ `FULL_WITH_COLLISIONS (3: física completa)`.

### 6.2 `LoadScene` (Teleporte e Troca Instantânea de Local)
Quando a câmera teletransporta instantaneamente para o outro lado do mapa (troca de personagem ou *spawn*), o streaming contínuo não dá conta. O `LoadScene` executa uma máquina de 3 estados (usando modo *Burst* com tela escura se necessário):
1. **`ProbeInterior`**: verifica se o destino está dentro de um interior; se sim, solicita `FULL_WITH_COLLISIONS`.
2. **`PopulatingInterior`**: aguarda o interior completar estado `3`.
3. **`StreamingVolume`**: cria um volume de streaming primário (esfera ou frustum) no destino exigindo colisores de movimento (`Mover Bounds`) + blocos de mapa + entidades da PVS. Só libera o controle ao jogador quando `volume.HasLoaded() == true`.
