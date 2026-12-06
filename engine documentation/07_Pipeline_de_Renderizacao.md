# 07 — Pipeline de Renderização de Alta Performance

Este módulo descreve a arquitetura completa de um motor gráfico moderno de mundo aberto com **renderização diferida (*Deferred Rendering*)**, **desacoplamento multi-thread via Draw Command Buffers**, **oclusão por rasterização em software (Hi-Z)**, **sombras em cascata estabilizadas**, **cache estático/dinâmico de sombras locais** e **pós-processamento HDR cinematográfico**.

---

## 1. Arquitetura Multi-Thread e *Draw Command Buffers*

Para manter alta taxa de quadros com milhares de objetos visíveis, a lógica de simulação/visibilidade (**Update Thread**) é completamente desacoplada da submissão de comandos gráficos (**Main Render Thread + 4 Sub-Render Threads**).

### 1.1 Ciclo de Sincronização e Double-Buffering
1. **Update Thread**: executa simulação, animação, física, visibilidade (`Scan`) e monta listas de desenho.
2. **Janela de Fence (Anel de 4 Frames)**: aguarda a conclusão da GPU de 4 frames atrás e libera referências de assets de streaming (texturas, malhas, tecidos) retidas durante aquele frame.
3. **Ponto de Sincronização (*Safe Mode Window*)**: bloqueia brevemente até a Render Thread concluir o frame anterior e realiza a troca atômica de buffers duplos (`buf = 1 - buf`) para: luzes, sombras em cascata, sombras locais, exposição adaptativa, água, partículas, resultados de queries de oclusão e 1 passo de desfragmentação.
4. **Construção e Consumo Paralelo de DrawLists**: assim que a Update Thread conclui uma `DrawList` e a envia para a fila (`Queue<DrawListInfo*, 128>`), a Render Thread já começa a consumi-la em paralelo enquanto a Update Thread ainda constrói as próximas listas.

### 1.2 *Sub-Render Threads* e Máscaras de Afinidade
- Um pool de **4 Sub-Render Threads** grava listas de comandos gráficos diferidos (*deferred command lists*) em paralelo.
- Fases pesadas são particionadas em múltiplas *DrawLists* independentes:
  - **G-Buffer**: até 48 sub-listas paralelas de opacos.
  - **Sombras em Cascata**: 4 listas (`Cascade 0..3`) + 1 lista de `Reveal`.
  - **Sombras Locais**: até 8 listas (`LocalShadow 0..7`).
  - **Transparência**: `PreAlpha`, `Alpha 01..N` (4 listas padrão), `PostAlpha`.
- Cada tipo de lista declara uma máscara de afinidade:
  - `ALL_WORKERS`: qualquer sub-thread pode gravar.
  - `MAIN_ONLY`: exige execução na *Main Render Thread* (ex.: passes que usam contadores UAV ou UI).
  - `SYNC_MAIN`: barreira que força a *Main Render Thread* a submeter todas as listas pendentes na ordem correta.

### 1.3 Buffer Paginado de Comandos (`DrawCommandBuffer`)
- Organizado em até **128 páginas** de **128 KB** cada, endereçadas por um handle compacto de 32 bits (`[31:24] = pageIndex`, `[23:0] = byteOffset`).
- Cada comando inicia com um cabeçalho de **4 bytes**: `commandSize` (12 bits em blocos de 4 bytes) e `instructionId` (8 bits indexando uma tabela de salto de 256 entradas).
- **Três pools de tempo de vida**:
  1. `RingBuffer`: stream de instruções (troca de página com comando `SwitchPage`).
  2. `LifetimeRenderThread`: matrizes de entidade e variáveis de shader copiadas até a Render Thread terminar.
  3. `LifetimeGPU`: matrizes de skinning e vértices dinâmicos liberados apenas após o fence da GPU.
- **Deduplicação por timestamp do frame**: esqueletos e materiais compartilhados entre G-Buffer, Sombras e Reflexos são copiados **uma única vez por frame** e referenciados pelo mesmo `DrawListAddress`.

---

## 2. Grafo Completo de Fases do Frame (*Render Phase Graph*)

```mermaid
flowchart TD
    P1["1. Auxiliares Offscreen\n(Nuvens procedurais, Decais de dano, Simulação de superfície de água)"]
    P2["2. Mapa de Reflexo Global\n(Cubemap 6 faces -> Dual-Paraboloid 1024x512 R11G11B10F + 6 mips)"]
    P3["3. G-Buffer (4 MRTs + Inverted-Z D32FS8)\n(Opacos, Recortes, Terreno, Decais Diferidos, Volumes de Ambiente)"]
    P4["4. Classificação Tiled Depth (16x16/20x20) + Marcação de Bordas MSAA"]
    P5["5. Sombras Locais (até 8 ativas) + Sombras em Cascata (4 cascatas) + Shadow Reveal -> RT2.a"]
    P6["6. Reflexo Planar da Água + Espelhos de Interiores"]
    P7["7. SSAO (HBAO/MRSSAO/HDAO)"]
    P8["8. Iluminação Diferida (HDR A16B16G16R16F)\n(Direcional + Ambiente + Reflexo + Folhagem + Luzes Locais + Poças + Pele SSS)"]
    P9["9. Cena Forward\n(Água -> FogRays & Névoa -> Céu -> Cópia Depth Pre-Alpha -> Alpha Paralelo -> Partículas -> Volumétricos)"]
    P10["10. Pós-Processamento HDR\n(Luminância/Exposição 30f -> DOF -> SSLR -> Pirâmide Bloom -> Motion Blur -> Filmic Tonemap -> AA)"]
    P11["11. HUD, Minimapa e UI"]

    P1 --> P2 --> P3 --> P4 --> P5 --> P6 --> P7 --> P8 --> P9 --> P10 --> P11
```

---

## 3. Visibilidade e Oclusão por Software Rasterizer (Hi-Z)

### 3.1 Scan de Cena em 2 Estágios Baseado em Jobs
1. **Estágio 1 — Travessia de Grafo (`ScanNodes`)**:
   - Avalia até **24 formas de culling simultâneas** (câmera principal, 4 cascatas de sombra, sombras locais, reflexos, espelhos, volumes de streaming).
   - **Exterior**: percorre quadtrees/contêineres espaciais contra frustums SIMD de 8 planos transpostos.
   - **Interiores (Travessia de Portais)**: busca em profundidade (pilha de até 192 portais) projetando os 4 cantos de cada portal para o espaço de tela NDC, recortando contra o `ScreenQuad` do portal pai e acumulando opacidade/profundidade. Espelhos invertem a orientação do portal e geram um frustum refletido.
   - Agrupa entidades dos nós visíveis em lotes de **320 descritores** e despacha jobs paralelos de Estágio 2.
2. **Estágio 2 — Culling Vetorizado de Entidades (`ScanEntities`)**:
   - Processa **4 entidades simultaneamente em SoA (SIMD)**: testa distância de LOD, máscara de fase, frustum de 8 planos, frustums restritos de portais e **oclusão Hi-Z**.
   - Entidades aprovadas escrevem em blocos de 32 entradas no buffer global da PVS (até 32.000 entradas) de forma *lock-free*, permitindo que o `PostScan` (troca atômica de LOD, Módulo 08) já consuma resultados enquanto os jobs ainda rodam.

### 3.2 Software Rasterizer & Hi-Z em CPU (`256 × 144`)
Para evitar *stalls* de readback de GPU ou latência de 1 frame em oclusão:
- Oclusores leves (caixas e malhas *low-poly* de edifícios criadas por artistas + planos de água) são rasterizados em CPU em uma grade de **`256 × 144` pixels** (`128 × 72` quads 2×2 divididos em `4 × 3 = 12` tiles, até 448 triângulos/tile).
- Gera um **buffer Hi-Z de `64 × 36` vetores `Vec4`** (profundidade conservativa máxima por bloco) ocupando apenas **36,8 KB** (+ **1,2 KB** de Hi-Stencil para água) — cabendo inteiramente no cache L1/L2!
- Mantém dois Hi-Z independentes: um para a câmera principal e outro para o sol (sombras em cascata).
- **Teste de oclusão de AABB**: transforma os 8 vértices da AABB em SoA, calcula o retângulo de tela e o $Z_{\min}$, e compara contra o Hi-Z com *early-out* no primeiro texel visível. Para sombras, projeta a OBB extrudada do receptor até o nível do solo e testa contra o Hi-Z da câmera principal (evitando renderizar sombras que caem atrás de prédios invisíveis!).

---

## 4. Layout Exato do G-Buffer e do Stencil de 8 Bits

O sistema utiliza **4 Render Targets de 32 bits (`R8G8B8A8_UNORM`)** + **Depth/Stencil `D32FS8` com Z Invertido (*Inverted-Z*)** (`near = 1.0`, `far = 0.0`, `clear = 0.0`, comparação `GREATER_EQUAL`), maximizando a precisão de ponto flutuante em grandes distâncias de mundo aberto.

### 4.1 Empacotamento de Canais (Packing & Unpacking Exatos)

| Target | Canal | Conteúdo | Equação de Empacotamento (G-Buffer Write) | Equação de Desempacotamento (Lighting Read) |
| :--- | :---: | :--- | :--- | :--- |
| **RT0** | RGB | Albedo (Difuso) | `albedo.rgb` (escurecido por umidade até `0.5x`) | `diffuse = col0.rgb * col0.rgb` (Gamma 2.0 $\to$ Linear) |
| **RT0** | A | Alpha / Decal Blend | `alpha` | Mistura de decais diferidos / SSA |
| **RT1** | RGB | Normal Mundial (8 bits altos) | `t = (N * 0.5 + 0.5) * 256.0`; `floor(t) / 256.0` | Com *twiddle* (**11-11-10 bits**): combina bits extras de `RT1.a` e normaliza `col1.rgb * 256 + tw - 128` |
| **RT1** | A | *Twiddle* da Normal (3-3-2 bits) / Bit Grama | `tw = floor(frac(t) * (8,8,4))`; `dot(tw, (32,4,1))/255` | Recupera precisão sub-byte sem banding em reflexos suaves |
| **RT2** | R | Intensidade Especular ($K_s$) | `sqrt(specIntensity)` | `Ks = col2.r * col2.r` |
| **RT2** | G | Expoente Especular (*Gloss*) | `sqrt(specExp / 512.0)` | `e = col2.g² * 512`; mapeamento por partes: `[0..500] -> [0..1500]` e `[501..512] -> [1500..8192]` |
| **RT2** | B | Fresnel ($1 - F_0$) | `fresnel` (padrão `0.98` $\implies F_0 = 0.02$) | `F(f, c) = (1 - f) + f * (1 - c)^5` |
| **RT2** | A | Auto-Sombra & **CSM Shadow Reveal** | Geometria escreve `1.0`; passe de **Shadow Reveal** grava a sombra solar filtrada aqui | `shadow = col2.a` |
| **RT3** | R | Ambiente Natural (Sky AO) | `sqrt(natAmb * 0.5)` | `amb = col3.r * SSAO`; `natAmb = (amb² * 2.0)²` |
| **RT3** | G | Ambiente Artificial | `sqrt(artAmb * 0.5)` | `amb = col3.g * SSAO`; `artAmb = (amb² * 2.0)²` |
| **RT3** | B | Intensidade Emissiva | `saturate(emissive / 16.0)` | `emissive = col3.b * 16.0` |
| **RT3** | A | Flag Pele (1 bit) + Reflexo (7 bits) | Empacota 1 bit `isSkin` + 7 bits `reflIntensity` | Separa `isSkin` (> 0.5) e `reflInt = saturate(v * 2.0)` |

### 4.2 Mapa de Bits do Stencil de 8 Bits
- **Bits 2:0 (`0x07`) — ID de Material**: `0` = Padrão, `1` = Personagem (ativa SSS de pele), `2` = Veículo, `3` = Árvore/Folhagem (ativa translucidez/backlighting), `4` = Terreno, `7` = Céu/Vazio (valor de *clear*).
- **Bit 3 (`0x08`)**: Flag de superfície em **Interior** (separa luz ambiente interna vs. externa).
- **Bit 4 (`0x10`)**: Bit especial (folhagem / água / volumétricos).
- **Bit 5 (`0x20`)**: `EDGE_FLAG` de bordas MSAA (e reutilizado para poças/luzes locais).
- **Bit 6 (`0x40`)**: Culling de volume de luz em 2 passagens.
- **Bit 7 (`0x80`)**: Máscara de exclusão de *Motion Blur* (evita borrar jogador/veículo em primeiro plano).

### 4.3 Reconstrução Rápida de Posição Mundial e Otimização MSAA por Borda
Em vez de multiplicar pela matriz `invViewProj` por pixel, o vertex shader passa `eyeRay` interpolado:
```hlsl
float linearDepth = LinearizeInvertedDepth(depthSample, projParams);
float3 worldPos   = cameraPos + (eyeRay.xyz / eyeRay.w) * linearDepth;
```
Em MSAA, o passe **`EdgeMarkPass`** detecta descontinuidades de profundidade/normal entre sub-amostras e grava `EDGE_FLAG` no stencil: passes pesados de iluminação e névoa rodam **por sub-amostra apenas nas bordas** e **1× por pixel** no interior das superfícies.

---

## 5. Arquitetura de Sombras

### 5.1 Sombras em Cascata (CSM — 4 Cascatas)
- **Resolução**: `1024 × 1024` por cascata em `Texture2DArray` (mais mapas auxiliares `512 × 512` para partículas, névoa volumétrica e fundo de água).
- **Divisão PSSM (Logarítmica + Linear)**:
  $$z_{\text{lin}} = z_0 + (z_n - z_0)\frac{i}{4}, \qquad z_{\text{exp}} = z_0 \left(\frac{z_n}{z_0}\right)^{\frac{z_{\text{lin}}-z_0}{z_n-z_0}}$$
  $$z_{\text{split}, i} = z_{\text{lin}} + (z_{\text{exp}} - z_{\text{lin}}) \cdot w_{\text{exp}} \qquad (w_{\text{exp}} \approx 0{,}89\text{–}0{,}96)$$
- **Estabilização contra *Shadow Swimming* (*Texel Snapping*)**:
  1. Calcula a **esfera mínima envolvente** de cada fatia do frustum (o raio passa a ser invariante à rotação da câmera!).
  2. Transforma o centro da esfera para o espaço ortográfico da cascata do frame anterior, arredonda para múltiplos inteiros do tamanho de texel (`floor(center.xy / texelSize) * texelSize`) e transforma de volta para o mundo.
- **Filtragem com *Receiver Plane Depth Bias (RPDB)***:
  Calcula derivadas de tela `ddx/ddy(shadowUVZ)`, inverte a matriz Jacobiana $2 \times 2$ para obter o gradiente da superfície receptora $\nabla_{uv} z$, e desloca a profundidade de referência de cada amostra do **disco de Poisson de 16 taps** por $\nabla_{uv} z \cdot \Delta uv$ — eliminando *shadow acne* em superfícies inclinadas sem causar *peter-panning*!
- **Passe *Shadow Reveal***: avalia o CSM + sombras de nuvens (lookup 2D animado) uma única vez em tela cheia e grava o resultado final em `RT2.a`.

### 5.2 Sombras Locais com Cache Estático + Camada Dinâmica
- **Formatos**: luzes pontuais usam **Cubemap (6 faces)**; holofotes com meio-ângulo $> 61^\circ$ usam **Hemisfério (5 faces)**; spots estreitos usam **1 mapa 2D perspectivo**.
- **Cache em 2 Níveis** (até 8 sombras ativas por frame + 32 a 48 slots em cache estático):
  1. A geometria estática do cenário é renderizada **uma única vez** no cache estático da luz (invalidado apenas se a luz se mover ou o checksum dos modelos mudar).
  2. Em cada frame ativo, o sistema **copia o mapa estático** via DMA/blit para o slot ativo e renderiza apenas **entidades dinâmicas** (personagens, veículos, objetos soltos) por cima — multiplicando a capacidade de luzes com sombra sem explodir draw calls!
  3. Faces de cubemap fora do frustum da câmera são puladas via *screen-space culling*.

---

## 6. Iluminação Diferida, BRDF, Materiais Especiais e Forward

### 6.1 Classificação *Tiled* de Profundidade (`Compute Shader` `16×16` / `20×20`)
Um *compute shader* reduz a profundidade por tile gravando `(linearDepthMin, linearDepthMax, isFullSkyTile)`. Tiles 100% céu são descartados via quad instanciado em iluminação direcional, névoa atmosférica e raios de luz. A profundidade mínima global também é lida de volta para apertar dinamicamente o plano próximo das cascatas de sombra.

### 6.2 BRDF Conservadora de Energia e Ambiente
Usa **Blinn-Phong normalizado conservador de energia + Fresnel de Schlick** em HDR linear:
```hlsl
float SchlickFresnel(float oneMinusF0, float cosTheta) {
    return (1.0 - oneMinusF0) + oneMinusF0 * pow(1.0 - cosTheta, 5.0);
}

float3 ShadeSurface(Material m, float3 N, float3 V, float3 L, float3 lightColor, float atten) {
    float3 H = normalize(L + V);
    float NdotL = saturate(dot(N, L));
    float NdotV = saturate(dot(N, V));
    float NdotH = saturate(dot(N, H));
    float HdotL = saturate(dot(H, L));

    float reflectFresnel = SchlickFresnel(m.fresnel, NdotV);
    float specFresnel    = SchlickFresnel(m.fresnel, HdotL);

    float Kd       = 1.0 - m.specIntensity * reflectFresnel;
    float specNorm = (2.0 + m.specExp) / 8.0;
    float spec     = pow(NdotH + 1e-8, m.specExp + 1e-8) * specFresnel * specNorm * m.specIntensity * NdotL;
    float diff     = NdotL * Kd;

    return (m.albedo * diff + spec) * lightColor * atten;
}
```
- **Ambiente**: soma ambiente natural (gradiente céu/chão + luz ambiente direcional) e ambiente artificial (interpolado entre exterior e interior pelo bit `INTERIOR` do stencil).
- **Reflexos Globais**: amostra o mapa *Dual-Paraboloid* pré-borrado (6 mips escolhidos pelo expoente especular `specExp`) ponderado por `(1 - Kd) * reflIntensity²`.
- **Folhagem (Stencil `TREE`)**: inverte a normal quando `dot(N, L) < 0` para translucidez retroiluminada e estima espessura atravessada amostrando profundidade do CSM.
- **Pele SSS (Stencil `PED`)**: blur difusivo em espaço de tela escalado por profundidade (`stepDist = k / depth`) com kernel Poisson de 12 ou 22 amostras onde o canal vermelho espalha mais que verde/azul, rejeitando vizinhos fora da máscara de pele.

### 6.3 Luzes Locais (Point, Spot, Capsule, LOD e Volumétricas) & Forward
- **Capacidade**: até `1024` luzes locais em buffer duplo.
- **Culling por Luz**: visibilidade + Hi-Z assíncrono $\to$ `Scissor Rect` + `Depth Bounds Test` em hardware $\to$ *Stencil Volume Culling* em 1 ou 2 passagens (bits `0x20`/`0x40`).
- **Luzes Cápsula**: sombreiam a partir do ponto mais próximo no segmento da lâmpada fluorescente/neon (`P0 + dir * clamp(dot(P - P0, dir), 0, extent)`).
- **Volumétricos**: renderizados em meia resolução (`A16B16G16R16F`) com integração analítica de interseção raio-cone / raio-esfera `[t0, t1]` e reconstrução intercalada.
- **Forward (Vidros, Partículas, Água)**: seleciona até **8 luzes mais próximas** que intersectam a AABB do objeto e avalia a mesma BRDF + até 8 sombras locais + CSM.

---

## 7. Pipeline de Pós-Processamento HDR (`A16B16G16R16F`)

1. **SSAO** (início da fase de iluminação): suporta HBAO/MRSSAO/HDAO com filtro bilateral sensível a profundidade; o resultado multiplica `RT3.rg` na leitura do G-Buffer.
2. **DepthFX (pós-Água, pré-Céu)**: *FogRays* a partir do mini-CSM (`512×512`) com blur bilateral + névoa atmosférica por altura e distância (tiled).
3. **Adaptação Ocular em GPU (Histórico de 30 Frames)**:
   - Reduz o buffer HDR em *compute shader* `16×16` para obter luminância média $L_{\text{curr}}$.
   - Calcula exposição alvo $E_{\text{alvo}} = \text{clamp}(-106{,}689 \cdot L_{\text{curr}}^{0{,}00419} + 104{,}6036,\; -2{,}3,\; +2{,}0)$.
   - Suaviza sobre uma textura circular de **30 frames** (com *snap* instantâneo em cortes de câmera) e grava $2^E$.
4. **Depth of Field Adaptativo**: redução de profundidade em 3 estágios calcula a distância de foco com mola amortecida em GPU; aplica blur gaussiano em *compute* ou *Bokeh splatting* usando o buffer de profundidade **Pre-Alpha** (para focar corretamente através de vidros transparentes).
5. **Raios de Luz em Espaço de Tela (SSLR)** e **Pirâmide de Bloom (4 níveis)**:
   - Extrai pixels acima do limiar $\to$ filtro mínimo (*anti-firefly*) $\to$ 4 downsamples (`1/2 -> 1/16`) $\to$ 4 upsamples aditivos (`1/16 -> 1/2`).
6. **Composição Final (`Composite`)**:
   - **Motion Blur de Câmera**: reprojeta a posição mundial com `PrevViewProj`, limita a velocidade máxima e coleta 6 a 16 amostras ponderadas pelo bit `0x80` do stencil (protegendo o jogador em primeiro plano).
   - **Tone Mapping Fílmico de Hable (Dual-Preset Claro/Escuro)**:
     Interpola parâmetros `Bright` e `Dark` conforme a exposição atual e aplica:
     $$f(x) = \frac{x(Ax + CB) + DE}{x(Ax + B) + DF} - \frac{E}{F}, \qquad \text{out} = \frac{f(\max(0, \text{color} \cdot \text{exp}))}{f(W)}$$
     *(Constantes padrão: $A=0{,}22,\; B=0{,}15,\; C=0{,}10,\; D=0{,}40,\; E=0{,}01,\; F=0{,}30,\; W=3{,}0$.)*
   - Correção de cor, Gamma (`1/2.2`) e grava luminância perceptual (`dot(rgb, (0.299, 0.587, 0.114))`) no canal Alpha.
7. **Anti-Aliasing**: passe final dedicado (TXAA, FXAA 3.11 lendo luma do Alpha, ou MLAA).
