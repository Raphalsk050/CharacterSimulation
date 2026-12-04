# Floresta (`LOCO_LEVEL=forest`)

Nível pequeno de mata fechada: 52 x 57 m jogáveis, menor que a parte principal da fase
de testes. Código em `src/world/ForestLevel.cpp`; plantas desenhadas por
`src/app/NatureRender.cpp`; chão em camadas por `src/app/GroundLayers.cpp`.

Trilha do muro sul até a crista ao norte, com dois ramais (oeste até o tronco caído,
leste até a lagoa entre pedras). Seis poças em cavas próprias (a água só fica dentro da
cava). Clareira com a árvore velha no morrinho. Na crista, a saída olha o vale coberto de
névoa.

## Densidade

| | antes | agora |
|---|---|---|
| árvores | 192 | 492 (190 na mata, 190 nos morros, 110 jovens) |
| plantas no total | 780 | 1307 |
| frame no spawn (ms) | 24.7 | 27.6 a 28.0 |

As árvores jovens (40 a 65% do tamanho) ficam entre as adultas e fecham a mata na altura
do olho. Sub-bosque dobrado: samambaias 300, arbustos 45 + 40, musgo 70.

## O que segura o frame (ferramentas da engine, genéricas)

Medido no spawn com `scripts\scene.ps1` (GPU por passe, janela 1600 x 900):

| mudança | efeito |
|---|---|
| `LodBatch`: cópias de cada malha numa chamada só (instancing), cortadas por vista e por cascata | 42.6 para 35.8 ms (192 árvores) |
| Impostores (16 vistas, troca por dither) a partir de ~13 m | 35.8 para 30.3 ms |
| Pre-pass de profundidade do que é recortado (`SceneRenderer::SetCutoutDepthPrepass`) | passe de cena 20.0 para 13.6 ms; imagem igual |
| Sombra pelo nível 4x mais grosso (`LodBatch::SetShadowLod`) | sombra do sol 13.8 para 8.3 ms com 492 árvores; imagem igual |
| Shader de camadas lê a pintura uma vez e guarda as parcelas | passe de cena -0.8 ms |

O pre-pass custa 1.6 ms e evita sombrear cada camada de folha de uma copa. O resto do
passe de cena (~12 ms) é sombreamento por pixel: o chão em camadas custa 3.3 ms dele.

## Luz

- Bake de probes 2 m sobre a mata. Cada copa é uma caixa porosa no bake (deixa passar 60%
  dos raios; o resto volta verde, a luz que as folhas refletem e transmitem). Debaixo das
  copas o chão recebe 2 a 10% do céu aberto (`loco_tests light floresta_poca`), o que é
  real para mata fechada.
- Exposição da zona 3.0: a câmera abre 1.7 stop na sombra da mata. O auto-exposure pode
  fechar até o mesmo mínimo de qualquer lugar, então a saída para o vale não estoura.
- Sol a 40° de sudeste: manchas no chão e raios na névoa.
- `LevelZone::airLight`: a luz que a névoa espalha (fora o sol). Antes era a do céu aberto,
  azul, mesmo debaixo das copas; na floresta é cinza-esverdeada e baixa, e o brilho da
  névoa vem dos raios de sol.
- Água debaixo de cobertura espelha o céu só na fração que a luz assada diz que se vê dali
  (`open_world.glsl`); antes a poça era um buraco branco para o céu.

## Chão

Camadas, de baixo para cima: solo, terra da trilha, folhas, folhagem miúda, grama,
lama com folhas, chão pedregoso, rocha com musgo (só no íngreme). A pintura (1024 x 1024):
R trilha, G grama da clareira, B lama, A chão pedregoso.

- Trilha: terra batida com cascalho e pedrinhas (`forest_ground_04`). O conjunto anterior,
  `dirt_floor`, era areia lisa como reboco (desvio de cor 0.03) e a trilha virava uma faixa
  cinza sem relevo. Lama: `brown_mud_02` (o `brown_mud_leaves_01` é terra vermelha com trevo).
- As folhas são pintadas onde a trilha **não** está (`MaterialLayerDesc::paintInverse`):
  na borda elas entram na trilha pelo próprio relevo, folha a folha.
- A trilha vai mais longe que as folhas (`MaterialLayerDesc::paintLevel` 0.22; as folhas
  em 0.5). Com as duas bordas no mesmo nível, as duas camadas ficavam pela metade na borda e
  o solo escuro de baixo aparecia como uma faixa ao longo da trilha.
- A borda da trilha vai de cheio a nada em ~1.4 m, com ruído fino (pé que sai da trilha) e
  montes de folha em cima dela onde pouca gente pisa.
- Lama só nos sulcos do meio da trilha, na sombra, e em volta das poças; nunca na clareira.
- Albedos calibrados (média sRGB): trilha 0.40, solo 0.29, folhas 0.31, lama 0.22. Os
  conjuntos fotografados vêm todos perto de 0.5; antes só a trilha tinha sido escurecida e
  virou uma faixa preta entre folhas claras.

## Chaves

| variável | o que faz |
|---|---|
| `LOCO_PREPASS=0` | sem o pre-pass de profundidade (para medir) |
| `LOCO_SHADOW_LOD=1` | sombra pelo mesmo nível desenhado |
| `LOCO_IMPOSTORS=0` | sem impostores |
| `LOCO_NATURE_BATCH=0` | plantas uma a uma, sem instancing |
| `LOCO_GROUND_DEBUG=1` | cada camada do chão numa cor |
| `LOCO_GROUND_DEBUG=2+k` | branco onde a camada k aparece, preto no resto (2 = o solo) |
| `LOCO_TRAIL_LEVEL=0.5` | a borda da trilha no nível das folhas (mostra a faixa de solo) |
| `LOCO_PAINT_PROBE=x0,z0,x1,z1` | imprime a pintura ao longo da linha |

## Conferência

- `loco_tests run forest_` (cavas das poças, spawn na trilha, inclinação, trilha livre).
- `scripts\render_checks.ps1 -Only forest_render`: pre-pass e sombra grossa não mudam a
  imagem e economizam tempo; névoa não azul; poça debaixo das copas escura; solo quase
  escondido na borda da trilha.
- `scripts\scene.ps1 -Only "^forest_"`: as vistas do nível, com frame e GPU por passe.
- Tour, segmento 82 (`$env:LOCO_LEVEL="forest"; scripts\run.ps1 -Tour -Segments 82-82`):
  anda a trilha do muro até a crista, passa pela poça da curva, dá uma volta inteira na
  clareira e para olhando o vale. A legenda mostra plantas desenhadas, triângulos, lotes,
  cartões e o GPU da sombra e da cena a cada frame.
