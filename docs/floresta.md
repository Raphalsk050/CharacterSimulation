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
| plantas no total | 780 | 1017 (grama e musgo saíram para a cobertura do chão) |
| touceiras no chão | 0 | 43 164 |
| frame no spawn (ms) | 24.7 | 27.6 a 28.0 (sem a grama), 28.5 com ela |

As árvores jovens (40 a 65% do tamanho) ficam entre as adultas e fecham a mata na altura
do olho. Sub-bosque dobrado: samambaias 300, arbustos 45 + 40. A grama e o musgo saíram das
plantas e viraram cobertura do chão (abaixo): 43 164 touceiras.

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

## Sem fantasmas (troca de nível, impostores, névoa)

Três defeitos davam a mata um ar de fantasma: troncos e copas meio transparentes, grão nos
raios de sol, e um anel escuro em volta do personagem quando a câmera gira.

- Troca de nível no tempo: antes, uma planta entre dois níveis era desenhada nos dois,
  cada um em metade dos pixels (padrão de tela), enquanto estivesse na faixa de distância
  entre eles: parada ali, ficava treliçada para sempre. Agora cada planta tem um id
  (`LodBatch::Add` com id) e troca em 0.3 s do relógio da cena (`LodBatch::HandOver`),
  depois fica inteira. Histerese: só volta ao nível de antes depois de sair da faixa. A
  sombra usa o nível mais grosso, inteiro, sem dither. Parado no spawn: 0 plantas trocando.
- Impostor sem treliça: as duas vistas mais próximas da câmera eram desenhadas em
  treliça; agora o shader mistura as duas (`seImpostorNext`, `model[2][3]` = parcela da
  segunda vista). Os três slots da matriz por instância: `[0][3]` dither, `[1][3]` vista do
  impostor, `[2][3]` parcela da próxima vista; todo vertex shader instanciado zera os três.
- Impostor de longe o bastante: o cartão começava a 4–7 m, onde a copa chapada e cinza
  aparece. Agora começa em `max(distância pelo tamanho na tela, 4 x meia largura da
  árvore)`: 8.3 a 13.5 m (`LodModel::SetImpostor(imp, 2.5, 4)`). Medido contra só modelos
  (metade de cima da imagem, blocos de 64 px): com 4 nenhum bloco passa de 8 de diferença
  (pior 6.4); com 3 o pior chega a 21.7, com 2 a 36. Custa ~2 ms de passe de cena contra 3,
  e ainda poupa ~8 ms contra sem impostores (spawn: 17.7–19.7 contra 27.4 ms).
- Névoa guardada de um frame para o outro: os raios de sol eram calculados de novo a
  cada frame com jitter aleatório: grão que andava. Agora o jitter anda pela razão áurea e
  cada frame guarda 0.9 dos anteriores, reprojetados (`VolumetricPass::Keep`,
  `volumetric_resolve.frag`), presos à caixa de cor dos vizinhos 3x3. Na clareira, a
  diferença de um frame para o próximo cai de 4.05 para 1.09 (o resto é o vento nas folhas).
  Custa ~0.15 ms.
- Sem anel em volta do personagem: a história da névoa vazava pela borda do personagem
  enquanto a câmera girava. A caixa de cor agora só usa vizinhos com profundidade até 10% da
  do pixel; girando, a borda fica igual à de sem história.

## Câmera entre os troncos

Cada tronco tem um cilindro de colisão. A câmera varria a linha até o personagem e, se um
tronco cruzasse essa linha, vinha na hora até antes dele e voltava devagar: girando a câmera
na mata, ela dava trancos para dentro e para fora (15 vezes em 12 s no teste, 13 sem motivo).

Agora (`ThirdPersonCamera::Update`, `PhysicsWorld::SweepSphereAll`) a varredura lista tudo
na linha. O que tem até `thinWidth` (1.4 m) de largura nas duas direções do chão (tronco,
poste) é ignorado; só o primeiro obstáculo largo (parede, pedra grande, a árvore retorcida)
puxa a câmera. Se o lugar da câmera cai dentro de algo ignorado (um tronco no fim da linha,
ou um em que ela entra ao voltar), ela recua 10 cm por vez até o primeiro ponto livre. O
tronco fino passa na frente do personagem por um instante, como em jogos do gênero.

`loco_tests run forest_camera`: girando entre troncos, 0 trancos sem motivo (eram 13), 3
necessários; câmera nunca dentro de tronco ou pedra; tronco fino no meio não puxa; lugar da
câmera no tronco puxa até antes dele; tronco largo ainda puxa.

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

## Grama no chão (`se::GroundCover`)

O chão era liso. Agora tem 43 164 touceiras (`Level::cover`), uma no máximo a cada quadrado
de 15 cm, desenhadas pela `se::GroundCover` da engine (genérica: serve a qualquer nível).

- Onde: fora do meio pisado da trilha, das poças, dos troncos, das pedras e do íngreme.
  Cheia na clareira (32 por m²), mais baixa e mais seca debaixo das copas (24 por m², mais
  grama morta), musgo em manchas onde a luz não chega. Tufos largos (`grass_medium_01`
  large, 0.5 a 0.8 m) fecham o chão; os altos (até 0.7 m) e as lâminas soltas dão textura.
- Os modelos são do tamanho real e pequenos (tufos de 10 a 30 cm, lâminas de 5 a 15,
  musgo de 1 a 4); vão escalados 1.4 a 2.8 vezes.
- `grass_bermuda_01` não tinha máscara e a cor é 93% preta em volta das lâminas: de longe
  os mips misturavam o preto e a grama ficava preta. `scripts/nature_alpha.py` faz a máscara
  (`*_alpha_1k.jpg`, ao lado da cor em `C:\dev\_assets\nature`).

Como segura o frame:

- Células de 6 m: célula fora da vista ou além de 25 m sai inteira.
- Cada touceira tem um posto fixo em [0, 1). Até 7 m todas; além, só as de posto abaixo de
  (7 / distância)²: cai mais ou menos o mesmo número em cada pedaço da tela. A que vai sair
  afunda no chão aos poucos (nenhuma some de vez) e as que ficam crescem até 1.8 vez.
- Nível de detalhe escolhido como se estivesse 2.5 vezes mais longe (`lodBias`), e as
  lâminas de cada touceira afinam até um quarto (crescendo até 1.6 vez; mais que isso uma
  lâmina vira espinho). Um tufo largo tem 6 000 triângulos de perto.
- Poucas variantes (12): cada variante é um lote por nível, e com 48 variantes eram ~100
  lotes e ~1.1 ms só de chamadas.

Custo medido (GPU, passe de cena, média de duas rodadas alternadas):

| vista | sem grama | com grama |
|---|---|---|
| clareira (a mais cheia) | 13.2 ms | 15.3 ms (+2.1) |
| spawn (debaixo das copas) | 13.1 ms | 14.0 ms (+0.9) |

Testado e deixado como opção: a grama de longe como cartão (`LOCO_COVER_IMPOSTORS=1`; a
`GroundCover` troca para o impostor do `LodModel` como o `LodBatch` faz). Só cartões custa
1.2 ms na clareira, mas sai um décimo mais escuro que a touceira; trocando entre os dois,
2.1 ms (a faixa de troca desenha os dois).

## Chaves

| variável | o que faz |
|---|---|
| `LOCO_PREPASS=0` | sem o pre-pass de profundidade (para medir) |
| `LOCO_SHADOW_LOD=1` | sombra pelo mesmo nível desenhado |
| `LOCO_IMPOSTORS=0` | sem impostores |
| `LOCO_IMPOSTOR_DEPTH` | impostor a partir de tantas meias larguras da árvore (4) |
| `LOCO_LOD_TIMED=0` | troca de nível pela faixa de distância, como antes (para comparar) |
| `LOCO_AIR_KEEP` | quanto a névoa guarda dos frames anteriores (0.9; 0 = nada) |
| `LOCO_NATURE_BATCH=0` | plantas uma a uma, sem instancing |
| `LOCO_GROUND_DEBUG=1` | cada camada do chão numa cor |
| `LOCO_GROUND_DEBUG=2+k` | branco onde a camada k aparece, preto no resto (2 = o solo) |
| `LOCO_TRAIL_LEVEL=0.5` | a borda da trilha no nível das folhas (mostra a faixa de solo) |
| `LOCO_PAINT_PROBE=x0,z0,x1,z1` | imprime a pintura ao longo da linha |
| `LOCO_COVER=0` | sem a grama do chão (para medir) |
| `LOCO_COVER_FULL`, `LOCO_COVER_REACH` | até onde todas as touceiras (7 m), até onde alguma (25 m) |
| `LOCO_COVER_GROW` | quanto uma touceira cresce quando as outras rareiam (1.8) |
| `LOCO_COVER_LOD` | nível escolhido como se estivesse tantas vezes mais longe (2.5) |
| `LOCO_COVER_IMPOSTORS=1` | grama de longe como cartão; `LOCO_COVER_IMPOSTOR_PX` diz de onde |
| `LOCO_STATS=2` | níveis de detalhe de todos os modelos, até os pequenos |

## Conferência

- `loco_tests run forest_` (cavas das poças, spawn na trilha, inclinação, trilha livre).
  `forest_cover`: quantidade de grama, nada no meio da trilha, na água, num tronco; mais
  grama verde na clareira que debaixo das copas; o desbaste por distância da `GroundCover`.
- `scripts\render_checks.ps1 -Only forest_render`: pre-pass e sombra grossa não mudam a
  imagem e economizam tempo; névoa não azul; poça debaixo das copas escura; solo quase
  escondido na borda da trilha; a grama muda o chão e custa até 2.8 ms de GPU.
- `scripts\render_checks.ps1 -Only forest_ghosts`: parado, nenhuma planta trocando de
  nível; andando, alguma troca; ruído fino das copas perto do de só modelos; névoa guardada
  treme menos de frame a frame e tem o mesmo brilho; girando a câmera, a borda do personagem
  não escurece.
- `scripts\scene.ps1 -Only "^forest_"`: as vistas do nível, com frame e GPU por passe.
- Tour, segmento 82 (`$env:LOCO_LEVEL="forest"; scripts\run.ps1 -Tour -Segments 82-82`):
  anda a trilha do muro até a crista, passa pela poça da curva, dá uma volta inteira na
  clareira e para olhando o vale. A legenda mostra plantas desenhadas, triângulos, lotes,
  cartões e o GPU da sombra e da cena a cada frame.
- Tour, segmento 83 (`-Segments 83-83`): anda pela grama da clareira fora da trilha, dá uma
  volta devagar olhando rente ao chão, atravessa a trilha. A legenda mostra touceiras
  desenhadas, triângulos, lotes e o GPU da cena.
