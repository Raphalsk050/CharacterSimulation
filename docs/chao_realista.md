# Chão realista: o que falta e como fazer

Estudo de 2026-12-04. Referências: a foto da trilha de pinheiral ao sol
(`C:\dev\_assets\reference\ground\pinheiral_trilha_sol.webp`) e quatro capturas de jogo
mandadas no chat (chão de mata na sombra com folhas soltas e pedrinhas, encosta de grama ao
sol, trilha de terra debaixo de uma estrutura, barranco com musgo). Comparadas com
`scripts\scene.ps1 -Only "forest_(spawn|ground)"` com `LOCO_AUTOEXPOSURE=1`.

## O que as referências têm

1. Detritos de verdade por cima da textura: folha por folha, gravetos, pedrinhas, pinhas.
   Cada um com sombra própria e escuro de contato. É o que mais aparece nas cinco imagens.
2. Relevo que faz sombra: ao sol, cada agulha e graveto deixa uma sombra fina e dura no chão.
3. Mistura em escala de palmo (20 a 60 cm): musgo, terra nua, monte de folha, pedra.
4. Na sombra o chão é escuro mas legível; nada de véu cinza perto da câmera.
5. Grama de várias espécies: lâmina verde, lâmina seca amarela, trevo, folha larga, flor.

## Medido (chão perto da câmera)

| | nosso (`forest_ground`) | foto |
|---|---|---|
| contraste fino: desvio da luma em blocos de 16 px (mediana) | 0.016 | 0.060 |
| luma p50 / p95 / p99 | 0.104 / 0.179 / 0.340 | 0.132 / 0.422 / 0.553 |

Quatro vezes menos detalhe fino, e as manchas de sol bem menos claras que na foto.

## O que a engine já tem (não refazer)

- Material em camadas (`assets/shaders/include/layered.glsl`): 8 camadas, mistura pela
  altura, pintura, triplanar no íngreme, duas leituras giradas contra repetição. A altura de
  cada camada já está no alfa da cor.
- Micro-sombra pelo AO (`computeMicroShadowing`, `model.frag:438`) e oclusão especular
  (`specularAO`, `model.frag:567`). Os AO das texturas de folha têm média 0.60, então isso já
  age nas folhas.
- Penumbra do sol que cresce com a distância do que faz sombra (`sun_shadow.glsl`), sombra de
  contato por raio curto na profundidade (`contact_shadow.glsl`), SSAO, 4 cascatas de 2048 até
  70 m.
- `se::GroundCover`: dezenas de milhares de cópias instanciadas, desbaste por distância,
  troca de nível. Hoje só grama e musgo (43 164 touceiras, +0.9 a +2.1 ms).

## O que falta, em ordem de ganho por esforço

### 1. Detritos 3D pela `GroundCover`

Folhas soltas, tufos de agulha, gravetos, pedrinhas e pinhas como malhas instanciadas, pela
mesma `GroundCover` da grama. Como têm profundidade de verdade, a sombra do sol, a sombra de
contato e o SSAO já enxergam cada um, sem código novo de iluminação.

- Folha: cartão de 2 a 4 triângulos, levemente dobrado, recortado de um atlas de folhas
  (o mesmo que a Megascans faz: recortar folha por folha do atlas e espalhar). Precisa de uma
  ferramenta que corta o atlas em cartões.
- Graveto: separar `dry_branches_medium_01` em galhos soltos; hoje são 14 no nível todo.
- Pedrinha: `rock_07` / `rock_09` a 3 a 8 cm.
- Onde: as mesmas regras da grama (fora do meio da trilha, da água, dos troncos), mais
  densas na borda da trilha e no pé das árvores. Horizon Zero Dawn faz assim, com mapas de
  densidade de 0.5 a 1 m por texel e limiar em camadas para um objeto não cair sobre outro
  (GDC 2017, ~250 µs de GPU para o posicionamento).
- Cuidado: cada variante é um lote; manter ~12 variantes por nível, como na grama.
- Assets: atlas de folha seca, tufo de agulha de pinheiro e pinha CC0 ainda a procurar
  (ambientCG, Poly Haven).

### 2. Sombra do próprio relevo, depois POM

O relevo das texturas só entra como normal map: ao sol, nada faz sombra em nada. Passo 1: um
raio curto do ponto para o sol na altura misturada das camadas (sombra própria, como na
técnica de Tatarchuk 2006); a imagem não muda de lugar, então não mexe na profundidade.
Passo 2: POM completo, com a profundidade empurrada só para dentro
(`layout(depth_greater) out float gl_FragDepth`, mantém o teste de profundidade antecipado),
para a sombra de contato e o SSAO verem o relevo.

- Só até ~8 m e só nas duas camadas de cima da mistura; número de passos variado por pixel
  e resolvido pelo TAA; desligar com `if`, não com mistura (mistura não economiza nada).
- Cuidado: sem escrever a profundidade, sombras e SSAO veem o chão liso. A altura das texturas
  tem desvio de 0.06 a 0.29 (0 a 1): a de `forrest_ground_01` é a mais funda.
- CryEngine só liga POM nos níveis altos de qualidade; Uncharted 4 só "onde dá".

### 3. Mistura em escala de palmo

As manchas de hoje andam em dezenas de metros (`noiseScale` 0.05 a 0.09). As referências
trocam de musgo para terra nua e para folha a cada 20 a 60 cm. Uma camada de musgo baixo e
uma de terra nua com ruído de 2 a 5 por metro, e a pintura com montinhos de folha no pé das
árvores e das pedras.

### 4. Mais texels perto da câmera

O array das camadas leva toda textura a 1024 (`LayeredMaterialDesc::size`), sobre 3 a 4 m:
256 a 340 texels por metro. A 1.5 m da câmera, em 1080p com 60° de campo, o chão pede ~620
pixels por metro. Ir para 2048 em RGBA8 dá ~550 MB; com compressão (BC7 na cor, BC5 na
normal) fica no tamanho de hoje (~140 MB).

### 5. Grama misturada

A referência da encosta mistura lâmina verde, lâmina seca amarela, trevo, folha larga e flor.
Trocar parte das 12 variantes da `GroundCover` por essas espécies (assets a procurar).

### 6. O ar perto da câmera

Na captura há um véu cinza sobre o chão a 2 a 5 m; nas referências não há. Medir o contraste
fino com a névoa desligada (hoje só pela UI; falta uma chave `LOCO_*`) antes de mexer.

## O que não vale agora

- Tesselação: a 1.5 a 4 m ganha pouco sobre POM; a Witcher 3 mostra que `discard` no terreno
  tesselado desliga o teste de profundidade antecipado.
- Textura virtual (Far Cry 4, Call of Duty, RVT da Unreal): acelera e economiza memória, não
  muda a imagem; é um subsistema grande.
- Nanite e Nanite Foliage: precisam de mesh shaders e são para árvores, não para detritos.

## Como saber se melhorou

- Contraste fino em blocos de 16 px na metade de baixo de `forest_ground`: de 0.016 para
  perto de 0.06.
- Luma p95 do chão: de 0.18 para perto de 0.4 nas manchas de sol.
- GPU do passe de cena em `scene.ps1`, rodadas alternadas, duas amostras cada.
- Cada item com teste próprio em `loco_tests` (detritos fora da trilha e da água, quantidade,
  desbaste) e vista em `render_checks.ps1`.

## Fontes

- Tatarchuk, POM, 2006: https://www.advances.realtimerendering.com/s2006/Tatarchuk-POM.pdf
- CryEngine, POM e níveis de qualidade: https://www.cryengine.com/docs/static/engines/cryengine-3/categories/1114113/pages/1048726
- RDR2, POM nos rastros de lama: https://imgeself.github.io/posts/2020-06-19-graphics-study-rdr2
- Naughty Dog, Uncharted 4 (sombra do relevo, micro-sombra): https://www.advances.realtimerendering.com/other/2016/naughty_dog/NaughtyDog_TechArt_Final.pdf
- POM com silhueta, 2026: https://80.lv/articles/how-to-create-rich-surface-details-like-crimson-desert-using-pom-silhouettes
- ARB_conservative_depth: https://registry.khronos.org/OpenGL/extensions/ARB/ARB_conservative_depth.txt
- Witcher 3, terreno (GDC 2014): https://www.gdcvault.com/play/1020394/Landscape-Creation-and-Rendering-in
- Call of Duty, terreno (Advances 2023): https://advances.realtimerendering.com/s2023/
- Horizon Zero Dawn, posicionamento na GPU (GDC 2017): https://www.guerrilla-games.com/media/News/Files/GDC2017_VanMuijden_GPUBasedProceduralPlacementInHorizonZeroDawn.pdf
- Book of the Dead, galhos e cena: https://unity.com/en/blog/industry/book-of-the-dead-quixel-wind-scene-building-and-content-optimization-tricks
- Megascans, recortar atlas: https://blog.megascans.se/?p=3194
- Far Cry 4, textura virtual adaptativa (GDC 2015): https://gdcvault.com/play/1021761/Adaptive-Virtual-Texture-Rendering-in
- Bend, sombras em espaço de tela (Days Gone): https://bendstudio.com/blog/inside-bend-screen-space-shadows
