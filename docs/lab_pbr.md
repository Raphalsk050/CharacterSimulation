# Lab PBR: salas de validação

Toda medida de rendering passa a ser feita só no lab (pedido de 2026-12-07): salas pequenas, cada
uma com um propósito e um valor esperado conhecido antes de renderizar. Cidade, ilhas, floresta e
apartamento não servem de régua: o conteúdo deles muda e não há resposta certa conhecida.

A pesquisa com as fontes e as contas está em `docs/lab_pbr_pesquisa.md` (cada número marcado como
lido na fonte, visto em trecho de busca, de memória ou dedução própria).

## Como se mede

- Leituras. Cada sala tem pontos com nome no nível (`LevelReading`). Na hora da captura o jogo
  projeta cada ponto, lê 5x5 pixels do alvo HDR da cena (radiância crua, antes do pós, em float) e
  imprime `## reading <nome> r g b`. Assim as contas não passam pela curva de tom, pela
  quantização de 8 bits nem por máscara de imagem.
- Razões dentro da mesma imagem. Onde a unidade da luz não importa, o check compara duas
  leituras da mesma captura (esfera / fundo, ponto perto da parede / chão aberto). A exposição e a
  intensidade do céu se cancelam.
- Passo fixo. `LOCO_FRAME_MS=16.7-16.7` em toda captura de comparação: duas capturas da mesma
  coisa dão o mesmo pixel.
- Uma variável por vez. Cada sala tem a própria zona (sol, céu, sem neblina); os efeitos que a
  sala não testa ficam desligados pelos `LOCO_*` do check.

## Salas

Ordem de construção. Status: feito, a fazer.

| Sala | Para quê | Check | Status |
|---|---|---|---|
| ao | Oclusão de ambiente (GTAO e o blur) | Bola apoiada no chão: V = 1 - (r / sqrt(s² + r²))³, 0,646 com s = r; chão junto à parede 0,5; canto 0,25; parede atrás de caixa, poste e prateleira: sem anel | feito (`lab_ao`) |
| calibração | Unidades da luz, cor, modelo da luz direta | ColorChecker fosco (24 albedos lineares) sob o sol sozinho: cada patch contra Burley + GGX x luz do sol x cosseno; sob céu uniforme 1 sozinho: patch branco lê 1 (fornalha branca), cores na reta dos cinzas | feito (`lab_calib`) |
| inverso do quadrado | Queda de luz pontual | Lâmpada de intensidade 1 a 1 m de uma faixa cinza: chão de x = 0 a 8 m e cartões virados para ela a 1,1, 2 e 4 m contra o mesmo modelo x 1/d²; placa de metal (rugosidade 0,5) mede o especular sozinho | feito (`lab_lamp`) |
| fornalha | Energia (já existe; ganha linhas) | Metal F0 = 1, rugosidade 0 a 1: esfera / fundo = 1,00 ± 0,02; dielétrico branco nunca acima de 1 | a ampliar |
| bancada BRDF | Normalização de D, G, F e do IBL | Lambert segue o cosseno; céu metade claro, metade escuro: esfera Lambert = ρ L (1 + z) / 2 exato com SH L2 | a fazer |
| GI fechada | Energia do bake e número de rebatidas | Caixa fechada, toda face emite Le com albedo ρ: L = Le / (1 - ρ) (2x com 0,5; 5x com 0,8), sem variação | a fazer |
| Cornell 1:1 | Sangria de cor | Medidas e câmera publicadas; teto (só luz indireta) / chão contra o Cycles | a fazer |
| sombras | Acne, peter panning, penumbra, cascatas, estabilidade | Placas iluminadas uniformes (CV < 0,5%); sem fresta na base; penumbra 0,0093 d; sem salto nas divisões | a ampliar |
| aliasing especular | AA especular e estabilidade no tempo | Média da região estável em 120 quadros, contagem de faíscas, brilho igual a 2, 8 e 32 m | a fazer |
| reflexos | Caixa com paralaxe e SSR | Listras refletidas encontram as reais na quina parede-chão; sem costura entre SSR e caixa; espelho perto de parede escura com o mesmo brilho que longe dela | a fazer |
| curva de tom | Curvas, matiz, faixas | Ladrilhos emissivos de matiz x EV iguais à curva calculada no script; rampa sem degrau acima de 1 código | a fazer |
| extensões de material | Verniz, sheen, anisotropia, vidro | Desligado = material base bit a bit; vidro n = 1,5 passa 0,923 | a fazer |

As salas que já existiam (esferas, Cornell de 4 m, emissiva, acabamentos, sombras, fornalha e as
salas do bake) continuam; as novas vão numa fileira própria.

## Rodar

- `scripts\scene.ps1 -Only "^ao_"`: as vistas da sala, com as leituras (`reading ...`) embaixo de cada uma.
- `scripts\render_checks.ps1 -Only "^lab_ao$"`: os checks da sala.
- `scripts\scene.ps1 -Only "^(calib|lamp)_"` e `scripts\render_checks.ps1 -Only "^lab_(calib|lamp)$"`:
  calibração e régua da lâmpada. Cada captura imprime também `## sun`: direção e luz (cor x
  intensidade) do sol desenhado.
- Os checks do lab rodam com `LOCO_PHYSICAL=1` (a luz dos lugares acabados: sem corte no pico do
  brilho) e `LOCO_WORLD_GI=0`. O modelo da luz direta (Burley + GGX + compensação de energia) está
  reescrito em `render_checks.ps1` (`Direct`): cada leitura é comparada com ele.
- `Level::readings` (Level.h) e `SceneRenderer::ReadPoint`: um ponto novo é uma linha no nível.

## Resultados

### Oclusão (sala ao, x -140 z -200)

Sob céu cinza uniforme 0,5, sem sol, tudo com albedo 0,5. O GTAO conta inteiro o que está a menos
de 0,24 m (0,4 do raio de 0,6 m) e nada além de 0,6 m: a resposta certa para ele fica entre a forma
fechada cortada em 0,24 m e em 0,6 m.

- Chão aberto: radiância 0,254 contra albedo x céu = 0,25 (1,6% acima: o brilho especular).
- Bola de raio r = 0,1 m a s = r do ponto de apoio: 0,580 ao lado, 0,738 na frente, média 0,659
  contra 0,646. O passo toma o que está atrás da bola como sólido e muda com o ângulo da vista.
- Parede e canto: dentro da faixa a partir de 20 cm; mais claro que ela nos vincos. Pé da parede
  (3 cm) 0,614 contra 0,532 a 0,579; canto 0,393 contra 0,283 a 0,334 (+0,06).
- Blur: só a mesma superfície (bilateral) e 5x5 (r 2) com as bordas a meio peso. Dá o mesmo que
  9x9 (diferença até 0,001), grão 0,002, 0,50 ms a menos. Tamanho ímpar (3) deixa grão 3 a 10
  vezes maior: o padrão das fatias é 4x4.
- Anel: na parede ao lado do fim do vinco da prateleira, 0,036 mais escuro com o blur bilateral,
  0,068 com a média simples.
- O volume de GI do mundo escurece os pés das paredes finas em manchas a cada 2 a 2,5 m (o chão
  aberto vai de 0,258 a 0,275 sem ele). Avisado à sessão de GI, que está corrigindo em
  LightBake.cpp; os checks da sala rodam com `LOCO_WORLD_GI=0`. Os checks leem a oclusão, não a
  radiância: a sessão de GI mediu que, sem o volume, a parede sob céu uniforme fica clara demais
  (o céu abaixo do horizonte a ilumina como se o chão não estivesse lá; o path tracer dá 1,30x a
  verdade, o volume 1,02x). Radiância de parede com o volume desligado não é referência.

### Calibração (x -100 z -200; céu em z -180)

ColorChecker fosco (rugosidade 1), valores lineares do sRGB 2012 da X-Rite, deitado a 0,8 m.

- Sol sozinho (luz 3,6 / 3,348 / 2,952, cosseno 0,743): os seis cinzas a até 0,54% do modelo, as
  cores a até 0,68%. A reta dos cinzas (vermelho) é 0,855 x albedo + 0,011; Lambert puro daria
  0,852 x albedo. O resto é o Burley (+0,1% aqui) e o brilho especular (o + 0,011).
- Céu uniforme 1 sozinho: reta dos cinzas 0,985 x albedo + 0,014 nos três canais. Albedo 1 lê
  1,000: o que o especular tira do difuso (1 - E, como no Filament) ele devolve. Cinzas sem
  tinta (0,000%). Cores na reta a até 1,5% (resíduo absoluto até 0,006 contra branco 0,9).
- A luz direta tira o difuso inteiro (sem 1 - E) e a do céu não: é a convenção do Filament.

### Lâmpada (x -60 z -200)

Lâmpada de intensidade 1 ("a do sol a 1 m") a 1 m sobre uma faixa de albedo 0,5, no escuro.

- Faixa de x = 0 a 8 m e cartões a 1,1, 2 e 4 m: todos a até 0,33% do modelo. O inverso do
  quadrado e a janela de alcance (40 m) estão certos.
- Longe da lâmpada o chão lê bem acima de Lambert (x = 4 m: +17%; x = 8 m: +59%). É o difuso de
  Burley com luz rasante e a vista do mesmo lado (retro-reflexão de superfície áspera): o modelo
  prevê isso a 0,3%. O ambiente usa Lambert.
- Defeito achado e corrigido (shading_standard.glsl): a compensação de energia do especular
  (Kulla-Conty, `1 + f0 (1/E - 1)`) tomava como E só o termo de bias da aproximação de Karis
  (perto de 0, segurado em 0,1), em vez de escala + bias. Todo brilho do sol e das lâmpadas saía
  1,36x em tinta e 2x (o teto do clamp) em metal. Placa de metal rugosidade 0,5: 0,930 contra o
  modelo 0,934; com o defeito, 1,392.
- No visual do nível de teste (`LOCO_PHYSICAL` 0) `D x V x F` é cortado em 1 (o pico que piscava
  antes do TAA): a mesma placa lê 0,659, o modelo com o corte 0,657. Os lugares acabados e o lab
  não cortam.

### A medir na sala de reflexos

Lido no código pela sessão de GI, ainda sem número:

- O retrato da sala é um panorama 384x192 com um raio por pixel (`BakePanorama`): bordas
  serrilhadas, que a bola espelhada (rugosidade 0,03) mostra.
- O reflexo da sala é multiplicado pela razão entre o ambiente do probe e o do ponto de captura
  (`indirectWithProbes`, scene_light.glsl): um espelho perto de uma parede escura fica mais escuro,
  e o brilho de um espelho não depende do ambiente em volta.
- O SSR começa cada pixel num ponto diferente da marcha: a passagem do SSR para o retrato da sala
  fica com a borda irregular.

### Lightmap mais fino onde há detalhe (salas bake_partition e pbr_cornell)

O texel do lightmap continua 10 cm. Onde a luz muda dentro de um texel (sombra, canto, borda de
luz) ele é dividido 4x4: 2,5 cm. `LightmapPlace::refine` (4 por padrão, 1 com qualidade de bake
mínima; `LOCO_LIGHTMAP_REFINE=1..8` força outro valor).

- A passada grossa guarda, por texel, quais lâmpadas e trechos acesos ele vê (2 bits cada) e a
  parte do rebatimento que veio de longe (raios que não bateram em nada a menos de 2,5 texels).
- No texel fino, o brilho das fontes a até 4 texels da face é feito de novo, exato. O das fontes
  longe é interpolado dos cantos grossos, e só refeito com raio de sombra onde os cantos discordam
  (um vê, outro não).
- O rebatimento fino traça só raios curtos (até 2,5 texels) e soma a parte de longe do texel
  grosso. Os raios longos são os caros; quase nunca mudam em 2,5 cm.
- Comparado com o mapa inteiro a 2,5 cm (texels escondidos dentro de outra caixa fora da conta):

  | sala | erro médio antes | depois | 99 em 100 abaixo de | tempo | inteiro fino |
  |---|---|---|---|---|---|
  | cozinha do apartamento | 5,35% | 2,57% | 33% (antes 77%) | 8,8 s (antes 5,9 s) | 40 s |
  | bake_partition | 2,67% | 0,79% | 7,3% | 0,9 s | 8,7 s |
  | pbr_cornell | 1,59% | 0,84% | 6,2% | 0,87 s | 8,0 s |

- Nível de teste inteiro: 8,7 s para 13,9 s; 602 faces divididas, 2,9 milhões de texels finos;
  atlas 1024x282 para 2048x1711 (cerca de 21 MB na GPU em RGB16F); cache 82 para 121 MB.
- `loco_tests light <marker> -compare 4`: o mapa dividido, o mapa só a 10 cm e o mapa inteiro
  a 2,5 cm, com o erro e o tempo de cada um e as faces mais erradas. `-part 1` só o brilho
  direto das fontes, `-part 2` só o rebatimento.
- Check `light_finer`: limites de erro e tempo acima, a parede de 4 cm da partição sem vazar luz
  (nem a 4 cm dela no lado escuro), `refine` 0 igual a 1 (nada dividido), e dois bakes iguais.
  O check roda no processador (`SetLightmapDevice("cpu")`): na placa a face dividida é traçada
  inteira, ver abaixo.

### Bake do lightmap na placa de vídeo (Vulkan e OptiX)

`LOCO_BAKE_DEVICE` = `auto` (padrão: Vulkan, depois OptiX, depois processador), `vulkan`,
`optix` ou `cpu`. Um nível com chão de height map assa no processador (o chão não vai para a
placa). `## lightmap baked on:` diz onde assou.

- Por texel, o brilho das fontes e o céu pelos buracos são os mesmos do processador (diferença
  0,008% no check). O rebatimento muda: em vez de ler as sondas, cada raio segue de superfície em
  superfície (até 12; da terceira em diante continua com a chance do que ainda carrega). Em cada
  superfície: sol e lâmpadas com raio de sombra, e o que brilha por um ponto sorteado pela
  potência, pesado contra o próprio caminho batendo na fonte (heurística da potência). Sem esse
  peso um trecho brilhante perto de um ponto dava 35 vezes a luz num texel.
- Face com detalhe: refeita inteira a 2,5 cm, não a mistura grossa + fina do processador.
- Caminhos por texel: 128 / 512 / 1024 / 2048 (draft / normal / high / ultra);
  `LOCO_BAKE_RAYS` e `LOCO_BAKE_BOUNCES` forçam outros valores.
- Contra a referência (`LightReference::Indirect`, 12 superfícies): Cornell 0,99, partição 1,02
  no total; ponto a ponto, 8 em 10 entre 0,93 e 1,06. O processador ficava em 1,12 a 1,14 da
  referência de 4 superfícies.
- Ruído texel a texel na sala da janela: 1,45% com 128 caminhos, 1,13% com 256, 0,75% com 512.
- Nível de teste inteiro (RTX 3070, 2,9 milhões de texels finos): 6,9 s com 512 caminhos; o
  processador levava 13,9 s com o rebatimento das sondas.
- Um raio que nasce dentro de uma caixa sólida para na face de trás dela (sem luz). Antes ele
  saía, como no processador: um caminho que começava um fio dentro do chão, na emenda com a
  parede de 4 cm, passava por baixo da parede e via o céu fora da sala fechada (0,0092 num texel
  do lado escuro, cor de céu). O teste de "ponto dentro de algo" em cada superfície do caminho
  saiu (a face de trás faz o papel): 256 caminhos de 10,3 s para 4,0 s.
- Vulkan: as caixas viram triângulos anti-horários vistos de fora, instâncias com `flags = 0`.
  Com `TRIANGLE_FRONT_COUNTERCLOCKWISE` a frente inverte e o rebatimento dobra.
- OptiX: o mesmo código (`gpu/bake_common.h`) em `gpu/bake_optix.cu`, compilado para PTX por
  NVRTC no build (`tools/ptx_embed`). Mapa igual ao do Vulkan (0,0001%), mas 27 s no nível:
  cada raio suspende o programa e guarda o estado do caminho, enquanto a ray query do Vulkan
  traça sem sair do shader. `optixTraverse` no lugar de `optixTrace`, 255 registradores e
  vetores sem índice por memória não mudaram o tempo.
- Build: Vulkan SDK (glslc) liga `LOCO_BAKE_VULKAN`; os headers do OptiX em
  `C:\dev\_tools\optix-dev\include` e o NVRTC em `C:\dev\_tools\nvrtc` ligam `LOCO_BAKE_OPTIX`.
  Nenhum dos dois entra no repositório (licença da NVIDIA). O jogo só precisa do driver.
- `loco_tests light <marker> -devices`: processador contra placa, os 16 texels mais diferentes;
  `-truth N`: o mapa contra a referência, face a face.
- Check `light_gpu`: contra a referência, brilho das fontes igual ao do processador, dois bakes
  iguais, OptiX igual ao Vulkan, a face escura da parede de 4 cm em zero, a placa mais rápida que
  o processador, e o processador assumindo quando pedido ou quando há chão de height map.

### Lanterna (L) e a luz que ela rebate

- Um spot só, com sombra: núcleo de 10° na intensidade cheia (30) e o resto do cone até 30° a
  12% dela (`PointLightData::CoreCos` e `Spill` no motor; `spotCone` e o ar seguem o mesmo
  perfil). Fica no peito, junto ao ombro esquerdo, e aponta para onde a mira está, no máximo 75°
  fora de onde o corpo olha. Desliga no carro.
- Rebatida (`src/world/Flashlight.*`): o feixe é cortado em 59 células (o núcleo mais fino:
  nenhuma passa de 3% do feixe). Um raio por célula acha onde a luz cai; ali nasce um pedaço
  (`BouncePatch`) com fluxo × albedo. Cada pedaço manda um raio fixo, espalhado pelo cosseno,
  para a segunda rebatida, e de novo para a terceira: até 177 pedaços.
- Os pedaços não viram lâmpadas: o motor (`LocalGiPass`) os soma em duas caixas de sondas em
  volta de quem segura a lanterna (0,5 m e 2 m entre sondas, 24 × 12 × 24 cada), cada sonda com
  um raio até cada pedaço pelo que está parado. A caixa fina anda até 3 m na direção de onde a
  luz cai. Cada ponto da tela lê as 8 sondas em volta; quando o alcance medido da sonda acaba
  antes do ponto, um raio do ponto até a sonda decide se ela vê o ponto (sem isso 1% da luz
  passava pela parede de 4 cm, uma linha clara no pé dela).
- `faint` 0,00002: o alcance de um pedaço fica bem além de onde a luz dele ainda conta (com
  0,0005 a sala perdia um quarto da rebatida).
- Custo (placa, Vulkan, quadro inteiro com e sem rebatida): cerca de 1,0 ms na sala de cores e
  no túnel; as sondas 0,85 a 0,93 ms (cada sonda dividida em 8 pixels, que somam um oitavo dos
  pedaços cada), a leitura por pixel 0,3 a 0,4 ms. Quando a caixa anda (a luz muda de lugar), o
  alcance das sondas é refeito: mais 0,5 a 1 ms naquele quadro.
- `LOCO_TORCH_BOUNCE=0`: só o feixe. `LOCO_TORCH_FIX=x,y,z,dx,dy,dz`: lanterna parada num ponto.
  `LOCO_TORCH_SWING=graus_por_s,de,até`: a lanterna parada gira em volta da vertical nesse
  intervalo (relógio das fotos).

#### O laboratório da lanterna (`LOCO_LEVEL=gi`, `src/world/GiLab.cpp`)

Um nível só para isso: céu preto, sem sol, sem lâmpadas, nada assado. A lanterna é a única luz,
então o que aparece fora do feixe é só rebatida. A exposição da zona é 20, para a rebatida ler
cinza médio. Cenas a 30 m uma da outra em x, cada uma com seu marcador e leituras com normal (o
jogo imprime `## torch`: a soma dos pedaços em cada leitura, para comparar com a da placa).

- `gi_color` (x 0): sala fechada 4 × 3 × 4 m, parede do fundo azul, a da direita vermelha com
  4 cm, uma câmara escura atrás dela, um caixote. Lanterna `0,1.4,-1.2,0,0,1`. Confere: placa
  contra a soma dos pedaços (0,99 a 1,08), azul no chão perto da parede azul, queda sem degrau
  pelo chão, sombra do caixote, dois olhos iguais, câmara atrás da parede fina em zero (leituras
  e a foto inteira contra a mesma sem lanterna), câmera girando.
- `gi_player`: o jogador dentro da `gi_color`, ao lado da lanterna: aceso e azulado pela parede.
- `gi_wall` (x 30): uma parede clara 4 × 3 m sozinha, cartões virados para ela fora do feixe.
  Uma rebatida só. Confere a placa contra a soma dos pedaços e contra a parede somada em
  quadrados de 2 cm. Os quatro números por cor da sonda dão 0,92 da luz nos cartões (limite da
  representação, não do método).
- `gi_tunnel` (x 60): corredor fechado 2,4 × 2,4 × 14 m com um ramal no meio que vira uma
  esquina. Lanterna `59.7,1.4,2,-0.139,0,0.990`. Confere a soma (rebatida = foto com tudo menos
  foto só com o feixe), o ramal depois da esquina aceso e mais escuro que antes dela, sem
  piscar parado, câmera girando, a lanterna girando sem saltos e, 1 s depois de parar, igual à
  lanterna parada naquela direção desde o início.
- `gi_textured` (x 90): a sala de cores em concreto com relevo. Os pontos que a lanterna antiga
  deixava eram brilhos nos relevos. Confere que não há pontos: pixels mais de 50% e 6/255 acima
  da média dos 5 × 5 em volta (0% medido); a mesma conta acha pontos postos de propósito.
- `gi_shadow` (x 150): sala fechada 6 × 3 × 7 m, chão branco (0,85), paredes e teto claros
  (0,7), a parede de x -3 vermelha. Duas lanternas apontadas para a vermelha: A
  `150,1.4,-2,-1,0,0` com um pilar 0,4 × 1,8 × 0,3 m atrás dela; B `150,1.4,2,-1,0,0` com o
  jogador atrás (`gi_shadow_in`, olhando para -x). Pilar e jogador ficam fora do feixe, acesos só
  pelo que a parede vermelha devolve, e fazem sombra no chão e na parede de x 3. Leituras
  `shadow_a_*` e `shadow_b_*`: no chão logo atrás a 15, 40, 80 e 140 cm das costas
  (`behind_*`) e as gêmeas 1,2 m ao lado (`open_*`), e na parede de x 3 a 0,9 m de altura
  (`wall_behind`, `wall_open`). Vistas `gi_shadow_a` e `gi_shadow_b`.
- Referência (`loco_tests reference x,y,z,dx,dy,dz [-player marcador]`, `tests/TorchReference.cpp`):
  path tracing na CPU, sem aproximação, no nível `gi`. As caixas do nível com o albedo que a
  lanterna usa (teto 0,92), o corpo do jogador pelas peças do ragdoll (cápsulas, caixas, esfera)
  com albedo 0,5. O feixe igual ao `spotCone` do shader. Em cada leitura imprime `## ref`: luz
  direta, primeira rebatida, todas as rebatidas (até 64, roleta depois da terceira), erro
  padrão e as três primeiras (o que os pedaços do jogo representam), na mesma unidade do
  `## torch`. Semente fixa, mesmo resultado em toda execução. `-image` faz uma foto da referência
  (radiância × 20, curva sRGB). `torch_reference` confere fórmulas fechadas: o perfil contra o
  `spotCone`, a luz no eixo, bloqueio, vidro, uma parede somada fina e a sala fechada cinza
  (cada rebatida ρ da anterior, soma ρ/(1-ρ)). `render_checks -Only '^torch_ref$'` põe na mesma
  tabela a referência, a foto (rebatida de tela desligada e ligada) e a soma dos pedaços, e a
  sombra (atrás sobre ao lado) de cada um.
- Rodar: `scripts\render_checks.ps1 -Only '^torch_gi$'` (e `'^torch$'`, que usa o túnel);
  `loco_tests run torch_` (`torch_level` roda neste nível); tour 102 com `LOCO_LEVEL=gi`
  (túnel, depois a sala de cores, rebatida liga e desliga a cada 4 s). Vistas em
  `scripts\scene.ps1`: `gi_room_a`, `gi_room_b`, `gi_leak`, `gi_player`, `gi_spin`,
  `gi_wall_a/b`, `gi_tunnel_back/end/branch/spin`, `gi_tex_a/b`.
