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
