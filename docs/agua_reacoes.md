# Reações da água: medidas contra água de verdade

O que a água faz quando algo entra nela ou passa por ela: anéis, onda de proa e esteira,
cratera, espuma, spray. Código em `src/physics/WaterRipples.*` (superfície) e
`src/physics/WaterSpray.*` (água jogada no ar), ligados em `Simulation::UpdateRipples` e
`Simulation::RippleSplash`. Medido por `loco_tests run water_react` (tabela por evento) e
checado por `water_react`, `water_react_off`, `water_ripples`, `water_ripples_off`.
Tour 84 mostra cada evento de perto (`LOCO_LEVEL=water`, `scripts\run.ps1 -Tour -Segments 84-84`).

## Números de referência

Todos saem da física de ondas e de queda; nenhum é ajuste a olho.

Velocidade de uma onda em água funda, `c = sqrt(g λ / 2π)` (a tensão superficial só pesa abaixo
de 10 cm); o pacote de energia anda a metade disso:

| λ (m) | 0,1 | 0,25 | 0,5 | 1 | 2 | 4 | 8 |
|---|---|---|---|---|---|---|---|
| c (m/s) | 0,40 | 0,63 | 0,88 | 1,25 | 1,77 | 2,50 | 3,53 |
| grupo (m/s) | 0,20 | 0,31 | 0,44 | 0,62 | 0,88 | 1,25 | 1,77 |

Por isso um splash solta um trem de anéis, os compridos na frente, e não um anel só.
Em água rasa (λ muito maior que a profundidade d) todas andam a `sqrt(g d)`:
0,1 m → 0,99 m/s; 0,3 m → 1,72 m/s; 0,5 m → 2,21 m/s.

Velocidade de entrada de uma queda, `v = sqrt(2 g h)`: 1 m → 4,4 m/s; 1,5 m → 5,4 m/s;
2 m → 6,3 m/s; 3 m → 7,7 m/s.

Quanto a água sobe na frente de algo que anda nela (onde ela para contra o corpo),
`v² / 2g`: 1 m/s → 5 cm; 1,4 m/s → 10 cm; 2 m/s → 20 cm; 2,7 m/s → 37 cm; 4 m/s → 82 cm.
Acima de uma caminhada esse filme que sobe pela canela se solta e voa: é o spray de quem corre
na água.

Esteira de Kelvin em água funda: ângulo de 19,5°, ondas transversais de comprimento
`2π v² / g` (1 m/s → 0,64 m; 1,4 m/s → 1,26 m).

Quanto tempo um anel dura. A viscosidade da água sozinha leva `1 / (2 ν k²)` para tirar a
energia de uma onda: λ 0,1 m → 127 s; 0,5 m → 3200 s; 1 m → 12700 s. Na prática quem baixa um
anel é o espalhamento (a altura cai com `1/sqrt(r)`) e a dispersão (o pacote vira um trem);
ondinhas de centímetros somem em segundos por causa da película da superfície. Um anel de
splash continua visível por dezenas de segundos e dezenas de metros.

Altura do anel a partir da energia: um anel de raio r e largura w com energia E tem altura
`A = sqrt(2E / (ρ g 2π r w))`.

Energia que entra:

| evento | massa | velocidade | energia |
|---|---|---|---|
| pessoa caindo de pé de 1,5 m | 75 kg | 5,4 m/s | 1100 J |
| caixote de 3 m | 9 kg | 7,7 m/s | 265 J |
| carro de chapa de 2 m | 1180 kg | 6,3 m/s | 23 kJ |
| bala de 9 mm | 8 g | 350 m/s | 490 J (quase toda gasta embaixo d'água) |

Partilha da energia (estimativas, não medidas aqui; ficam em constantes nomeadas):
ondas `WaterRipples::kWaveShare` = 6%, coroa de spray `WaterSpray::kCrownShare` = 8%, jato
`WaterSpray::kJetShare` = 2%; o resto vira turbulência, bolha e calor. Com 6%, a pessoa de
1,5 m dá anéis de 2,6 cm a 2 m, 1,9 cm a 4 m, 1,3 cm a 8 m pela fórmula acima.

Spray: uma gota lançada a u sobe `u² / 2g`. A coroa de um corpo estreito sai com até a
velocidade de entrada (pessoa a 5,4 m/s: até ~1,3 m com o arrasto do ar); um fundo chato
espreme a água para os lados mais rápido que a entrada (teoria de Wagner), então um carro de
chapa joga a folha mais alto. O jato do meio (Worthington) sobe quando a cavidade fecha,
0,3 a 0,7 s depois, a ~0,6 da velocidade de entrada; só buraco estreito fecha em jato.
Bala: pluma fina de meio metro a metro e meio, poucas centenas de gramas.

## O que havia antes e por que era fraco

Medido com a mesma cena (`water_react`) no código anterior:

| evento | antes | o que faltava |
|---|---|---|
| pessoa de 1,5 m | anel 3,6 cm a 1 m, 2 cm a 2 m, 0,3 cm a 8 m; parado em 5,5 s; espuma 0,7 m² por 2 s; **spray 0** | não havia spray; anéis morriam em 2,4 s (`fade`); um anel só, todos a 1,1 m/s |
| caixote de 3 m | cratera 17 cm, anel 2 cm a 2 m; parado em 8 s; **spray 0** | idem |
| carro de 2 m | anel 20 cm a 2 m; **spray 0** | idem |
| bala | anel de 1,4 mm a 1 m (invisível); **spray 0** | sem pluma |
| andar/correr com água no joelho | onda de proa fraca (a covinha só seguia o corpo); **spray 0** | sem a altura `v²/2g` na frente das pernas |

Causas, em ordem de peso:

1. Nenhuma água ia para o ar. O splash era só uma cratera no mapa de alturas e espuma; o que
   se vê de um splash de verdade é a coroa e o jato.
2. `fade = 2,4 s` tirava a energia de todos os anéis em poucos segundos, quando na água real
   anéis de meio metro para cima quase não perdem energia em um minuto.
3. Equação de onda com velocidade única (1,1 m/s): sem dispersão, um splash virava um anel só,
   e não o trem de anéis com os compridos correndo na frente.
4. A onda de proa vinha de uma covinha deslocada com o corpo, sem a pressão dinâmica `v²/2g`.
5. A bala deixava 2,5 cm de cratera num sino de 12 cm: um anel de mm a 1 m.

## O que mudou

- `WaterRipples`: a superfície segue `ω² = g k tanh(k d)`. O operador é um Laplaciano mais
  quatro borrões da superfície (2, 4, 8 e 16 células, por pirâmide), com pesos ajustados por
  mínimos quadrados para cada profundidade (0,05 m a funda) de modo que a velocidade de uma
  onda plana fique a 10% da real para λ de 0,5 a 12 m, ao longo e através da grade. Só o
  ruído do tamanho da célula perde energia rápido (uma hiperviscosidade, `ν k⁴`: o xadrez de
  células some em 1 s, λ 0,5 m em ~4 s, 1 m em ~16 s, 2 m em ~3 min); tudo some em 60 s
  (`fade`). A primeira versão usava `ν k²`, que tirava dois terços da energia de um splash
  no primeiro segundo. Corpos na superfície pressionam a água: a
  linha d'água de algo boiando segura uma covinha, o que anda empurra a água a `v²/2g` na frente
  e deixa um vale atrás, o que sobe e desce faz anéis. Uma perna parada não faz covinha.
  Queda forte (`Impact`): cratera com borda (o volume que sai sobe em volta), com 6% da
  energia, e espuma tão larga quanto a energia.
- `WaterSpray` (novo): coroa (8% da energia vezes `v² / (v² + 3²)`: devagar, a gravidade segura
  a folha, e um passo de 30 cm para dentro da água a 2,4 m/s quase não joga nada), névoa,
  jato depois do fechamento (só buraco estreito), pluma de bala, spray das pernas e de cascos
  andando rápido (filme de 1 a 2,5 mm de espessura arrancado acima de 1 m/s). Cada partícula é
  um punhado de água (30 g) que voa com gravidade e arrasto de gota; ao cair na água faz uma
  covinha e um pingo de espuma (o "chiado" em volta de um splash); na areia, some.
- `Simulation::RippleSplash` passa a energia da queda (½ m v²) em vez de profundidades e
  espumas fixas; a bala deixa 20 J na superfície.
- As partes de uma pessoa (pernas, quadril, peito, braços) são um corpo só passando pela água:
  onde estão lado a lado a água sobe pela carga da mais rápida, não pela soma delas
  (`wakeIn_`/`wakeOut_`). Somadas, quem andava com água no peito levantava 29 cm de água.
- Um corpo mole entra na água osso por osso: cada osso põe a sua energia onde entrou, e para o
  jogo (som, contagem) é um splash só, de 75 kg, numa janela de 0,6 s. Antes eram 9 splashes.
- Spray das pernas (`Wade`) só do movimento horizontal, e nunca mais rápido que a própria parte:
  perna mergulhando é a coroa do splash, perna saindo escorre. Um salto de pose da animação
  (osso andando 10 cm num tick) jogava gotas a 0,7 m numa descida de 30 cm.
- Na primeira vez e depois de `Reset`, o que boia já começa na sua covinha (`seat_`):
  antes todo caixote do nível tocava um anel ao mesmo tempo.
- Cratera nunca mais estreita que 2 células (50 cm): energia num buraco mais estreito ia para
  ondinhas que a grade não carrega e sumia em um segundo.
- `RenderWorld` desenha o spray como gotas esticadas pelo movimento (1/60 s de obturador) e a
  névoa como fumaça branca fraca.

## Medido depois

Saída de `loco_tests run water_react` e `water_react_off` (2026-12-04). Entre parênteses, o
número de referência.

| evento | anéis | spray | outros |
|---|---|---|---|
| pessoa de 1,5 m (5,4 m/s, 1100 J) | 3,5 cm a 1 m, 2,1 cm a 2 m, 1,1 cm a 4 m, 0,5 cm a 8 m (2,6 / 1,9 / 1,3 cm a 2 / 4 / 8 m); 5 cristas; frente 2→4 m a 1,18 m/s; cristas a 0,91 da velocidade real; água mexendo por 11,8 s | até 1,04 m (~1,3 m), 14,3 kg | cratera 20 cm; espuma 4,8 m² por 8,8 s; 4% da energia em ondas (6%) |
| caixote de 3 m (7,7 m/s, 265 J) | 2 cm a 1 m, 1 cm a 2 m, 0,5 cm a 4 m | até 2,04 m (abaixo dos 3 m da queda), 1,9 kg | cratera 15 cm; espuma 1,6 m² |
| carro de 2 m (23 kJ) | 4,5 cm a 2 m, 2,4 cm a 4 m, 1 cm a 8 m | até 2,63 m, 82 kg | espuma 36 m² |
| bala | 5 mm a 1 m | pluma de 1,03 m, 0,25 kg (0,5 a 1,5 m, centenas de gramas) | |
| andar com água no joelho, 1,44 m/s | esteira 3 cm a 1 m | até 0,22 m, 0,65 kg/s | frente das pernas 7,4 cm = 0,70 de `v²/2g` (10,6 cm) |
| trotar, 2,72 m/s | esteira 2,4 cm a 1 m | até 0,65 m, 3,5 kg/s | |
| correr, 5,13 m/s | esteira 1 cm a 1 m | até 1,14 m, 7,8 kg/s | |
| descer 30 cm (2,4 m/s) | | 7,5 kg, 5,7 kg da coroa | |
| corpo mole de 2 m | 1,3 cm a 2 m | 20 kg | um splash só |
| água rasa (0,30 m) | frente a 1,46 m/s (`sqrt(g d)` = 1,72) | | |

Fora do caminho feliz (`water_react_off`): bola de 0,45 kg de meio metro joga 50 g a 23 cm e
um anel de 1 mm; caixote posto parado na água não joga nada, fica parado (sem subir e descer,
sem balançar) e a água em volta não cresce de 15 para 30 s; caixote na areia: nada de água;
teleporte dentro da água: nenhum spray, nenhuma onda; cem caixotes de uma vez: 5000 partículas
(limite 6000), spray 0,24 ms e ondulação 1,7 ms por passo; `Reset` com spray no ar: nada sobra.
O laboratório, ao carregar, assenta o que boia, e a energia que isso solta na bacia cai à
metade a cada 10 s (30 J aos 10 s, 7 J aos 30 s).
