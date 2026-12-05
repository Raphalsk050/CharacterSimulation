# Ondas do mar: medidas contra mar de verdade

Como a superfície do mar se mexe: ondas de vento em água funda e o que o fundo faz com elas
perto da praia (refração, empinamento, arrebentação, espraiamento na areia). Uma descrição só
serve o desenho e a física: `se::OceanWaves` no engine (`engine/src/physics/OceanWaves.cpp`),
as mesmas somas no shader (`assets/shaders/include/ocean_waves.glsl`, desenhado por
`OceanSurface`). O jogo usa em `src/physics/Water.*` (o que boia) e `src/app/WaterRender.cpp`.
Checado por `loco_tests run "wave_"` (`wave_life`, `wave_shape`, `wave_shoal`, `wave_ride`,
`wave_whitecaps`, `wave_time`, `wave_offpath`). Tour 81 mostra o mar aberto, a arrebentação
e o espraiamento (`LOCO_LEVEL=water`, `scripts\run.ps1 -Tour -Segments 81-81`).

## O que estava errado

| Medida | Antes | Agora | Mar real |
|---|---|---|---|
| Quanto o mar se repete a favor do vento (2 a 8 comprimentos de pico) | 0,73 | 0,37 | 0,19 |
| ... de lado | 0,64 | 0,34 | 0,16 |
| ... no tempo (3 a 60 períodos depois) | 0,84 | 0,40 | 0,13 |
| Ao longo de uma crista, meio comprimento de pico | — | 0,16 | 0,17 |
| Velocidade das ondas no raso, 1,1 m de fundo | 6,06 m/s | 3,13 m/s | 3,22 m/s |
| Altura significativa sobre a profundidade na arrebentação | crista presa a 0,4 d | 0,46 a 0,65 | 0,4 a 0,55 |
| Espraiamento na areia em 1 min, sobre Stockdon | linha d'água parada (7 cm) | 0,67 (8,5 m de areia molhada e seca) | 1 |

O "mar real" das três primeiras linhas é o mesmo espectro somado com 1500 ondas e o
espalhamento medido de Mitsuyasu; um mar de verdade quase não se repete.

Antes: 16 ondas com alturas e direções pouco espalhadas, e no raso só um teto na altura.
A onda não freava, não virava para a praia, não crescia nem arrebentava, e a água não subia
na areia.

## Mar aberto

`OceanWaves::FromWind(vento, direção)`: espectro de Pierson-Moskowitz (mar plenamente formado)
para o vento a 10 m de altura. A 7 m/s: Hs 1,05 m, período de pico 5,11 s, comprimento de
pico 40,8 m.

- 32 ondas de Gerstner. São 22 faixas de energia igual entre 0,7 e 2 vezes a frequência de
  pico, mais 10 faixas em escala logarítmica de 2 a 4 vezes. A frequência de cada uma é
  sorteada dentro da sua faixa, para o mar não repetir em ciclos curtos.
- Direções espalhadas em torno do vento por cos^2s(θ/2) (Mitsuyasu): s = 10 no pico, cai dos
  dois lados (`10 (ω/ωp)^5` abaixo, `10 (ω/ωp)^-2.5` acima, mínimo 0,6). As direções são
  estratificadas em grupos de 4, para cada faixa cobrir o leque todo.
- Espuma de crista onde a superfície quase dobra (jacobiano do movimento lateral). A fração
  de área branca a 7 m/s fica a 0,93 da curva de Monahan (3,84e-6 U^3,41), com 24 manchas
  em 4 × 4 comprimentos de pico, alongadas 1,5 vez na direção da onda.
- O shader soma as 32 ondas por pixel. Um objeto que boia sente as mesmas 32
  (`Water::kFeltWaves`), então a água desenhada e a sentida coincidem (0,000 m rms).

## Perto da praia: `OceanWaves::Shape()`

Feito uma vez no carregamento, sobre a grade do fundo (`OceanFloor`), em 85 a 125 ms no
laboratório. Por onda e por ponto da grade:

- **Refração.** Fase φ com |∇φ| = k(d), onde k vem da dispersão `ω² = g k tanh(k d)`.
  Resolvida por varredura rápida (Godunov) a partir das bordas por onde a onda entra. No
  raso a onda anda a sqrt(g d), encurta e vira para a praia. Medido: 7,3° fora do eixo
  da praia em alto mar, 2,5° sobre o banco.
- **Empinamento.** Ks = sqrt(cg∞ / cg): a energia segue na velocidade do grupo, que cai.
- **Arrebentação.** A altura significativa que a profundidade aguenta é
  γ d, com γ = min(0,19 + 1,05 β / (kp d), 0,55) (Raubenheimer et al. 1996, β a inclinação).
  As ondas curtas são cortadas antes (fator B^max(1, ω/ωp), B achado por bisseção). Onde
  arrebenta, a crista se inclina para a frente e a água vai e volta mais do que sobe
  (órbita 1 / tanh(k d), no máximo 2,5).
- **Espraiamento.** Perto da linha d'água sobra uma parcela que sobe na areia, do tamanho
  que Stockdon et al. (2006) medem para a inclinação da praia: R2 =
  sqrt(H0 L0 (0,563 β² + 0,004)). No laboratório (β 0,093) dá 0,57 m.
- **Sobrelevação.** O nível médio sobe na zona de arrebentação: 0,35 β sqrt(H0 L0), até a
  profundidade onde as ondas começam a quebrar.

O resultado fica num buffer (SSBO, binding 7) que o vertex e o fragment shader leem. Por
ponto, onda a onda: atraso de fase, fator de altura, vetor de onda. Mais uma camada comum a
todas: sobrelevação, quanto quebra, profundidade, Hs. A espuma da arrebentação vem de quanto
quebra e da dobra da frente. O rastro fica na água: o shader olha a dobra 0,8, 1,9 e 3,4 s
atrás.

## Custo

- Shader: 32 ondas por vértice e por pixel. `model.vert` passou para `#version 430` por causa
  do SSBO.
- Física: o que boia lê a superfície numa grade pequena sobre o corpo, refeita a cada 4
  subpassos (240 Hz), cada corpo na sua vez. Entre uma e outra, a altura segue pela
  velocidade com que a superfície sobe. Um corpo que acaba de chegar começa com um ponto só
  (água plana no meio dele) até a sua vez. Um ponto custa 6 a 8 µs (altura e fluxo a
  0, 1 e 3 m juntos; o mapa da praia é lido uma vez para os dois).
- 100 caixas no mar: pior subpasso 2,24 ms (limite 3 ms); 1,2 ms disso nas grades.

## Fontes

- Pierson, Moskowitz (1964): espectro de mar plenamente formado.
- Mitsuyasu et al. (1975): espalhamento direcional cos^2s.
- Raubenheimer, Guza, Elgar (1996): altura sobre profundidade na zona de arrebentação.
- Thornton, Guza (1982): perfil de altura na arrebentação.
- Stockdon et al. (2006): espraiamento em praias.
- Monahan, O'Muircheartaigh (1980): fração de espuma pelo vento.
- Cox, Munk (1954): inclinação média quadrática da superfície.

## Armadilhas

- `near` é macro no Windows: não usar como nome de variável.
- Shaders do engine são copiados para a pasta de execução no build. Depois de mexer num
  shader, recompilar ou copiar.
- `Felt(n)` com menos de 32 ondas deixa o que boia fora da superfície desenhada (16 ondas:
  0,14 m rms).
