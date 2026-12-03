# Física do personagem e ragdoll: o que falta (docs 01–06)

Comparação feita em 2026-12-03 entre `engine documentation/01`–`06` e o código
(`src/character/ActiveBody.*`, `src/physics/*`, `src/character/Character*.cpp`).

A base já existe: corpo de 16 partes com músculo implícito, limites em cone e caixa,
compensação de gravidade, passos pelo ponto de captura, pernas que cedem uma depois
da outra, mão na ferida, troca para ragdoll com velocidades, levantar com casamento de pose
e sem estalo, queda longa com braços e pernas.

## Ordem de trabalho (impacto alto, risco baixo primeiro)

| # | Item | Doc | Onde entra |
|---|---|---|---|
| 1 | ~~Cambaleio que termina em queda: passos cada vez mais longos, pernas cansam a cada passo~~ feito | 06 §2.2 | `ActiveBody::OnHit`, `UpdateBalance` (início do passo) |
| 2 | Cair de joelhos quando a perna baleada cede, vivo | 06 §2.4 | `UpdateBalance` ("leg gave way") e `UpdateFall` |
| 3 | Proteger-se do carro antes da batida: braços à frente, tronco de lado | 06 §2.5 | `Simulation` (carro vindo), `ActiveBody::Start` com a pose |
| 4 | ~~Mãos na queda sobre o chão real (escada, rampa), palma no chão, braço cede aos poucos~~ feito | 06 §2.3 | `UpdateFall` |
| 5 | Atrito por parte a cada tick: pé de apoio alto, pé no ar quase zero, tronco rolando baixo | 02 §5 | `ActiveBody::Update` depois de `Sense` |
| 6 | Bacia gira na direção do empurrão (passo cruzado em vez de caranguejo) | 03 §5.1 | `UpdateBalance`, `facing_` |
| 7 | Impulso do pé de apoio (calcanhar sobe) | 03 §6.4 | alvo do pé de apoio |
| 8 | Limite macio em joelho e cotovelo | 02 §2 | depois de `Ragdoll::Drive` |
| 9 | Compensação de gravidade com 0,1 s de previsão | 02 §3.4 | `CompensateGravity` |
| 10 | Levantar: interromper com o analógico, virar para onde se quer ir, pés na rampa | 05 §3.5 | `Character.cpp` (GetUp) |
| 11 | Rolar escada/rampa abaixo; contorcer-se no chão ferido | 06 §2.3 | `UpdateFall`, `UpdateGround` |
| 12 | Agarrar parede, corrimão ou carro com a mão (junta que rompe) | 04 §3 | braços de reação, `PhysicsWorld::AddJoint` |

## Braços (o usuário marcou como importante)

O que os docs mandam os braços fazerem, e como está o código:

| Situação | O que o doc diz | Código |
|---|---|---|
| Em pé, empurrado | Abrem para os lados por até 1,1 s, conforme a velocidade de tombar; caem a 10% quando o corpo já volta (06 §2.1) | Feito: abrem após 0,10 s, entram em 0,35 s, braço do lado de longe sobe, mãos 0,30 m contra a queda, saem em 0,5 s |
| Andando ou dando passos | Balançam ao contrário dos quadris, cotovelo dobra (`bendElbowsGait` 0,7) (06 §2.1) | Falta |
| Tronco ou braço atingido | Cotovelo dobra para se proteger (1,9 rad por 0,3 s) ou o outro braço sobe (06 §2.1) | Feito: golpe de 4 N·s ou mais (inteiro a 20), não bala; cotovelo do lado do golpe (os dois no meio) dobra a 1,9 rad na frente do peito de 0,10 a 0,45 s, entra em 0,25 s e desce em 0,4 s; braço atingido, o outro sobe ao rosto; some se o golpe tira os pés (severidade 0,10–0,25); braço amortecido e punho firme enquanto cobre (`body_hit_flex`, tour 74) |
| Cambaleando para a frente ou de lado | Braços à frente, prontos para aparar (`ArmsBrace`) (06 §2.2) | Feito (item 1, `body_stagger`, tour 72) |
| Cambaleando para trás | Braços girando para recuperar o equilíbrio (`ArmsWindmill`) (06 §2.2) | Feito (item 1) |
| Caindo | Raio por ombro na direção da queda; IK de dois ossos (0,4 m no mínimo) (06 §2.3) | Feito: mão vai ao chão sob ela (escada, rampa, caixote, mesmo caixote empurrado), 0,05 m à frente do ombro para tocar com o braço quase reto (`body_catch_fall`, tour 73) |
| Caindo, perto do chão | Palma alinhada à normal do chão a < 0,5 s ou < 0,2 m do impacto (06 §2.3, 04 §2.2) | Feito: palma a 10–25° do chão ao tocar, de frente |
| Mão no chão | Força do braço cai 2,5/s em contato e volta 2/s no ar: cede sob o peso (06 §2.3) | Feito: braço guarda a pose do toque e dobra conforme a força cai; peito chega a 3,2 m/s (antes 3,8, sem braços 4,1) |
| Mão encostada | Punho firma (rigidez 16) quando a mão toca algo (05 §1.3) | Feito na queda: punho firme com a palma no chão |
| Baleado | Braço mais próximo vai à ferida; tiro pelas costas é trazido para a frente por um raio de 0,4 m (06 §2.4) | Parcial: mão na ferida feita; sem trazer o tiro das costas para a frente |
| Braço baleado | É jogado para trás, depois fica junto ao corpo (06 §2.4) | Parcial: fica mole e a outra mão protege; não volta ao corpo |
| Carro vindo | Braços sobem na altura do capô a 0,7 m, com previsão de 0,4 s (06 §2.5) | Falta (item 3) |
| Atravessar o corpo | Mão desvia do tronco por um caminho em volta do cilindro do peito (04 §1.2) | Falta: a mão esbarra no peito |
| Ombro alto | Clavícula divide o ângulo com o ombro (04 §2.1) | Só na animação; o ragdoll não tem clavícula |
| Agarrar | Mão gruda em borda, corrimão ou capô com junta que rompe (04 §3) | Falta (item 12) |

Ordem dos braços: ~~braços no cambaleio~~, ~~mão no chão real com a palma e cedendo aos
poucos~~, ~~cotovelo de proteção no impacto~~, balanço com os passos, desvio do tronco, braço
baleado junto ao corpo.

Visto no vídeo da queda para a frente: os pés sobem ~0,3 m (joelhos dobrados na queda),
igual com ou sem braços; não é dos braços, fica para quando mexer nas pernas da queda.

## Aterrissar uma queda (feito 2026-12-03)

O corpo assume no ar assim que o chão está a mais de 1,8 m do ponto mais alto, depois de
cair 0,6 m e andando a menos de 1,5 m/s (`bodyFallCommit`, `bodyFallRun`); correndo, a
animação segue até 1,8 m. No ar: pernas sob o centro de massa, quase retas 0,3 s antes
do toque, braços para os lados, tronco firme. Tocando de pé (tronco a menos de 35°):
`StartLanding` desce o quadril por um caminho que freia a no máximo 6 pesos do corpo
(o joelho satura em ~4), até o agachamento de 45% da altura do quadril; a força excêntrica
é 1,6 vez a concêntrica. O tronco, a cabeça e os braços tomam a forma de `land_heavy` no
quadro cuja descida do quadril é a do corpo. O tronco pode dobrar até 75° sobre os joelhos
enquanto o ponto de captura está a menos de um passo dos pés. Segura um instante e sobe
de onde o quadril está, no máximo 6 cm à frente dele (sem mola).

| Queda | Resultado (`body_drop_landing`, tour 75) |
|---|---|
| 1 a 1,5 m | A animação aterrissa |
| 2 a 3,5 m parado | Agacha (quadril a 0,40–0,23 m), levanta sem cair; vida 100–95 |
| 4 a 7 m parado | Pernas freiam 0,7–4 s e cedem: mãos, joelho ou assento primeiro, nunca cabeça ou peito; vida 90/75/58/42 |
| 2,5 m andando | Segura 0,75 s, o resto do embalo leva a um joelho |
| 5 m andando | Pernas cedem em 0,15 s, mãos |
| Empurrado no ar | Mãos à frente antes do toque (antebraço primeiro, 5,5 m/s) |
| Morto no ar | Mole, não pousa nem levanta |
| Baleado na coxa agachado | A perna cede, cai, levanta |

Falta: sair correndo de uma queda com embalo (passos a partir do agachamento fundo
tropeçam: o pé que pisa fica na ponta e não conta como apoiado).

Armadilha: todo clipe novo no animset precisa de `"hinges": false`, e tirar um clipe
medido muda os eixos também (o `roll` fica no animset só para a medida).

Fora por agora (trabalho profundo): resolvedor Featherstone (`btMultiBody`), corpo
dividido (metade animada, metade física), gerenciador de tarefas com máscaras,
bacia sem a "mão invisível" (`Ragdoll::Support`).

Cada item: teste do caminho feliz e dos casos fora dele em `loco_tests`, trecho no tour,
vídeo; `physical_shove_matrix` e `loco_tests balance` não podem piorar.
