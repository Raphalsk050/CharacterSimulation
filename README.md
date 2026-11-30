# Locomotion Lab

Level de testes de animação em terceira pessoa, feito sobre a Monster Engine (usada como
biblioteca). Um personagem que anda, corre, agacha, pula, rola, pega objetos, carrega caixotes,
atira com pistola e rifle (parado, andando, agachado e com um objeto na outra mão), e NPCs que
reagem fisicamente a tiros e a objetos arremessados, com ragdoll.

## Rodar

```powershell
scripts\run.ps1
```

O script compila e abre o jogo. A saída de build fica em `C:\dev\_build\gta-loco` (fora do
OneDrive). A Monster Engine é lida de `C:\dev\jogos\Monster-Engine`; para outro caminho, configure
o CMake com `-DMONSTER_ENGINE_DIR=<pasta>`. A engine precisa das correções listadas em
[Correções feitas na Monster Engine](#correções-feitas-na-monster-engine).

## Repositório

Ficam fora do git (`.gitignore`), e é preciso copiá-los para a mesma pasta antes de rodar:

| Pasta | O que é | Por que fica fora |
|---|---|---|
| `assets/packs/uefn`, `assets/packs/lyra` | animações da Epic (manequim UEFN, Lyra) | conteúdo da Epic: fica fora até haver certeza de que os arquivos podem ser publicados |
| `assets/packs/ual1`, `assets/packs/ual2` | Universal Animation Library (Quaternius) | CC0, poderia entrar; fica fora com os outros packs (31 MB de FBX) |
| `assets/packs/mocaponline` | captura da MoCap Online | a licença proíbe redistribuir os arquivos |
| `assets/packs/lafan1` | captura do Ubisoft LAFAN1 | CC BY-NC-ND 4.0: não comercial, sem derivados |
| `assets/characters/ybot` | Y Bot e clipes do Mixamo | a Adobe não permite distribuir os arquivos |
| `assets/vehicles/*/car.bin` | malhas dos carros | geradas do *Vehicle Variety Pack* da Epic (licença só para Unreal); refazer com `car_bake bake` a partir dos originais |
| `videos/`, `docs/video/` | vídeos de progresso | grandes; o tour regrava (`scripts\run.ps1 -Tour -Record`) |

Os pacotes originais inteiros estão em `C:\dev\_assets`. O que entra: código, testes, scripts,
conjuntos de animação (`assets/animsets/*.json`), receitas e descrições dos carros
(`recipe.json`, `car.json`), `third_party/meshoptimizer` (MIT) e as capturas de tela de `docs/`.

## Controles

| Ação | Teclado e mouse | Controle (Xbox) |
|---|---|---|
| Andar / olhar | WASD / mouse | Analógicos |
| Correr (segurar) | Shift | L3 |
| Agachar | C | B |
| Pular / rolar | Espaço / Ctrl | A / RB |
| Pegar | E | X |
| Soltar / arremessar | G / Q | D-pad baixo / LB |
| Pistola / rifle / guardar | 1 / 2 / 3 | Y (alterna) |
| Mirar / atirar | Botão direito / esquerdo | LT / RT |
| Recarregar | R | D-pad cima |
| Derrubar o jogador (teste de ragdoll) | K | |
| Reiniciar o level | F5 | |
| Painéis de debug | F1 | |
| Roda de armas (segurar) / soltar o mouse para os painéis (tocar) | Tab | |
| Visão noturna (liga sozinha no pátio à noite) | N | |
| Pausar | P | |

O personagem anda por padrão. Segurando Shift ele corre; soltando, continua trotando enquanto
houver direção apertada, e só volta a andar depois de parar (soltar as teclas de direção por 0,2 s)
e recomeçar.

Sem arma na mão, o botão de atirar arremessa o objeto que estiver segurando.

## Testar sem compilar

`C:\dev\_build\gta-loco-teste` tem o jogo pronto. Cada `.bat` abre numa estação:

| Arquivo | Onde abre |
|---|---|
| `jogar.bat` | início do level |
| `jogar_cobertura.bat` | muros de 0,5 a 2,2 m para mirar por cima (marcador `cover`) |
| `jogar_imortais.bat` | os três NPCs que nunca morrem (marcador `immortals`) |
| `jogar_quinas.bat` | formas para escalar por todos os lados (marcador `edges`) |
| `jogar_apartamento.bat` | o apartamento de dia, no corredor da entrada (marcador `apartment`) |
| `jogar_patio.bat` | o pátio à noite, na câmara antes do cano (marcador `night_yard`) |

Para abrir em outro marcador: `set LOCO_TELEPORT=<marcador>` antes de `loco_lab.exe`, ou o painel
**Camera / Render** (F1).

## Apartamento e pátio à noite

Dois lugares para testar as mecânicas num ambiente que parece real. No início do level há dois
pads no chão, um azul (apartamento) e um verde (pátio). Pisar num deles leva até lá; dentro de cada
lugar há um pad igual que traz de volta. O pad só funciona a pé e com os pés no chão: pular por
cima não leva a lugar nenhum.

- **Apartamento** (de dia, num 10.º andar de frente para o mar), nas medidas que um apartamento
  tem: sala de 7,4 × 6,8 m com pé-direito de 2,7 m, corredor de 1,2 m, bancada a 0,92 m com
  1,05 m até a ilha, mesa redonda de 1,2 m a 0,75 m com quatro poltronas, sofá em L com assento a
  0,44 m, mesa de centro, rack de TV, aparador com prateleiras iluminadas e sacada de 1,5 m com
  guarda-corpo de vidro de 1,1 m. Uma pessoa na sacada. Planta, cores e quadros são do projeto.
- **Pátio** (à noite): começa numa câmara de concreto com grade; um cano de 12 m, onde só se passa
  agachado (não dá para levantar lá dentro), sai num pátio de contêineres com um galpão, postes de
  luz de sódio, paletes e tambores. Dois vigias fazem ronda e um fica na porta do galpão.

Lá dentro as quinas não têm a faixa colorida da estação de quinas, mas continuam sendo achadas e
escaladas do mesmo jeito. No pátio a luz do sol vira luz da lua e a visão noturna liga sozinha
(tela verde, com granulação e borda escura); a tecla N desliga e liga. A visão noturna tem uma
lâmpada infravermelha na cabeça, como os óculos de verdade.

```powershell
scripts\test.ps1 -Filter places        # pads, corredor, sacada, cano agachado, pessoas
scripts\test.ps1 -Filter climb_edges   # inclui todas as quinas dos dois lugares
```

## Itens para interagir e missões

A tecla de interagir (E) faz o que estiver ao alcance, e o texto sob a mira diz o quê:

- **Itens fixos** (`LevelFixture`, em `world/Level.h`): a mão vai até o puxador ou botão e só
  então a coisa acontece. Dois tipos servem para quase tudo: **porta** (abre e fecha; peças que
  giram numa dobradiça ou deslizam) e **dispensador** (trabalha um tempo e entrega um objeto). No
  apartamento: a porta da **geladeira** e a **cafeteira**, que leva 4 s e deixa uma caneca na
  bandeja. Uma porta não atravessa ninguém: se há um corpo no caminho, ela espera.
- **Objetos com uso** (campos de `PropDef`): `sips` faz do objeto uma bebida (E com ela na mão
  dá um gole, a mão vai à boca); `value` faz dele um espólio; `bag` faz dele uma **bolsa**, que vai
  nas costas em vez da mão. Com a bolsa nas costas, pegar um espólio guarda-o nela. G com as mãos
  vazias tira a bolsa.
- O que está atrás de uma porta fechada ou de uma parede não é oferecido à mão.

Tudo que acontece vai para um diário (`Simulation::Journal`, `Happened("opened", "fridge")`). Uma
**missão** (`sim/Mission.h`) é uma lista de passos, cada um uma pergunta ao diário ou ao estado do
jogo; a do apartamento ("A morning at the flat": abrir a geladeira, fazer café, pegar a caneca,
beber, pôr a bolsa, guardar três espólios, sair pelo pad) aparece no canto da tela enquanto se
está lá. Para criar outra: uma função como `ApartmentMorning()` em `sim/Missions.cpp`.

```powershell
scripts\test.ps1 -Filter items         # geladeira, cafeteira, caneca, bolsa, espólios e a missão
```

## Luz e materiais

O que o jogo usa da engine para um lugar parecer real (os detalhes das mudanças na engine estão
em "Correções feitas na Monster Engine"):

- **Sondas de luz com bake**: cada zona pode pedir um volume de sondas (`LevelZone::probeMin`,
  `probeMax`, `probeSpacing`). Ao abrir o jogo, um traçador de raios próprio (`world/LightBake.h`,
  em todas as threads) calcula em cada sonda a luz que chega de todos os lados: céu pelas janelas,
  sol e lâmpadas rebatidos nas paredes, três rebatidas. Leva menos de 0,1 s por zona. Sob um teto
  a luz do céu deixa de entrar como se não houvesse teto.
- **Sombra do sol inteira** e sem as luzes de preenchimento da engine: só luz que existe.
- **Spots**: lâmpada com cone (`Builder::Spot`), para embutidos de teto e postes.
- **Luz volumétrica**: o ar de uma zona pode espalhar luz (`LevelZone::haze`); o sol aparece em
  feixes onde as sombras deixam, e cada poste tem seu cone na névoa.
- **Materiais**: pedra com veios e juntas, laje, madeira com veio, tecido, reboco, asfalto e
  concreto de fôrma (`app/Surfaces.h`), cada um com cor, relevo e rugosidade desenhados em código,
  sem arquivos. Caixas com quina chanfrada (`LevelBox::bevel`), cilindros e esferas.
- **Céu aberto** (`LevelZone::openSky`): céu liso até um horizonte de mar, no lugar do panorama.

```powershell
scripts\scene.ps1                       # cada vista: custo do quadro, brilho e um PNG
scripts\scene.ps1 -Only apartment
scripts\test.ps1 -Filter light_bake     # o bake pelos números
```

Na RTX 3070 em 1600 × 900 o quadro custa 9 a 10 ms nas três cenas (academia, apartamento, pátio),
o mesmo de antes dessas mudanças. Falta: vidro desenhado (hoje é só colisão), sombra das
lâmpadas (só o sol faz sombra) e reflexo do ambiente no piso polido.

## Armas

- **Roda de armas**: segure Tab. O mouse escolhe a fatia (desarmado e os sete modelos), soltar Tab
  equipa. Com a roda aberta, as teclas 1 a 8 escolhem direto.
- **Recarga**: R. A mão de apoio acompanha o carregador durante a animação; a munição de cada
  modelo guardado pela roda é lembrada.
- **Muro na frente**: mirando, a arma passa por cima do que estiver abaixo da linha dos olhos. Em
  pé, até 1,40 m; agachado, até 1,00 m; agachado atrás de 1,20 a 1,40 m o personagem levanta para
  mirar. De 1,60 m para cima a arma sobe para a posição alta (cano para cima), sem atravessar a
  parede. Subindo, a arma vem primeiro rente ao corpo e só depois passa por cima, como uma pessoa
  faz: a mão não entra no muro em nenhum momento do movimento.
- **NPCs que nunca morrem** (estação 13): têm o comportamento dos outros (caem com tiro,
  empurrão, atropelamento e queda, e levantam), mas nunca morrem.

```powershell
scripts\test.ps1 -Filter weapon_                          # 13 cenários de arma
loco_tests probe cover pistol cover1_4 [crouch]           # quadro a quadro diante de um muro
```

## Subir nas coisas

Pular de frente para um obstáculo faz o que a forma dele pede (medida com raios na face e no topo):

| Obstáculo | O que acontece |
|---|---|
| Menor que 0,45 m | Pulo comum |
| Fino (menos de 0,65 m) e até 1,3 m | Passa por cima e cai do outro lado |
| Topo estreito demais para ficar em pé (menos de 0,45 m de fundo) | Recusa |
| Até 1,55 m | Sobe apoiando as mãos |
| Até 2,95 m | Escala |
| Mais alto | Recusa |

Chegando torto, o personagem primeiro se alinha com a face. Não sobe carregando algo com as duas
mãos nem nas paredes da borda do mapa. A pista de testes fica no marcador `parkour`
(`trav_<pista>` a uma corrida de distância, `trav_<pista>_near` a 0,7 m).

Toda quina do level que dá para subir tem uma faixa embaixo: amarela, sobe apoiando as mãos;
laranja, escala; verde, passa por cima. Sem faixa, não dá. As faixas saem de um levantamento que
julga cada quina como o personagem julga ao pular nela (`sim/ClimbSurvey.h`), e só marca o que
dá certo também a poucos centímetros para os lados, mais perto e mais longe. A estação 15
(marcador `edges`) tem formas para subir por todos os lados (pirâmide de degraus de 0,9 m, muro de
1,4 m, viga de 1 m, bloco girado 45°, contêiner de 2,6 m) e três que não dão (bloco de 3,4 m, bloco
sob um teto, beiral de 0,35 m). O cenário `climb_edges` lista cada quina e tenta subir em cada uma.

```powershell
loco_tests run traverse                    # matriz de obstáculos, interrupções, encadeamento, limites
loco_tests traverse <clipe ou pasta>       # mede os clipes de escalada (alturas, mãos, pés)
loco_tests exits mantle1 -gait walk -trace # pés e quadril quando a animação devolve o controle
scripts\run.ps1 -Tour -Segments 27-27      # o vídeo
```

## Trocar animações

Tudo passa por `assets/animsets/uefn.json`, o conjunto padrão: cada comportamento pede um *slot* (`walk_f`,
`pistol_aim`, `throw`...) e o arquivo diz qual clipe preenche o slot.

```json
"walk_f": { "file": "characters/ybot/animations/YBot_Walking.fbx", "sourceRig": "characters/ybot/Y_Bot.fbx" }
```

- `file`: FBX, GLB, BVH... relativo a `assets/`. Arquivos com vários clipes usam também `take`.
- Clipes feitos para outro esqueleto (Mixamo, por exemplo) são convertidos na importação. Se o
  arquivo de animação não tem malha, aponte `sourceRig` para um arquivo desse esqueleto em T-pose.
- `loop`, `root` (`linear`, `smooth`, `none`), `speed` (velocidade de um clipe "in place") e `rate`
  são opcionais.

O jogo observa o arquivo: salvar o JSON com o jogo aberto troca os clipes na hora. O painel
**Animation Set** (F1) faz o mesmo pela interface, lista os takes de cada arquivo e toca qualquer
clipe no jogador (*Preview on player*).

Na importação cada clipe é medido: velocidade no chão, tempo de passada, fase do pé esquerdo,
contatos dos pés. É isso que mantém os passos sincronizados quando dois clipes são misturados, e
os números aparecem no painel.

## Painéis de debug (F1)

- **Character**: estado, velocidades e todos os ajustes de resposta e das camadas procedurais.
- **Animation**: clipes na mistura e seus pesos, fase da passada, contatos dos pés, pesos das
  camadas (arma, mira, carga, agachado) e gráficos das métricas de qualidade.
- **Animation Set**: tabela slot → clipe, troca de takes, recarregar, salvar, preview.
- **Physics**: derrubar personagens, lista de NPCs, criar objetos, ajuste das reações.
- **Camera / Render**: câmera, luz, desenho de debug (esqueleto, pés, cápsula, mira, corpos do
  ragdoll), teleporte para as estações.
- **Performance**: tempo de quadro e da simulação.

## Testes

```powershell
scripts\test.ps1              # todos os cenários
scripts\test.ps1 -Filter jog  # só os que contêm "jog"
scripts\test.ps1 -FailOnly    # só as falhas
```

Os testes rodam a simulação inteira sem abrir janela, com controles roteirizados, e verificam
números: velocidade atingida, deslize de pé plantado, pé afundando no chão, perna esticada além do
alcance, saltos de pose (aceleração angular dos ossos), erro de mira, mão no alvo, acertos de tiro,
ragdoll que não atravessa o chão e joelhos que não dobram ao contrário. São 74 cenários e cerca de
7250 verificações:

- **Base**: gaits, arrancar/parar, virar, agachar, rampas, escadas, terreno irregular, pulo,
  rolamento, pegar em quatro alturas, quatro tipos de objeto, carregar caixote, tiro fatal,
  arremesso, derrubar e levantar, NPCs.
- **Matriz** (`matrix_*`): os mesmos números repetidos para cada combinação de mãos (nada, pistola,
  rifle, pistola + lata, rifle + lata, caixote), postura (em pé, agachado) e movimento (parado,
  andar, trote, corrida, oito direções mirando), arrancando e parando.
- **Arma** (`weapon_*`): segurar (ombros que andam com o passo, dedos encostados no cabo e no
  guarda-mão sem entrar neles, olho na linha da mira, coronha no ombro), pistola baixa ao lado do
  corpo sem mirar e o tiro saindo dela, cano do rifle que não sobe sem mirar, o dedo no gatilho
  (fora do guarda-mato sem mirar, puxa e solta no tiro), o tranco do tiro no ombro, sacar e guardar,
  mira no ponto certo, recuo, recolher a arma na parede.
- **Blends** (`blend_*`): cada lugar onde duas animações se misturam, medido.
  - `blend_space_stand` / `blend_space_crouch`: o blend space sozinho, sem simulação. Pesos somam 1,
    cadência, quanto o pé plantado anda dentro da mistura, clipes concordando sobre qual pé está no
    chão, continuidade ao longo da velocidade e em volta das direções, e cada velocidade de regime
    (andar, trote, corrida, mirando nas quatro direções) tocando um clipe só perto da velocidade dele.
  - `blend_layers`: camadas do tronco (arma, mira, carga, recarga). Os pesos não dão degrau e nada
    vaza para as pernas (medido em graus, osso por osso).
  - `blend_switches`: troca de faixa de direção e de marcha em movimento, sem tranco.

Sondas para olhar os números de um caso só:

```powershell
loco_tests probe blend stand free          # tabela do blend space ao longo da velocidade
loco_tests probe blend stand strafe 1.6    # idem, em volta das direções a 1,6 m/s
loco_tests probe cycle 2.0 0               # um ciclo misturado, pé por pé
loco_tests probe feet aim -1 0 slides      # só os ticks em que um pé plantado se mexe
```

Rodada sem ninguém no teclado, com estatísticas de quadro e de imagem:

```powershell
scripts\run.ps1 -Demo -Seconds 30
```

Galeria de poses (uma imagem por variante, cada uma num level limpo) e folhas de contato:

```powershell
scripts\run.ps1 -Gallery -Capture C:\dev\_build\gta-loco\cap\lote
scripts\run.ps1 -Gallery -Only caixote,parede -Scale 1 -Capture <pasta>   # só algumas, tamanho real
python scripts\contact_sheet.py <pasta das capturas> docs\screenshots\lote 4 12
scripts\shot.ps1 -Only caixote -Variants "normal=;normais=LOCO_RENDER_DEBUG:2;sem_sombra=LOCO_CSM:0"
```

Vídeo: um tour roteirizado e legendado por todas as variantes (trechos 0–8: gaits, agachar/pulo/
rolamento, pistola, parede, rifle, lata + pistola, caixote, tiros em NPCs, ragdoll; 9–17: carros;
18–26: corpo físico; 27: subir nas coisas; 28: armas andando; 29: armas sem mirar; 30: mãos de
perto, gatilho e tiro; 31: mirar por cima de muros; 32: quinas marcadas; 33: apartamento de
dia; 34: pátio à noite com visão noturna; 35: itens para interagir), gravado direto
do app em H.264 pelo codificador do próprio Windows, sem ferramenta externa. A simulação anda um
passo fixo por quadro, então o vídeo sai na velocidade certa. Use caminho absoluto no `-Record`.

Toda execução por script (tour, gravação, capturas, `LOCO_QUIT_AT`) abre no segundo monitor,
escondida até chegar lá, sem pegar o teclado nem prender o mouse, para não atrapalhar quem está no
monitor principal. `set LOCO_MONITOR=n` escolhe outro (contado de 1, o principal primeiro). Abrir
o `loco_lab.exe` à mão continua no monitor principal, como antes.

```powershell
scripts\run.ps1 -Tour                                             # só assistir
scripts\run.ps1 -Tour -Record C:\caminho\tour.mp4                  # gravar tudo (720p, 30 fps)
scripts\run.ps1 -Tour -Segments 2-3 -Record C:\caminho\pistola.mp4  # só alguns trechos (contados do 0)
```

Travadas de quadro com o jogo nas mãos: `scripts\record-camera.ps1` abre o jogo e grava cada
quadro (tempos de simulação, de render e o resto, movimento do mouse, câmera) em
`C:\dev\_build\gta-loco\trace\frames.csv`, junto com o uso da placa de vídeo por processo. Jogue
como de costume e feche com Esc.

`shot.ps1` captura a mesma pose com chaves de diagnóstico do renderizador (normais, AO, sem sombra
em cascata, sem pós-processo): é como se separa defeito de malha, de sombra e de pós.

Cada cenário começa num mundo de física novo, então o resultado de um teste não depende dos que
rodaram antes. Os cenários de tiro rodam sem a dispersão da arma: medem se o tiro sai do cano e vai
até onde a mira está, não o sorteio.

### Quedas e equilíbrio

`loco_tests balance [filtro] [-v]` derruba, empurra e acerta o personagem (inclusive no meio de uma
escalada: `climb_shot_*`, `ledge_shot_*`) e julga cada decisão como uma pessoa faria: pé que dá o
passo para o lado certo, braços que vão ao chão antes do corpo, cabeça que não bate nem chicoteia,
mão atrás ao cair sentado. Cada caso fora do esperado sai com um nome curto (`head_whips`,
`hands_not_back`...) e o número medido.

### Auditoria de animação (sem vídeo, sem imagem)

Dois comandos do `loco_tests` dizem, em texto curto, o que está errado no movimento:

```
loco_tests clips [filtro] [-v] [-pose slot segundos]
loco_tests audit [filtro] [-top N] [-ascii N] [-at segundos] [-npc]
```

- `clips` confere cada clipe do conjunto sozinho: salto na emenda do loop, estalos dentro do
  clipe, articulação além do limite, parte do corpo dentro de outra, pé abaixo do chão, ossos
  que nunca se mexem (buraco de conversão). Lista só os clipes com achado.
- `audit` roda os cenários com o `MotionAudit` ligado na simulação e lista **ocorrências**:
  quando, por quanto tempo, quão grave, qual osso, em que estado e clipe. Uma ocorrência é um
  defeito em um osso enquanto dura, então o relatório não cresce com a duração do teste.
- `-ascii N` desenha a pose no pico das N piores ocorrências (dois bonecos de palito, de lado e
  de frente, com `X` no ponto do defeito); `-at T` desenha o jogador em T segundos.
- `loco_tests seat [modelo] [-seat N]` senta um personagem em cada carro e mostra como ele cabe:
  a altura do assento, a frente do encosto e o piso medidos na malha do próprio carro (cortes de
  1 cm), as articulações no espaço do carro, e dois cortes em texto (de lado e de frente) com o
  corpo por cima. É por ele que se acertam `hip`, `recline` e `feet` de cada banco em
  `assets/vehicles/<modelo>/recipe.json` (e no `car.json` gerado).

O que o `audit` procura além das métricas do personagem:

| Tipo | O que mede |
|------|------------|
| `knee_back`, `knee_side`, `elbow_back`, `elbow_fold`, `wrist_*`, `ankle_bend`, `spine_*`, `neck_*` | articulação fora do que um corpo faz (graus) |
| `self_hit` | uma parte do corpo dentro de outra, com o corpo aproximado por cápsulas (metros) |
| `pop`, `hips_jerk`, `root_jerk` | salto de velocidade de um osso, do quadril ou do personagem inteiro em um tick |
| `foot_slide`, `foot_sink`, `foot_float`, `skate` | pé plantado que desliza, afunda, flutua; pernas fora do ritmo do corpo |
| `world_hit` | membro do outro lado da geometria do nível (raio ao longo do osso) |
| `car_hit` | membro do outro lado da malha do carro, amassado e porta aberta incluídos, com a posição no espaço do carro |
| `balance`, `hand_miss`, `seat_miss` | peso fora dos pés parado, mão longe do que segura, quadril longe do banco |

Os limites ficam em `src/anim/PoseAudit.cpp` (`kKinds`). O código é `src/anim/PoseAudit.*` (pose
e clipe) e `src/sim/MotionAudit.*` (em execução); liga-se em qualquer simulação com
`sim.audit = &auditor`, o app incluído.

## Como é organizado

```
src/core        matemática, molas, JSON
src/anim        esqueleto em espaço de personagem, clipes com root motion, retarget entre
                esqueletos, conjunto de animações, blend space, inertialização, IK
src/physics     mundo Bullet, cápsula do personagem, ragdoll
src/character   o personagem: intenção, movimento, camadas de animação, camada procedural
src/world       level e objetos
src/camera      câmera em terceira pessoa
src/sim         Simulation: tudo acima, executável sem janela
src/app         render (Monster Engine), entrada, HUD, painéis ImGui
tests           cenários e2e
```

`loco_core` não depende de render: é o que os testes usam. `loco_lab` é o jogo.

### Como a locomoção mistura clipes

- Os clipes ficam em **faixas**, uma por direção (frente, trás, esquerda, direita). Dentro da faixa
  a velocidade mistura os dois vizinhos; entre faixas nada se mistura (meio passo para a frente
  mais meio passo de lado encurta a passada e cruza as pernas): toca a faixa mais próxima e o
  quadril gira pelo que falta (orientation warp).
- Cada clipe é posto na velocidade que o jogo realmente pede (`CharacterTuning`: andar, trote,
  corrida, mirando), dentro de uma taxa de reprodução de 0,85 a 1,2. Em regime toca um clipe só.
- Os clipes são alinhados pelos **apoios** (pé esquerdo planta, levanta, pé direito planta,
  levanta), com deformação de tempo por trecho. Um trote fica com o pé no chão mais tempo que uma
  corrida; alinhar por um instante só mistura pé plantado com pé no ar.
- A posição dos pés é misturada como posição e as pernas são resolvidas para chegar lá: misturar
  rotações não põe o pé no meio do caminho.
- Dois vizinhos que pisam de jeitos incompatíveis não são misturados: a faixa troca de marcha
  entre eles. Quem decide é uma medição feita ao montar o conjunto, então vale para qualquer
  conjunto de animações que for colocado.
- Ao arrancar, o ciclo começa na fase cujos pés estão mais perto de onde os pés estão.

Por quadro, o personagem faz: intenção → velocidade desejada por mola → cápsula → clipes
(blend space de locomoção ou clipe de ação, trocados com inertialização) → camadas de tronco
(arma, carga, arremesso, reação a tiro) → camada procedural (inclinação, mira, mãos, pés no chão
com trava, olhar) → corpos do ragdoll seguem a pose e servem de volume de acerto; num impacto forte
eles assumem.

## Animações usadas

O conjunto padrão (`assets/animsets/uefn.json`):

- Clipes do UEFN Mannequin da Epic (Game Animation Sample, licença em
  `assets/packs/uefn/EULA_Animation_Assets.txt`) em `assets/packs/uefn`, tocados no próprio
  manequim da Epic (`SKM_UEFN_Mannequin.glb`), sem conversão: parado, andar, trote, corrida e
  sprint em todas as direções, pulo e queda.
- O que esses clipes não cobrem (agachar, rolar, carregar, arremesso, levantar) vem dos packs
  abaixo, convertido para o esqueleto da Epic.

O modelo vem de `SKM_UEFN_Mannequin.FBX`, convertido com
`loco_tests mannequin convert <modelo.fbx> <saida.glb> <um clipe.fbx>`. A conversão mantém os 88
ossos (o carregador descarta os que nenhum vértice segue, entre eles o `root`, que leva o
deslocamento) e põe a malha na pose de repouso dos clipes.

O conjunto anterior (`assets/animsets/ual.json`, `scripts\run.ps1 -AnimSet animsets/ual.json`):

- Universal Animation Library 1 e 2, de Quaternius (CC0), em `assets/packs/ual*`: parado, corrida,
  sprint, agachado, pulos, pistola, carregar, arremesso, golpes, levantar.
- Clipes do Y Bot (Mixamo) em `assets/characters/ybot`, convertidos para o esqueleto do pack:
  andar e trote, andar e correr de lado e para trás, rifle.

Existe um terceiro conjunto, `assets/animsets/mocap.json`, com captura de movimento da MoCap Online
(packs gratuitos: uso em projeto, sem redistribuir os arquivos) e do Ubisoft LAFAN1 (CC BY-NC-ND
4.0, **não comercial**). Ele foi testado e descartado como padrão; fica guardado como referência.
Ele pede outras velocidades (andar 1,3, trote 3,3, sprint 4,5 m/s) e a conversão por posição
(`"convert": "position"`), e não tem cobertura de testes.

As armas usam as poses do Lyra da Epic (`assets/packs/lyra`). O tronco é montado em camadas:

1. **Postura**: pronto (parado ou andando), a corrida armada na direção do movimento (frente,
   trás, lados) acima da velocidade de andar, agachado, ou mirando. Cada clipe gira a arma na mão
   do seu jeito (osso `weapon_r`), e o jogo usa esse giro. A correção do peito para a pose tirar
   só o desvio médio deixa o cano onde o clipe manda.
2. **Aim offset** 3×3 (cima/baixo, esquerda/direita): o giro de cada osso em relação à pose
   reta, somado à mira.
3. **Balanço do passo**: o que cada caminhada armada (frente, trás, lados; em pé e agachado) gira
   em torno da própria média, em fase com as pernas. Mirando, entra pela metade. Andando sem
   mirar, soma 30% do balanço da corrida (as caminhadas do Lyra são de mira, feitas para a arma
   ficar parada), e a arma tem peso: atrasa nas arrancadas, paradas e giros.
4. **Mira por IK**: o tronco vira para o alvo, e a arma é colocada na linha. O rifle encosta a
   coronha na cova do ombro e a cabeça desce até a mira; a pistola sobe até a linha do olho.
5. **Mãos na arma**: os dedos fecham até encostar no cabo e no guarda-mão (medidos como caixas
   da própria arma), a mão de apoio segura o guarda-mão por baixo, e mirando o indicador entra no
   guarda-mato e puxa o gatilho a cada tiro.
6. **Tiro**: o clipe de disparo do Lyra entra como aditivo no tronco (70% no rifle, 35% na
   pistola: inteiro, o da pistola girava o ombro 18° por tiro), além do recuo procedural.

Sem mirar, a pistola vai baixa, numa mão só, ao lado do corpo (como em jogos de mundo aberto), e
sobe em pouco mais de um quarto de segundo quando se atira. O cano do rifle sem mirar fica no
máximo 5° acima do horizonte (o clipe do Lyra o deixava 10° para cima).

Os ombros do Lyra repousam 17° diferentes dos do manequim UEFN e os metacarpos 20–30°; o importador
corrige os dois. O uso das animações da Epic fora da Unreal se apoia no EULA que acompanha os
arquivos (`assets/packs/uefn/EULA_Animation_Assets.txt`). `loco_tests probe armed rifle|pistol`
mostra ombros, dedos, olho e coronha em cada situação.

Os pacotes baixados inteiros ficam fora do projeto, em `C:\dev\_assets`.

### Conversão de animações de outro esqueleto

Um clipe feito para outro esqueleto é convertido assim (`src/anim/ClipImporter.cpp`):

1. **Pose de referência.** As duas poses de repouso são comparadas osso a osso. Arquivo de rig em
   T-pose: usa o próprio (`"sourceRig"`). Captura crua (BVH, que repousa numa pose sem sentido):
   a referência é construída pela anatomia (`"reference": "auto"`): um quadro em que o tronco está
   em pé é "desposado" junta por junta, usando só as posições das juntas.
2. **Membros por direção.** Quadril, joelho, tornozelo, ombro, cotovelo e punho são os mesmos
   marcos em qualquer rig: cada segmento aponta para onde o da origem aponta. Mão, dedo do pé e
   última falange herdam o alinhamento do osso de que pendem.
3. **Tronco por variação.** As juntas da coluna ficam onde cada rig quis ao longo de uma curva;
   cada osso repete quanto o da origem saiu da própria pose em pé.
4. **Mãos e pés por posição** (opcional, `"convert": "position"`; o conjunto padrão não usa).
   Copiar ângulos num corpo de outras proporções muda onde a mão e o pé acabam. As mãos vão para onde a origem as tem (medido do ponto entre os ombros), os pés para a
   mesma altura acima do chão; braços e pernas são resolvidos por IK até lá.
5. **Eixos** (junto com o item 4). O "para cima" da origem é encaixado no eixo da cena (medido pelas juntas ele sai
   inclinado 1 a 2 graus, porque a cabeça fica à frente dos tornozelos).

A conversão é **auditada**: cada quadro convertido é comparado com a pose da origem avaliada no
esqueleto da origem. `loco_tests probe convert x` imprime a tabela; o cenário `conversion_audit`
falha se um membro aponta para outro lado ou se uma mão ou pé está torcido; nos clipes convertidos
por posição, também se a distância entre as mãos ou a altura do quadril mudou.

Ferramentas para captura crua:

```powershell
loco_tests probe mine <take.bvh> 3.4 6.0     # passadas retas e estáveis num take longo (trimStart/trimEnd)
loco_tests probe posture run_f jog_f         # inclinação do tronco e altura do quadril de um clipe
scripts\run.ps1 -Seconds 4 -Camera side -Preview run_f   # o clipe convertido sozinho, sem as camadas
```

## Correções feitas na Monster Engine

Feitas no repositório da engine, sem commit:

- `Buffer.cpp`: criar um `IndexBuffer` trocava o buffer de índices da última malha criada ou
  desenhada (o envio passava por `GL_ELEMENT_ARRAY_BUFFER`, que é estado do vertex array que
  estiver ligado). Caixas iguais escondiam o defeito; um caixote desenhado com os índices de um
  cilindro, não.
- `SceneRenderer.cpp`: amostradores de tipos diferentes ficavam na mesma unidade de textura quando
  as sombras em cascata ou os cubemaps de IBL estavam desligados, o que invalida o desenho: a cena
  inteira sumia. E a textura de oclusão ambiente dividia a unidade 11 com a tabela DFG.
- `Window.cpp`, `InputManager.cpp` (e os `.h`): leitura do mouse em entrada bruta, em lote, com o
  cursor preso (`InputManager::SetRawMouseMotion`, desligada a menos que o jogo peça). Lidas uma a
  uma, as mensagens de movimento do Windows custavam cerca de 0,4 ms cada nesta máquina; com um
  mouse que manda milhares por segundo, girar a câmera rápido travava quadros em 30 a 80 ms e
  cortava o movimento na borda da janela. O jogo liga; `LOCO_RAW_MOUSE=0` volta ao jeito antigo.
- Luzes pontuais e spots (`assets/shaders/include/point_lights.glsl`,
  `SceneRenderer::SetPointLights`): até 32, sem sombra, nos três shaders de malha (`model`,
  `instanced`, `skinned_model`). Com zero luzes, nada muda.
- `scene_light.glsl`: força da sombra do sol (`SetShadowStrength`; antes 35% do sol atravessava
  qualquer sombra) e volume de sondas de luz em três texturas 3D (`SetLightProbes`).
- O SSAO, que já era calculado todo quadro, passou a ser lido também por `model.frag` (cenário).
- `VolumetricPass` (`SetVolumetric`): luz espalhada pelo ar, antes do bloom. Desligado até o ar
  ter densidade.
- `IBLData::SkyIntensity` escurece o céu, `SkyOpen` desenha um céu liso no lugar do panorama e
  `AmbientFloorCut` tira os preenchimentos de luz ambiente dos shaders.
- `model.frag`: tangente calculada pelas derivadas ficou ortogonal à normal e protegida contra
  comprimento zero; um pixel inválido não vira mais um ponto branco no bloom.
- Todo uniforme novo vale 0 = "como era", e os amostradores 3D nomeiam a própria unidade: um
  programa que não conhece nada disso desenha igual.
- Visão noturna no `ColorGradingPass` (`NightVision()`, `NightVisionGain()`): verde de fósforo,
  granulação e borda do tubo. Desligada por padrão.

## Carros

Cinco veículos, cada um com um jeito de andar, no campo de provas ao lado do nível de animação.
Chega-se a pé pela ponte do portão leste do ginásio, ou direto com `scripts\run.ps1 -Teleport carpark`.

| | Hatch | Picape | Esportivo | SUV | Caminhão baú |
|---|---|---|---|---|---|
| Tração | dianteira | traseira | traseira | integral | traseira |
| Massa | 1180 kg | 1780 kg | 1380 kg | 2050 kg | 5600 kg |
| 0–100 km/h | 9,7 s | 9,0 s | 4,3 s | 7,3 s | 26,2 s |
| Máxima | 191 km/h | 192 km/h | 303 km/h | 219 km/h | 119 km/h |
| 100–0 km/h | 42 m | 45 m | 32 m | 44 m | 48 m |
| Aderência lateral | 0,97 g | 0,78 g | 1,28 g | 0,94 g | 0,71 g |
| Inclinação em curva | 5,2° | 7,7° | 1,0° | 5,6° | 3,3° |

Os números saem do teste `vehicle_figures`, que mede todos do mesmo jeito.

**Teclas:** `F` entra e sai (anda até a porta do motorista, abre, senta, fecha). Ao volante,
`W`/`S` são os pedais (S parado engata a ré), `A`/`D` o volante, `Espaço` o freio de mão. `F` com o
carro andando é pular fora.

**Como funciona** (`src/vehicle`):

- `Vehicle`: um corpo rígido e, 240 vezes por segundo, suspensão (mola, amortecedor com
  compressão e retorno separados, batente, barra estabilizadora), pneus (uma curva de escorregamento
  combinado, limitada pela carga e pelo piso) e transmissão (curva de torque, embreagem, câmbio
  automático, diferencial, freios, ABS). Cada roda tem o seu giro: patinar e travar são estados.
- `VehicleBody`: a lataria. Uma batida é um ponto, uma direção e quantos m/s ela tirou do carro; os
  vértices em volta são empurrados, menos na cabine, nunca além do limite do carro. O casco de
  colisão acompanha (um carro amassado fica mais curto para a física). Vidros quebram, trincos
  falham, portas e capô balançam com a aceleração e o vento e se soltam.
- `Car`: junta os dois, os ocupantes e os danos (motor, rodas desalinhadas, pneu furado).
- `CharacterVehicle.cpp`: o personagem com o carro (entrar, dirigir com as mãos no volante, sair,
  arrancar o motorista, pular do carro).

**Modelos** (`assets/vehicles/<nome>`): gerados pela ferramenta `car_bake` a partir do arquivo
original e de uma receita (`recipe.json`) que diz quais peças são portas, capô, rodas e volante,
quanto simplificar e quão fino dividir as chapas para o amassado.

    car_bake list <arquivo do modelo>
    car_bake islands <arquivo do modelo> [quantas] [mínimo de triângulos]
    car_bake bake assets\vehicles\sports\recipe.json assets\vehicles\sports

Os cinco carros do jogo (`hatchback`, `pickup`, `sports`, `suv`, `truck`) vêm cada um como uma
malha só, com um osso por roda. Nesse caso não há um nó por peça, e a receita escolhe os
triângulos direto na malha, nas unidades e nos eixos do arquivo (os que `islands` imprime):

- `"bone"`: as cascas que seguem aquele osso (as rodas). Casca é um pedaço da malha que não
  encosta em nenhum outro; `islands` lista cada uma com tamanho, limites e osso.
- `"box"`: as cascas que cabem inteiras na caixa (porta, capô e volante modelados à parte).
- `"prism"`: tudo o que está dentro de um contorno, cortando os triângulos que o atravessam. É
  como se tira a porta de uma lataria modelada em uma peça só (hatch e SUV).
- `"minSize"`, `"maxSize"`, `"offAxis"`, `"material"`: filtros (pneu é a casca maior da roda;
  pinça de freio é a que fica fora do eixo e não pode girar).
- `"as"`: o material que esses triângulos recebem; `"hull": false` tira da forma de colisão.
- `"hullHalfWidth"` e `"hullFloor"` (na raiz): pontos além dessa meia largura ou abaixo dessa
  altura ficam fora da forma de colisão (retrovisores, para-lamas de borracha).

A forma de colisão é espelhada: cada ponto escolhido ganha o seu par do outro lado. Sem isso um
canto do para-choque ficava à frente do outro e uma batida de frente fazia o carro rodopiar.

Créditos:

- Os cinco carros: *Vehicle Variety Pack*, da Epic Games. É conteúdo da Epic para a Unreal
  Engine: a licença só cobre uso em produto feito com a Unreal. Serve para testar aqui; para
  publicar o jogo é preciso trocar os modelos. Os arquivos vieram sem textura, por isso cada
  material tem uma cor só.
- Simplificação de malha: meshoptimizer, de Arseny Kapoulkine, MIT (`third_party/meshoptimizer`).

Os arquivos originais ficam em `C:\dev\_assets\vehicles\varietypack`. Os três carros
anteriores (CarConcept da Khronos e dois do Cartoon Vehicles Pack), já convertidos e com as
receitas, estão em `C:\dev\_assets\vehicles\retired`.

**Testes** (`tests/ScenariosVehicle.cpp`, 11 cenários, com os cinco carros): números de cada carro, batida na parede a
12/40/70/110 km/h, batida lateral entre carros, queda de teto, dobradiças, entrar/dirigir/sair,
arrancar o motorista, pular do carro, atropelamento, estações do campo de provas (rampa de 20°,
gelo, salto, lombadas, guias) e tiros (pneu, vidro, lataria).

**Vídeo:** `docs/video/carros_v1.mp4`, fora do git (`scripts\run.ps1 -Tour -Segments 9-17 -Record arquivo.mp4`).

Ainda não tem: vidro transparente (o renderizador da engine não tem passe de transparência; os
vidros são escuros e opacos), painel de ajuste do carro no ImGui, marcas de pneu, fumaça e som,
abrir capô e porta-malas com a mão, NPCs dirigindo.
