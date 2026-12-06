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
OneDrive). A Monster Engine é lida de `C:\dev\jogos\Monster-Engine-dev` (a branch `dev` da
engine: renderer OpenGL e som OpenAL); para outro caminho, configure o CMake com
`-DMONSTER_ENGINE_DIR=<pasta>`. O som precisa do `OpenAL32.dll` ao lado do `loco_lab.exe` (o build
copia); sem ele o jogo roda mudo. A engine precisa das correções listadas em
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
| `assets/weapons/*.wmesh`, `*.json`, `<arma>/` | malhas, ossos e texturas das armas | geradas dos modelos em `assets/source/armas_fbx/` (origem e licença não registradas); refazer com `scripts\bake-weapons.ps1` (Blender) |
| `videos/`, `docs/video/` | vídeos de progresso | grandes; o tour regrava (`scripts\run.ps1 -Tour -Record`) |

Os pacotes originais inteiros estão em `C:\dev\_assets`. O que entra: código, testes, scripts,
conjuntos de animação (`assets/animsets/*.json`), receitas e descrições dos carros
(`recipe.json`, `car.json`) e as capturas de tela de `docs/`. (O meshoptimizer, MIT, passou para a engine: `engine/third_party/meshoptimizer`.)

## Controles

| Ação | Teclado e mouse | Controle (Xbox) |
|---|---|---|
| Andar / olhar | WASD / mouse | Analógicos |
| Correr | Shift (segurar) | L3 (um clique; vale até soltar o analógico) |
| Agachar | C | B |
| Correr agachado | C, depois Shift (segurar) | B, depois L3 |
| Pular / rolar | Espaço / Ctrl | A |
| Pegar | E | X |
| Soltar / arremessar | G / botão esquerdo (sem arma) | D-pad baixo / LB (toque) |
| Cobertura: entrar / sair | Q (perto de parede ou mureta; mirar espia por cima ou pela quina) | RB |
| Pistola / rifle / guardar | 1 / 2 / 3 | D-pad direita (alterna) / D-pad esquerda (guarda) |
| Roda de armas (segurar) | Tab, aponta com o mouse | LB, aponta com o analógico direito |
| Mirar / atirar | Botão direito / esquerdo | LT / RT |
| Recarregar | R | D-pad cima |
| Entrar / sair do carro | F | Y |
| No carro: acelerar / frear / freio de mão | W / S / Espaço | RT / LT / A |
| Pausar | P | Start |
| Visão noturna (liga sozinha no pátio à noite) | N | Back |
| Derrubar o jogador (teste de ragdoll) | K | |
| Reiniciar o level | F5 | |
| God mode (nada tira vida do jogador; ele ainda é arremessado) | F3 | |
| Munição infinita (o tiro não gasta o pente) | F4 | |
| Painéis de debug | F1 | |
| Soltar o mouse para os painéis (tocar) | Tab | |

O controle é o primeiro que estiver ligado, em qualquer porta, e funciona junto com o teclado. Os
gatilhos são analógicos no carro (curso inteiro, de 0 a 1); a câmera é lenta perto do centro do
analógico e mais lenta ainda mirando.

Agachado ele anda devagar (0,85 m/s); com Shift corre agachado a 2,25 m/s para qualquer lado (os
clipes de agachado da Epic, 8 direções), e atira assim com a arma erguida (`crouch_run`).

O lança-granadas (última fatia da roda de armas, tecla 9 com a roda aberta) joga uma granada em arco
a 30 m/s que cai onde a mira está; explode ao bater depois de 3,5 m de voo (antes disso quica e
explode pelo pavio, 2,5 s). A explosão alcança 6,5 m, não passa por parede, fere e arremessa
pessoas, objetos e carros (`grenade_launcher`, `god_mode`).

Carros (30/11/2026):

- Ajudas ao motorista (`VehicleSpec::stability`, desligam com o freio de mão): o esterço pedido não
  passa do que os pneus da frente aproveitam na velocidade; derrapagem da traseira é respondida com
  contra-esterço; carro girando mais ou menos do que o volante pede é freado numa roda só e perde
  acelerador; freio traseiro alivia quando a traseira escorrega; controle de tração em todos.
  Medido em `vehicle_handling` (teclado: tudo ou nada): desvio a 100 km/h derrapava 39 a 78 graus,
  agora 3 a 10; curva de pé embaixo a 80 km/h rodava (90 graus) na picape e no esportivo, agora 5 a 7.
- Câmera: o atraso atrás do carro para em 1,1 m (`carMaxTrail`); antes crescia com a velocidade sem
  limite. Velocidade se lê por: campo de visão abrindo, tremor de até 1,6 cm, e as laterais da imagem
  riscando acima de 70 km/h (o centro, com o carro e a pista, fica nítido).
- Amassados: dobras suaves de ~16 cm com vincos de ~5 cm, atravessadas ao empurrão (era um número
  por vértice: papel-alumínio).
- Materiais: tinta em duas camadas (cor fosca sob verniz que espelha céu, sala e tela), cinza/prata
  metálico, cor viva sólida; vidro fumê translúcido; liga polida; borracha fosca.
- Entrar no carro: a perna de dentro entra primeiro, o corpo vira, passa sob o teto e desce no
  banco com o outro pé no chão, depois essa perna entra (sem clipe de captura: é feito por IK).

O personagem anda por padrão. Segurando Shift ele corre; soltando, continua trotando enquanto
houver direção apertada, e só volta a andar depois de parar (soltar as teclas de direção por 0,2 s)
e recomeçar.

Sem arma na mão, o botão de atirar arremessa o objeto que estiver segurando.

**Pegar pela mira**: entre as coisas ao alcance, a tecla de pegar leva a que está sob a mira (a até
12% da altura da tela do centro), mesmo com outra mais perto; sem nada sob a mira, vale a mais
próxima à frente do corpo. O mesmo entre uma maçaneta e um objeto.

**Atirar de perto**: o tiro sai do cano para o ponto que a mira mostra, por mais perto que ele
esteja. (Antes, com o alvo a menos de 1 m do cano, o tiro saía reto e errava pela distância entre
a arma e o olho.)

Com os painéis de debug abertos (F1), clicar não devolve o mouse ao jogo: só um toque em Tab.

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

- **Bake de luz** (`world/LightBake.h`, traçador de raios próprio, em todas as threads). Cada zona
  pode pedir (`LevelZone::probeMin`, `probeMax`, `probeSpacing`, `lightTexel`, `reflections`):
  - **sondas de luz** para o que se move (personagens, objetos, esferas): em cada sonda a luz que
    chega de todos os lados, mais um retrato de até onde ela enxerga em cada direção. Ao ler entre
    sondas, a que não vê o ponto fica de fora: a luz do outro lado de uma parede não atravessa;
  - **lightmap** para paredes, pisos, tetos e móveis: para cada face de cada caixa, uma grade da
    luz que cai nela vinda de tudo menos dos raios diretos do sol e das lâmpadas (céu pela
    janela, o que emite luz, e tudo isso rebatido). O que emite luz e o primeiro rebatimento do
    sol e das lâmpadas são somados fonte a fonte, sem sorteio: não dá ruído;
  - **reflexos locais**: um panorama de cada cômodo, corrigido pela caixa do cômodo, para pisos
    polidos, metal e telas.
- **Reflexo do que está na tela**: numa superfície lisa o raio refletido é seguido na profundidade
  do quadro e, onde encontra algo que está na tela, mostra a cor que esse algo tinha no quadro
  anterior. É o que acerta o reflexo onde duas coisas se encostam (bola sobre mesa, cadeira no
  piso polido); onde o raio não acha nada na tela, fica o reflexo do cômodo. Quando o raio cai num
  espelho (a esfera cromada vendo o piso espelhado), ele é seguido mais uma vez a partir dali, em
  vez de mostrar o quadro anterior do espelho (que vira um borrão preto). Na saída da tela o passo
  encolhe até achar a borda, sem a emenda irregular com o reflexo do cômodo. `LOCO_SSR=0` desliga.
- **O bake é feito uma vez e o arquivo é reaproveitado** (`cache\light_<chave>.bin`, ao lado do
  programa). A chave é o nível, o sol, a qualidade e a versão do código do bake (`kBakeVersion`,
  `world/LightBake.h`): compilar o jogo de novo não refaz mais o bake (antes a data do programa
  entrava na chave, e toda build nova passava uns 8 s assando). Quem mudar o que o bake produz
  sobe `kBakeVersion`. `LOCO_BAKE_CACHE=0` refaz sempre.
- **Qualidade do bake** (`RenderSettings::bakeQuality`, `LOCO_BAKE_QUALITY=draft|normal|high|ultra`):
  raios por sonda ×0,5 / 1 / 2 / 4, raios por texel do lightmap 16 / 48 / 160 / 512, texel ×1,5 no
  rascunho e ×0,75 no ultra. Cada qualidade tem o seu arquivo. `scripts\bake.ps1 -Quality high`
  assa de antemão e copia o arquivo para a pasta de teste.
- **Abertura em etapas**: a janela abre logo com uma barra de carregamento; a simulação (animações,
  nível, pessoas, carros) é montada numa thread à parte, e o que é desenhado (céu, luz assada,
  malhas, personagens), um passo por quadro. Com o bake em arquivo, 6 s até jogar; cada etapa
  imprime o seu tempo (`## start: ...`).
- **Materiais emissivos** (`Builder::Glow`) iluminam de verdade: entram no bake como fonte com
  tamanho (tubo, painel, tela) e brilham na tela com o mesmo valor. Perto da fonte a luz de cada
  face do tubo é a integral exata do retângulo (`RectIrradiance`), não a de um ponto: a parede logo
  atrás de um tubo recebe a luz que deve, sem mancha escura.
- **Janelas** (`LevelZone::openings`): o céu visto por uma abertura entra no bake de uma vez, como
  o que emite luz, e os raios que saem por ela não contam de novo. Janela pequena sem ruído.
- **Vidro** (`LevelBox::glass`, `Builder::Glass`): desenhado depois de tudo, misturado por cima:
  reflete o que o ângulo pede (Fresnel das duas faces da placa) e deixa passar 90% do que está
  atrás. Não entra na profundidade, nas sombras nem no bake. Desenhado com 8 mm de espessura,
  qualquer que seja a colisão. `LOCO_GLASS=0` não desenha (para comparar).
- **Sombras**: sol em quatro cascatas com borda que alarga com a distância de quem faz a sombra;
  spots com mapa próprio; lâmpadas sem cone com um cubo de sombra cada (o que está parado é
  desenhado uma vez só). Onde o mapa não sabe dizer (pé de parede fina, canto, borda da sombra),
  a sombra das lâmpadas é seguida como raio até elas pelas caixas paradas do nível
  (`LOCO_TRACED_SHADOWS=0`: só os mapas).
- **Luz volumétrica e névoa de altura** (`LevelZone::haze`, `fogDensity`).
- **Luz do céu no personagem**: o shader de personagem soma nove números (harmônicos esféricos)
  em vez de ler os mapas do céu. Eles eram os valores de exemplo da engine, feitos para um céu com
  "cima" no eixo Z: aqui Z é horizontal, e o corpo recebia o triplo de luz virado para um lado e
  quase nada virado para o outro (de costas para o sol ficava preto). Agora são calculados do
  próprio céu (`SkyIrradiance`, `world/LightBake.h`), com o disco do sol limitado: ele já é uma
  luz à parte. `light_bake` confere: mesma luz para qualquer direção na horizontal.
- **Luz que o chão devolve** (`SceneRenderer::SetGroundBounce`): ao ar livre, onde não há bake, o
  que olha para baixo ou para o lado recebe a luz do sol rebatida pelo piso (cor 0,4); o panorama
  do céu não a tem. `LOCO_GROUND_BOUNCE=0` desliga.
- **Poeira no ar** (`LevelZone::dust`): pontinhos presos no mundo (uma grade de 12 cm em volta do
  olho, até 3,5 m), cada um aceso pela luz que cai nele (sol pelas cascatas, lâmpadas pelo cone e
  pela sombra). Só aparecem num facho de luz; na sombra somem. Custa 0,2 a 0,4 ms.
  `LOCO_DUST=0` desliga.
- **Materiais**: pedra com veios e juntas, laje, madeira com veio, tecido, reboco, asfalto e
  concreto de fôrma (`app/Surfaces.h`), cada um com cor, relevo e rugosidade desenhados em código.
  Caixas com quina chanfrada (`LevelBox::bevel`), cilindros e esferas; por caixa também metal,
  rugosidade, verniz, anisotropia e brilho de tecido.
- **Céu aberto** (`LevelZone::openSky`): céu liso até um horizonte de mar, no lugar do panorama.
  De dia ele é calculado pelo ar (`LevelZone::skyPhysical`, `BakeSky::Physical`): luz do sol
  espalhada uma vez pelas moléculas e pela névoa, com a Terra redonda e a camada de ozônio, mais
  uma parcela do espalhamento múltiplo. Azul em cima, pálido no horizonte, claro em volta do sol.
  A tabela é feita uma vez (256 × 64) e serve ao bake e ao céu desenhado; o brilho total no chão
  é igualado ao das três cores antigas, então a exposição não muda. A sombra ao ar livre ficou
  menos azul (azul/vermelho de 5,1 para 3,0).
- **Sombra de contato** (`SceneRenderer::SetContactShadows`): os últimos centímetros da sombra,
  onde as coisas se encostam, seguidos por 25 cm na profundidade da própria imagem em direção à
  luz (sol: 10 passos; cada lâmpada que ilumina o ponto: 5). Personagens projetam essa sombra no
  chão mas não a recebem: num corpo redondo o raio passa por trás do próprio contorno e pontilhava
  o ombro. `LOCO_CONTACT=0` desliga.
- **Luz rebatida pelo que se move** (`SceneRenderer::SetScreenBounce`, `BouncePass`): em meia
  resolução, 6 raios de até 2 m por ponto na profundidade da imagem; onde encontram uma superfície
  que não está no bake (carro, pessoa, objeto solto, ou qualquer coisa onde não há bake), trazem a
  luz que ela mandou no quadro anterior. O que tem lightmap não conta de novo. Um borrão que
  respeita bordas tira o grão. `LOCO_BOUNCE=0` desliga.
- **Reflexo com rugosidade**: o reflexo da tela borra conforme a rugosidade e a distância do que é
  refletido (o pé da cadeira nítido onde encosta no piso encerado, mole mais acima), lendo cópias
  menores do quadro anterior. `LOCO_SSR_BLUR=0` volta ao reflexo nítido.
- **Decalques** (`SceneRenderer::SetDecals`, `include/decals.glsl`): buraco de bala onde o tiro
  acerta o cenário, marca de pneu enquanto a roda derrapa (`WheelState::slide`), manchas do nível
  (`Level::decals`; a lógica fica em `world/Marks.h`, `LOCO_DECALS=0` não desenha). Cada um é uma
  caixa chata; a superfície dentro dela muda de cor e rugosidade
  no formato da marca, desenhado em código. O jogo guarda 192 e manda os 24 mais perto do olho.
- **Vidro**: além do reflexo, sujeira (poeira em manchas e riscos de pano, que pegam luz) e a
  ondulação da placa (o que está atrás aparece levemente fora do lugar).
- **Pele e tecido no personagem** (`TextureMaterial::SubsurfaceColor`, `SheenColor`): a luz entra
  um pouco no corpo, a passagem de luz para sombra fica mais suave e quente, e partes finas
  brilham contra o sol; o acabamento de tecido tem brilho rasante. `LOCO_SKIN=0` desliga.
- **Lente, para cenas filmadas** (desligada no jogo): profundidade de campo
  (`LOCO_DOF="foco,faixa"` em metros) e borrão do movimento da câmera (`LOCO_MOTION_BLUR=0.5`).
  O borrão é só o da câmera: o que se move sozinho continua nítido.
- **Luzes em quantidade**: até 96 lâmpadas. A partir de 24 elas são separadas a cada quadro em
  16 × 9 × 16 células da vista e cada pixel calcula só as da sua célula; com menos, separar custa
  mais do que calcular todas (0,2 a 0,4 ms medidos). `LOCO_CLUSTERS=0` nunca separa, `=1` sempre.

### Cenas de validação

Como as engines com PBR têm: cenas em que o resultado certo é conhecido antes. Cada uma tem um
marcador para ir até lá, uma vista em `scripts\scene.ps1` e, quando faz sentido, um teste.

| Vista | O que mostra | O que tem de dar |
| --- | --- | --- |
| `lab_furnace` | bolas de albedo 1 num céu cinza uniforme | somem no fundo (`scripts\furnace.ps1`: 1,00) |
| `lab_spheres` | rugosidade de 0 a 1, dielétrico e metal, materiais nomeados | sem pontos brancos, sombra encostada na bola |
| `lab_cornell` | caixa de Cornell iluminada só por um painel emissivo | chão avermelhado junto da parede vermelha, esverdeado junto da verde |
| `lab_emissive` | três tubos de cor e uma tela | cada tubo ilumina a parede ao lado com a sua cor |
| `lab_materials` | um painel de cada acabamento, luz rasante | relevo visível, sem faíscas |
| `lab_shadows` | postes de 1 a 16 cm, marquise, bola | sombra fina sem falha, borda mais mole longe do poste |
| `lab_marks` | dois buracos de bala, uma mancha de óleo, uma marca de pneu | cada marca com a sua forma, iluminada como o piso |
| `lab_player` | o personagem de perto, ao sol | sem pontilhado; passagem de luz para sombra suave |
| `bake_noise` | sala branca, painel pequeno forte, pilar | luz lisa: texel a menos de 1% dos vizinhos |
| `bake_dark` | sala fechada sem luz, parede de 5 cm, no sol | preto: zero nas sondas e no lightmap |
| `bake_window` | janela do lado do sol, uma parede laranja | mancha de sol no chão e o rebatimento dela no teto |
| `bake_partition` | sala cortada por parede de 4 cm, lâmpada de um lado | o outro lado escuro |
| `bake_lamps` | spot numa parede vermelha | a parede branca em frente recebe luz vermelha |
| `bake_ladder` | quatro quadrados emissivos (1, 4, 16, 64) | mais luz sob cada um mais forte |
| `bake_mirror` | chão espelhado, faixa de luz, objetos coloridos | cada objeto refletido exatamente embaixo dele |

```powershell
scripts\scene.ps1                       # cada vista: custo do quadro, brilho e um PNG
scripts\scene.ps1 -Only "bake_|lab_"
scripts\furnace.ps1                     # a fornalha branca pelos números
scripts\test.ps1 -Filter light_         # bake, salas de teste e tabela DFG pelos números
```

**Cada recurso de imagem tem a sua checagem.** `scripts\render_checks.ps1` desenha cada um com e
sem (pela variável `LOCO_*` dele), da mesma vista, e compara as duas imagens por números: onde o
recurso tem de aparecer e onde não pode mexer. São 44 checagens em 26 imagens:

| Recurso | O que é conferido |
| --- | --- |
| Céu | azul em cima, horizonte mais claro e mais pálido, sombra ao ar livre com azul/vermelho até 3,8 |
| Sombra de contato | escurece um pouco (0,05% a 3% da imagem), nada clareia, o corpo do personagem não fica pontilhado |
| Luz rebatida | clareia onde nada tem bake, nada escurece, sala com bake fica igual |
| Reflexo borrado | muda alguns reflexos, o brilho total fica igual, o piso espelhado continua espelho |
| Decalques | cada marca (pneu, mancha, buracos) escurece o seu lugar e só ele |
| Vidro | o céu passa um pouco mais escuro (não menos de 85%), o resto da sala fica igual |
| Pele | muda o corpo, só acrescenta luz, o chão ao lado fica igual |
| Profundidade de campo | o fundo perde nitidez (menos de 70%), o que está em foco não (mais de 85%), brilho igual |
| Borrão de movimento | câmera parada fica nítida; câmera girando a 180°/s perde nitidez na horizontal |
| Células de luz | imagem igual à de calcular todas as lâmpadas em todo pixel |

```powershell
scripts\render_checks.ps1                          # todas (uns quatro minutos); código de saída 1 se alguma falhar
scripts\render_checks.ps1 -Only "dof|sky" -Keep    # só essas, guardando as imagens
```

As capturas desligam a poeira, a exposição automática (`LOCO_AUTOEXPOSURE=0`) e a visão noturna:
as três mudam de uma execução para outra, e o granulado da visão noturna sozinho já dava 4% de
diferença. A linha "cost" de cada recurso é uma medida única, só indicativa.

O que é conta pura fica no `loco_tests`, sem janela: `render_clusters` (nenhuma lâmpada que alcança
um ponto pode faltar na lista da célula dele; três vistas, 60 mil pontos), `marks_from_shots` (um
buraco por tiro que acerta o cenário, no chão, virado para cima; 192 guardados, 24 desenhados, os
mais perto primeiro), `vehicle_skid_marks` (dirigindo manso, nada; com freio de mão em curva,
pedaços de 30 cm deitados na pista cobrindo o que as rodas derraparam) e `light_bake` (o céu). Também: `traverse_glued` (encostado na
parede e parado, de frente e a 35°, o pulo sobe), `shoot_up_close` (o tiro acerta o ponto da mira a
1,3 m e 2 m de uma parede), `pick_by_crosshair`, `physical_muscle_strength` (o mesmo empurrão com
força 1, 0,1 e 0) e `rough_ground_standing` / `stairs_soles` (nenhuma parte da sola dentro de um
degrau: dedos, calcanhar e meio do pé, no chão e no ar).

Para olhar a luz assada sem imagem, sala por sala:

```powershell
C:\dev\_build\gta-loco\RelWithDebInfo\loco_tests.exe light bake_window
C:\dev\_build\gta-loco\RelWithDebInfo\loco_tests.exe light bake_dark -face +y -all
```

Imprime as sondas numa altura (grade, `..` onde a sonda está dentro de algo) e cada face grande do
lightmap como grade de números, com o mais escuro, a média, o mais claro, o ruído (quanto um
texel difere dos quatro vizinhos) e a cor. Na tela, `LOCO_RENDER_DEBUG=13` mostra só a luz assada
e `14` a mesma com a grade dos texels (laranja: lightmap; azul: iluminado por sonda); `11` só o
sol, `12` só as lâmpadas, `15` só o que emite.

**Duas faces desenhadas no mesmo plano, uma sobre a outra, não podem existir**: a placa desenha
uma através da outra em pontinhos, e quando uma tem luz assada e a outra não, o piso parece
manchado e nada encosta direito nele. `scripts\test.ps1 -Filter light_faces` acusa cada par, com
o lugar. (Eram 32 no apartamento, no pátio e nos laboratórios; o piso das salas fechadas do
laboratório estava no plano do chão de fora.)

**Regra do bake nas junções**: onde uma parede separa dois texels vizinhos do lightmap, os dois
ficam com a luz do mais escuro (nunca vaza). Um objeto apoiado numa face (pilar, móvel) não
separa: a luz do piso continua por baixo dele, sem borrão escuro no pé.

Na RTX 3070 em 1600 × 900 o quadro custa 11,8 ms na academia, 12,6 a 13,3 ms nas salas de teste,
12,4 a 13,8 ms no pátio e 13,6 a 15,8 ms no apartamento (a cozinha é o pior caso). As novidades de
30/11 somam cerca de 1 ms num lugar simples e 2 ms na cozinha: luz rebatida 0,3, sombra de contato
0,2 a 0,5, cópias menores do quadro para o reflexo borrado 0,3, o resto vidro e decalques. Cada uma
tem a sua variável `LOCO_*=0` para desligar e medir. O que sobra de ruído no bake (0,3 a 0,4%) é o
do rebatimento, sorteado; some com mais raios.

Falta: anti-aliasing temporal (o jogo usa FXAA; resolveria o cintilar da poeira e o grão na borda
dos reflexos, e precisa de vetores de movimento), borrão de movimento por objeto, e sombra de
contato nos personagens (precisa de espessura por pixel).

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
| Colado na face, parado, e ela pede distância (escalada) | Dá um passo para trás, de frente para ela, e sobe |
| Um degrau de mais de 0,25 m no caminho até a face | Recusa: sobe-se nele primeiro |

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

**Pés em degraus e piso irregular**: o chão é lido sob a sola inteira (calcanhar, planta e ponta
dos dedos), não só sob o tornozelo, e o pé no ar olha até 24 cm à frente do lado que vai chegando:
sobe por cima do degrau em vez de atravessá-lo. Ao pisar com só a ponta (ou só o calcanhar) num
degrau, o pé recua (ou avança) até 18 cm para ficar inteiro num só. No piso irregular os dedos
dentro do bloco caíram de 14,7 cm para 1 cm. Ainda raspa ao girar o corpo de repente (1,2% do
tempo no ar acima de 4 cm), e na escada íngreme a descida ficou mais brusca (ver Testes).

**Força muscular** (painel Physics): multiplica o torque máximo de todo músculo depois que o corpo
sai da animação. 1 é o ajustado; o controle não fazia nada antes (o valor era guardado e nunca
lido). Só tem efeito depois de um golpe: ponha 0,2 e aperte K.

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

Achados pelas cenas de validação (30/11/2026), todos na engine:

- **Sombra do sol vazava nas junções**: o mapa guardava só as faces de trás dos objetos, então
  onde uma parede encontrava outra, ou uma bola o chão, luz e sombra ficavam na mesma
  profundidade e passava uma linha de luz. Agora guarda os dois lados; quem evita a sombra em si
  mesma é a inclinação da própria superfície (`include/sun_shadow.glsl`, usado pelos três
  shaders, personagens inclusive).
- **Ponto branco no meio de toda esfera**: o cosseno do ângulo de visão passava de 1 por uma
  margem somada a ele, e `pow` de base negativa no Fresnel virava NaN.
- **Emissivo sem textura não emitia**: a cor de emissão era multiplicada por zero.
- **Lâmpada sem cone iluminava através da parede**: não tinha sombra. Ganhou um cubo de sombra.
- **Reflexo por cômodo** (`SceneRenderer::SetReflectionProbes`), **lightmap**
  (`TextureMaterial::Lightmap`, atributo 5 do vértice) e **sondas com alcance**
  (`LightProbeVolume::Reach`).
- **Esfera cromada com borrão preto**: o reflexo da tela lia, num espelho, o quadro anterior desse
  mesmo espelho, e os dois se escureciam um ao outro. O G-buffer passou a guardar a cor de base e
  quanto a superfície é espelho (`gbuffer.frag`, `uBaseColor`, `uMirror`); num espelho o raio
  segue mais uma vez (`scene_light.glsl`, `ssrMarch`).
- **Sombra das lâmpadas por raio** (`SceneRenderer::SetStaticOccluders`,
  `include/traced_shadow.glsl`): árvore de caixas das formas paradas, lida pelos shaders onde o
  mapa de sombra não decide.
- **Vidro** (`TextureMaterial::Glass`, `SceneRenderer::RenderGlassPass`): passe próprio depois da
  cena, do mais longe ao mais perto, mistura pré-multiplicada; fica fora da profundidade, do
  G-buffer e das sombras.
- **Poeira** (`SceneRenderer::SetDust`, `postprocess/dust.frag`): dentro do `VolumetricPass`,
  somada em resolução cheia depois do ar; as luzes e as sombras do ar estão em
  `include/air_light.glsl`, comum aos dois.
Em 01/12/2026 (também sem commit na engine; o jogo deste commit precisa delas):

- `SceneRenderer`: passe de partículas (`SetParticles`, `effects/particle.vert` e `.frag`), 64
  marcas em vez de 24 e os tipos sangue e fuligem (`include/decals.glsl`), `SetClouds`.
- `CloudPass.h/.cpp`, `postprocess/cloud.frag`, `cloud_noise.frag`, `cloud_shadow.frag`,
  `cloud_composite.frag`, `include/cloud_density.glsl`: nuvens volumétricas e a sombra delas.
- `Camera`: `SetClip(perto, longe)`. O plano distante era fixo em 100 m.
- `renderer/MeshLod.h/.cpp`, `tools/lod_tool`, `third_party/meshoptimizer`: níveis de detalhe.
- `LensPass` e `motion_blur.frag`: borrão de movimento só nas bordas (`keepCentre`).
- `core/model.frag`: verniz reflete o ambiente. `deferred/gbuffer.frag` e `postprocess/bounce.frag`:
  superfícies que emitem luz não entram na luz rebatida da tela.

## Carros
- **Sombra de contato** (`include/contact_shadow.glsl`, `SetContactShadows`): lida pelos três
  shaders de malha e pelas lâmpadas; a profundidade do quadro (unidade 27) passou a ser ligada
  sempre, não só para o reflexo.
- **`BouncePass`** (`postprocess/bounce.frag`, `bounce_blur.frag`, unidade 30): luz rebatida pelo
  que não está no bake. O `gbuffer.frag` marca no alfa do albedo o que tem lightmap (`uBaked`).
- **Decalques** (`include/decals.glsl`, `SetDecals`), só no shader do cenário.
- **Lente** (`LensPass.h`: `DepthOfFieldPass`, `MotionBlurPass`), desligados até pedirem.
- **Células de luz** (`BuildLightClusters`, SSBO 6): `kMaxPointLights` foi de 32 para 96.
- **Céu** (`skybox.frag`, `SkyOpen = 2`): desenha o panorama que o jogo fez, com o sol por cima.
- `RenderSystem.cpp`: o shader de personagem recebe brilho de tecido e luz sob a pele do material
  de cada malha.
- **Personagem escuro e pontilhado ao andar** (`RenderSystem.cpp`, `SceneRenderer::RenderLightPasses`):
  os personagens eram desenhados antes de os mapas de sombra do quadro serem refeitos e liam os do
  quadro anterior, onde o próprio corpo estava alguns centímetros atrás: andando de costas para o
  sol, o corpo fazia sombra em si mesmo. Agora tudo é submetido, os mapas e a profundidade do
  quadro são feitos, e só então os personagens são desenhados. `render_checks.ps1 -Only walk`.
- **Personagem em pose de repouso no buffer de profundidade** (`deferred/gbuffer_skinned.vert`):
  lia os ossos nos atributos 3 e 4 (tangentes) em vez de 5 e 6, os pesos davam zero e o corpo
  entrava ali de braços abertos. Tudo que lê a profundidade via um segundo corpo: aparecia como
  um fantasma claro contra o céu. `scripts\render_checks.ps1 -Only ghost` confere.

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
- Simplificação de malha: meshoptimizer, de Arseny Kapoulkine, MIT (na engine, `engine/third_party/meshoptimizer`).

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

## Cidade, partículas, marcas e nuvens (01/12/2026)

### Cidade (level separado)

O level de testes continua como era (piso xadrez, paredes lisas). A cidade é outro level:

```powershell
$env:LOCO_LEVEL = "city"; scripts\run.ps1 -NoBuild
```

- Quatro quarteirões entre ruas de asfalto de 12 m: prédios de tijolo, lojas com vitrine e toldo,
  uma praça com gramado, fonte e bancos, um estacionamento. Um anel de prédios mais altos fecha o
  mapa.
- Calçadas com guia, faixas e travessias pintadas, postes, semáforos, lixeiras, hidrantes, carros
  estacionados, pessoas andando nas calçadas.
- Todo acabamento tem mapas próprios feitos em código (`src/app/Surfaces.cpp`): cor, relevo e
  rugosidade. Entraram tijolo, grama, concreto de piso, reboco, tinta, aço, tábuas e borracha.
  No level de testes eles só aparecem onde já apareciam (`Level::finished` é falso lá).
- As sombras do sol vão a 140 m na cidade (70 m no level de testes).
- Marcadores: `city_cross`, `city_drive`, `city_crash`, `city_shoot`, `city_park`, `city_lot`.

### Partículas

`src/app/Particles.h` simula e a engine desenha (`SceneRenderer::SetParticles`,
`effects/particle.frag`). Não há textura: cada tipo é desenhado por ruído no shader e recebe a luz
da cena (sol com sombra, céu ou sondas, lâmpadas). Somem suavemente onde encostam na geometria.

| Efeito | Quando |
|---|---|
| Clarão, língua de fogo e fumaça do cano | cada tiro |
| Poeira, lascas e faíscas | bala em concreto, terra, madeira ou metal |
| Gotas e névoa de sangue | bala em pessoa |
| Bola de fogo, coluna de fumaça, anel de poeira, brasas, terra | explosão |
| Faíscas, cacos de vidro, lascas de tinta | batida de carro |
| Fumaça de pneu | roda deslizando rápido |
| Escapamento; vapor, fumaça preta e fogo | motor ligado; motor danificado |
| Poeira | corpo ou objeto que cai forte |

Faíscas, lascas, cacos e gotas colidem com o cenário (até 700 raios por passo; quem fica sem
raio espera a vez parado, em rodízio). O raio de cada partícula começa atrás dela e, na queda,
8 cm acima: um raio de milímetros que nasce a milímetros de uma superfície não acerta nada no
Bullet, e as lascas afundavam no chão. O limite é 7000
partículas; cheia, a mais velha dá lugar. As linhas amarelas de tiro e as bolinhas de impacto
eram depuração: agora só aparecem com `LOCO_SHOW_SHOTS=1`.

### Marcas (decals)

- A engine desenha 64 marcas por vez (eram 24); o jogo guarda 512 (eram 192) e manda as mais próximas.
- Tipos novos: sangue (respingo onde a gota cai, escorre em parede, poça sob quem morreu) e
  fuligem de explosão.

### Nuvens volumétricas

`CloudPass` na engine. A nuvem existe no mundo: é um volume de densidade tirada de ruído 3D, e a
imagem sai de uma marcha ao longo de cada raio de visão, do olho até o que o raio encontra. Dá para
ver de baixo, de lado e de dentro.

- Uma camada no céu inteiro (cidade: de 950 a 2100 m) e até 12 volumes em caixas próprias
  (`se::CloudVolume`): bancos de nuvem no chão e corpos de fumaça. Os mais próximos da câmera são
  marchados primeiro.
- Level de testes, campo de provas: um banco grande (marcador `clouds`) e uma fila de cinco bancos
  iguais, cada um mais denso que o anterior (marcador `cloud_row`): 0,006, 0,02, 0,06, 0,15 e
  0,40 por metro. A placa de cada um diz a densidade e até onde se enxerga dentro dele.
- Fumaça usa a mesma marcha: é nuvem que guarda a maior parte da luz em vez de espalhar
  (`Color` baixo). Explosão deixa um corpo de fumaça que sobe, cresce e some em 16 s
  (`Particles::SmokeBody`); carro com motor abaixo de 30 % ganha uma coluna enquanto queima
  (`Particles::SmokeColumn`).
- As nuvens são desenhadas depois da névoa do level. Antes, a névoa cobria o trecho da nuvem que
  ficava na frente do céu e a nuvem aparecia cortada em duas.
- Luz: marcha curta em direção ao sol, espalhamento para a frente e para trás, soma de ordens
  mais altas para a parte branca, luz do céu por cima e por baixo.
- Forma: cúpulas que estreitam com a altura sobre uma base plana, bordas roídas por ruído mais
  fino. O ruído é lido com a mistura entre texels suavizada; lida em linha reta, o corte da
  densidade mostrava os texels como facetas (nuvens em blocos).
- A nuvem faz sombra no mundo: um mapa de 512 x 512 no plano da base diz quanto sol passa
  (`cloud_shadow.frag`); chão, paredes, carros, personagens e partículas leem esse mapa ao longo
  do raio do sol (`cloudShade` em `scene_light.glsl`). `LOCO_CLOUD_SHADE=0` tira só a sombra.
- Meia resolução, passos que crescem com a distância, 9 texels misturados por profundidade na
  composição. Nada é guardado de um quadro para o outro: a câmera pode girar ou saltar sem rastro.
- `LOCO_CLOUDS=0` desliga.

### Distância de desenho e níveis de detalhe

- O plano distante era 100 m (padrão da engine): o campo de provas acabava no ar. Agora é 100 km
  em todos os levels (`Camera::SetClip`). A precisão da profundidade depende do plano próximo,
  que não mudou.
- `se::MeshLod` na engine (`engine/renderer/MeshLod.h`, meshoptimizer): cada nível é uma lista
  menor de triângulos sobre os mesmos vértices, com o erro em metros. Como os vértices são os
  mesmos, um carro amassado leva os níveis junto.
- `MeshLod::Select` escolhe o nível mais grosso cujo erro fica abaixo de 0,75 pixel na distância
  em que o carro está, com folga de 20 % para não ficar trocando na fronteira.
- Ferramenta: `se_lod_tool <modelo> [--ratios 0.5,0.25,0.12,0.05] [--out pasta]` lista, por malha,
  triângulos, erro e a distância a partir da qual cada nível pode ser usado; com `--out` grava um
  `.obj` por nível. Compilar: `cmake --build C:\dev\_build\gta-loco\engine --config RelWithDebInfo --target se_lod_tool`.
- Medido na cidade (14 carros): 1 956 458 triângulos viram 415 581, e a imagem difere em 0,008 %
  dos pixels. `LOCO_LOD=0` desliga.
- Só os carros têm níveis por enquanto. Personagens e prédios são desenhados inteiros.

### Checagens de imagem (`scripts\motion_checks.ps1 -Only "clouds|row|lod"`)

| Checagem | Medido | Limite |
|---|---|---|
| Nuvem com câmera girando contra câmera parada | 0,00 % | 1,5 % |
| Buracos dentro do contorno do banco | 4,6 % | 15 % |
| Sombra das nuvens na cidade (parte da imagem que muda) | 43,8 % | mínimo 5 % |
| Fila de bancos: mais denso deixa passar menos | sempre | sempre |
| Carros com níveis de detalhe contra detalhe total | 0,01 % | 0,3 % |

`SE_CLOUD_THROUGH=1` mostra só o que atravessa as nuvens (branco onde nada é escondido); a
checagem da fila mede essa imagem.

### Arma nas costas

- O rifle fica atravessado nas costas com a coronha atrás do ombro direito e o cano para baixo.
  A mão sobe por cima do ombro com o cotovelo para cima e para a frente do tronco.
- A outra mão só pega o rifle quando ele já quase chegou (antes ela corria atrás dele no meio do giro).
- Tempos: pistola guarda em 0,48 s e saca em 0,66 s (eram 0,60 e 0,84); rifle guarda em 0,64 s e
  saca em 0,92 s (eram 0,66 e 0,95).
- O teste `weapon_draw_holster` agora mede o braço: quanto o braço vai para trás do tronco, quanto
  o cotovelo fecha e se a mão passa da coluna.

### Ainda não tem

Árvores, sujeira e desgaste nas fachadas, vidro de vitrine transparente, trânsito, níveis de
detalhe para personagens.

### Materiais dos carros

Faróis (refletor espelhado sob lente), lanternas vermelhas, grades, cromados e plástico preto
saem das receitas (`"as": "headlight"` etc. em `assets/vehicles/*/recipe.json`), escolhidos pela
caixa onde a casca da malha fica. Feito no esportivo, SUV, picape e hatch (este só a grade: os
faróis dele são soldados na lataria). O caminhão ficou como estava.

## Polícia a pé, sangue de saída e sombra das nuvens (01/12/2026)

### Pátio da polícia (level separado)

`LOCO_LEVEL=police` (ou `jogar_policia.bat` na pasta de teste). Pátio murado de 100 m com
coberturas de todas as alturas (0,5 m que não cobre ninguém, 0,9 m, 1,1 m, 1,4 m, 1,8 m, contêineres
de 2,6 m), carros, pilares, um canto sem nada e uma casa com quarto dos fundos que nenhuma porta
mostra. Seis policiais (pistola, rifle, submetralhadora, espingarda) saem do norte; o jogador, do sul.
Marcadores: `police_field`, `police_open`, `police_house`, `police_backroom`, `police_north`, `police_mid`.

`LOCO_SHOW_POLICE=1` escreve em cima de cada policial o papel dele no esquadrão e o que está fazendo.

### Como os policiais pensam

Arquivos: `src/sim/Nav.h` (chão em grade, A* e caminho esticado), `src/sim/Cover.h` (pontos de
cobertura tirados das caixas e dos carros do level) e `src/sim/Police.h` (a cabeça). Cada policial é
um `Character` comum, comandado pelo mesmo `CharacterInput` do jogador: agachado atrás de algo
baixo e mandado mirar, é o próprio personagem que se levanta para atirar por cima.

Cada um:
- escolhe a cobertura que esconde do jogador (cabeça, tronco e ombros), dá linha de tiro, fica no
  alcance da arma dele e não é de outro;
- esconde e aparece por turnos; abaixa na hora quando uma bala passa perto da cabeça; ferido, fica
  mais tempo escondido e mais longe;
- larga a cobertura que deixou de esconder (o jogador deu a volta) ou de onde não vê nada;
- sem cobertura com linha de tiro, vai a um ponto que tenha; sem cobertura nenhuma, luta em campo
  aberto, andando de lado, no lugar dele no arco;
- não atira com colega na linha de tiro, nem atrás do alvo (bala que erra, chumbo de espingarda).

Em conjunto (`PoliceSquad::Plan`):
- o esquadrão fica em arco em volta do jogador, um lado para cada um: o meio é a base de fogo, as
  duas pontas são os flancos. Nunca um anel: ninguém fica de frente para um colega;
- ninguém atravessa campo aberto à vista do jogador sem uma arma apontada: quem sai chama os
  escondidos para atirar, e quem está atirando fica em pé enquanto o colega corre;
- jogador que corre é antecipado: as pontas do arco viram "corta a fuga", calculam por onde alguém
  fugiria daquele esquadrão (a mesma conta que faz o jogador fugir no vídeo) e vão ao primeiro ponto
  dessa rota aonde chegam antes dele;
- jogador que some: vão ao último lugar visto e varrem o pátio inteiro, um ponto do chão por vez,
  riscando o que já foi olhado; entram na casa.

Parede no caminho (`PoliceTuning::mindWalls`):
- a mira vai para o que aparece do jogador: o peito; só a cabeça, se é só ela que sobra por cima do muro;
- o tiro só sai se o caminho do cano até o alvo está livre, com folga (a bala não sai exatamente na
  linha: uma linha que passa a um dedo da quina é uma bala na quina), e só quando a arma responde na
  hora (um aperto de gatilho que a arma ainda não pode atender fica guardado e dispara depois, para
  onde o cano estiver);
- sem ver o jogador, não fica com a arma apontada para uma parede a poucos passos: arma baixa, olho
  no último lugar visto;
- com o jogador à vista e a arma tapada: levanta (atrás de cobertura baixa), dá mais um passo para
  fora (na ponta de cobertura alta) ou troca de lugar;
- nenhum lugar de fora tem linha de tiro (ele está num quarto, atrás de uma quina): entram atrás
  dele, dois por vez.

Medido em `police_walls`, a mesma luta sem e com a regra: tempo com a arma erguida para uma parede
sem ver o jogador, de 23% para menos de 5%; tiros com algo sólido entre o cano e o jogador, de 2,5%
para 0.

### Testes da polícia (`scripts\test.ps1 -NoBuild -Filter police`)

17 cenários, 280 checagens, sem desenhar nada:

| cenário | o que cobra |
|---|---|
| `police_nav` | grade, caminhos entre marcadores, pontos de cobertura, pontos da varredura |
| `police_takes_cover` | alertados, vão para trás das coisas, separados, escondidos de verdade |
| `police_eliminates` | jogador parado morre; tiros só de trás de cobertura; zero fogo amigo |
| `police_hunts` | jogador no quarto dos fundos é varrido, achado e morto lá dentro |
| `police_adapts` | jogador aparece atrás deles: largam a cobertura que não serve mais |
| `police_open_ground` | sem cobertura nenhuma: lutam andando |
| `police_alarm` | de costas não sabem de nada; um tiro e o esquadrão reage |
| `police_suppressed` | bala rente à cabeça: abaixa na hora |
| `police_high_ground` | jogador em cima do contêiner: cobertura escolhida para um olho lá em cima |
| `police_losses` | metade morta: o resto continua, ninguém guarda lugar de morto |
| `police_moving_target` | alvo que não para |
| `police_soak` | jogador jogado em lugares ao acaso, três sementes: nada quebra |
| `police_surrounds` | arco em volta do jogador, um lado cada, ninguém de frente para colega |
| `police_covers_moves` | quem atravessa à vista tem colega com arma apontada |
| `police_cuts_off` | jogador que foge: alguém à frente dele, e ele é obrigado a voltar |
| `police_walls` | ninguém atira numa parede nem fica com a arma apontada para uma; com e sem a regra |
| `police_cost` | quanto custa pensar |

`LOCO_POLICE_TRACE=1` com `-Filter police_cuts` imprime posição, papel e estado de cada um a cada 3 s.

Trechos 39 a 42 do tour (`LOCO_LEVEL=police`): fuga vista de cima com os papéis escritos, por cima do
ombro de quem persegue, varredura e invasão da casa, de frente na cobertura.

### Sangue na saída da bala

`Simulation::Fire` acha o lado de trás do corpo na linha do tiro; a bala atravessa o quanto a arma
tem força para atravessar (rifle: um tronco; pistola: quase; chumbo: um braço). O evento `Hit` leva
entrada e saída. `Particles::Blood` solta na saída um cone estreito de gotas finas e rápidas, uma
névoa que para em menos de um metro e some em meio segundo, gotas pesadas que fazem arco e caem,
fios (gotas que saem juntas numa linha) e pedaços; na entrada, só um pouco, para trás. As gotas
finas deixam pontinhos na parede, as pesadas deixam manchas. Bala que fica dentro não solta jato.
Checado em `particles` (para onde vai, a que distância, quanto tempo dura).

### Sombra das nuvens

Dois mapas em vez de um (`cloud_shade.glsl`, `CloudPass::RenderShade`): o da camada do céu
(quilômetros) e o dos volumes perto do chão (bancos, fumaça: centenas de metros, texel fino).
Antes, debaixo de uma camada de nuvens, fumaça e banco não faziam sombra nenhuma. Cada volume é
marchado só dentro da própria caixa, com a mesma densidade com que é desenhado: a sombra tem a
forma da nuvem. O mapa guarda também a que altura está o que faz sombra: o chão debaixo de um
banco fica na sombra, o que sai por cima dele fica no sol. Leitura com filtro cúbico (borda sem
losangos de texel). A sombra entra também no ar (raios de sol entre as nuvens, onde há névoa) e
nos próprios volumes (fumaça debaixo de nuvem fica mais escura).

`scripts\motion_checks.ps1 -Only shade`: fumaça debaixo das nuvens escurece o chão, e a sombra não
se mexe quando a câmera se mexe. `SE_CLOUD_SHADE_NEAR=0` desliga só o mapa dos volumes.

### Rastro de bala

`Particles::Tracer` (`LOCO_TRACERS=0` desliga): um risco que percorre o caminho do tiro na velocidade
daquela arma (pistola 360 m/s, rifle 880 m/s), do tamanho do que uma câmera com o obturador aberto um
sexagésimo de segundo pegaria, de modo que o pedaço de um quadro começa onde terminou o do anterior.
Não aparece antes de 1,2 m do cano nem depois de onde a bala parou. Tiro comum: linha fina, clara e
fraca. A cada quatro tiros de rifle ou submetralhadora, um traçante: vermelho, muito mais forte, com um
fio de fumaça atrás. Longe, o risco não fica mais fino que um pixel (fica mais fraco na mesma medida).
Bala que pega concreto ou metal em ângulo raso ricocheteia: uma centelha que sai rente à superfície e
cai. Novo tipo de partícula no motor (`kParticleTracer`). Checado em `particles`.

### Locomoção: as falhas antigas da suíte (01/12/2026)

Quinze checagens falhavam havia tempo. Cada uma tinha uma causa no controle, não no limite:

- **Postura do tronco nos clipes convertidos** (agachado, rolar, escalar, arremesso, empurrão, levantar):
  a conversão copiava a rotação de cada osso da coluna, mas o manequim tem 5 ossos de coluna contra 3
  da origem, e as mesmas curvas somavam outra linha do quadril ao peito (até 26° fora). Agora os ossos
  abaixo do peito são girados até o peito ficar onde a origem o tem (erro de 0,0 a 0,1°); o peito em si
  e os braços continuam virados como na origem. `LOCO_CONVERT_TRACE=1` imprime as duas linhas por clipe.
- **Pegar do chão**: a inclinação era estimada de uma vez e ficava curta. Agora é procurada (cresce pelo
  que ainda falta ao braço), para em cerca de 60° de tronco e o resto vem dos joelhos, sem o quadril
  descer abaixo de um agachamento. Mão a 8,6 cm da empunhadura, cabeça a 0,47 m.
- **Perna esticada demais na corrida**: a perna nunca mais é pedida além do comprimento. Os últimos 3%
  do alcance são tomados cada vez mais devagar, e o que falta sai da altura do pé (calcanhar que sobe),
  não do caminho até o quadril.
- **Escada íngreme**: em terreno íngreme ninguém corre (até 0,8 m/s descendo, 1,05 subindo, de 23° em
  diante). O quadril só desce por um pé que está no chão, nunca mais do que a outra perna tem de espaço
  para dobrar (56% do comprimento), e nunca num tique só. A altura do chão sob o pé é seguida por mola.
  O tranco de 16.000 rad/s² na coxa sumiu.
- **Pulo**: sai do pé que está no chão (o outro continua o balanço, em vez de ser puxado para o chão), o
  quadril não é segurado embaixo na impulsão, e o pé solto volta à animação com suavidade. Aceleração de
  pose p99 de 1904 para 653 rad/s².
- **Mistura andar/correr**: perto da velocidade de um clipe ele toca sozinho, um pouco mais rápido ou
  mais devagar, em vez de levar um décimo do outro andar misturado.
- **Auditoria de mistura**: media o salto do fim de uma passada para o começo da mesma passada, o que o
  jogo nunca faz (os clipes têm de 2 a 4 passadas e são tocados por inteiro). Agora mede como o jogo toca.

`LOCO_ACCEL_TRACE=<rad/s2>` em qualquer cenário imprime cada tique acima disso: quando, qual osso, os
alvos dos dois pés, o quadril. Foi esse traço que achou as causas.

## Polícia: medo, mira, granadas, carros; jogador sob fogo (01/12/2026, tarde)

### Quem é cada policial

Cada um nasce com **nervo** (o que é preciso para assustá-lo) e **mão** (pontaria). O **medo** é o que
está acontecendo com ele: tiro rente à cabeça, tiro que acerta, colega que cai ao lado, explosão,
esquadrão reduzido a dois. Passa com o tempo, mais rápido atrás de cobertura.

Com medo ele fica mais tempo abaixado, aparece menos, escolhe cobertura mais longe, atira pior e não se
oferece para entrar atrás de ninguém. Medido em `police_fear` (esquadrão apavorado contra esquadrão sem
medo, na mesma luta): 61% do tempo abaixado contra 17%, e 10 m mais longe.

### Mira sem aimbot

Onde a bala vai é o alvo mais um erro: o da mão de cada um, vezes tudo o que piora uma mão.

| o que | efeito no erro |
|---|---|
| atirador mediano, calmo, parado, alvo parado a 15 m | 0,35 m (um desvio padrão) |
| atirador bom / ruim | ×0,64 / ×1,18 |
| com medo | ×2,0 |
| quinto tiro seguido | ×2,0 |
| arma recém-erguida | ×2,2 |
| no fim do alcance da arma | ×1,5 |
| alvo cruzando a 6 m/s, a 15 m | ×1,8 ou mais (quanto mais perto, pior: é a arma que tem de girar) |
| sem olhar, por cima da cobertura | ×6 |
| errando há um tempo (ele capricha) | ×0,65, e demora mais entre tiros |

Ele sabe quanto está abrindo: atirando em movimento em alguém perto e largo demais (ou errando duas
vezes), **para um instante e atira parado**. Se está sob fogo com cobertura a poucos passos, continua
correndo. Perseguindo quem foge sem atirar, quem é base de fogo **para, dá alguns tiros e segue**.

### Atirar sem olhar

Com medo demais para pôr a cabeça para fora, atrás de cobertura baixa: ergue a arma por cima e atira sem
olhar (`CharacterInput::blindFire`: o corpo fica abaixado, só os braços sobem). Quase não acerta. Em
`police_blind_fire`: cabeça à vista do jogador em 0,4% do tempo, nenhum tiro na própria cobertura.

### Granada

Granada que cai perto, ou que vem voando para onde ele está: corre para fora do alcance, para trás de
algo se houver a tempo. Se ela rola, ele repensa. `police_grenade`: três policiais ao alcance, os três
correndo em 0,75 s, nenhum ao alcance quando estoura, zero de vida perdida; com a regra desligada, 195
de vida perdida.

### Avançar

Atrás de cobertura longe demais para a arma (ou com os tiros indo todos para fora), com o jogador
parado sem atirar: os calmos saem e vão até uma distância boa, até três por vez, e ficam lá atirando em
pé enquanto ninguém atira neles. Sob fogo voltam a pensar em cobertura, qualquer uma que esconda.

### Carros

Quem foge de carro não é alcançado a pé: os mais próximos dos carros parados vão até a porta do
motorista, entram e vão atrás (no máximo metade do esquadrão).

- Caminho numa grade própria, fechada a meia largura de carro de cada parede.
- Volante num ponto alguns metros à frente no caminho; velocidade pela curva.
- Freia para o que está à frente do nariz: parede, carro, caixote, qualquer pessoa. Sensores laterais
  desviam do que passaria raspando. Dá passagem a carro que cruzaria com ele.
- Atrás de um carro andando, fica a uns 11 m no passo dele.
- Preso, dá ré virando para o lado com mais espaço.
- Perto de alguém a pé, ou ao lado de carro que parou: para e desce para lutar a pé.

`police_drives` (45 checagens): senta ao volante em 7,5 s, dirige até 11,5 m/s, para a 12 m do jogador;
na perseguição, carro da polícia a 19 m do carro do jogador em média, 3 batidas acima de 3 m/s num
minuto, ninguém atropelado por colega, nenhum capotamento. `LOCO_POLICE_TRACE=1` imprime quem pegou
qual carro, quando ficou preso e por que desceu.

### Jogador e NPCs sob fogo

Antes, toda bala que não fosse na cabeça tirava o corpo da animação (cambaleava, muitas vezes caía).
Agora, para quem o jogo marca (`SimOptions::playerBulletShock` 75, `npcBulletShock` 45): a bala é
sentida em pé (recuo, molas) e é a **soma** das balas que derruba. Os impulsos somam (perna conta 1,6×,
braço 0,5×) e a soma some em cerca de um segundo.

`player_under_fire`: quatro tiros de pistola no peito, espaçados, correndo: nunca cai e continua
correndo; rajada de rifle: cai no quarto tiro; tiros seguidos na perna: cai antes; o tiro que mata
derruba. `LOCO_PLAYER_SHOCK=0` e `LOCO_NPC_SHOCK=0` voltam ao comportamento antigo.

### Quem morre solta o que segura

Só soltava a arma quem morria em pé. Derrubado vivo e morto no chão, ou morto pela queda, ficava com a
arma grudada na mão. Agora todo caminho para a morte solta tudo (mão, costas, coldre), e quem perde a
vida em pé sem levar golpe cai. `dead_drop_items`: 30 checagens.

### Arma e parede

- **Por cima do muro, mais rápido**: as correções (subir, puxar, girar) eram molas lentas e a própria
  mira subia na metade do ritmo perto de um topo. Tempo até a arma estar alinhada por cima: de
  0,62–0,88 s para 0,27–0,33 s em pé, 0,42–0,62 s quando precisa levantar. O giro de volta, que levava
  mais de um segundo, agora é uma mola de um terço de segundo.
- **Arma que subia só por olhar para a parede atrás**: a sondagem era feita na direção da câmera,
  fizesse a mão o que fizesse. De costas para um muro, olhar para ele por cima do ombro punha a arma
  para o céu. Agora sonda para onde a arma aponta: mirando, a mira; só carregando, a frente do corpo.
  Caso novo em `weapon_wall_retract`.

### Level da polícia a partir do level de testes, e voar

- Pad vermelho **POLICE YARD** entre os dois pads do level de testes. O pátio da polícia é outro level:
  pisar no pad reabre o jogo lá (uns 10 s). Atrás do spawn do pátio há o pad de volta.
- **V** voa: W/S na direção da câmera, A/D de lado, Espaço sobe, Ctrl desce, Shift rápido. Atravessa
  tudo. V de novo solta.

### Testes novos

`police_fear`, `police_aim`, `police_steadies`, `police_blind_fire`, `police_grenade`, `police_drives`,
`player_under_fire`, `dead_drop_items`, mais sete perseguições (`chase_*`: correndo e virando, em volta
do contêiner, por dentro da casa, escondendo-se, ziguezague, correndo e atirando, beco sem saída) com as
mesmas regras de conduta em todas: ninguém atira correndo sem precisar, em parede ou com colega na
frente; ninguém dentro de parede ou em cima de colega; sem arrancadas, guinadas ou troca de passo a
toda hora.

Trechos 43 (perseguição de carro) e 44 (granada, depois tiro sem olhar) do tour, com `LOCO_LEVEL=police`.

## A mente da IA: quem é, como está, o que percebe (01/12/2026, noite)

Três coisas separadas (`src/sim/Mind.h`):

- **Quem é** (fixo): nervo, temperamento, disciplina, pontaria. Da mistura sai um nome: firme, novato,
  veterano, esquentado, cauteloso.
- **Como está** (muda): medo, raiva e o susto de uma surpresa. Sobem com o que acontece e passam com o
  tempo (a raiva mais devagar; o esquentado nunca perde toda). Os dois juntos dão um número só, o
  **impulso**: de -1 (fugir) a +1 (ir para cima).
- **O que acontece**: tiro rente, ferido, colega caído, explosão, granada, **arma apontada**, **alguém
  correndo para cima**, **carro vindo**, **ser descoberto**, errar tiros.

A mesma coisa não é a mesma coisa para duas pessoas: arma apontada dá medo no novato tímido e raiva no
veterano esquentado. Medido em `mind_persona`: tiro rente dá ao tímido mais de 2,5× o medo do corajoso;
ao esquentado, mais de 2× a raiva do calmo.

### O que cada estímulo faz na polícia

| estímulo | quem tem medo | quem é corajoso ou está com raiva |
|---|---|---|
| arma apontada, ele aparecendo | abaixa em menos de 1,2 s; no aberto, corre para qualquer coisa que esconda | fica, e atira antes |
| arma apontada no topo da cobertura dele | não sobe ali | sobe, depois de um instante |
| jogador correndo para cima | atira recuando, de frente para ele | fica onde está e atira |
| carro vindo | sai da frente, de lado, correndo (rola com menos de um segundo) | igual: ninguém fica |
| descoberto atrás da cobertura | um instante parado (longo para o cru), depois foge para outro lugar | um instante curto, depois atira dali mesmo, os primeiros tiros abertos |

A raiva faz o contrário do medo na tática: menos tempo abaixado, mais tempo aparecendo, mais perto, tiro
mais rápido e mais aberto, mais disposto a avançar (`police_mood_tactics`: 2,8 m mais perto em média).

Em cima de cada policial (tour, ou `LOCO_SHOW_POLICE=1`): perfil | papel | o que faz | humor e o que o
causou. Exemplo: `esquentado | flanco | atirando | com raiva: na mira`.

### Civis

Com `SimOptions::npcsReact` (ligado no jogo): arma apontada ou tiro perto faz a maioria correr para
longe do jogador e abaixar quando está longe ou encurralada; os corajosos e esquentados ficam e encaram.
Carro vindo: saem da frente. Só olhar, sem arma erguida: ninguém liga. `npc_reacts`: de seis pessoas
miradas uma a uma, pelo menos três correm 6 m ou mais.

### Testes

`mind_persona`, `police_aimed_at`, `police_charged`, `police_dodges_car` (com a regra desligada ele é
atropelado: o teste tem dentes), `police_found`, `police_mood_tactics`, `npc_reacts`.

## Som (01/12/2026, noite)

A simulação não faz barulho. `src/world/Sound.cpp` lê cada passo dela e diz o que um ouvinte num lugar
ouviria: qual som, onde, com que volume e tom, com que atraso e quanto abafado pela distância. Quem tem
alto-falante toca a lista (`src/app/Audio.cpp`, XAudio2 do Windows, nada para instalar); os testes leem
a lista como ela é.

### De onde vem cada som

- **Pés**: o pé que desce (o mesmo contato da animação que trava o pé) dá um passo do tipo que o corpo
  está fazendo: andar, correr, de lado, de costas. Mais alto quanto mais rápido, mais baixo agachado.
  Impulso do pulo, queda (pela velocidade), freada e giro no lugar (arrasto do tênis), mãos na borda,
  corpo que cai.
- **Armas**: cada tiro é o estampido, a cauda e o mecanismo. Uma carga de espingarda é um estampido só.
  De longe (55 m em diante) a cauda é outra, um ronco. Carregador saindo, entrando, ferrolho; clique
  de arma vazia; sacar e guardar. Submetralhadora e fuzil de precisão usam a gravação do rifle em
  outro tom.
- **Balas**: o que acertam (parede e o reboco que cai, vidro, carro, corpo) e as que passam perto do
  ouvinte (até 3 m, e de 3 a 9 m).
- **Explosões**: estouro, ruído e corpo; a mais de 80 m, só o ronco distante. Estilhaços depois.
- **Carros**: motor pelas rotações e pelo pé no acelerador, pneus cantando, batidas.

### O que a distância faz

Volume cai com um sobre a distância a partir da distância própria de cada som (passo some a 60 m, tiro
de rifle se ouve a 300 m, explosão a 1 km). O ar tira os agudos. E o som chega atrasado, a 343 m/s:
uma explosão a 250 m é vista e só 0,7 s depois ouvida.

### Quais gravações, e por quê

Escolha feita por medida (ataque, cauda, quanto é ruído e quanto é tom), não de ouvido:

- **Tiros**: as camadas `sfx_Weapon_*`. Sobem em 3 a 7 ms e são ruído largo, como tiro gravado. As
  camadas "Punch" e "Sweetener" do Lyra ficaram de fora: graves sintéticos (quatro quintos da energia
  abaixo de 250 Hz, em poucas frequências).
- **Passos**: todos do pacote de foley (tênis no concreto). Nenhum do Lyra.
- **Impactos**: reboco e detritos, vidro e cacos, corpo. "EnemyKilled" e "EnemyDestroyed" (confirmação
  de abate) ficaram de fora.
- **Zunidos**: o conjunto `sfx_AR_Whizbys`. Os "BulletIn/Out" do Lyra ficaram de fora.
- Nada de música, interface, coleta ou emote.

Três sons são **feitos**, porque nenhum pacote tinha: motor (dois laços, grave e agudo, cada um tocado
no tom das rotações e misturados por elas), pneu cantando e lataria batendo.

`scripts\sounds.ps1` copia as 290 gravações escolhidas (39 MB) para `assets\sounds\<som>\`. Elas são
de terceiros e **não vão para o repositório**; sem elas o jogo roda mudo, só com motor e batidas.

### Teclas e variáveis

**M** silencia. `LOCO_VOLUME=0..1`, `LOCO_AUDIO=0` desliga. Execuções por script (tour, captura,
gravação) ficam mudas, a não ser com `LOCO_AUDIO=1`.

### Testes (`-Filter sound`)

`sound_hear` (distância), `sound_steps` (parado: nada; andar e correr no ritmo dos pés; pulo: impulso
antes da queda; agachado mais baixo), `sound_weapons` (um estampido por tiro, cauda certa para a
distância, recarga na ordem), `sound_impacts` (impacto, zunido só de bala alheia e só perto, explosão
perto e longe), `sound_engines` (rotações sobem com o pé, pneu canta com freio de mão, desligado em
silêncio), `sound_assets`, `sound_cost`.
