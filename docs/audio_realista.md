# Áudio realista: plano e medidas

Como o som chega ao ouvido em um jogo que quer soar de verdade, o que já temos, o que os motores
de áudio prontos fazem e o que vamos construir, fase por fase. Cada fase tem teste em `loco_tests`
e um trecho no tour.

## O que já temos (2026-12-07)

- Motor: `se::AudioSystem` (OpenAL Soft) com vozes, posição 3D, HRTF em fone, Doppler, atraso,
  um low-pass por voz e um reverb EFX num slot auxiliar.
- Jogo (`src/world/Sound.cpp`, `src/app/Audio.cpp`):
  - sala do ouvinte medida em tempo real com raios: fração fechada, caminho livre médio, Sabine,
    nível do reverb, atraso da primeira reflexão;
  - oclusão de cada som com um raio direto e seis desvios (lado, por cima), que dão 0, 0,35, 0,6 ou 1,
    mapeados para no máximo −11 dB e low-pass de 6000 para 650 Hz;
  - distância: ganho 1/r e um low-pass do ar por distância;
  - passos pelo chão, som da água, motores.
- Limitações: material da parede não muda nada; o som não contorna a porta (só fica abafado);
  o reverb é um só número por sala, sem graves e agudos separados, sem direção; o ar corta só
  agudos com uma curva inventada; tudo é medido a cada quadro em vez de calculado uma vez.

## O que os outros fazem

- **Project Acoustics / Triton** (Gears of War, Sea of Thieves): simulação de onda feita antes
  (bake) em probes no espaço jogável, de 1000 a 1500 por mapa de Gears. Guarda por par fonte/ouvinte
  oclusão, obstrução, direção de chegada (o portal por onde o som vem), molhado do reverb e tempo de
  decaimento; o tempo de execução só lê e interpola.
  [Raghuvanshi, Gears of War](https://cdn.gearsofwar.com/thecoalition/publications/Raghuvanshi_Nikunj_Gears_Of_War.pdf),
  [Microsoft Research](https://developer.microsoft.com/en-us/games/articles/2020/08/research-spotlight-project-acoustics/),
  [artigo de 2018](https://www.microsoft.com/en-us/research/publication/parametric-directional-coding-for-precomputed-sound-propagation/).
- **Steam Audio** (Valve): tudo em 3 bandas (grave até 800 Hz, médio até 8 kHz, agudo acima);
  oclusão por raio ou volume, transmissão pelo material como EQ de 3 bandas aplicado só à parte
  ocluída; reflexões feitas antes em probes no chão (espaçamento 2 m, altura 1,5 m no exemplo deles);
  "pathing": o menor caminho de probe em probe que não atravessa nada, para o som que contorna
  quinas e passa por portas. Aceita o nosso próprio traçador de raios.
  [Guia da API](https://valvesoftware.github.io/steam-audio/doc/capi/guide.html).
- **Wwise Spatial Audio**: salas e portais; o ângulo que o som dobra no portal vira obstrução;
  perda de transmissão de 0 a 1 por superfície (vale a maior do caminho) e por sala.
  [Salas e portais](https://audiokinetic.com/en/blog/rooms-and-portals-with-wwise-spatial-audio),
  [perda de transmissão](https://www.audiokinetic.com/en/blog/transmission-loss-practical-application-in-unreal/).
- **Snowdrop** (The Division 2): reverb interno de ray tracing feito antes, só aplicado em tempo real;
  sistema próprio de "slapback" (eco de fachada).
  [Ubisoft, 2021](https://news.ubisoft.com/en-us/article/6ArQkb9jpo9w7gCvh61bVA/how-nextgen-audio-improvements-in-snowdrop-could-mean-realtime-raytracing-audio).

## Números

Materiais (Steam Audio, valores dos materiais que vêm com o plugin de Unity;
[arquivos](https://github.com/ValveSoftware/steam-audio/tree/master/unity/src/project/SteamAudioUnity/Assets/Plugins/SteamAudio/Resources/Materials)):

| material | absorção grave/médio/agudo | transmissão grave/médio/agudo |
|---|---|---|
| tijolo | 0,03 / 0,04 / 0,07 | 0,015 / 0,015 / 0,015 |
| concreto | 0,05 / 0,07 / 0,08 | 0,015 / 0,002 / 0,001 |
| carpete | 0,24 / 0,69 / 0,73 | 0,020 / 0,005 / 0,003 |
| cerâmica | 0,01 / 0,01 / 0,02 | 0,060 / 0,044 / 0,011 |
| vidro | 0,06 / 0,03 / 0,02 | 0,060 / 0,044 / 0,011 |
| cascalho | 0,60 / 0,70 / 0,80 | 0,031 / 0,012 / 0,008 |
| metal | 0,20 / 0,07 / 0,06 | 0,200 / 0,025 / 0,010 |
| gesso | 0,12 / 0,06 / 0,04 | 0,056 / 0,056 / 0,004 |
| pedra | 0,13 / 0,20 / 0,24 | 0,015 / 0,002 / 0,001 |
| madeira | 0,11 / 0,07 / 0,06 | 0,070 / 0,014 / 0,005 |
| genérico | 0,10 / 0,20 / 0,30 | 0,100 / 0,050 / 0,030 |

Espalhamento 0,05 em todos. Transmissão tomada como ganho de amplitude (concreto: −36 dB no grave,
−54 no médio).

Ar: absorção da ISO 9613-1 (fórmula da norma, 20 °C e 50% de umidade como padrão), em dB por metro
por frequência; cada banda usa a sua frequência central.
[ISO 9613-1](https://www.iso.org/standard/17426.html).

## O que vamos construir

### Fase 1: bandas, ar e materiais (motor)

- `engine/audio/Acoustics.h`: bandas (grave, médio, agudo), tabela de materiais, absorção do ar
  da ISO 9613-1.
- `se::AudioSystem`: EQ de 3 bandas por voz (filtro passa-banda do EFX: ganho, grave e agudo) no
  lugar do low-pass; reverb EAX (decaimento de graves e agudos separados, direção das primeiras
  reflexões e da cauda, eco) com mudança suave de parâmetros.
- Teste: a voz com EQ mede no loopback o ganho de cada banda; o ar a 1 km tira o que a norma diz.

### Fase 2: bake acústico com a física (motor + jogo)

- Probes no chão andável (grade de 3 m, 1,6 m acima do chão), achadas com raios para baixo.
- Em cada probe, raios em todas as direções com até N reflexões; cada batida tira a absorção do
  material por banda e o ar pela distância; o probe recebe a energia que volta (difusa: raio de
  sombra de cada batida até o probe). Sai uma curva de energia por banda: T60 por banda
  (integração de Schroeder), energia das primeiras reflexões (até 80 ms) e da cauda, a direção de
  cada uma, quanto do céu se vê, atraso da primeira reflexão.
- Grafo de visibilidade entre probes (para contornar quinas).
- O jogo dá os raios (`PhysicsWorld::Raycast`, camada estática) e o material de cada corpo (a
  superfície da caixa, o chão do terreno). Guardado em `cache/acoustics_<hash>.bin`, refeito quando
  a geometria muda.
- Teste: sala de concreto fechada com T60 perto de Sabine/Eyring; carpete encurta o agudo; céu
  aberto sem cauda; o grafo liga as salas pela porta e não pela parede.

### Fase 3: o som pelo caminho (tempo de execução)

- Reverb do ouvinte interpolado dos probes próximos e visíveis.
- Som direto: transmissão pelas paredes do caminho (material, por banda) e, quando bloqueado,
  o menor caminho pelo grafo de probes: o som chega pela porta, com perda de difração por banda
  (a diferença de caminho em comprimentos de onda: o grave contorna, o agudo não) e vindo da
  direção da porta.
- Ar por banda pela distância de verdade (a do caminho).
- Teste e tour: laboratório acústico (salas de concreto e carpete, corredor em L, parede fina e
  grossa, vidro, campo aberto com um muro longe para eco).

### Fase 4: o resto

- Eco de fachada ao ar livre (slapback) a partir dos refletores grandes do probe.
- Folhagem atenuando por metro (ISO 9613-2, anexo A).
- Diretividade das armas (mais alto à frente do cano).
