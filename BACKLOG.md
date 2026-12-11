# Backlog

O que ficou para depois, do mais fácil ao mais difícil. Cada item sai daqui quando for feito (com o
teste que o prova).

## Câmera com mais movimento

A câmera precisa de mais movimento para parecer real.

Estado (2026-12-07): primeira parte feita. A câmera balança devagar, como na mão (até 0,1° parado,
0,2° andando, 0,35° correndo, 0,02° mirando), desce a cada passo (9 mm andando, 21 mm correndo,
26 mm no sprint) e inclina para baixo no pouso (2,2° numa queda de 1,2 m, volta em 0,45 s). Teste
`camera_motion`, tour 96; `LOCO_CAMERA_MOTION=0` desliga. Falta: inclinar nas curvas (a câmera
não tem rolagem), tremor de tiro e de explosão, e você dizer se já parece real.

## Braço girando no fuzil (testes das armas)

Duas checagens falham nos testes das armas (`loco_tests run weapon`, 2026-12-05, conjunto padrão
uefn), as duas com o fuzil:

- `rifle jogging: upper arm spun about itself in a tick`: 14,2° (máximo 13°)
- `rifle walking, camera turning: other arm: forearm spun about itself in a tick`: 12,4° (máximo 12°)

O braço gira sobre o próprio eixo num único tick. Não vem do lança-objetos (o modelo do fuzil não
mudou). Olhar junto com a bandoleira: é o mesmo braço segurando o mesmo fuzil.

Situação em 2026-12-05: no conjunto uefn as duas passam (`weapon` 2428/2428). No conjunto novo,
agora o padrão, o fuzil ainda falha em 41 checagens, entre elas braço e antebraço girando num tick
(correndo, andando com a câmera girando), o fuzil na cintura (cano no chão, cano balançando) e o
fuzil agachado.

Estado (2026-12-07): `weapon_draw_holster` falha em 15 checagens; 4 delas são do braço girando:
antebraço 12,4° andando com a câmera girando e 12,7° correndo com ela girando (o da arma, sempre
0,12 s depois de começar a sacar), antebraço do outro braço 15,1° correndo com a câmera girando e
14,2° no sprint (sempre 0,72 s depois, quando a mão de apoio pega o fuzil). Já falhava antes da
câmera nova (igual com `LOCO_CAMERA_MOTION=0`). Parado para fazer as ferramentas de terreno.

## Cobertura mais rápida e dinâmica

Entrar, sair e trocar de cobertura mais rápido, com menos espera entre os estados.

## Ícones das armas

Depois que a sessão das armas novas (`armas_fbx`) terminar, refazer os ícones de todas as armas.
Criar uma ferramenta própria que põe a arma na posição, tira o print e gera o ícone no estilo do
HUD (cinza sombreado, contorno preto, fundo transparente, como o do lança-objetos e o da roda de
armas). Hoje os ícones da roda são desenhados a partir das peças do modelo em código
(`DrawWeaponIcon` em `src/app/GameLayer.cpp`); com os modelos novos eles deixam de bater.

## Animação de pegar a bolsa

## Animação de guardar itens na bolsa

## Animação de interagir com objetos

Implementar direito a animação de interagir com objetos.

## Subir nos obstáculos

A movimentação para subir nos obstáculos está muito ruim, parece não funcionar mais.

O que já se sabe (2026-12-05): no conjunto novo (`animsets/novo.json`) só 4 dos 10 clips `trav_`
viram movimento; os outros são recusados, e a matriz de travessia falha com "no clip fits the
distance and speed" em quase toda pista (mantle, climb, hurdle). O teste de travessia agora lista
cada clip recusado e o motivo (`not usable: <slot> <motivo>`). No conjunto padrão (uefn) a matriz
passa inteira.

Situação em 2026-12-05: `climb_edges` passa inteiro nos dois conjuntos (725/725) e a matriz do novo
passa 847 de 848 (falta `mantle0_5 walk`, aceleração da pose 3960 rad/s² contra 3000). Falta a
saída das subidas no novo: `traverse_exit_feet` falha 13 vezes, nas que terminam numa parada (pé
escorrega até 0,39 m, tornozelo acelera até 398 m/s²).

## Interação entre NPCs e jogador

## Sistema de missões

Começar por uma missão simples. Perguntar ao usuário antes de começar.

## NPCs aliados

Seguem o jogador, procuram cobertura, atiram nos inimigos e ajudam outros aliados jogando armas e
munição para eles.

## Qualidade da renderização

Melhorar a renderização da engine, principalmente a iluminação global.

## Impostores e vegetação densa

Referência (print de 2026-12-07): `C:\dev\_assets\reference\vegetation\beira_estrada_mato_denso.webp`.
Beira de estrada com mato alto até a cintura, capim com espiga, flores amarelas e roxas, arbustos
baixos e árvores ao fundo. Não aparece terra entre os tufos; o chão some debaixo do mato. É essa
densidade que os nossos mapas precisam ter.

Impostores, como estão hoje (`src/app/NatureRender.cpp`):

- Árvores trocam para card de impostor a partir de 8-14 m (`LOCO_IMPOSTOR_DEPTH`, padrão 4), com
  troca por tempo de 0,3 s (`LOCO_LOD_TIMED`).
- Impostor de grama existe, mas fica cerca de um décimo mais escuro que o modelo e a faixa de troca
  custa tanto quanto os modelos; está desligado (`LOCO_COVER_IMPOSTORS=1` liga).
- A melhorar: mesma cor e mesma luz do modelo, sem copa achatada cinza, troca que não se vê. Conferir
  com `render_checks.ps1 -Only forest_ghosts`.

Vegetação, como está hoje (`se::GroundCover`, nível `LOCO_LEVEL=forest`):

- 43 164 tufos, +2,2 ms de GPU na clareira. Os modelos de grama são do tamanho real (10-30 cm) e
  entram com escala 1,4-2,8.
- O custo vem dos lotes de desenho (um por variante, manter ~12) e dos 6 mil triângulos do tufo
  largo.
- Falta para chegar na referência: capim alto (50-100 cm) com espiga, flores, arbustos baixos,
  espécies misturadas em manchas, densidade bem maior sem estourar a GPU, vento no mato.

Por onde começar: medir quanto chão aparece numa vista baixa (fração de pixels de terra) na
referência e no forest, e o custo por tufo. Depois decidir o mato distante (cards cruzados ou capim
feito no shader) e o impostor de grama com a cor certa. Tudo como ferramenta genérica da engine
(Monster-Engine-dev); o jogo só passa os dados.

## Editor de missões

Editor completo de missões.

## Editor de mapas e pipeline de conteúdo

Editor de mapas completo, no nível do Hammer, para editar os mapas. Montar os mapas no Blender.
Referência de desenho: a documentação da Monster Engine (formatos e ferramentas nossos, não os do GTA).

- Pipeline de assets + bakers sem janela: compilar a cena exportada nos formatos da engine e gerar
  offline navmesh, grafo de ruas, mapa de altura e oclusão do som, usando a física da engine.
- Blender como editor do mundo: geometria, cadeia de LOD (HD, LOD, SLOD), interiores com salas e
  portais, luzes, oclusores, referências a outros arquivos; exportação dos assets e da cena.
- Edição ao vivo Blender ↔ jogo: servidor HTTP no build de desenvolvimento que sincroniza mover,
  escalar, remover e LOD nos dois sentidos.
- Bancada de produção: mapa 3D, inspeção do streaming, edição ao vivo de metadados por esquema,
  controle remoto por TCP, editor de máquinas de estado de animação, editor de diálogos.

Fazer de forma profissional e completa.

## Geometria virtualizada na engine (tipo Nanite)

Sistema nativo da engine que reduz os triângulos em tempo real sem perda visível, sem o jogo
precisar cuidar disso: a malha é quebrada em blocos pequenos, com uma hierarquia de versões
simplificadas, e a GPU escolhe a cada quadro quais blocos desenhar pelo tamanho na tela.

Serve para cenário com muita geometria (cidade, floresta, terreno); para personagem com esqueleto
o ganho é pequeno e hoje vale o LOD automático por distância (`se::MeshLod`). Fazer como recurso
genérico da engine (Monster-Engine-dev), nos dois backends, com medição em cena de teste própria.
