# Backlog

O que ficou para depois, do mais fácil ao mais difícil. Cada item sai daqui quando for feito (com o
teste que o prova).

## Decalques sumindo

As marcas de tiro somem conforme a câmera se mexe ou quando há muitas. Revisar a lógica dos
decalques: o que é descartado, quando, e o recorte pela câmera.

Já existe o teste `shots_marks` (tour 87-90): conferir se falta algo e tirar daqui.

## Rastro dos tiros no caminho todo

O rastro do tiro aparece só perto da bala. Deve ficar visível ao longo de todo o caminho, da arma ao
ponto atingido, e sumir aos poucos.

Já existe o teste `shots_trails` (tour 87-90): conferir se falta algo e tirar daqui.

## Superfícies que o tiro atravessa

Tiro varando superfícies finas ou macias (madeira, chapa, vidro, porta de carro), com perda de
energia e desvio na saída, e marca dos dois lados.

Já existe o teste `shots_through` (tour 87-90): conferir se falta algo e tirar daqui.

## Superfícies que quebram proceduralmente

Superfícies que se partem pelo tiro e pelo impacto, em pedaços gerados na hora a partir do ponto
atingido (vidro, madeira, placas), não peças quebradas prontas.

Já existe o teste `shots_break` (tour 87-90): conferir se falta algo e tirar daqui.

## Todas as bolsas no mapa de testes

Pôr todos os modelos de bolsa (`mochilas_fbx/`) no mapa de testes, para o personagem pegar.

## Alça da bolsa sem física

Tirar a física da alça de vez: só o modelo preso ao personagem, sempre na posição certa.

## Cobertura: ombro certo ao mirar

Ao mirar da cobertura, escolher sempre o ombro do lado aberto da borda.

## Câmera com mais movimento

A câmera precisa de mais movimento para parecer real.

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

## Editor de missões

Editor completo de missões.

## Editor de mapas e pipeline de conteúdo

Editor de mapas completo, no nível do Hammer, para editar os mapas. Montar os mapas no Blender.
Referência de desenho: `engine documentation/` (formatos e ferramentas nossos, não os do GTA).

- Pipeline de assets + bakers sem janela: compilar a cena exportada nos formatos da engine e gerar
  offline navmesh, grafo de ruas, mapa de altura e oclusão do som, usando a física da engine.
- Blender como editor do mundo: geometria, cadeia de LOD (HD, LOD, SLOD), interiores com salas e
  portais, luzes, oclusores, referências a outros arquivos; exportação dos assets e da cena.
- Edição ao vivo Blender ↔ jogo: servidor HTTP no build de desenvolvimento que sincroniza mover,
  escalar, remover e LOD nos dois sentidos.
- Bancada de produção: mapa 3D, inspeção do streaming, edição ao vivo de metadados por esquema,
  controle remoto por TCP, editor de máquinas de estado de animação, editor de diálogos.

Fazer de forma profissional e completa.
