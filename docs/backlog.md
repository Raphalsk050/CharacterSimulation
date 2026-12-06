# Backlog

O que ficou para depois, na ordem em que foi pedido. Cada item sai daqui quando for feito (com o
teste que o prova).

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

## Ícones das armas

Depois que a sessão das armas novas (`armas_fbx`) terminar, refazer os ícones de todas as armas.
Criar uma ferramenta própria que põe a arma na posição, tira o print e gera o ícone no estilo do
HUD (cinza sombreado, contorno preto, fundo transparente, como o do lança-objetos e o da roda de
armas). Hoje os ícones da roda são desenhados a partir das peças do modelo em código
(`DrawWeaponIcon` em `src/app/GameLayer.cpp`); com os modelos novos eles deixam de bater.

## Superfícies que o tiro atravessa

Tiro varando superfícies finas ou macias (madeira, chapa, vidro, porta de carro), com perda de
energia e desvio na saída, e marca dos dois lados.

## Superfícies que quebram proceduralmente

Superfícies que se partem pelo tiro e pelo impacto, em pedaços gerados na hora a partir do ponto
atingido (vidro, madeira, placas), não peças quebradas prontas.

## Rastro dos tiros no caminho todo

O rastro do tiro aparece só perto da bala. Deve ficar visível ao longo de todo o caminho, da arma ao
ponto atingido, e sumir aos poucos.

## Decalques sumindo

As marcas de tiro somem conforme a câmera se mexe ou quando há muitas. Revisar a lógica dos
decalques: o que é descartado, quando, e o recorte pela câmera.
