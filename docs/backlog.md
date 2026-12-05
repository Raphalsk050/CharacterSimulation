# Backlog

O que ficou para depois, na ordem em que foi pedido. Cada item sai daqui quando for feito (com o
teste que o prova).

## Física da bandoleira

O fuzil na bandoleira entra no corpo do personagem e fica tremendo. Fazer a melhor física
possível para ele, e feita de forma que sirva para outras partes da engine (qualquer coisa
pendurada no corpo por uma alça ou corda: bolsa, coldre, cabo).

Ponto de partida: `holster IK and draw` (memória), segmento 47 do tour ("Fuzil na bandoleira"),
os testes `weapon_draw_holster`.

## Braço girando no fuzil (testes das armas)

Duas checagens falham nos testes das armas (`loco_tests run weapon`, 2026-12-05, conjunto padrão
uefn), as duas com o fuzil:

- `rifle jogging: upper arm spun about itself in a tick`: 14,2° (máximo 13°)
- `rifle walking, camera turning: other arm: forearm spun about itself in a tick`: 12,4° (máximo 12°)

O braço gira sobre o próprio eixo num único tick. Não vem do lança-objetos (o modelo do fuzil não
mudou). Olhar junto com a bandoleira: é o mesmo braço segurando o mesmo fuzil.

## Subir nos obstáculos

A movimentação para subir nos obstáculos está muito ruim, parece não funcionar mais.

O que já se sabe (2026-12-05): no conjunto novo (`animsets/novo.json`) só 4 dos 10 clips `trav_`
viram movimento; os outros são recusados, e a matriz de travessia falha com "no clip fits the
distance and speed" em quase toda pista (mantle, climb, hurdle). O teste de travessia agora lista
cada clip recusado e o motivo (`not usable: <slot> <motivo>`). No conjunto padrão (uefn) a matriz
passa inteira.

## Pulo piscando

O pulo ainda está com defeito: a pose pisca durante o salto.

## Ícones das armas

Depois que a sessão das armas novas (`armas_fbx`) terminar, refazer os ícones de todas as armas.
Criar uma ferramenta própria que põe a arma na posição, tira o print e gera o ícone no estilo do
HUD (cinza sombreado, contorno preto, fundo transparente, como o do lança-objetos e o da roda de
armas). Hoje os ícones da roda são desenhados a partir das peças do modelo em código
(`DrawWeaponIcon` em `src/app/GameLayer.cpp`); com os modelos novos eles deixam de bater.
