# Realismo: recursos para montar cenas

Pedido (2026-11-29): recursos que ajudem a criar cenários realistas e performáticos — materiais,
luz (sondas, luz volumétrica, bake) — depois o apartamento em escala real e os itens interagíveis
(geladeira, cafeteira, bolsa de espólios), reutilizáveis para missões de teste.

Máquina de referência: RTX 3070, janela 1600 × 900. Medir com `scripts\scene.ps1`.

## Antes e depois

| Cena | Quadro antes | Quadro depois | Brilho antes | Brilho depois |
|---|---|---|---|---|
| academia, início | 11,6 ms | 9,8 ms | 0,56 | 0,53 |
| apartamento, cozinha | 11,1 ms | 9,4 ms | 0,30 | 0,25 |
| apartamento, sala | — | 9,0 ms | — | 0,35 |
| pátio à noite (visão noturna) | 11,0 ms | 9,6 ms | 0,05 (sem visão) | 0,30 |

A diferença de quadro é ruído da máquina, não ganho: o que importa é que sondas, névoa, spots e
materiais não custaram nada mensurável. Simulação: ~3 ms desses.

## O que a engine tinha e o jogo não usava (ou estava errado)

- Sombra do sol nunca fechava: `visibility = 1 - shadow * 0.65` (35% do sol atravessava o teto).
- SSAO era calculado todo quadro, mas só `instanced.frag` lia; `model.frag` (cenário) não.
- Luz do céu (IBL) entrava igual em ambiente fechado.
- Luzes pontuais sem cone: spot de teto estourava o teto.
- `TextureMaterial` aceita normal, rugosidade, metal e oclusão; o jogo só mandava a cor.

## Feito

1. **Luz (engine)**: força da sombra, SSAO no shader do cenário, luz com cone, volume de sondas
   (SH de primeira ordem em três texturas 3D), passe de luz volumétrica, céu aberto.
2. **Bake (jogo)**: `world/LightBake.h`, traçador de raios próprio sobre as caixas do level (BVH),
   todas as threads; céu + sol + lâmpadas + emissivos, 3 rebatidas. Apartamento: 2.652 sondas em
   0,06 s. Pátio: 11.552 sondas em 0,06 s. Rápido o bastante para dispensar cache em disco.
3. **Materiais**: `app/Surfaces.h`, sete acabamentos com cor + relevo + rugosidade em código;
   quina chanfrada; cilindro e esfera.
4. **Apartamento** em escala real, planta e paleta próprias; pátio com asfalto, concreto de fôrma
   e postes com cone.
5. **Interagíveis**: itens fixos (porta, dispensador), objetos com uso (bebida, espólio, bolsa),
   diário de eventos e missões.

## Regras que valeram

- Uniformes novos valem 0 = "como era"; amostrador 3D nomeia a própria unidade de textura. Um
  executável antigo com shaders novos tem que desenhar igual (um céu preto ensinou isso).
- Cada passo: medir quadro e brilho nas cenas, antes e depois.
- Prédio com interior tem que ser sólido em volta (os vizinhos): sonda dentro de sólido é
  inválida e é preenchida pelas vizinhas válidas, o que impede a luz de fora de vazar pela
  parede. Colocar as bordas do volume a um espaçamento das paredes, para as sondas ficarem meio
  espaçamento de cada lado.
- Relevo forte + luz rasante de uma lâmpada a poucos centímetros da parede vira chuvisco de
  pontos: relevo de reboco fica baixo (0,10) e em frequência baixa.

- Corpo ao lado da parede: as sondas de luz são lidas a 6 cm da superfície (`kProbeSurfaceOffset`),
  não a 30 cm. A 30 cm o ponto caía atrás da parede, nenhuma sonda o via e a cabeça e o braço saíam
  pretos em manchas. Teste: `light_rooms`, "mirror room".
- O que brilha (tubo de lâmpada) e o que é espelho não entram na luz rebatida da tela: a luz do tubo
  já é a da lâmpada. Contada de novo, deixava pontos claros na parede. Checagem: `render_checks.ps1`,
  "a room lit by a tube".
- `scripts\motion_checks.ps1`: câmera em órbita contra a mesma vista parada; o que difere é erro do
  que depende do quadro anterior (reflexo da tela, luz rebatida).

- Membro que bate no chão: cada parte do corpo tem a própria elasticidade (cabeça 0,30; antebraço,
  canela e mão 0,28; braço 0,20; coxa 0,15; tronco 0,10; pé 0,05) e ela vale sozinha contra o chão.
  O Bullet multiplicava a da parte pela do chão (0,05 x 0,05) e tudo caía morto. Vivo no chão: os
  músculos entram em meio segundo, não no instante em que o tronco bate. Morto: a resistência da
  junta é pela junta (punho 0,5 N m, não 6). Teste `physical_limb_impact`; tabela por parte com
  `python scripts/impact.py <tag>` sobre os traços do bodylab.
- Membro duro e que para seco: vivo no chão, cada junta era um amortecedor de ~54 por segundo (o
  alvo é a pose em que está, sobra só a resistência); agora 1,4 a 10, entrando em meio segundo. Um
  golpe forte numa parte (`impact_`) faz os músculos cederem 85% por ~0,2 s, caindo ou deitado.
  Morto: amortecimento da junta 1 por segundo (era 4). Atrito do corpo no chão 0,55 (era 0,7).

## Falta

- **Vidro desenhado**: a passada de cena da engine não tem mistura (blend); janelas e guarda-corpo
  são só colisão e moldura.
- **Sombra das lâmpadas**: só o sol projeta sombra; a luz de uma lâmpada atravessa móveis e
  paredes finas (o bake das sondas já considera a sombra delas; a luz direta não).
- **Reflexo do ambiente** no piso polido (a engine tem `SSRPass`, fora do pipeline).
- **Estação de materiais** na academia (uma fileira de amostras ao sol).
- Sondas na academia (hoje só as duas zonas pedem).

## Estado em 30/11/2026

Feito nesta rodada, guiado pelas cenas de validação (tabela no README, "Luz e materiais"):

- Lightmap por face de caixa para a geometria parada; sondas só para o que se move, com o alcance
  de cada uma (a que não vê o ponto fica de fora). Regra do bake: na dúvida, mais escuro; nunca
  mais claro.
- Emissivos como fonte com tamanho no bake e brilhando na tela; primeiro rebatimento do sol e das
  lâmpadas somado fonte a fonte (sem ruído).
- Reflexo por cômodo, corrigido pela caixa do cômodo.
- Sombra do sol refeita (os dois lados no mapa, borda que alarga com a distância); cubo de sombra
  para lâmpada sem cone.
- Ferramenta `loco_tests light <sala>` e vistas de depuração 11 a 15.

Feito depois, no mesmo dia (README, "Luz e materiais"): reflexo da tela com segundo salto em
espelhos e borrão por rugosidade, vidro desenhado (com sujeira e ondulação), céu pela janela
somado de uma vez, poeira no ar, sombra das lâmpadas por raio nas junções, céu calculado pelo ar,
sombra de contato, luz rebatida pelo que se move, decalques, pele e tecido no personagem,
profundidade de campo e borrão de movimento (para cenas), luzes em células da vista.

Falta, por ordem do que mais muda a imagem:

1. Anti-aliasing temporal (hoje FXAA): tira o cintilar da poeira e o grão na borda dos reflexos.
   Precisa de vetores de movimento no G-buffer.
2. Borrão de movimento por objeto (hoje só o da câmera): os mesmos vetores.
3. Sombra de contato nos personagens: a profundidade da tela não tem espessura, e o raio passa por
   trás do contorno do próprio corpo.
4. Estação de materiais e sondas na academia.
