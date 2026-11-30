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

## Falta

- **Vidro desenhado**: a passada de cena da engine não tem mistura (blend); janelas e guarda-corpo
  são só colisão e moldura.
- **Sombra das lâmpadas**: só o sol projeta sombra; a luz de uma lâmpada atravessa móveis e
  paredes finas (o bake das sondas já considera a sombra delas; a luz direta não).
- **Reflexo do ambiente** no piso polido (a engine tem `SSRPass`, fora do pipeline).
- **Estação de materiais** na academia (uma fileira de amostras ao sol).
- Sondas na academia (hoje só as duas zonas pedem).
