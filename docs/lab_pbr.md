# Lab PBR: salas de validação

Toda medida de rendering passa a ser feita só no lab (pedido de 2026-12-07): salas pequenas, cada
uma com um propósito e um valor esperado conhecido antes de renderizar. Cidade, ilhas, floresta e
apartamento não servem de régua: o conteúdo deles muda e não há resposta certa conhecida.

A pesquisa com as fontes e as contas está em `docs/lab_pbr_pesquisa.md` (cada número marcado como
lido na fonte, visto em trecho de busca, de memória ou dedução própria).

## Como se mede

- Leituras. Cada sala tem pontos com nome no nível (`LevelReading`). Na hora da captura o jogo
  projeta cada ponto, lê 5x5 pixels do alvo HDR da cena (radiância crua, antes do pós, em float) e
  imprime `## reading <nome> r g b`. Assim as contas não passam pela curva de tom, pela
  quantização de 8 bits nem por máscara de imagem.
- Razões dentro da mesma imagem. Onde a unidade da luz não importa, o check compara duas
  leituras da mesma captura (esfera / fundo, ponto perto da parede / chão aberto). A exposição e a
  intensidade do céu se cancelam.
- Passo fixo. `LOCO_FRAME_MS=16.7-16.7` em toda captura de comparação: duas capturas da mesma
  coisa dão o mesmo pixel.
- Uma variável por vez. Cada sala tem a própria zona (sol, céu, sem neblina); os efeitos que a
  sala não testa ficam desligados pelos `LOCO_*` do check.

## Salas

Ordem de construção. Status: feito, a fazer.

| Sala | Para quê | Check | Status |
|---|---|---|---|
| ao | Oclusão de ambiente (GTAO e o blur) | Bola apoiada no chão: V = 1 - (r / sqrt(s² + r²))³, 0,646 com s = r; chão junto à parede 0,5; canto 0,25; parede atrás de caixa, poste e prateleira: sem anel | feito (`lab_ao`) |
| calibração | Unidades da luz, cor, curva de tom | ColorChecker e cartão 18% sob sol E = π: cada patch iluminado igual ao gêmeo sem luz (emissivo com a cor linear) | a fazer |
| inverso do quadrado | Queda de luz pontual e spot | Chão sob a lâmpada a h: L(x)/L(0) = (1 + x²/h²)^-1,5 (0,354 em x = h); cartões a 1, 2, 4 m em 1 : 0,25 : 0,0625 | a fazer |
| fornalha | Energia (já existe; ganha linhas) | Metal F0 = 1, rugosidade 0 a 1: esfera / fundo = 1,00 ± 0,02; dielétrico branco nunca acima de 1 | a ampliar |
| bancada BRDF | Normalização de D, G, F e do IBL | Lambert segue o cosseno; céu metade claro, metade escuro: esfera Lambert = ρ L (1 + z) / 2 exato com SH L2 | a fazer |
| GI fechada | Energia do bake e número de rebatidas | Caixa fechada, toda face emite Le com albedo ρ: L = Le / (1 - ρ) (2x com 0,5; 5x com 0,8), sem variação | a fazer |
| Cornell 1:1 | Sangria de cor | Medidas e câmera publicadas; teto (só luz indireta) / chão contra o Cycles | a fazer |
| sombras | Acne, peter panning, penumbra, cascatas, estabilidade | Placas iluminadas uniformes (CV < 0,5%); sem fresta na base; penumbra 0,0093 d; sem salto nas divisões | a ampliar |
| aliasing especular | AA especular e estabilidade no tempo | Média da região estável em 120 quadros, contagem de faíscas, brilho igual a 2, 8 e 32 m | a fazer |
| reflexos | Caixa com paralaxe e SSR | Listras refletidas encontram as reais na quina parede-chão; sem costura entre SSR e caixa; espelho perto de parede escura com o mesmo brilho que longe dela | a fazer |
| curva de tom | Curvas, matiz, faixas | Ladrilhos emissivos de matiz x EV iguais à curva calculada no script; rampa sem degrau acima de 1 código | a fazer |
| extensões de material | Verniz, sheen, anisotropia, vidro | Desligado = material base bit a bit; vidro n = 1,5 passa 0,923 | a fazer |

As salas que já existiam (esferas, Cornell de 4 m, emissiva, acabamentos, sombras, fornalha e as
salas do bake) continuam; as novas vão numa fileira própria.

## Rodar

- `scripts\scene.ps1 -Only "^ao_"`: as vistas da sala, com as leituras (`reading ...`) embaixo de cada uma.
- `scripts\render_checks.ps1 -Only "^lab_ao$"`: os checks da sala.
- `Level::readings` (Level.h) e `SceneRenderer::ReadPoint`: um ponto novo é uma linha no nível.

## Resultados

### Oclusão (sala ao, x -140 z -200)

Sob céu cinza uniforme 0,5, sem sol, tudo com albedo 0,5. O GTAO conta inteiro o que está a menos
de 0,24 m (0,4 do raio de 0,6 m) e nada além de 0,6 m: a resposta certa para ele fica entre a forma
fechada cortada em 0,24 m e em 0,6 m.

- Chão aberto: radiância 0,254 contra albedo x céu = 0,25 (1,6% acima: o brilho especular).
- Bola de raio r = 0,1 m a s = r do ponto de apoio: 0,580 ao lado, 0,738 na frente, média 0,659
  contra 0,646. O passo toma o que está atrás da bola como sólido e muda com o ângulo da vista.
- Parede e canto: dentro da faixa a partir de 20 cm; mais claro que ela nos vincos. Pé da parede
  (3 cm) 0,614 contra 0,532 a 0,579; canto 0,393 contra 0,283 a 0,334 (+0,06).
- Blur: só a mesma superfície (bilateral) e 5x5 (r 2) com as bordas a meio peso. Dá o mesmo que
  9x9 (diferença até 0,001), grão 0,002, 0,50 ms a menos. Tamanho ímpar (3) deixa grão 3 a 10
  vezes maior: o padrão das fatias é 4x4.
- Anel: na parede ao lado do fim do vinco da prateleira, 0,036 mais escuro com o blur bilateral,
  0,068 com a média simples.
- O volume de GI do mundo escurece os pés das paredes finas em manchas a cada 2 a 2,5 m (o chão
  aberto vai de 0,258 a 0,275 sem ele). Avisado à sessão de GI, que está corrigindo em
  LightBake.cpp; os checks da sala rodam com `LOCO_WORLD_GI=0`.

### A medir na sala de reflexos

Lido no código pela sessão de GI, ainda sem número:

- O retrato da sala é um panorama 384x192 com um raio por pixel (`BakePanorama`): bordas
  serrilhadas, que a bola espelhada (rugosidade 0,03) mostra.
- O reflexo da sala é multiplicado pela razão entre o ambiente do probe e o do ponto de captura
  (`indirectWithProbes`, scene_light.glsl): um espelho perto de uma parede escura fica mais escuro,
  e o brilho de um espelho não depende do ambiente em volta.
- O SSR começa cada pixel num ponto diferente da marcha: a passagem do SSR para o retrato da sala
  fica com a borda irregular.
