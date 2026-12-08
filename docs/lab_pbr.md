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
| ao | Oclusão de ambiente (GTAO e o blur) | Bola apoiada no chão: V = 1 - (r / sqrt(s² + r²))³, 0,646 com s = r; chão junto à parede 0,5; canto 0,25; poste de 1 cm a 2 m da parede: sem anel na parede | a fazer |
| calibração | Unidades da luz, cor, curva de tom | ColorChecker e cartão 18% sob sol E = π: cada patch iluminado igual ao gêmeo sem luz (emissivo com a cor linear) | a fazer |
| inverso do quadrado | Queda de luz pontual e spot | Chão sob a lâmpada a h: L(x)/L(0) = (1 + x²/h²)^-1,5 (0,354 em x = h); cartões a 1, 2, 4 m em 1 : 0,25 : 0,0625 | a fazer |
| fornalha | Energia (já existe; ganha linhas) | Metal F0 = 1, rugosidade 0 a 1: esfera / fundo = 1,00 ± 0,02; dielétrico branco nunca acima de 1 | a ampliar |
| bancada BRDF | Normalização de D, G, F e do IBL | Lambert segue o cosseno; céu metade claro, metade escuro: esfera Lambert = ρ L (1 + z) / 2 exato com SH L2 | a fazer |
| GI fechada | Energia do bake e número de rebatidas | Caixa fechada, toda face emite Le com albedo ρ: L = Le / (1 - ρ) (2x com 0,5; 5x com 0,8), sem variação | a fazer |
| Cornell 1:1 | Sangria de cor | Medidas e câmera publicadas; teto (só luz indireta) / chão contra o Cycles | a fazer |
| sombras | Acne, peter panning, penumbra, cascatas, estabilidade | Placas iluminadas uniformes (CV < 0,5%); sem fresta na base; penumbra 0,0093 d; sem salto nas divisões | a ampliar |
| aliasing especular | AA especular e estabilidade no tempo | Média da região estável em 120 quadros, contagem de faíscas, brilho igual a 2, 8 e 32 m | a fazer |
| reflexos | Caixa com paralaxe e SSR | Listras refletidas encontram as reais na quina parede-chão; sem costura entre SSR e caixa | a fazer |
| curva de tom | Curvas, matiz, faixas | Ladrilhos emissivos de matiz x EV iguais à curva calculada no script; rampa sem degrau acima de 1 código | a fazer |
| extensões de material | Verniz, sheen, anisotropia, vidro | Desligado = material base bit a bit; vidro n = 1,5 passa 0,923 | a fazer |

As salas que já existiam (esferas, Cornell de 4 m, emissiva, acabamentos, sombras, fornalha e as
salas do bake) continuam; as novas vão numa fileira própria.
