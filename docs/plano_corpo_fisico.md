# Plano: equilíbrio e reação a tiros com jeito de gente

Problema relatado: ao se equilibrar ele parece um robô, e ao levar tiro o músculo não responde direito.

O método é sempre o mesmo: medir em texto (`loco_tests balance`), mudar uma coisa no controlador, medir de novo. Limiar nenhum é afrouxado para "passar".

## 1. Por que parece robô (hipóteses a medir)

| # | Hipótese | Como um humano faz | Como medir |
|---|---|---|---|
| 1 | Corpo rígido: tronco, pescoço e braços seguem a pose parada com mola forte e amortecimento crítico | O tronco cede com o empurrão (10–25° num empurrão médio) e volta passando um pouco do ponto | Giro do tronco desde o instante do golpe; razão de ultrapassagem do centro de massa na volta |
| 2 | "Mão invisível": um torque externo segura bacia e peito em pé o tempo todo | Não existe; só músculos | Parcela média do apoio externo em uso |
| 3 | Pernas esticadas: o quadril quase não desce | Dobra joelhos e quadril, baixa o centro de massa 3–8% | Altura mínima do quadril em recuperações |
| 4 | Passo de máquina: sempre 0,23 s, pé levanta 1,8 cm, pousa chapado | Pé sobe 4–8 cm, duração cresce com o tamanho do passo | Altura máxima do pé no passo; variação da duração |
| 5 | Tudo reage junto e na hora | Cada parte tem atraso próprio (80–200 ms) e os braços atrasam mais | Instante em que cada segmento começa a se mover |
| 6 | Braços espelhados e parados numa pose | Assimétricos, continuam se movendo, cotovelos dobram | Diferença entre o braço esquerdo e o espelho do direito |
| 7 | Volta para a animação cedo e com estalo (0,5–0,9 s) | Leva 1,5–3 s para aquietar | Tempo até entregar para a animação; velocidade dos ossos nos quadros seguintes |
| 8 | Sempre igual | Há variação entre uma vez e outra | Mesma entrada, medir se a saída muda (depois) |

## 2. Por que o tiro parece errado

Hoje, tiro no tronco: o corpo vira físico, o músculo da parte perde força por ~1 s, e os braços abrem como se fosse empurrão. Tiro no braço: só um clip de reflexo.

O que deve acontecer:
1. A parte atingida recua na hora (o ombro vai para trás, o tronco gira para o lado do tiro).
2. Reflexo de proteção em ~0,1 s: o corpo se encolhe na direção da ferida, joelhos cedem um pouco.
3. A mão do lado mais próximo vai até a ferida e fica lá.
4. Um passo para trás se o tiro tirar o equilíbrio; sem abrir os braços.
5. Tiro no braço: o braço é jogado para trás e depois fica recolhido junto ao corpo.
6. O tônus cai por um instante e depois o corpo fica tenso, não mole.

Medidas: quanto a parte atingida se deslocou em 0,1 s; quanto o tronco curvou em 0,4 s; menor distância de uma mão até a ferida em 1,5 s; se as mãos subiram abertas.

## 3. Ordem do trabalho

1. **Auditoria de naturalidade.** Acrescentar as medidas das tabelas acima a `loco_tests balance`, com a faixa humana de cada uma. Guardar o resultado de hoje como linha de base.
2. **Complacência.** Mola mais fraca e menos amortecida em tronco, pescoço e braços enquanto equilibra; reduzir o torque externo ao mínimo que ainda segura de pé.
3. **Quadril e joelhos.** Baixar o centro de massa quando o equilíbrio aperta; deixar o tronco dobrar na direção certa (estratégia de quadril).
4. **Passos.** Altura e duração do passo proporcionais ao tamanho; pouso com calcanhar ou ponta conforme a direção.
5. **Braços.** Atraso próprio, assimetria, cotovelo dobrando; soltam devagar.
6. **Tiro.** Recuo local, encolher, mão na ferida, sem abrir os braços; braço baleado físico.
7. **Entrega para a animação.** Só depois de aquietar de verdade, com transição suave.
8. **Conferir.** Auditoria completa, cenas físicas, suíte nos dois sets, vídeo.

Cada passo só fica se a auditoria melhorar e as cenas físicas continuarem passando.

## 4. O que não entra agora

- Variação aleatória entre repetições (hipótese 8): depois que o comportamento base estiver certo.
- Equilíbrio andando e correndo: mesma auditoria, depois do parado.
- Novo ajuste automático dos parâmetros (CMA-ES): só depois das mudanças de estrutura.
