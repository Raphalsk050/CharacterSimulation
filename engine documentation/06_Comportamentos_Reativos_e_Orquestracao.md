# 06 — Comportamentos Reativos e Orquestração de Tarefas

Os módulos anteriores construíram toda a base: corpos articulados (01), efetores e mistura de membros (02), equilíbrio dinâmico (03), IK/agarre (04) e blend com animação (05). Este módulo explica **como múltiplos comportamentos reativos são orquestrados simultaneamente** e como implementar os comportamentos que dão vida ao personagem: `BodyBalance`, `StaggerFall`, `CatchFall`, reações balísticas (`Shot`) e `BraceForImpact`.

---

## 1. Arquitetura do Gerenciador de Comportamentos (`BehaviorTaskManager`)

### 1.1 Escalonador Cooperativo Multi-Tick
Cada personagem possui um vetor fixo de comportamentos instanciados (`tasks[BehaviorID::Count]`) e uma lista de tarefas ativas mantida **estritamente ordenada por `BehaviorID` crescente**.

O `BehaviorTaskManager::Tick(dt)` usa escalonamento **round-robin cooperativo** entre todos os personagens acordados:
1. Tira um snapshot das tarefas ativas de cada personagem acordado.
2. Executa a próxima tarefa do personagem $c$:
   - Empurra automaticamente o contexto de membro: `body.Setup(id, priority = id, subPriority = 0, blend, mask)`.
   - Chama `task->OnTick(dt)`.
   - Descarrega os `LimbInput` gerados nas filas dos 5 membros.
3. Se a tarefa retornar **`TaskComplete`**, avança imediatamente para a próxima tarefa do mesmo personagem.
4. Se retornar **`MoreTicksRequired`** (como o `DynamicBalancer` em 3 fases distribuídas), **cede a vez** para o próximo personagem e retoma na próxima rodada — escondendo latência de *worker threads* sem bloquear o frame.

### 1.2 Ordem de Execução vs. Ordem de Prioridade
Esta dualidade é fundamental para a composição limpa de comportamentos:
- **Ordem de execução (Fase 2)**: `BehaviorID` **crescente**:
  `Buoyancy` $\to$ `DynamicBalancer` $\to$ `BodyBalance` $\to$ `BraceForImpact` $\to$ `Shot` $\to$ `StaggerFall` $\to$ `ArmsWindmill` $\to$ `SpineTwist` $\to$ `CatchFall` $\to$ `RollDownStairs` $\to$ `Grab` $\to$ `AnimPose` $\to$ `PointGun` $\to$ `HeadLook` $\to$ `PointArm`.
- **Ordem de mistura nos membros (Fase 1 seguinte)**: `priority` **decrescente** (maior ID vence!).

**Consequência elegante**: o `DynamicBalancer` (menor ID) sempre executa primeiro e fornece a base de pernas/pelve; comportamentos especializados com ID maior (`Shot`, `StaggerFall`, `CatchFall`, `Grab`) conseguem **ler o estado atualizado do balanceador no mesmo frame** e sobrescrever seletivamente braços, coluna ou cabeça usando máscaras sem precisar de `if/else` acoplados dentro do balanceador.

### 1.3 Despacho por Mensagens e Sistema de *Feedback*
A comunicação entre o jogo e o motor de física ativa é 100% desacoplada por mensagens parametrizadas e eventos de retorno:
- **Entrada (`InvokeMessage`)**: despacha mensagens de configuração única (`ConfigureBalance`, `LeanInDirection`, `StayUpright`, `ShotNewBullet`, `ShotRelax`) ou mensagens de comportamento (`start = true/false` + parâmetros).
- **Saída (`FeedbackInterface`)**: dispara callbacks tipados (`OnBehaviorStart`, `OnBehaviorFinish`, `OnBehaviorSuccess`, `OnBehaviorFailure`, `OnBehaviorEvent`) com argumentos numéricos/booleanos (ex.: tipo de falha do equilíbrio ou valor de instabilidade).

---

## 2. Comportamentos Reativos Principais

### 2.1 `BodyBalance` (Equilíbrio de Corpo Inteiro)
Camada superior que coordena tronco, cabeça e braços em cima do `DynamicBalancer`:
- **Coluna**: mantém uma curva anatômica em "S" (`lean1`: `-0.07, +0.25, -0.07, +0.07`), deixa `spine0.lean2` livre para o `DynamicBalancer`, e aplica contra-rotação de marcha na coluna proporcional à diferença de flexão dos quadris distribuída em `(35%, 30%, 20%, 15%)` em `Spine0..3`.
- **Braços (Contra-balanço e Abertura em Empurrão)**:
  - **Contra-balanço de passo**: oscila ombro e cotovelo em oposição ao movimento dos quadris (`bendElbowsGait = 0.7`).
  - **`ArmsOutOnPush`**: mede inclinação do corpo e velocidades angulares de tombamento (`wSom`, `wTilt`, `wTwist`), atenuando para `10%` quando já está voltando à vertical; abre os braços lateralmente (ombro `lean2` negativo) por até `1,1 s` para aumentar o momento de inércia rotacional — exatamente como humanos fazem ao escorregar.
  - **Reação a contato**: se o tronco/braço sofrer impacto, dobra o cotovelo defensivamente (`1,9 rad` por `0,3 s`) ou levanta o braço oposto.
  - **Retorno à pose neutra**: conforme a velocidade média cai, mistura de volta para a `ZeroPose` com `blend = 0.2 + (1 - motionMult) * 0.8`.
- **Transição para Queda**: assim que `DynamicBalancer` falha, ativa automaticamente `CatchFall` com rigidezes proporcionais (`legs = 5.5, torso = 10, arms = 15`).

### 2.2 `StaggerFall` (Cambaleio Prolongado e Queda Cinematográfica)
Usado para empurrões fortes, tiros pesados ou explosões próximas onde o personagem dá vários passos desajeitados antes de tombar:
- Configura o `DynamicBalancer` em modo **`stagger = true`** (projeção do CoM parte da pelve em vez do CoM real, desativa PID estático de tornozelo, eleva atrito dos pés `4x` e zera compensação de gravidade na coluna).
- **Indução ativa de momento**: aplica inclinação progressiva (`autoLeanInDirection`) na direção da velocidade para forçar passos cada vez mais longos.
- **Fadiga progressiva por passo**: após $N$ passos iniciais (`stepsTillStartEnd = 2`), reduz a rigidez base das pernas em `0,7` a cada novo passo (de `13.0` até `8.0`, com pisos mínimos `ankle >= 7, knee >= 5, hip >= 5`).
- **Rigidez diferenciada por fase da marcha**:
  - Perna em balanço (*swing*): mais macia (`base - 1` quadril/tornozelo, `base - 3` joelho).
  - Perna de apoio (*stance*): mais firme (`base + 2` tornozelo, `base` joelho/quadril).
  - Impacto do calcanhar (*foot strike*): absorve choque (`base - 3` joelho).
- **Push-Off ativo**: quando o pé de apoio fica para trás do CoM (`> 0,2 m`), estende ativamente joelho e tornozelo para impulsionar o próximo passo cambaleante.
- **Braços**: aciona `ArmsBrace` se caindo para frente/lado, ou rotação defensiva dos braços (`ArmsWindmill`) se caindo para trás. Ao falhar, ativa `RollDownStairs` + `CatchFall`.

### 2.3 `CatchFall` (Amortecimento de Queda com as Mãos)
Quando o personagem perde o equilíbrio e cai em direção ao solo:
- **Direção prevista de queda**:
  $$\hat{d}_{\text{fall}} = \text{normalize}\big(v_{\text{chest}} - v_{\text{floor}} - 4{,}9\,\hat{g}_{\text{up}}\big)$$
- **Decaimento orgânico de força**:
  - `bodyStrength` acompanha a velocidade média do corpo (clamp `[0.2, 1.0]`).
  - Cada braço perde `armStrength` a `2,5 / s` enquanto está colidindo com o chão (cedendo sob o peso do impacto para não parecer rígido!) e recupera `+2,0 / s` no ar.
  - **Proteção torácica**: mantém `Spine2` e `Spine3` com rigidez mínima `12.0` e punhos com força mínima `0.6` (`muscleStiffness = 10.0`).
- **Raycasts e IK dos Braços**:
  - Dispara um raio por ombro ao longo de $\hat{d}_{\text{fall}}$ (com deslocamento frontal/lateral proporcional à inclinação).
  - Resolve `TwoBoneIK` (`advancedIK = true, straightness = 0.4`, comprimento mínimo de amortecimento `0,4 m`) + `WristIK` alinhando a palma à `groundNormal` quando a mão está a `< 0,5 s` ou `< 0,2 m` do impacto.
- **Proteção de Cabeça e Rolamento**:
  - Olha para a direção da queda (`HeadLook`) e ativa `KeepHeadAwayFromGround` após impacto do tronco/coxas.
  - Se a velocidade relativa ao chão continuar alta (`> 2,0 m/s + 2 * slope`) após `0,2 s`, aciona automaticamente `RollDownStairs` (enrola o corpo e reduz atrito para rolar organicamente por escadas ou ladeiras).

### 2.4 Reações Balísticas (`Shot`)
Um comportamento composto por **sub-estados modulares** executados em ordem fixa (`ControlStiffness` $\to$ `DefaultArmMotion` $\to$ `InjuredArm` $\to$ `OnGround` $\to$ `Fling` $\to$ `ShotFromBehind` $\to$ `ShotInGuts` $\to$ `ReachForWound` $\to$ `InjuredLeg` $\to$ `HeadLook` $\to$ `FallToKnees` $\to$ `PointGun`):
1. **Localização do Ferimento e Saída**: converte ponto e normal de impacto para o espaço local do segmento atingido. Se o tiro veio pelas costas, lança um raio `0,4 m` para frente para localizar o ponto frontal equivalente (para que o braço consiga alcançar).
2. **Reação da Coluna em 2 Estágios**:
   - **Estágio 1 — Exagero Balístico (imediato)**: dobra e torce a coluna na direção do impulso (`exagDuration` $\to$ suaviza a zero) + torque de giro (`shockSpin`).
   - **Estágio 2 — Dor Consciente (atrasado)**: curva o tronco de volta na direção do ferimento (`cpainDuration`).
3. **Alcançar o Ferimento (`ReachForWound`)**: escolhe o braço mais próximo (evitando soltar arma principal se aplicável) e envia alvo IK colado à posição local do ferimento no tronco/ombro/perna.
4. **Modulação de Rigidez pós-Impacto (`ControlStiffness`)**:
   - No instante do tiro, derruba temporariamente a rigidez (`initialWeaknessZeroDuration`) para que o impulso físico produza o recuo real do membro atingido ("chicotada"), e depois rampa de volta para `1.0` durante `initialWeaknessRampDuration` (permitindo o personagem se recompor).
   - Se o dano for letal (`ShotRelax`), rampa `upperBodyStiffness` e `lowerBodyStiffness` linearmente de `1 -> 0` e força falha do balanceador ao zerar a parte superior.
5. **Cair de Joelhos (`FallToKnees`)**: reduz progressivamente a extensão das pernas e dobra os joelhos enquanto mantém o tronco semiereto por uma fração de segundo antes de tombar para frente/lado.

### 2.5 Antecipação de Impacto (`BraceForImpact`)
Quando um veículo ou obstáculo se aproxima rapidamente:
- Constrói a caixa delimitadora 2D do veículo (`4 cantos` expandidos em `+0,05 m`) e a envia como zona de exclusão para o `DynamicBalancer`.
- **Antes do impacto**: vira o tronco para o veículo, afasta-se lateralmente (`MoveAwayFromCar`), olha para o para-brisa/motorista (`HeadLook`), levanta os braços na altura do capô quando `dist < braceDistance (0,7 m)` com previsão de `0,4 s` e absorção de `0,15 s`.
- **Durante o impacto**: exagera o primeiro impacto no capô (`snapBonnet`), amortece velocidade vertical excessiva (`dampUpVel`) e giro excessivo (`dampSpin`) para evitar lançamentos cômicos, e opcionalmente aciona `Grab` na borda do capô/teto se a velocidade do carro for `< 15 m/s`.

---

## 3. Guia Prático de *Tuning* e Checklist de Implementação do Zero

### 3.1 Faixas Seguras de Parâmetros Físicos (Humanoide ~75 kg)

| Parâmetro | Faixa Recomendada | Efeito Prático |
| :--- | :---: | :--- |
| Massa total / Pelve / Torso / Cabeça / Coxa / Canela / Braço | `75 kg` / `14` / `20` / `5` / `7` / `4` / `3` | Distribuição realista evita que braços girem o tronco inteiro. |
| `stiffness` ($\omega_n$) — Relaxado / Normal / Firme / Travado | `4–6` / `9–12` / `13–15` / `16+` | $k_p = \omega_n^2$; acima de `16` exige `muscleStiffness` alto para não oscilar. |
| `dampingScale` ($\zeta$) | `0.7 – 1.2` | `< 0.6` gera mola elástica; `1.0` é criticamente amortecido. |
| `muscleStiffness` (estabilidade implícita) | `1.0` (padrão) até `10.0–12.0` (punho/tornozelo apoiado) | Aumenta a rigidez implícita $\sigma$ na matriz ABA. |
| `opposeGravity` | `0.0` (caindo) / `1.0` (braços/quadris) / `2.0` (joelhos/tornozelos/coluna) | Anula "arriamento" estático sem precisar inflar `stiffness`. |
| Passo de simulação ($\Delta t$) | `1/60 s` fixo (ou sub-steps de `1/120 s`) | Essencial para estabilidade do ABA e do controlador PD. |

### 3.2 Ordem Recomendada de Implementação do Zero
1. **Semana 1–2**: Implementar `SpatialVector`, `SpatialInertia` (Schur inverse), árvore articulada de 21 links e **ABA Bidirecional** (Módulo 01) + teste de queda livre de um boneco passivo sem separação de juntas.
2. **Semana 3**: Adicionar juntas 1-DOF e 3-DOF (`lean1/lean2/twist`), limites elípticos, motores PD com estabilidade semi-implícita $\sigma$ e `SoftLimitController` (Módulos 01 e 02). Testar o boneco mantendo uma pose fixa no ar sem gravidade.
3. **Semana 4**: Implementar `PostureController` (compensação de gravidade ZMP) e o `LimbManager` com composição ponderada por prioridade (Módulo 02). Testar o boneco parado em pé no chão sob gravidade normal.
4. **Semana 5–6**: Implementar `TwoBoneIK` + `WristIK` + `HeadLook` (Módulo 04) e o `DynamicBalancer` completo (`FootPlacement` + `PelvisControl` + `BalanceSolve`, Módulo 03). Testar empurrões laterais, frontais e pisos inclinados.
5. **Semana 7**: Implementar `AnimPose` (ITM $\to$ ângulos de junta), herança de velocidade 2-frames na ativação Animação $\to$ Física e *Pose Matching* por nuvem de pontos + crossfade na saída Física $\to$ Animação (Módulo 05).
6. **Semana 8**: Camada de comportamentos reativos (`BodyBalance`, `CatchFall`, `StaggerFall`, `Grab`, `Shot`, `BraceForImpact`) sobre o `BehaviorTaskManager` (Módulos 04 e 06).
