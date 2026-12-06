# 02 — Efetores Musculares, Limites Suaves, Compensação de Gravidade e Sistema de Membros

Acima da simulação articulada de baixo nível (Módulo 01), existe a camada de **controle biomecânico**. Ela traduz intenções de alto nível (ex.: "dobre o joelho a 40° com rigidez média", "mantenha a coluna ereta contra a gravidade", "misture equilíbrio com apontar arma") em parâmetros estáveis para as juntas físicas.

---

## 1. Camada de Efetores Musculares (`Effector1DOF` e `Effector3DOF`)

Enquanto a junta física de baixo nível opera em limites simétricos `[-extent, +extent]` e valores brutos de torque, o **Efetor** fornece uma interface anatômica consistente (com faixas assimétricas `[min, max]`, inversão configurável de direção por eixo, amortecimento mínimo de segurança, lesão/fadiga e escalonamento).

### 1.1 Mapeamento de Espaço Anatômico $\leftrightarrow$ Espaço da Junta
Para cada eixo (`angle` em 1-DOF; `lean1`, `lean2`, `twist` em 3-DOF):
- Ponto médio anatômico: $\text{mid} = \frac{1}{2}(\text{min} + \text{max})$.
- Extensão simétrica: $\text{extent} = \frac{1}{2}(\text{max} - \text{min})$.
- **Anatômico $\to$ Bruto**: `raw = (val - mid) * (reverseMotor ? -1.0f : 1.0f)`.
- **Bruto $\to$ Anatômico**: `val = raw * (reverseMotor ? -1.0f : 1.0f) + mid`.

### 1.2 Parâmetros Musculares e Conversão Física
O controle de rigidez é expresso de forma intuitiva por frequência natural ($\omega_n$, chamada `stiffness`), razão de amortecimento ($\zeta$, chamada `dampingScale`, onde $1.0$ = criticamente amortecido) e um multiplicador de rigidez implícita (`muscleStiffness`):

$$\text{muscleStrength} = \text{stiffness}^2 \qquad (\omega_n^2)$$
$$\text{muscleDamping} = 2 \cdot \text{dampingScale} \cdot \text{stiffness} \qquad (2 \zeta \omega_n)$$

Para relaxar progressivamente o personagem (ex.: nocaute, morte ou queda livre):
```cpp
void EffectorBase::SetRelaxation(float mult) {
    m_MuscleStrength = std::clamp(m_DefaultStrength * mult * mult, 2.0f, 225.0f);
    m_MuscleDamping  = m_DefaultDamping * mult;
}
```

### 1.3 Pré-Passo do Efetor (`PreStep`)
Antes de cada passo físico, todo efetor executa 4 etapas de proteção e estabilização:
1. **Clamp dinâmico do alvo desejado** (evita que metas absurdas causem torques explosivos):
   - Em **1-DOF**: `desiredAngle` é limitado a $\text{mid} \pm 1.6 \cdot \text{extent}$.
   - Em **3-DOF**: calcula uma margem elástica inversamente proporcional à força muscular:
     $$\text{extendAmount} = 1.0 + \frac{20.0}{\text{muscleStrength} + 10^{-10}}$$
     Se o ponto normalizado $(\tilde{l}_1, \tilde{l}_2)$ sair da elipse de raio $\sqrt{\text{extendAmount}}$, é projetado de volta sobre sua borda; `twist` é limitado a $\text{mid}_T \pm \text{extent}_T \cdot \text{extendAmount}$.
2. **Modulação por lesão (`injuryAmount` $\in [0, 1]$)** e escalas globais:
   $$S = S_{\text{scale}} \cdot \text{muscleStrength}, \qquad D = D_{\text{scale}} \cdot \text{muscleDamping}$$
   $$\text{Se } \text{injury} > 0: \quad S \leftarrow \max\!\big(0.1,\; S (1 - \text{injury})^2\big), \quad D \leftarrow D (1 - \text{injury})$$
   $$D \leftarrow \max(D, \; D_{\min})$$
3. **Cálculo da rigidez implícita $\sigma$ e compensação do teto de torque** (conforme Módulo 01, Seção 7.3).
4. **Projeção Exata em Elipse (quando um comportamento precisa limitar ângulos estritamente dentro do cone 3-DOF)**:
   Quando $(l_1/A)^2 + (l_2/B)^2 > 1$, o ponto é refletido para o primeiro quadrante e projetado sobre a elipse $(A\cos\theta, B\sin\theta)$ usando iteração de Newton sem funções trigonométricas via substituição de meia-tangente $t = \tan(\theta/2) \in [0, 1]$ ($\cos\theta = \frac{1-t^2}{1+t^2}$, $\sin\theta = \frac{2t}{1+t^2}$), convergindo para tolerância $10^{-7}$ em poucas iterações.

### 1.4 Pós-Passo do Efetor (`PostStep`)
Se algum comportamento tiver afrouxado ou alterado limites de junta em tempo de execução, o pós-passo restaura os limites gradualmente na taxa de **$10\text{ rad/s}$** (evitando choques violentos de limite rígido) e invalida o cache de ângulos atuais.

---

## 2. Limites Suaves em Juntas 1-DOF (`SoftLimitController`)

Quando joelhos ou cotovelos ficam completamente relaxados ou sofrem impactos rápidos, bater contra o limite rígido em extensão total ($0^\circ$) produz um travamento mecânico artificial ("efeito boneco de madeira"). Quatro controladores de **limite suave** são acoplados a `ElbowLeft`, `ElbowRight`, `KneeLeft` e `KneeRight`.

### 2.1 Pré-Cálculo Geométrico
Para a junta entre pai $p$ e filho $c$:
$$m_{\text{comb}} = \frac{m_p m_c}{m_p + m_c}, \qquad r_{\text{arm}} = \frac{1}{2}\Big(\|p_c - p_{\text{joint}}\| + \|p_p - p_{\text{joint}}\|\Big)$$

O ângulo de início da zona suave é definido a partir do batente de extensão (`minAngle` com $d_{\text{app}} = +1$ para cotovelos; `maxAngle` com $d_{\text{app}} = -1$ para joelhos):
$$\theta_{\text{lim}} = \theta_{\text{from}} + d_{\text{app}} \cdot \min(\text{marginAngle},\; \theta_{\max} - \theta_{\min})$$

### 2.2 Cálculo do Torque por Frame
Executado ao final do `PreStep` (antes da física):
```cpp
void SoftLimitController::Tick(float comAngularSpeed) {
    if (!m_Enabled) return;

    float angle = m_Effector->GetActualAngle();
    float vel   = m_Effector->GetActualAngleVel();

    // Só atua quando o ângulo entra na zona suave (ultrapassa theta_lim na direção do batente)
    if ((angle - m_LimitAngle) * m_ApproachDir > 0.0f) return;

    float k = m_Stiffness;
    if (m_VelocityScaled) {
        float scale = std::clamp(comAngularSpeed, 0.0f, 4.0f) / 4.0f;
        k = std::max(m_Stiffness * scale, 3.0f);
    }

    float angAccel = -(k * k * (angle - m_LimitAngle) + 2.0f * k * m_Damping * vel);
    float torque   = m_CombinedMass * angAccel * m_ArmRadius;

    m_Effector->ApplyTorque(torque);
}
```

---

## 3. Compensação de Gravidade e Controle de Postura via ZMP (`PostureController`)

Sem compensação de gravidade, um controlador PD simples nas articulações faz o personagem "arriar" (erro em regime permanente proporcional ao peso dos segmentos acima da junta). Aumentar o ganho $k_p$ para evitar isso deixa o personagem duro e robótico.

A solução biomecânica é o **Controle de Postura com ZMP (Zero Moment Point)** executado no `PostStep`: ele calcula exatamente o torque gravitacional estático que cada junta precisa sustentar — levando em conta **quais membros estão apoiados no chão ou segurando objetos** — e injeta esse torque de *feedforward*, permitindo que os ganhos PD permaneçam orgânicos e responsivos.

### 3.1 Identificação de Cadeias Apoiadas (*Grounded Chains*)
A cada frame, o sistema identifica quais extremidades estão conectadas ao ambiente (por colisão detectada ou sobrescrita explícita de comportamentos como `DynamicBalancer` ou `Grab`):
- `leftFootConnected` $\implies$ marca `HipLeft`, `KneeLeft`, `AnkleLeft` como `isPartOfGroundedChain = true`.
- `rightFootConnected` $\implies$ marca `HipRight`, `KneeRight`, `AnkleRight`.
- `leftHandConnected` / `rightHandConnected` $\implies$ marca o braço correspondente **e** os segmentos da coluna (`Spine0..3`).

### 3.2 Polígono de Suporte e Gravidade Direcionada ao ZMP
1. A partir das matrizes dos pés conectados, constrói-se um quadrilátero de suporte (margem lateral $\pm 0{,}05\text{ m}$, margem longitudinal $\pm 0{,}15\text{ m}$).
2. O Centro de Massa global ($\text{CoM}$) é projetado no plano dos pés e, caso esteja fora do quadrilátero, é projetado sobre a aresta mais próxima, definindo o **ZMP**.
3. O vetor gravidade efetivo $\vec{g}_{\text{eff}}$ é projetado ao longo do eixo $\text{CoM} \to \text{ZMP}$:
   $$\hat{d}_{\text{ZMP}} = \text{normalize}(\text{ZMP} - \text{CoM}), \qquad \vec{g}_{\text{eff}} = (\vec{g} \cdot \hat{d}_{\text{ZMP}})\,\hat{d}_{\text{ZMP}}$$
   Isso evita que a compensação de gravidade tente "empurrar" o corpo de forma irreal quando ele já tombou para fora da base de apoio.

### 3.3 Acumulação Bidirecional de Massas e Momentos por Subárvore
A genialidade deste algoritmo está em inverter o fluxo de carga nos membros apoiados no chão:
- Para um braço suspenso no ar, o ombro sustenta o peso da subárvore **abaixo** dele (braço + antebraço + mão + arma segurada).
- Para uma perna apoiada no chão, o tornozelo e o joelho sustentam o peso de **todo o corpo acima** deles!

O algoritmo resolve isso em duas passagens lineares $O(N)$:
1. **Inicialização**: para cada segmento $i$, registra massa $m_i$, momento posicional $\vec{c}_i = p_i m_i$ e momento linear relativo ao piso $\vec{v}_i = (v_i - v_{\text{floor}}) m_i$. Soma-se a massa de objetos/armas acoplados nas mãos diretamente ao segmento correspondente.
2. **Passagem 1 (*Bottom-Up*, $i = N-2 \dots 0$)**: para cada efetor que **não** pertence a uma cadeia apoiada, soma `(m, c, v)` do filho no pai.
3. **Passagem 2 (*Top-Down*, $i = 0 \dots N-2$)**: para cada efetor que **pertence** a uma cadeia apoiada, soma `(m, c, v)` do **pai** no **filho** (descendo todo o peso do tronco e membros livres através das pernas de suporte até os pés!).

### 3.4 Cálculo do Torque de Oposição com Amortecimento Preditivo
Usando uma janela preditiva $\tau_d = 0{,}1\text{ s}$ (que adiciona amortecimento postural natural contra oscilações):

- **Cadeia Simples** (braços, coluna, perna no ar ou apoio unipodal):
  - Se `isPartOfGroundedChain`: a carga suportada está no `parent`; caso contrário, no `child`.
  - Prediz posições da junta e do CoM da subárvore em $t + \tau_d$:
    $$p_{\text{pred}} = p_{\text{joint}} + (v_{\text{joint}} - v_{\text{floor}})\tau_d, \qquad c_{\text{pred}} = \frac{\vec{c}_{\text{part}} + \vec{v}_{\text{part}}\tau_d}{m_{\text{part}}}$$
  - Torque necessário:
    $$\vec{\tau} = (p_{\text{pred}} - c_{\text{pred}}) \times (m_{\text{part}} \vec{g}_{\text{eff}})$$
- **Apoio Bipodal (ambos os pés no chão)**:
  - Para cada junta das pernas (`Hip`, `Knee`, `Ankle`), pareia com a junta simétrica da outra perna.
  - Calcula a média de massa e CoM entre as duas cadeias, projeta o CoM sobre a linha que liga as duas juntas e remove o componente de peso paralelo a essa linha (evitando que as duas pernas briguem lateralmente uma contra a outra), multiplicando o peso por $2$ para compensar a divisão de carga abaixo.
- **Divisão de Carga e Sinal**:
  - Se a junta pertence a uma cadeia apoiada, divide $\vec{\tau}$ pelo número total de membros conectados ($1 \dots 4$) e inverte o sinal (`-torque`).

### 3.5 Limitação e Proteção dos Tornozelos
Para cada efetor ativo com fator `opposeGravity` $> 0$:
$$\tau_{\text{lim}} = \text{muscleStrength} \cdot \text{clampLimit} \cdot \text{opposeGravity} \qquad (\text{padrão } \text{clampLimit} = 0{,}2)$$
- Em **3-DOF**: limita $\|\vec{\tau}\| \le \tau_{\text{lim}}$. Nos tornozelos, aplica uma assimetria crucial para realismo: limita o torque lateral positivo a $0{,}25\,\tau_{\text{lim}}$ (impedindo que o calcanhar levante artificialmente ao ser empurrado para trás) e o torque de rolagem longitudinal a $\pm 0{,}5\,\tau_{\text{lim}}$.
- Em **1-DOF**: projeta $\tau_{\text{axis}} = \text{clamp}(\vec{\tau} \cdot \hat{z}_{\text{axis}}, -\tau_{\text{lim}}, +\tau_{\text{lim}})$.

> **Valores típicos de `opposeGravity`**: tornozelos `2.0`, joelhos `2.0`, quadris e base da coluna `1.0`, coluna superior `1.0` a `2.0`, pescoço `1.0`, braços `0.5` a `1.0`.

---

## 4. Sistema de Membros (*Limb System*), Máscaras e Mistura por Prioridade

Em um sistema de física ativa, múltiplos comportamentos rodam simultaneamente (ex.: `DynamicBalancer` controlando pernas e pelve + `Shot` reagindo a um impacto no ombro + `PointArm` apontando uma arma + `HeadLook` olhando para a ameaça). Se todos escrevessem diretamente nos efetores, o último a rodar sobrescreveria os demais de forma brusca.

A arquitetura resolve isso com **filas de entrada por membro** (*Limb Input Queues*) e **composição ponderada por prioridade**.

### 4.1 Divisão Anatômica e Máscaras de Corpo (`BodyMask`)
O corpo é dividido em **5 membros lógicos** (`LimbType`):
1. `LeftArm`: Clavicle, Shoulder, Elbow, Wrist
2. `RightArm`: Clavicle, Shoulder, Elbow, Wrist
3. `LeftLeg`: Hip, Knee, Ankle
4. `RightLeg`: Hip, Knee, Ankle
5. `Spine`: Spine0, Spine1, Spine2, Spine3, LowerNeck, UpperNeck

Uma **máscara de bits de 32 bits (`BodyMask`)** indexa cada segmento (`1 << partIndex`). Um efetor $j$ pertence à máscara se seu **segmento filho** (`j + 1`) estiver com o bit ligado. Isso permite que um comportamento atue apenas na parte superior (`UpperBodyMask`), apenas num braço (`RightArmMask`), ou no corpo inteiro (`FullBodyMask`).

### 4.2 Tipos de `LimbInput` e Alocador de Arena por Frame
Todo comportamento submete comandos imutáveis do tipo `LimbInput` alocados em um **bump allocator linear por frame** (resetado no final do `PreStep`, zero fragmentação de heap):
- `kIK`: comando de cinemática inversa (alvo 3D, *swivel*, orientação do punho/pé, parâmetros de rigidez).
- `kArmPose` / `kLegPose` / `kSpinePose`: ângulos e ganhos diretos por efetor do membro.
- `kSetStiffness`: altera apenas rigidez/amortecimento/oposição à gravidade sem sobrescrever ângulos alvo.
- `kStopAll`: limpa/bloqueia entradas de menor prioridade.

Cada comportamento empurra um contexto (`BodyState`) contendo `(behaviorId, priority, subPriority, mask, blendWeight)`.
- A prioridade principal vem da hierarquia do comportamento.
- A `subPriority` ordena fases internas: `Activate = -10`, `Tick = 0`, `Deactivate = +10` (permitindo que `Tick` sobrescreva `Activate` no mesmo frame).

### 4.3 Algoritmo de Composição Top-Down ("Under Compositing")
No início do `PreStep`, cada um dos 5 membros processa sua fila (capacidade típica: 18 inputs por membro):

1. **Ordenação**: ordena os inputs em ordem **decrescente** de `(priority, subPriority)` (insertion sort é ideal para $n \le 18$).
2. **Avaliação preguiçosa de IK**: um input do tipo `kIK` só executa o solver de IK se os ângulos essenciais do membro ainda **não estiverem travados** (peso acumulado $< 1{,}0$) por um comportamento de maior prioridade! Isso economiza CPU quando um comportamento prioritário já dominou o braço/perna.
3. **Mistura por parâmetro individual**: cada parâmetro misturável (ex.: `DesiredLean1`, `DesiredLean2`, `DesiredTwist`, `MuscleStrength`, `MuscleDamping`, `MuscleStiffness`, `OpposeGravity`) tem seu próprio bit de travamento e peso acumulado $W \in [0, 1]$:

```cpp
// Composição "Under" (do mais prioritário para o menos prioritário)
inline void BlendParameter(
    float& accumValue,
    float& accumWeight,
    uint32_t& lockedFlags,
    uint32_t paramBit,
    float incomingValue,
    float incomingWeight)
{
    if (lockedFlags & paramBit) return; // Já 100% dominado por prioridade superior

    // O valor de maior prioridade mantém seu peso atual; o novo preenche o restante (1 - accumWeight)
    accumValue  = incomingValue * (1.0f - accumWeight) + accumValue * accumWeight;
    accumWeight = std::min(1.0f, accumWeight + incomingWeight);

    if (accumWeight >= 1.0f) {
        lockedFlags |= paramBit; // Travado: ignora prioridades menores
    }
}
```

4. **Saída antecipada**: se todos os parâmetros de todos os efetores do membro atingirem `lockedFlags == ALL_BITS`, o loop interrompe imediatamente.
5. **Escrita final no Efetor**:
   - Se $W = 1{,}0$: escreve `accumValue` diretamente no efetor.
   - Se $0 < W < 1{,}0$: interpola com o valor que já estava no efetor no frame anterior:
     $$v_{\text{out}} = W \cdot v_{\text{accum}} + (1 - W) \cdot v_{\text{prev}}$$
   - Se $W = 0$: mantém o efetor intocado.

---

## 5. Controle Dinâmico de Atrito (`FrictionHelper`)

Personagens físicos derrapam ou "emperram" facilmente se todos os ossos tiverem coeficiente de atrito constante. O `FrictionHelper` calcula por frame um multiplicador de atrito por segmento:
$$\mu_{\text{final}, i} = \mu_{\text{base}, i} \cdot s_{\text{pre}, i} \cdot s_{\text{post}, i} \cdot s_{\text{stepUp}, i}$$
- **Pé de apoio no balanceador**: atrito elevado (para empurrar o chão e recuperar equilíbrio sem deslizar).
- **Pé em movimento (swing) ou subindo degrau (`stepUp`)**: atrito reduzido próximo a zero para que a ponta do pé não enrosque em quinas/calçadas durante o passo.
- **Corpo rolando escada abaixo / caindo**: atrito reduzido no tronco para permitir rolamento natural em vez de parar abruptamente.

---

## 6. Ciclo Completo de um Frame de Simulação

A integração entre todas as camadas obedece estritamente à seguinte ordem em duas fases em torno do passo físico:

```mermaid
flowchart TD
    A["FASE 1 (Pre-Physics)"] --> A1["1. Aplicar Transforms da Animação (ITM)"]
    A1 --> A2["2. LimbManager / Body.Tick(): ordenar filas, rodar IK se destravado, misturar inputs"]
    A2 --> A3["3. Effector.PreStep(): clamp de alvos, lesão, rigidez implícita σ, limites de torque"]
    A3 --> A4["4. SoftLimitController.Tick(): torques suaves em cotovelos e joelhos"]
    A4 --> A5["5. Resetar arena de memória do LimbManager"]

    A5 --> B["PASSO FÍSICO ARTICULADO"]
    B --> B1["6. Aplicar gravidade nos links"]
    B1 --> B2["7. Forças de Coriolis (ABA 2-pass) e atualização de velocidades"]
    B2 --> B3["8. Motores Musculares PD: aceleração -> resposta articulada -> torque -> impulsos"]
    B3 --> B4["9. Solver LCP de Contatos e Limites Rígidos (impulsos incrementais preguiçosos)"]
    B4 --> B5["10. Integrar posições, JoinBack conservativo e recalcular inércias (ABA)"]

    B5 --> C["FASE 2 (Post-Physics — torques acumulados/diferidos)"]
    C --> C1["11. Propagar velocidades, calcular CoM e velocidade do CoM"]
    C1 --> C2["12. BehaviorTaskManager.Tick(): rodar comportamentos ativos e enfileirar LimbInputs"]
    C2 --> C3["13. Effector.PostStep(): restaurar limites a 10 rad/s"]
    C3 --> C4["14. Compensação de deslizamento de pé + ZMP PostureControl (gravidade)"]
    C4 --> C5["15. FrictionHelper + forças auxiliares (step-up / upright)"]
    C5 --> C6["16. Descarregar todos os impulsos acumulados (folhas -> raiz)"]
```

> **Detalhe crucial de arquitetura**: Durante a **Fase 2**, os comportamentos e o `PostureController` não aplicam forças instantaneamente a cada chamada — todas as forças e torques são **acumulados** e descarregados em lote ao final (passo 16), das folhas para a raiz, evitando distorções por ordem de execução entre comportamentos no mesmo frame.
