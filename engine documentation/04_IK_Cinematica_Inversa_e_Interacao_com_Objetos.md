# 04 — Cinemática Inversa (IK) Analítica e Sistema de Agarre de Objetos

Este módulo explica do zero como um motor de *Active Ragdoll* calcula ângulos articulares em tempo real para levar mãos, pés e cabeça a alvos no espaço 3D — e como o sistema de **Agarre de Objetos (`Grab`)** detecta superfícies/bordas no mundo, posiciona a palma da mão, aplica forças magnéticas de atração (*sticky hands*), cria restrições físicas quebráveis e coordena todo o corpo ao se pendurar ou puxar.

---

## 1. Cinemática Inversa Analítica de 2 Ossos (`TwoBoneIK`)

Em um sistema de física ativa, a IK **não teleporta ossos** — ela calcula os **ângulos alvo** (`desiredLean1`, `desiredLean2`, `desiredTwist`, `desiredAngle`) que serão enviados aos efetores musculares (Módulo 02). Como o corpo está se movendo fisicamente e os músculos têm atraso de resposta PD, uma IK ingênua falha em movimento. Por isso, o pipeline possui **4 estágios de condicionamento do alvo** antes da trigonometria analítica.

### 1.1 Convenção Geométrica de Referência
Para um membro de 2 ossos (Braço: Ombro 3-DOF $\to$ Cotovelo 1-DOF $\to$ Mão; Perna: Quadril 3-DOF $\to$ Joelho 1-DOF $\to$ Pé):
- Pré-calcula-se na inicialização a matriz local da dobradiça no espaço do segmento superior (`hingeInUpper`):
  $$M_{\text{hingeLocal}} = M_{\text{1dof,parent}} \cdot M_{\text{3dof,child}}^T$$
  onde $M_{\text{hingeLocal}}.d$ é o vetor do ombro até o cotovelo e $M_{\text{hingeLocal}}.c$ é o eixo da dobradiça $\hat{h}$.
- Sinais anatômicos por membro:
  | Membro | `direction` (simetria L/R) | `hingeDirection` (sentido de flexão) | Segmento Raiz | Extremidade |
  | :--- | :---: | :---: | :--- | :--- |
  | Braço Esquerdo | $+1$ | $+1$ | Clavícula Esq. | Mão Esq. |
  | Braço Direito | $-1$ | $+1$ | Clavícula Dir. | Mão Dir. |
  | Perna Esquerda | $+1$ | $-1$ | Pelve | Pé Esq. |
  | Perna Direita | $-1$ | $-1$ | Pelve | Pé Dir. |

### 1.2 Estágios de Condicionamento do Alvo (Pré-Solve)

#### Estágio A: Compensação de Arrasto Dinâmico (`DragReduction`)
Um músculo PD com ganho $k$ e amortecimento $d$ apresenta atraso efetivo proporcional a $\Delta t_{\text{DR}} = \frac{d}{k + 0.1} \cdot \text{dragReduction}$. Quando o tronco está girando ou caindo rápido, a mão fica "para trás" do alvo.
Para compensar preditivamente:
1. Compensação angular em torno do pivô do ombro/quadril $p_3$:
   $$\vec{r} = p_{\text{target}} - p_3, \qquad \vec{v}_1 = (\vec{r} \times \omega_{\text{root}}) \cdot \Delta t_{\text{DR}}$$
   Reprojetamos $\vec{v}_1$ para preservar o raio $\|\vec{r}\|$ (evitando que a compensação tangencial empurre o alvo para fora do alcance):
   $$\vec{r}' = \vec{r} + \vec{v}_1, \qquad \vec{v}_1 \leftarrow \vec{v}_1 + \frac{\vec{r}'}{\|\vec{r}'\|}\big(\|\vec{r}\| - \|\vec{r}'\|\big)$$
2. Compensação linear:
   $$\vec{v}_2 = (v_{\text{root}} - v_{\text{target}}) \cdot \Delta t_{\text{DR}}, \qquad p_{\text{stab}} = p_{\text{target}} + (\vec{v}_1 - \vec{v}_2)$$
3. Distância mínima frontal: garante que $(p_{\text{stab}} - p_3) \cdot \hat{d} \ge 0{,}1\text{ m}$.

#### Estágio B: Auto-Evitação de Torso (*Self-Avoidance*)
Quando a mão esquerda precisa alcançar um ponto à direita do corpo, o caminho linear atravessaria o tórax. O cilindro do tronco é modelado ao longo do eixo $\hat{u} = \text{normalize}(p_{\text{chest}} - p_{\text{pelvis}})$ com raio $R$:
- Projeta-se a mão atual e o alvo no plano horizontal ortogonal a $\hat{u}$.
- Calcula-se um alvo intermediário em **coordenadas polares tangentes** ao cilindro:
  $$p_{\text{polar}} = c + \hat{c}(r_t - r_c) + c_\perp (\phi_t - \phi_c)$$
- Compara-se a distância mínima ao eixo da coluna no caminho linear ($d_{\text{lin}}$) versus o caminho polar ($d_{\text{pol}}$) e mistura-se com $W = \text{clamp}\big(\frac{R - d_{\text{lin}}}{d_{\text{pol}} - d_{\text{lin}}}, 0, 1\big)$, fazendo o braço contornar o peito organicamente.

#### Estágio C: Linearização de Trajetória (*Advanced IK — Straightness & Speed Limit*)
Em IK puramente angular, mover a mão de A até B gera um arco curvo. Para fazer a mão viajar em **linha reta** no espaço cartesiano com limite de velocidade $v_{\max}$:
1. Limita o deslocamento a partir da posição atual da mão $p_{\text{end}}$:
   $$e_{\max} = v_{\max} \cdot \frac{d}{k}, \qquad \Delta p = p_{\text{target}} - p_{\text{end}}, \qquad L = \min(\|\Delta p\|, e_{\max}) + 10^{-4}$$
2. Calcula um fator adaptativo de retidão $s \in [0, 1)$ (reduzido perto de $0{,}1\text{ m}$ para evitar tremor) e aproxima o alvo para $p'_{\text{target}} = p_{\text{end}} + \widehat{\Delta p} \cdot L \cdot (1 - s)$.
3. Resolve a IK para esse pequeno passo (aproximando o Jacobiano localmente) e **extrapola** os ângulos resultantes de volta pelo fator $\beta = \frac{1}{1.0001 - s} \ge 1$:
   $$\theta_{\text{final}} = \theta_{\text{atual}}(1 - \beta) + \theta_{\text{IK}} \cdot \beta$$

#### Estágio D: Clamp de Alcance Máximo
Se `maxReachDistance > 0`, limita $\|p_{\text{target}} - p_3\| \le \text{maxReachDistance}$.

---

### 1.3 Resolução Analítica dos 2 Ossos (Passo a Passo)

1. **Comprimentos exatos e ângulo de repouso (`extraAngle`)**:
   Converte o vetor da dobradiça até a mão/pé para o espaço do segmento superior com dobradiça zerada: $\vec{v}_{\text{lower}} = R_{\text{hingeLocal}} \cdot (M_{\text{1dof,child}}^{-1} \cdot p_{\text{end}})$.
   $$L_u = \|M_{\text{hingeLocal}}.d\|, \qquad L_l = \|\vec{v}_{\text{lower}}\|$$
   Como os ossos humanos não são perfeitamente colineares no zero da junta, calcula-se o desvio angular de repouso em torno do eixo $\hat{h}$:
   $$\theta_{\text{extra}} = \arcsin\!\left(\frac{\hat{h} \cdot (\vec{v}_{\text{lower}} \times M_{\text{hingeLocal}}.d)}{L_u L_l}\right)$$

2. **Lei dos Cossenos para a Dobradiça (Cotovelo / Joelho)**:
   Transforma o alvo para o espaço pai da junta 3-DOF: $p_{\text{local}} = M_{\text{3dof,parent}}^{-1} \cdot p_{\text{target}}$, com $L_t = \|p_{\text{local}}\|$.
   $$\cos\alpha = \text{clamp}\!\left(\frac{L_l^2 + L_u^2 - L_t^2}{2 L_u L_l},\; -1,\; 1\right)$$
   $$\theta_{\text{1dof}} = \theta_{\text{extra}} + \text{hingeDirection} \cdot \big(\pi - \arccos(\cos\alpha)\big)$$
   *(Se $L_t > L_u + L_l$, `cos(alpha)` satura em $-1$, gerando $\pi - \pi = 0$ de flexão — extensão máxima segura sem NaN).*

3. **Vetor do Membro Dobrado (Corda $\vec{e}_0$)**:
   Rotaciona $\vec{v}_{\text{lower}}$ por $\theta_{\text{1dof}}$ em torno de $\hat{h}$:
   $$\vec{e}_0 = \text{QuatFromAxisAngle}(\hat{h}, \theta_{\text{1dof}}) \cdot \vec{v}_{\text{lower}} + M_{\text{hingeLocal}}.d$$

4. **Orientação 3-DOF (Ângulo *Swivel* ou *Pole Vector*)**:
   - **Modo *Swivel* (torção explícita $\tau_{\text{swivel}}$)**:
     1. Aplica a rotação de *swivel* em torno da corda $\hat{e}_0$: $q_{\text{swivel}} = \text{QuatFromAxisAngle}(\hat{e}_0,\; \text{direction} \cdot \tau_{\text{swivel}})$.
     2. Menor arco de $\vec{e}_0$ até $p_{\text{local}}$: $q_{\text{swing}} = \text{QuatFromVectors}(\vec{e}_0, p_{\text{local}})$.
     3. Compõe $q_{\text{3dof}} = q_{\text{swing}} \cdot q_{\text{swivel}}$ e decompõe em `(lean1, lean2, twist)` (Módulo 01, Seção 7.2).
   - **Modo *Pole Vector* (plano desejado para o cotovelo/joelho)**:
     1. Calcula $q_1 = \text{QuatFromVectors}(\vec{e}_0, p_{\text{local}})$.
     2. Projeta o `poleVector` desejado e o eixo lateral atual do membro ($M(q_1).x$) no plano perpendicular a $p_{\text{local}}$, obtendo $\hat{p}_\perp$ e $\hat{e}_\perp$.
     3. Calcula a rotação de alinhamento $q_2 = \text{QuatFromVectors}(\hat{e}_\perp, \hat{p}_\perp)$ e compõe $q_{\text{3dof}} = q_2 \cdot q_1$.

5. **Compensação de Limite Elíptico do Ombro/Quadril**:
   Se a solução $(l_1, l_2)$ extrapolar o cone elíptico do ombro/quadril:
   $$m = \left(\frac{l_1}{E_{l1}}\right)^2 + \left(\frac{l_2}{E_{l2}}\right)^2 > 1$$
   flexiona-se levemente o cotovelo/joelho como compensação visual:
   $$\theta_{\text{1dof}} \mathrel{+}= \text{clamp}\!\left(\text{hingeDirection} \cdot \sqrt{l_1^2 + l_2^2}\left(1 - \frac{1}{\sqrt{m}}\right),\; -0{,}5,\; 0{,}5\right)$$

```cpp
struct TwoBoneIKResult {
    float lean1, lean2, twist; // Junta 3-DOF (Ombro / Quadril)
    float hingeAngle;          // Junta 1-DOF (Cotovelo / Joelho)
    bool  valid;
};

TwoBoneIKResult SolveTwoBoneIK(
    const Mat34& parent3DofWorld,
    const Mat34& hingeInUpper,
    const Vec3&  lowerVecInZeroHinge,
    const Vec3&  targetWorld,
    float        direction,       // +1 esq, -1 dir
    float        hingeDirection,  // +1 braço, -1 perna
    float        swivelTwist,
    const Vec3*  optionalPoleLocal,
    float        extentLean1,
    float        extentLean2)
{
    TwoBoneIKResult out{};
    Vec3 upperVec = hingeInUpper.d;
    Vec3 hingeAxis = hingeInUpper.c;
    float Lu = Length(upperVec);
    float Ll = Length(lowerVecInZeroHinge);

    // 1. Ângulo de repouso (não-colinearidade anatômica)
    float sinExtra = Dot(hingeAxis, Cross(lowerVecInZeroHinge, upperVec)) / (Lu * Ll);
    float extraAngle = asinf(std::clamp(sinExtra, -1.0f, 1.0f));

    // 2. Alvo no espaço do pai da junta 3-DOF
    Vec3 pLocal = parent3DofWorld.UnTransform(targetWorld);
    float Lt = Length(pLocal);
    if (Lt < 1e-5f) { out.valid = false; return out; }

    Vec3 pClamped = (Lt > Lu + Ll) ? (pLocal * ((Lu + Ll) / Lt)) : pLocal;

    // 3. Lei dos Cossenos para dobradiça
    float cosAlpha = std::clamp((Ll*Ll + Lu*Lu - Lt*Lt) / (2.0f * Lu * Ll), -1.0f, 1.0f);
    float hingeAngle = extraAngle + hingeDirection * (PI - acosf(cosAlpha));

    // 4. Posição prevista da extremidade no frame zerado da 3-DOF
    Quat qHinge = QuatFromAxisAngle(hingeAxis, hingeAngle);
    Vec3 e0 = qHinge.Rotate(lowerVecInZeroHinge) + upperVec;

    // 5. Rotação 3-DOF (Swivel ou Pole Vector)
    Quat q3dof;
    if (!optionalPoleLocal) {
        Quat qSwivel = QuatFromAxisAngle(Normalize(e0), direction * swivelTwist);
        Quat qSwing  = QuatFromVectors(e0, pClamped);
        q3dof = qSwing * qSwivel;
    } else {
        Quat qSwing = QuatFromVectors(e0, pClamped);
        Vec3 curAxisX = qSwing.Rotate({1, 0, 0});
        Vec3 pDir = Normalize(pClamped);
        Vec3 ePerp = Normalize(curAxisX - pDir * Dot(curAxisX, pDir));
        Vec3 pPerp = Normalize(*optionalPoleLocal - pDir * Dot(*optionalPoleLocal, pDir));
        Quat qTwistPole = QuatFromVectors(ePerp, pPerp);
        q3dof = qTwistPole * qSwing;
    }

    // 6. Decomposição Swing-Twist e compensação de cone elíptico
    Vec3 l1l2tw = QuatToLeanAndTwist(q3dof);
    float m = (l1l2tw.x / extentLean1) * (l1l2tw.x / extentLean1)
            + (l1l2tw.y / extentLean2) * (l1l2tw.y / extentLean2);
    if (m > 1.0f) {
        float r = sqrtf(l1l2tw.x * l1l2tw.x + l1l2tw.y * l1l2tw.y);
        hingeAngle += std::clamp(hingeDirection * r * (1.0f - 1.0f / sqrtf(m)), -0.5f, 0.5f);
    }

    out.lean1      = l1l2tw.x;
    out.lean2      = direction * l1l2tw.y;
    out.twist      = direction * l1l2tw.z;
    out.hingeAngle = hingeAngle;
    out.valid      = true;
    return out;
}
```

---

## 2. Clavícula, Punho (`WristIK`) e Olhar (`HeadLook`)

### 2.1 Coordenação Clavícula–Ombro (*Clavicle Matching*)
Mover o braço acima da cabeça ou para a frente sem mover a clavícula quebra o realismo anatômico e estoura o cone do ombro. Após `SolveTwoBoneIK`, distribui-se o ângulo entre clavícula e ombro em um de 3 modos:
1. **Espelhamento proporcional**: `clavLean_i = shldLean_i * (clavLimit_i / shldLimit_i)`.
2. **Distribuição conjunta (*Better Match*)**: soma o ângulo atual da clavícula com o desejado do ombro ($T_i = \text{clavAtual}_i + \text{shldDes}_i$) e reparte proporcionalmente aos limites de cada junta para que ambas cheguem ao limite simultaneamente:
   $$\text{clav}_{i} = T_i \frac{\text{clavLim}_i}{\text{clavLim}_i + \text{shldLim}_i}, \qquad \text{shld}_{i} = T_i \frac{\text{shldLim}_i}{\text{clavLim}_i + \text{shldLim}_i}$$
3. **Transbordo para torção (*Using Twist*)**: usado em quedas (`CatchFall`), onde o excesso de `lean1` do ombro além do limite é transferido como torção (`desiredTwist = -excess`) na clavícula.

### 2.2 Orientação da Palma da Mão (`WristIK`)
Para encostar a palma contra uma parede ou borda com normal $\hat{n}$:
1. Prediz a posição futura do cotovelo $p_{\text{elbow}}$ aplicando cinemática direta (`FK`) com os ângulos desejados do ombro.
2. Constrói a base ortonormal virtual do antebraço:
   $$\vec{s} = p_{\text{shoulder}} - p_{\text{elbow}}, \qquad \vec{w} = p_{\text{target}} - p_{\text{elbow}}$$
   $$\hat{y} = \text{direction} \cdot \text{normalize}(\vec{w} \times \vec{s}), \quad \hat{z} = \text{normalize}(\vec{w}), \quad \hat{x} = \hat{y} \times \hat{z}$$
   *(Se o braço estiver quase reto, $\|\vec{w} \times \vec{s}\| \le 0{,}05$, usa a matriz física atual do punho como fallback.)*
3. Projeta $\hat{n}$ nessa base: $d_x = \hat{x}\cdot\hat{n}$, $d_y = -\hat{y}\cdot\hat{n}$, $d_z = \hat{z}\cdot\hat{n}$, $r_{xy} = \sqrt{d_x^2 + d_y^2} + \epsilon$.
4. Calcula torção com atenuação próxima à singularidade (quando antebraço fica paralelo à normal):
   $$\text{lim} = \text{twistLimit} \cdot r_{xy} \quad (\text{padrão } 2{,}4\text{ rad}), \qquad \tau_{\text{wrist}} = \text{clamp}\!\left(\text{atan2}\!\left(\frac{d_x}{r_{xy}}, \frac{d_y}{r_{xy}}\right), -\text{lim}, +\text{lim}\right)$$
5. Rotaciona a base XY por $\tau_{\text{wrist}}$ ($\vec{v}_{xy} = \sin\tau_{\text{wrist}}\hat{x} - \cos\tau_{\text{wrist}}\hat{y}$), calcula $\theta_{\text{lean}} = \text{atan2}(d_z,\; \vec{v}_{xy} \cdot \hat{n})$ e grava:
   $$\text{wrist.twist} = \tau_{\text{wrist}}, \qquad \text{wrist.lean1} = -\theta_{\text{lean}}\sin\tau_{\text{wrist}}, \qquad \text{wrist.lean2} = \theta_{\text{lean}}\cos\tau_{\text{wrist}}$$

### 2.3 IK de Cabeça e Pescoço (`HeadLook`)
1. Parte da matriz do peito (`Spine3`), corrigindo o pitch anatômico de repouso ($\approx -13{,}65^\circ$) e elevando a origem virtual para a altura da cabeça.
2. Aplica compensação preditiva de velocidade $\Delta t_N = d_N / k_N$ sobre o alvo.
3. Verifica o cone de visão (base $60^\circ$, expandindo para $90^\circ$ acima/abaixo).
4. Mantém a linha dos olhos horizontal (quando o tronco está a menos de $60^\circ$ da vertical) usando $\hat{r}_{\text{des}} = \text{normalize}(\hat{g}_{\text{up}} \times \hat{b}_{\text{des}})$.
5. Aplica **histerese de sinal ($\pm 0{,}3$)** para alvos atrás do personagem (evita que a cabeça fique oscilando entre olhar pela esquerda e pela direita).
6. Distribui a rotação proporcionalmente aos limites entre `LowerNeck` e `UpperNeck`; se a torção total ultrapassar $1{,}2 \times (\text{lim}_{\text{LN}} + \text{lim}_{\text{UN}})$, o excesso transborda para a coluna (**65% em `Spine3` e 35% em `Spine2`**).

---

## 3. Como o Sistema de Agarre de Objetos (`Grab`) Funciona do Zero

O agarre físico realista exige duas camadas trabalhando em conjunto:
1. **Camada de Sondagem do Mundo (*Grab Prober*)**: descobre pontos, arestas ou superfícies agarráveis ao redor do personagem.
2. **Camada de Comportamento de Agarre (`GrabBehavior`)**: conduz os braços via IK, orienta a palma, aplica atração magnética (*sticky hands*), cria a restrição física rígida (*spherical/distance constraint*) no contato, gerencia força de ruptura, *pull-up* e soltura.

```mermaid
flowchart LR
    P["Sondagem do Mundo\n(Esfera 0.6m / 4 Cápsulas)"] --> E["Avaliação de Alcance\n(Dist. Preditiva + Cone Frontal)"]
    E --> G["Geometria do Alvo\n(Ponto, Linha ou Borda de Quad)"]
    G --> IK["IK do Braço + WristIK\n+ Elevação de Palma (Lift)"]
    IK --> Z1{"Dist. Palma < 0.75m?"}
    Z1 -- Sim --> SH["Zona 1: Sticky Hands\n(Impulso Magnético PD)"]
    SH --> Z2{"Dist. Palma < 0.25m?"}
    Z2 -- Sim --> HC["Zona 2: Criar Restrição\nFísica (Spherical Constraint)"]
    HC --> HOLD["Manutenção: Pull-Up,\nTorque de Palma, Checar Ruptura"]
```

### 3.1 Sondagem do Mundo (Detecção de Pontos e Bordas)
Dois padrões de sondagem cobrem a maioria dos cenários:
- **Sondagem Automática por Esfera** (quando o personagem está em equilíbrio sofrendo empurrão com $\|v_{\text{root}} + v_{\text{chest}}\| > 0{,}3\text{ m/s}$, ou caindo com $> 0{,}5\text{ m/s}$):
  - Dispara um teste de esfera de raio **$0{,}6\text{ m}$** posicionado **$0{,}3\text{ m}$ à frente do peito**.
  - Filtra colisores válidos (cenário, veículos com velocidade relativa $\le 12\text{ m/s}$, objetos físicos soltos; ignora portas soltas e o próprio ragdoll).
  - Converte o ponto e normal de impacto para o **espaço local do objeto atingido** (para que o ponto acompanhe veículos ou objetos móveis!).
  - Decide a mão pelo produto escalar com o eixo lateral do personagem: direita se $> 0$, esquerda se $\le 0$.
- **Sondagem Multi-Ponto (Tropeço / Queda contra Paredes)**:
  - Dispara **4 cápsulas** (raio $0{,}30\text{ m}$, alcance $0{,}35\text{ m} \to 1{,}35\text{ m}$ à frente da pelve): esquerda/direita ($\pm 0{,}30\text{ m}$) em duas alturas ($0{,}65\text{ m}$ e $1{,}25\text{ m}$ acima do pé).
  - Objetos dinâmicos são resondados a cada ~10 frames.

### 3.2 Avaliação de Alcance e Seleção de Geometria
1. **Distância percebida compensada pela velocidade** (antecipa a chegada em um objeto enquanto cai):
   $$d_{\text{percebida}} = \|\vec{d}\| - \text{clamp}\!\big(0{,}45 \cdot (\hat{d} \cdot v_{\text{COM}}),\; 0,\; \|\vec{d}\|\big)$$
   Ativa quando $d_{\text{percebida}} < 1{,}0\text{ m}$ e só desativa acima de $1{,}2\text{ m}$ (**histerese de $0{,}2\text{ m}$**).
2. **Cone de alcance frontal** (no frame local do peito):
   $$\phi = \text{atan2}(p_y, -p_z), \qquad |\phi| < \text{reachAngle} \;(2{,}8\text{ rad})$$
   Desativa o braço do lado oposto se o alvo cruzar além da margem `oneSideReachAngle` ($1{,}4\text{ rad}$), evitando que o braço torça por trás das costas.
3. **Projeção em Geometria**:
   - **Linha (corrimão / borda de carro)**: projeta o ombro no segmento $[p_0, p_1]$. Se as duas mãos ficarem a menos de **$0{,}15\text{ m}$**, afasta o alvo da mão ainda não presa ao longo da linha.
   - **Superfície (quad de 4 pontos)**: projeta o ombro no plano e encontra o ponto mais próximo nas 4 arestas. Se estiver fora do quad **ou** a menos de **$0{,}8\text{ m}$** de uma borda, encaixa o alvo exatamente na **aresta** (para os dedos agarrarem a quina/parapeito em vez do meio liso da parede).

### 3.3 Condução da Mão: Elevação, `Sticky Hands` e Criação da Restrição
1. **Elevação de Palma (`LiftBadHand`)**: Se a mão estiver atrás da superfície ($(p_{\text{alvo}} - p_{\text{mão}})\cdot \hat{n} < 0$) ou mal orientada, desloca o alvo IK temporariamente até $0{,}2\text{ m}$ para fora ao longo de $\hat{n}$, fazendo a mão passar *por cima* da borda em vez de enroscar por baixo.
2. **Desativação temporária de colisão da mão**: Quando a mão chega a menos de 1 comprimento de antebraço do ponto de agarre, desliga-se a colisão da mão para que ela não quique na superfície antes de travar a restrição.
3. **Ponto da Palma**: Todos os testes de distância usam um ponto deslocado $4\text{ cm}$ para a palma:
   $$p_{\text{palm}} = p_{\text{hand}} + 0{,}04 \cdot \text{direction} \cdot M_{\text{hand}}.a, \qquad d = \|p_{\text{target}} - p_{\text{palm}}\|$$
4. **Zona 1 — Atração Magnética (*Sticky Hands*, $d < 3 T = 0{,}75\text{ m}$)**:
   Enquanto ainda não há restrição rígida, um impulso PD suave puxa a palma exatamente para o ponto de agarre (e aplica reação igual e oposta no objeto alvo se for dinâmico):
   $$k = \text{clamp}\!\left(\frac{3T - d}{2T},\; 0,\; 1\right) \cdot \text{stickyStrength}, \qquad \zeta = 0{,}1$$
   $$\vec{J} = k^2 (p_{\text{target}} - p_{\text{palm}}) + 2 k \zeta (v_{\text{target}} - v_{\text{hand}})$$
5. **Zona 2 — Criação da Restrição Física ($d < T = 0{,}25\text{ m}$)**:
   Cria uma **restrição esférica (ball-socket) ou de distância mínima ($0{,}001\text{ m}$)** conectando `HandPart` (na posição local da palma) ao objeto alvo (ou ao mundo estático se `targetInstance == null`).
   - **Aperto gradual**: a cada frame já preso, a separação permitida da restrição é reduzida em $0{,}6 \cdot \Delta t$ até colar em $0{,}001\text{ m}$ (evita "puxão" explosivo no frame do travamento).
   - **Força de ruptura (`grabStrength`)**: configura o limite de impulso quebrável na restrição. Se o solver reportar `constraint->IsBroken()`, a restrição é liberada e entra um **cooldown de 1,0 segundo** antes de tentar agarrar novamente com aquela mão.

### 3.4 Manutenção, `Pull-Up`, Prevenção de Braços Cruzados e Soltura
Uma vez presa a restrição:
- **Alinhamento suave de palma e quebra por torção excessiva**:
  Calcula o erro angular $\theta_{\text{err}} = \arccos(\hat{h}_{\text{palm}} \cdot \hat{n})$ e aplica um torque corretivo proporcional a $\theta_{\text{err}}$. Se $\theta_{\text{err}} > \text{maxWristAngle}$ (braço torcido demais), solta a restrição imediatamente.
- **Força de *Pull-Up* (puxar o próprio corpo)**:
  Rampa a rigidez do braço ao longo de `pullUpTime`:
  $$S_{\text{pull}} = \text{clamp}\!\left(5{,}0 + \frac{9{,}0 \cdot \text{pullUpStrength}}{\text{pullUpTime} + 0{,}01}\cdot t_{\text{hold}},\; 5{,}0,\; 9{,}0\cdot\text{pullUpStrength}\right)$$
  Trava o punho com rigidez alta e dobra cotovelo (`3.0 * pullUpStrength`) e ombro (`0.7 * pullAmount`) enquanto relaxa a coluna inferior (`stiffness = 4.0`) para o corpo balançar com peso realista quando as pernas saem do chão.
- **Detecção de Mãos Cruzadas**: compara o vetor entre os alvos (`rightTarget - leftTarget`) com o vetor entre cotovelos (horizontal) e mãos (vertical). Se o produto escalar inverter, impede travar a segunda mão — ou solta aleatoriamente uma delas se ambas já estiverem presas.
- **Coordenação de Corpo Inteiro**:
  - `HeadLook` olha para o ponto de agarre durante os primeiros `1,6 s`.
  - `SpineTwist` gira a coluna em direção ao alvo (ponderado pela verticalidade do tronco).
  - `DynamicBalancer` recebe direção de giro customizada voltada para o objeto agarrado.
- **Condições de Soltura**: tempo máximo (`grabHoldMaxTimer`), ruptura física da restrição, velocidade relativa do veículo $> 12\text{ m/s}$, erro angular de punho excedido, ou sinal explícito de aborto do jogo.

```cpp
// Núcleo de atração magnética (Sticky Hands) + criação e aperto da restrição física
void UpdateHandGrabConstraint(
    BodyPart& hand,
    PhysicsBody* targetBody,
    const Vec3& targetWorldPos,
    const Vec3& targetWorldVel,
    float direction,
    float stickyStrength,
    float breakForce,
    float dt,
    ConstraintHandle& outConstraint)
{
    constexpr float kThreshold = 0.25f;
    Vec3 palmPos = hand.GetPosition() + hand.GetMatrix().a * (0.04f * direction);
    Vec3 toTarget = targetWorldPos - palmPos;
    float dist = Length(toTarget);

    if (!outConstraint.IsValid()) {
        // Zona 1: Impulso magnético PD (atrai a palma suavemente quando perto)
        if (dist < 3.0f * kThreshold && stickyStrength > 0.0f) {
            float k = std::clamp((3.0f * kThreshold - dist) / (2.0f * kThreshold), 0.0f, 1.0f) * stickyStrength;
            constexpr float zeta = 0.1f;
            Vec3 impulse = toTarget * (k * k) + (targetWorldVel - hand.GetVelocity()) * (2.0f * k * zeta);
            if (dt < 1.0f / 60.0f) impulse = impulse * (dt * 60.0f);
            hand.ApplyImpulse(impulse, palmPos);
            if (targetBody && targetBody->IsDynamic()) {
                targetBody->ApplyImpulse(-impulse, targetWorldPos);
            }
        }

        // Zona 2: Criação da restrição esférica ao atingir limiar de contato
        if (dist < kThreshold) {
            outConstraint = PhysicsWorld::CreateSphericalConstraint(
                &hand, palmPos,
                targetBody, targetWorldPos,
                /*initialSeparation=*/std::max(dist, 0.001f),
                /*breakable=*/(breakForce > 0.0f),
                /*breakImpulse=*/breakForce
            );
        }
    } else {
        // Zona 3: Reduz progressivamente a folga até colar a palma no ponto
        if (outConstraint.IsBroken()) {
            PhysicsWorld::ReleaseConstraint(outConstraint);
            return;
        }
        outConstraint.ReduceAllowedSeparation(0.6f * dt, /*minSep=*/0.001f);
    }
}
```
