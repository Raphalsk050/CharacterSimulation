# 03 — Equilíbrio Dinâmico Bípede (*Dynamic Balancer*)

O **Dynamic Balancer** é o coração de um sistema de *Active Ragdoll* (Euphoria). Ele permite que um personagem totalmente simulado por física reaja a empurrões, colisões, pisos inclinados, superfícies em movimento e impactos balísticos **dando passos procedurais** para reposicionar os pés sob o Centro de Massa (CoM) e recuperando o equilíbrio — ou falhando organicamente em direção a uma queda.

---

## 1. Arquitetura em 4 Pacotes de Dados e Pipeline de 3 Fases

Para permitir paralelização (execução dos cálculos matemáticos em *worker threads* isoladas sem tocar na cena física), todo o estado do balanceador é particionado em **4 structs alinhadas a 16 bytes**:

1. **`BalanceReadOnlyPacket`**: configurações e ambiente do frame (`gUpReal`, `gUp` inclinado, resultados de raycast de terreno sob os pés, zonas de exclusão de obstáculos/paredes/veículos, comprimento de perna $L_{\text{full}}$, largura de quadril, `balanceTime`, `stepHeight`, `legStraightness`).
2. **`BalanceBodyPacket`**: snapshot cinemático do corpo no frame (`COM`, `COMvel`, `COMvelRelative`, `COMrotvel`, `COMTM`, `floorVelocity`, `floorAcceleration`, matrizes/velocidades/ângulos de pelve, coxas, canelas, pés, quadris, joelhos, tornozelos e base da coluna `Spine0`).
3. **`FootStatePacket`** (persistente entre frames): posições alvo dos pés (`leftFootPos`, `rightFootPos`), `centreOfFeet`, ponto inicial do passo (`stepFootStart`), contador de passos (`numOfSteps`), estado do passo (`kNotStepping`, `kLeftStep`, `kRightStep`), flags de contato e suporte (`leftFootBalance`, `rightFootBalance`, `leftGround`, `achievedGoal`, `isInsideSupport`).
4. **`PelvisStatePacket`** (persistente entre frames): `pelvisSway`, `customTurnDir`, `hipPitch/Roll/Yaw`, acumuladores integrais PID (`totalForwards`, `totalRight`), torção dos quadris (`twistLeft`, `twistRight`), `waistHeight`, e saídas `hipRollCalc` e `ankleLean`.

### Execução Cooperativa em 3 Fases no Mesmo Frame
```mermaid
flowchart LR
    P1["Fase 1 (Prep & Raycasts)\n• Calibrar rigidez pernas\n• Lean e piso móvel\n• Status estabilidade/falha\n• Raycasts de terreno"] --> P2A["Sub-Solver A\nFootPlacement"]
    P1 --> P2B["Sub-Solver B\nPelvisControl"]
    P2A --> P2C["Sub-Solver C\nBalanceSolve\n(IK Pernas + Tornozelos)"]
    P2B --> P2C
    P2C --> P3["Fase 3 (Aplicação)\n• Conectar pés no ZMP\n• Gravar ângulos nos efetores\n• Taper de joelhos e tornozelos\n• Rampa de fadiga/falha"]
```

---

## 2. Métricas de Estabilidade, Instabilidade Preditiva e Critérios de Falha

Todas as distâncias horizontais e alturas usam a vertical real da gravidade $\hat{g}_{\text{real}} = -\text{normalize}(\vec{g})$ (sem inclinação artificial).

### 2.1 Distância de Suporte e Altura
Sejam $L$ e $R$ as posições dos pés, $C = \frac{1}{2}(L + R)$ e $P = \text{CoM}$:
$$d_{\text{horiz}} = \min\!\big(\|P_\perp - L_\perp\|,\; \|P_\perp - R_\perp\|,\; \|P_\perp - C_\perp\|\big)$$
$$h = P \cdot \hat{g}_{\text{real}} - \min(L \cdot \hat{g}_{\text{real}},\; R \cdot \hat{g}_{\text{real}})$$
Calculam-se analogamente $d_{\text{horiz,joelho}}$ e $h_{\text{joelho}}$ a partir dos joelhos.

### 2.2 Condições de Falha (`BalanceFailType`)
O balanceador falha imediatamente (disparando evento `onBalanceFailure` para ativar reações como `CatchFall`) se qualquer condição ocorrer (com padrões `giveUpThreshold = 0.6`, `giveUpHeight = 0.5`, `kneeHeightMult = 2.4`):

| Condição | Tipo de Falha | Significado Físico |
| :--- | :--- | :--- |
| $d_{\text{horiz}} > 0{,}6 \cdot h$ | `Leaning` | CoM inclinado demais fora dos pés |
| $d_{\text{horiz,joelho}} > 2{,}4 \cdot h_{\text{joelho}}$ | `Draped` | Corpo tombado/pendurado sobre um obstáculo |
| $h < 0{,}5\text{ m}$ | `FootToHipHeight` | Pelve baixa demais (agachou/colapsou) |
| `Leaning` e `FootToHipHeight` | `LeaningAndHeight` | Queda severa combinada |
| $(\hat{s}_{\text{spine}} \cdot \hat{g}_{\text{real}} < 0{,}75) \land (\sum \text{spineLean1} < -0{,}5)$ | `BackArched` | Coluna arqueada violentamente para trás |

### 2.3 Métrica de Instabilidade Preditiva ($I \in [0, \infty)$)
Projeta-se o CoM e os pés **$0{,}3\text{ s}$ no futuro**:
$$L' = L + 0{,}3\,v_L, \qquad R' = R + 0{,}3\,v_R, \qquad P' = P + 0{,}3\,v_{\text{COM,rel,lvl}}$$
$$d_{\text{next}} = \min\!\big(\|P'_\perp - L'_\perp\|,\; \|P'_\perp - R'_\perp\|,\; \|P'_\perp - \tfrac{L'+R'}{2}_\perp\|\big)$$
$$I_{\text{new}} = \frac{d_{\text{next}}}{0{,}18 \cdot h}$$
Aplica-se **suavização assimétrica** (sobe instantaneamente em impactos, decai suavemente ao estabilizar):
$$I \leftarrow \begin{cases} I_{\text{new}} & \text{se } I_{\text{new}} > I \\ I + 0{,}25\,(I_{\text{new}} - I) & \text{caso contrário} \end{cases}$$
Quando $\|v_{\text{COM,rel}}\| < 0{,}25\text{ m/s}$ e $\|\omega_{\text{COM}}\| < 0{,}25\text{ rad/s}$ (ou $I < 1{,}0$ e $h > 0{,}7\text{ m}$), o balanceador sinaliza **recuperação bem-sucedida**, permitindo o *blend* de volta para animação.

---

## 3. Sondagem de Terreno Irregular e Compensação de Piso em Movimento

### 3.1 Raycasts Sob os Pés
Para cada pé, lança-se um raio vertical para baixo ($1{,}0\text{ m}$) partindo do $(X, Y)$ do alvo do pé na altura $Z$ do joelho correspondente:
- **Acerto**: eleva a posição de impacto em $+0{,}03\text{ m}$ (espessura sola $\to$ tornozelo) e combina a normal do terreno com a inclinação artificial do balanceador.
- **Sem acerto (borda/abismo)**: projeta a altura para $h_{\text{hip}} - \text{legStraightness} \cdot L_{\text{full}}$.
- **Proteção contra Tropeço em Degraus (`StopTripping`)**: se o pé em balanço (*swing*) detectar uma queda de altura $> 0{,}1\text{ m}$ enquanto ainda está atrás do pé de apoio na direção da velocidade, mantém temporariamente a altura do pé de apoio para não enroscar em degraus ao descer escadas.
- **Assistência de Subida (`StepUp`)**: se o pé em balanço sondar um piso $> 0{,}1\text{ m}$ mais alto que o pé de apoio, soma $+0{,}1\text{ m}$ em `stepHeight`.

### 3.2 Piso em Movimento (ex.: Em Cima de um Veículo / Elevador)
Lê a velocidade $v_{\text{floor}}$ do corpo rígido atingido pelo raycast e calcula a aceleração horizontal suavizada:
$$a_{\text{floor}} \leftarrow a_{\text{floor}} + 0{,}6\left(\frac{\text{level}(v_{\text{floor}} - v_{\text{floor,old}})}{\Delta t} - a_{\text{floor}}\right)$$
Ignorando picos de colisão ($\|a_{\text{floor}}\| > 20\text{ m/s}^2$), inclina-se a gravidade percebida pelo balanceador para que o personagem incline contra a aceleração do veículo como um passageiro em pé num ônibus:
$$\vec{g}_{\text{up}} \mathrel{+}= k_{\text{leanAcc}} \frac{a_{\text{floor}}}{9{,}81}, \qquad \vec{g}_{\text{hipUp}} \mathrel{+}= k_{\text{hipLeanAcc}} \frac{a_{\text{floor}}}{9{,}81}$$
E opcionalmente aplica-se uma força auxiliar $F_i = k_{\text{resistAcc}} \cdot m_i \cdot a_{\text{floor}}$ nas partes acima das pernas.

---

## 4. Sub-Solver A: Posicionamento de Pés (`FootPlacement`)

### 4.1 Projeção do Centro de Massa (*Capture Point* Simplificado)
Calcula-se onde o CoM estará em $t_{\text{bal}}$ segundos (padrão `0.2 s`):
$$P_{\text{proj}} = \text{level}\big(P_{\text{base}} + v_{\text{COM,rel,lvl}} \cdot t_{\text{bal}},\; h_{\text{centreOfFeet}}\big)$$
*(No modo cambaleio `stagger`, $P_{\text{base}}$ usa a posição da pelve em vez do CoM para tornar o passo atrasado e instável).*
Se houver uma **zona de exclusão** (parede, beirada ou carro detectado), $P_{\text{proj}}$ é projetado para o lado seguro do plano/polígono.

### 4.2 Polígono de Suporte e Decisão de Dar um Passo
1. Constrói-se o **fecho convexo 2D** dos 8 cantos expandidos dos pés (cada pé contribui $\pm(0{,}05 + \delta_{\text{thresh}})$ lateral e $\pm(0{,}15 + \delta_{\text{thresh}})$ longitudinal).
2. Testa se $P_{\text{proj}}$ está dentro do fecho (`isInsideSupportHonest`).
3. **Override de abertura/fechamento excessivo**: mesmo dentro do polígono, força um passo corretivo (`isInsideSupport = false`) se a distância horizontal $d_{LR}$ entre os pés ficar larga demais ($> \text{legSep} + \text{legsApartRestep}$) ou estreita demais ($< \text{legSep} - \text{legsTogetherRestep}$).

### 4.3 Cálculo do Alvo de Cada Pé e Evitação de Cruzamento de Pernas
Com deslocamento lateral $s_{\text{lat}} = 0{,}08 + 0{,}3(\text{legSep} + \text{extraFeetApart})$, o alvo do pé direito (esquerdo é simétrico) é:
$$\hat{d}_R = \text{normalize}\big(\text{level}(P_{\text{proj}} - L)\big), \qquad f = \hat{d}_R \cdot \hat{x}_{\text{COM}}$$
$$P_{\text{proj}, R} = P_{\text{proj}} + \hat{z}_{\text{COM}} \cdot (\hat{z}_{\text{COM}} \cdot \hat{d}_R) \cdot f \cdot s_{\text{lat}}$$
$$p_{\text{des}, R} = P_{\text{proj}, R} + \hat{x}_{\text{COM}} \cdot s_{\text{lat}}$$
*(O termo diagonal desloca o pé ligeiramente para frente/trás em passos diagonais para evitar que a perna de balanço bata na perna de apoio.)*

**Prevenção de Cruzamento (`avoidLeg`)**: define uma linha de exclusão passando pelo lado interno do calcanhar de cada pé ao longo da normal entre as coxas $\hat{n}_{\text{in}} = \text{normalize}(\text{level}(\text{thigh}_R - \text{thigh}_L))$. Limita o alvo de cada pé ao seu próprio semiplano; se os pés já cruzaram por penetração $p$, aplica feedback proporcional $-k_{\text{avoid}} \cdot p \cdot \hat{n}_{\text{in}}$.

### 4.4 Escolha do Pé e Geração do Arco do Passo
- **Escolha**: quando `footChoice == kNotStepping` e `!isInsideSupport`:
  - No **primeiro passo**, compara a distância bruta horizontal $\|L_\perp - P_{\text{proj},\perp}\|$ vs $\|R_\perp - P_{\text{proj},\perp}\|$ (assim, num empurrão lateral, a perna interna fica plantada e a externa inicia o passo).
  - Nos passos seguintes, escolhe o pé mais distante do seu alvo desejado (ou o pé no ar, se só um estiver apoiado).
- **Altura do Arco do Passo**:
  Seja $\hat{u} = \text{normalize}(\text{level}(p_{\text{des}} - p_{\text{start}}))$ a direção do passo:
  $$d = (p_{\text{des}} - p_{\text{foot}}) \cdot \hat{u}, \qquad \Delta v = \min\!\big(0,\; (v_{\text{COM}} - v_{\text{foot}}) \cdot \hat{u}\big)$$
  $$h_{\text{arc}} = \text{clamp}\!\big(0{,}5 \cdot (d + 0{,}03\,\Delta v),\; -h_{\text{step}},\; +h_{\text{step}}\big)$$
  - Se o pé ainda não deixou o chão (`!leftGround`) e o corpo está desequilibrado, adiciona impulso inicial de elevação $+0{,}07\text{ m}$ para desencostar a sola.
  - Em rampas, escala o arco por $\frac{1{,}5}{\hat{n}_{\text{probe}}\cdot \hat{g}_{\text{up}} + 0{,}5}$ e compensa a inclinação da ponta do pé para não raspar o dedão no chão.
  - Adiciona pequeno *lead-ahead* de até $0{,}1\text{ m}$ em direção a $p_{\text{des}}$ e limita o alvo dentro da elipse de alcance do quadril (`clampTarget`).
- **Critério de Encerramento do Passo (`stepExit`)**:
  Calcula a taxa de aproximação `speedToTarget = (oldDist - dist) / dt`. O passo termina quando o pé de balanço **colide com o chão** com `speedToTarget < 0` (ou calcanhar pousado) tendo atingido o alvo ou percorrido $< 0{,}5\text{ m}$ do início — ou imediatamente se o pé de apoio perder contato com o chão. Ao encerrar, reavalia instantaneamente se outro passo é necessário no mesmo frame!

```cpp
// Cálculo da trajetória vertical do pé em balanço (FootPlacement)
Vec3 ComputeSwingFootTarget(
    const Vec3& desiredHoriz,
    const Vec3& stepStart,
    const Vec3& activeFootPos,
    const Vec3& activeFootVel,
    const Vec3& comVel,
    const Vec3& probeHitPos,
    const Vec3& probeNormal,
    const Vec3& gUp,
    float stepHeight,
    bool leftGround,
    bool insideSupport,
    bool stanceGrounded)
{
    Vec3 stepDir = Normalize(LevelVector(desiredHoriz - stepStart, gUp));
    float dGoal = Dot(desiredHoriz - activeFootPos, stepDir);
    float relVel = std::min(0.0f, Dot(comVel - activeFootVel, stepDir));
    dGoal += 0.03f * relVel;

    float gain = stanceGrounded ? 0.5f : 0.01f;
    float arcHeight = std::clamp(gain * dGoal, -stepHeight, stepHeight);

    if (!leftGround && !insideSupport) {
        arcHeight += 0.07f; // Impulso de decolagem da sola
    }

    float slopeScale = 1.5f / (Dot(probeNormal, gUp) + 0.5f);
    float targetH = arcHeight * slopeScale + Dot(probeHitPos, gUp);

    return LevelVector(desiredHoriz, gUp) + gUp * targetH;
}
```

---

## 5. Sub-Solver B: Controle da Pelve e PID Estático (`PelvisControl`)

1. **Controle de Giro (Yaw / Hip Twist)**:
   - Direção desejada $\vec{v}$: usa `customTurnDir` se configurado; senão usa $v_{\text{COM,rel,lvl}}$ (ou a frente do corpo se $\|v\| < 0{,}15\text{ m/s}$).
   - Em **apoio unipodal (dando passo)**: gira gradualmente a torção do quadril da perna de apoio em direção ao erro de yaw $\theta \in [-0{,}6, 0{,}6]$ proporcional à velocidade, e aplica $0{,}5 \times$ essa torção na perna em balanço.
   - Em **apoio bipodal parado**: relaxa `twistLeft/Right` suavemente em direção a `±hipYaw` a $0{,}5\text{ rad/s}$.
2. **Controlador PID de Equilíbrio Estático** (quando os dois pés estão apoiados e fora de modo `stagger`):
   Erros horizontais do CoM em relação ao centro dos pés (`toCOM = COM - centreOfFeet`):
   - `forwardsLean = clamp(-toCOM · backAxis, -0.075, +0.15)`
   - `rightLean = toCOM · rightAxis`
   - Constantes PID (normalizadas pela força muscular padrão $144 = 12^2$):
     - Tornozelo (frente/trás): $K_p = 476,\; K_i = 208,\; K_d = 476 \cdot t_{\text{bal}}$
     - Quadril (lateral): $K_p = 238,\; K_i = 104,\; K_d = 238 \cdot t_{\text{bal}}$
     $$\text{PID}(e, I, \dot{e}) = \frac{K_p e + K_i I + K_d \dot{e}}{144}$$
   - Saídas:
     - `hipRollCalc = 0.5 * PID_hip(rightLean)` (eleva uma perna e abaixa a outra para corrigir rolagem lateral).
     - `ankleLean = -PID_ankle(forwardsLean)` (inclina o tornozelo para manter o CoM centrado sobre a planta dos pés).
     - **Amortecimento contra queda para trás**: soma `-clamp(-0.7 * forwardsLeanVel, 0, 0.5)` no `hipPitch` quando o corpo está acelerando para trás.
     - **Atenuação de ponta levantada (*Toe-Lift*)**: se os dedos dos pés começarem a levantar do chão, reduz `ankleLean` para zero para não piorar o tombamento traseiro.

---

## 6. Sub-Solver C: Resolução de Equilíbrio (`BalanceSolve`)

Converte os alvos de `FootPlacement` e `PelvisControl` em ângulos reais de **Quadris, Joelhos, Tornozelos e `Spine0`**:

1. **Cálculo da Altura Dinâmica da Cintura (Teorema de Pitágoras)**:
   Com comprimento efetivo de perna $L_{\text{leg}} = L_{\text{full}} \cdot \text{legStraightness}$ e meia distância entre pés $l = \frac{1}{2}\|L_\perp - R_\perp\|$:
   $$h_{\text{waist}} = \sqrt{L_{\text{leg}}^2 - \min\!\big(l^2,\; 0{,}5625\, L_{\text{leg}}^2\big)}$$
   *(O cap $0{,}5625 = 0{,}75^2$ garante que o agachamento máximo nunca fique abaixo de $\approx 0{,}661\,L_{\text{leg}}$.)*
   A posição desejada da pelve é $p_{\text{pelvis}} = \text{centreOfFeet} + \hat{g}_{\text{up}} h_{\text{waist}} + \text{pelvisSway}$.
   Aplica o comando lateral `hipRollCalc`: eleva um alvo de pé em $+h_{\text{roll}} \cdot w_{\text{hip}}$, abaixa o outro em $-h_{\text{roll}} \cdot w_{\text{hip}}$ e aplica `spine0.lean2 = clamp(hipRollCalc, -0.2, 0.2)`.

2. **Contra-Rotação da Pelve (*Pelvis Counter-Rotation*)**:
   Este é um dos truques mais importantes do equilíbrio físico: **como a pelve não tem um "motor global" preso ao mundo, ela é girada indiretamente pelos quadris empurrando as pernas apoiadas no chão**.
   - Constrói-se a matriz de orientação desejada da pelve `desiredPelvisMat` (alinhada a `leanHipUp`, girada por `(hipYaw, -hipPitch, hipRoll - hipRollCalc)` e multiplicada por um quatérnion de amortecimento angular `Quat(-0.1 * pelvisAngVel)`).
   - Para cada pé apoiado no chão, transforma-se sua posição alvo pelo inverso do erro de orientação da pelve:
     $$T_{\text{corr}} = M_{\text{pelvis,des}}^{-1} \cdot M_{\text{pelvis,atual}}, \qquad p_{\text{foot}}' = T_{\text{corr}} \cdot p_{\text{foot}}$$
   - Quando a IK resolve o quadril para $p_{\text{foot}}'$, os músculos do quadril geram exatamente o torque de reação necessário para girar a pelve até `desiredPelvisMat`!

3. **IK Analítica das Duas Pernas (Módulo 04)**:
   - **Perna de apoio**: `advancedIK = false`, `dragReduction = 0`.
   - **Perna de balanço (swing)**: `advancedIK = true`, `dragReduction = 1.0`, `maxSpeed = 5.0`, com retidão (`straightness` $\in [0{,}15, 0{,}60]$) ajustada dinamicamente pelo erro vertical de rastreamento para garantir que o pé erga o suficiente.

4. **Alinhamento de Tornozelo e Impulso de Saída (*Push-Off*)**:
   - **Pé em balanço**: alinha a sola ao plano do terreno (`getAnkleAngle` / `matchFootToGround`), nivelando o pé antes do pouso.
   - **Pé de apoio**: quando o corpo avança dando passo, aplica flexão plantar (`-ankleLean`) para empurrar o chão para trás (*push-off*); quando parado, soma o termo PID `+ankleLean ± hipRollLean`.

5. **Compensação de Limite Lateral de Quadril (`lean2` Overshoot)**:
   Se um impacto lateral fizer o quadril de um lado estourar o limite de abdução/adução `lean2`, rola **ambos** os quadris pelo excesso e subtrai o mesmo valor de `spine0.lean2`, evitando travamento das pernas.

---

## 7. Modelagem Final de Rigidez e Rampa de Fadiga (Fase 3)

Ao aplicar os resultados nos efetores musculares:
- **Tornozelos adaptativos**: `muscleStiffness = 10.0` enquanto o pé está em contato com o chão (firmeza na sola) e cai para `1.0..5.0` no ar (tornozelo solto durante o passo).
- **Taper de força no joelho (`taperKneeStrength`)**: na perna de apoio, reduz a força do joelho quando muito dobrado:
  $$\text{taper} = \text{clamp}\!\left(1 - 2 \frac{\theta_{\text{knee}} - 1{,}5}{\pi - 1{,}5},\; 0{,}2,\; 1{,}0\right), \qquad k_{\text{knee}} = (S_{\text{knee}} \cdot \text{taper})^2$$
  e impõe flexão mínima (`kneeAngle <= -minKneeAngle`) para evitar travar a perna esticada em singularidade.
- **Compensação de gravidade ponderada no tornozelo**: escala `opposeGravity` do tornozelo de apoio por $(\hat{n}_{\text{probe}} \cdot \hat{y}_{\text{foot}})^2$ — se o pé tombar de lado, remove automaticamente o torque gravitacional.
- **Decaimento por tempo máximo ou limite de passos (*Give-Up Ramp*)**:
  Ao atingir `maxSteps` ou `maximumBalanceTime`, inicia o colapso natural reduzindo a rigidez das pernas hiperbolicamente ao longo do tempo $t$:
  $$S(t) = \frac{S_0}{M_{\text{fall}} \cdot k_{\text{junta}} \cdot t + 1}$$
  com taxas assimétricas por junta ($k = 0{,}6$ joelho/tornozelo direito, $0{,}4$ quadris/tornozelo esquerdo, $0{,}3$ joelho esquerdo) para que o personagem dobre uma perna antes da outra em vez de cair simetricamente como uma estátua!

---

## 8. Tabela de Parâmetros Padrão (Ponto de Partida para Implementação)

| Parâmetro | Valor Padrão | Papel |
| :--- | :---: | :--- |
| `left/rightLegStiffness` | `12.0` | Frequência natural das pernas ($k_p = 144$) |
| `legDamping` | `1.0` | Amortecimento crítico ($\zeta = 1.0$) |
| `balanceTime` / `balanceTimeHip` | `0.2 s` / `0.3 s` | Horizonte preditivo do CoM |
| `legSeparation` / `legStraightness` | `0.10 m` / `0.95` | Largura de base e extensão da perna |
| `stepHeight` / `stepHeightInc4Step` | `0.10 m` / `0.10 m` | Altura do arco do passo e bônus de degrau |
| `giveUpThreshold` / `giveUpHeight` | `0.60` / `0.50 m` | Limites geométricos de falha do equilíbrio |
| `opposeGravityLegs` / `Ankles` | `1.0` / `1.0` | Multiplicadores de compensação de gravidade |
| `stableSuccessMinLinSpeed` / `RotSpeed` | `0.25 m/s` / `0.25 rad/s` | Limiar para declarar equilíbrio recuperado |
| `legsApartRestep` / `legsApartMax` | `0.20 m` / `2.00 m` | Margem de passo corretivo e limite máximo |
