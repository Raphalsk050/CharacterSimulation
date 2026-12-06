# 05 — Animação Ativa e Blend Exato entre Animação e Física

Uma das partes mais difíceis de implementar do zero em um motor de *Active Ragdoll* é a **costura invisível** entre o mundo cinemático (animações tradicionais baseadas em esqueletos e clipes) e o mundo dinâmico (corpos articulados com física real). Se houver qualquer erro de um único frame na passagem de velocidades, na escolha da animação de levantar (*get-up*) ou no alinhamento da cápsula do personagem, o jogador percebe "estalos" (*popping*), membros teletransportando ou colisões explosivas.

Este módulo documenta **todos os mecanismos exatos**:
1. Como a física segue uma animação em tempo real (*Active Pose / AnimPose*).
2. O **frame exato** da transição **Animação $\to$ Física** (herança de pose e velocidade).
3. O **frame exato** da transição **Física $\to$ Animação** (matching por nuvem de pontos 3D, validação de cápsula, snapshot sem *pop*, crossfade e IK de terreno).
4. **Modo Híbrido (Física Parcial)** misturando membros animados e físicos simultaneamente.

---

## 1. Pipeline de Transforms de Animação (*Incoming Transforms — ITM*) e `AnimPose`

Para que os músculos do ragdoll possam acompanhar uma animação em andamento (ou herdar velocidade ao ativar), o personagem físico mantém até **três buffers paralelos** de matrizes mundiais $M[0 \dots N-1]$ (uma por segmento físico):
- **`Current` ($M_{\text{curr}}$)**: pose da animação no frame atual.
- **`Previous` ($M_{\text{prev}}$)**: pose da animação no frame anterior (essencial para derivar velocidades lineares e angulares sem atraso).
- **`Animation` ($M_{\text{anim}}$)**: canal opcional de referência para mistura de saída.

### 1.1 Conversão Esqueleto Animado $\to$ Segmentos Físicos
Cada segmento físico $i$ tem um deslocamento local estático $M_{\text{boundLocal}}[i]$ em relação ao osso `boneIdx` do esqueleto. A cada frame de sincronização:
$$M_{\text{curr}}[i] = M_{\text{boundLocal}}[i] \cdot M_{\text{boneGlobal}}[\text{boneIdx}]$$

### 1.2 Extração de Ângulos Alvo (1-DOF / 3-DOF) e Velocidades Angulares Alvo
A partir das matrizes mundiais do pai ($M_P$) e filho ($M_C$) de uma junta e das orientações locais da âncora ($R_{\text{orientP}}, R_{\text{orientC}}$):
1. Frames mundiais da junta:
   $$J_P = R_{\text{orientP}}^T \cdot M_P, \qquad J_C = R_{\text{orientC}}^T \cdot M_C$$
2. Rotação relativa da junta:
   $$R_{\text{joint}} = J_C \cdot J_P^T \implies q_{\text{joint}} = \text{ToQuaternion}(R_{\text{joint}})$$
3. Decompõe $q_{\text{joint}}$ em `(lean1, lean2, twist)` (Módulo 01, Seção 7.2):
   - **Junta 1-DOF**: `desiredAngle = twist` (o eixo da dobradiça é o eixo Z do frame da junta).
   - **Junta 3-DOF**: aplica o offset do ponto médio e inversão anatômica (`desired_k = ±raw_k + mid_k`).
4. **Velocidade angular alvo por diferença finita entre 2 frames (`Previous` $\to$ `Current`)**:
   $$R_{\Delta P} = M_{P,\text{prev}}^{-1} M_{P,\text{curr}} \to \vec{\delta}_P, \qquad R_{\Delta C} = M_{C,\text{prev}}^{-1} M_{C,\text{curr}} \to \vec{\delta}_C$$
   $$\vec{\omega}_{\text{joint}} = \frac{1}{\Delta t} \, J_P^T \cdot (\vec{\delta}_C - \vec{\delta}_P)$$
   Mapeia para: $\dot{\theta}_{\text{1dof}} = \omega_z$; ou em 3-DOF: $\dot{l}_1 = \omega_y$, $\dot{l}_2 = -\omega_x$, $\dot{\tau} = \omega_z$.

### 1.3 Os Três Níveis de Acoplamento Animação $\to$ Física

| Modo | Mecanismo | Uso Típico |
| :--- | :--- | :--- |
| **1. `AnimPose` (Motor Muscular PD)** | Converte ITMs em ângulos alvo de juntas, aplica `stiffness`, `damping`, `muscleStiffness` e `gravityCompensation` sobre uma `BodyMask`. | Personagem mantendo pose/gesto enquanto reage a impactos, gravidade e colisões. |
| **2. `SoftKeyframe` (Rastreamento de Velocidade)** | Alinha a normal do torso da animação ao torso atual, calcula aceleração linear/angular necessária para alcançar cada matriz alvo, limita por `maxAcceleration` (ex.: $200\text{ m/s}^2$) e aplica com fator `followMultiplier`. | Movimentos coreografados que ainda podem ser desviados por obstáculos fortes. |
| **3. `HardKeyframe` (Travamento Cinemático + Handoff)** | Fixa diretamente `part->SetMatrix(toTM)` para os segmentos na máscara e, no **frame exato** em que um segmento sai da máscara (`disablingMask`), injeta a velocidade linear e angular de diferença finita (`fromTM -> toTM`). | Transições de cinemática parcial ou soltura instantânea de membros com conservação exata de momento. |

No `AnimPose`, há dois detalhes críticos de produção:
- **Estabilização de extremidades conectadas**: quando uma mão ou pé está em contato com o cenário/objeto (`connected == AutoByImpacts`), o punho ou tornozelo sobe automaticamente para `stiffness = 16.0`, `damping = 1.0`, `muscleStiffness = 12.0` e registra a cadeia no `PostureController` (ZMP).
- **Arbitragem**: comportamentos como `HeadLook` e `PointArm` cedem controle automaticamente se `AnimPose` estiver ativo na máscara correspondente com flag de override.

---

## 2. O Momento Exato: Transição Animação $\to$ Física (Ativação do Ragdoll)

O segredo para uma ativação **100% sem "estalo" (*zero-pop*)** começa **antes** do impacto, ainda durante o modo animado.

### 2.1 Sincronização Contínua Pré-Ativação
Enquanto o personagem corre ou anda normalmente com animação:
- Os colisores compostos do ragdoll (ainda inativos) acompanham o esqueleto animado a cada frame (`PoseBoundsFromSkeleton`):
  1. Copia `CurrentBoundMatrices` $\to$ `LastBoundMatrices`.
  2. Atualiza `CurrentBoundMatrices[i] = BoneObjectMatrix[boneIdx] * ChildLocalBound[i]`.
  3. Salva a posição/rotação raiz (`RootFrame`).

### 2.2 Sequência Exata no Frame da Ativação (`SwitchToRagdoll`)

```mermaid
sequenceDiagram
    participant Game as Motor de Jogo / Anim
    participant Phys as Mundo Físico
    participant Body as Corpo Articulado + Euphoria

    Game->>Game: 1. Finalizar atualização do esqueleto e calcular v_avg do mover
    Game->>Phys: 2. Remover cápsula animada e ativar instância do ragdoll
    Game->>Body: 3. Construir M_curr_world[21] e M_last_world[21]
    Body->>Body: 4. Teleportar cada link para M_curr_world (sem deslocar centro)
    Body->>Body: 5. Calcular v_lin e omega via (M_last -> M_curr) com clamp relativo a v_avg
    Body->>Body: 6. Desabilitar auto-colisão por 1 tick + configurar ZeroPose/métricas
    Game->>Body: 7. Injetar impulso inicial (tiro/carro) e ativar 1º comportamento
```

#### Passo 1: Cálculo da Velocidade Média do Mover e Normalização
Antes de trocar as instâncias físicas, calcula-se a velocidade do deslocamento raiz do personagem:
$$\vec{v}_{\text{avg}} = \frac{p_{\text{inst,curr}} - p_{\text{inst,last}}}{\Delta t}$$
Ortonormalizam-se todas as matrizes `Current` e `Last` dos colisores compostos para evitar drift numérico.

#### Passo 2: Construção das Matrizes Mundiais de 2 Frames
Para cada um dos $N$ segmentos ($i = 0 \dots 20$):
$$M_{\text{curr,world}}[i] = M_{\text{bound,curr}}[i] \cdot M_{\text{inst,curr}}$$
$$M_{\text{last,world}}[i] = M_{\text{bound,last}}[i] \cdot M_{\text{inst,last}}$$

> **Cuidado crítico com sub-steps (time-slicing)**: Se o motor físico rodar $K$ sub-passos por frame de jogo ($\Delta t_{\text{slice}} = \Delta t_{\text{frame}} / K$), as matrizes `Last` vieram de 1 frame de jogo inteiro, mas a derivada de velocidade usa $1 / \Delta t_{\text{slice}}$. Portanto, deve-se aplicar `velocityScale = 1.0f / numTimeSlices` para não multiplicar a velocidade inicial do ragdoll por $K$!

#### Passo 3: Herança Exata de Pose e Velocidade por Segmento (`SetInitialTransform`)
Para cada segmento $i$, com centro de massa local $\vec{c}_{\text{CG}}$:
1. **Pose**: converte $M_{\text{curr,world}}[i]$ para o frame relativo ao colisor do corpo articulado e grava diretamente no link $i$.
2. **Velocidade Linear e Angular com Clamp Relativo ao Mover**:
   $$\vec{v}_{\text{lin}} = \frac{(M_{\text{curr}} - M_{\text{last}}) \cdot \vec{c}_{\text{CG}}}{\Delta t} \cdot s_{\text{vel}}$$
   $$R_\Delta = M_{\text{curr}} \cdot M_{\text{last}}^T \xrightarrow{\text{Quat} \to (\hat{a}, \alpha)} \vec{\omega} = -\frac{\alpha}{\Delta t}\, s_{\text{vel}}\,\hat{a}$$
   Por que fazer **clamp relativo** a $\vec{v}_{\text{avg}}$? Se o personagem estiver pulando de um carro a $30\text{ m/s}$, limitar $\|\vec{v}_{\text{lin}}\|$ a $3\text{ m/s}$ congelaria o personagem no ar! Em vez disso, limita-se apenas o movimento **interno dos ossos em relação ao corpo**:
   $$\vec{v}_{\text{lin}} \leftarrow \vec{v}_{\text{avg}} + \text{ClampMag}\!\big(\vec{v}_{\text{lin}} - \vec{v}_{\text{avg}},\; 0,\; 3{,}0\text{ m/s}\big)$$
   $$\vec{\omega} \leftarrow \text{ClampMag}\!\big(\vec{\omega},\; 0,\; 6{,}0\text{ rad/s}\big)$$

#### Passo 4: Proteção de 1 Frame e Calibração de Zero-Pose
- **Desativa auto-colisão entre membros por 1 tick** (`TemporarilyDisableSelfCollision(1)`): evita explosões caso a animação tenha cruzado levemente dois ossos no frame exato da ativação.
- **Captura de `ZeroPose` e Métricas Corporais**: envia a pose neutra (*idle* ou mira) do personagem para armazenar os ângulos de repouso (`storeZeroPose`) e medir `legSeparation`, `legStraightness` e `defaultHipPitch`.
- **Ativação do Comportamento Inicial**: despacha a tarefa inicial (`Balance`, `Shot`, `HighFall`, etc.) e aplica eventuais impulsos externos (bala, para-choque, explosão).

```cpp
void InitializeLinkFromTwoFrames(
    ArticulatedBody& body,
    int partIdx,
    const Mat34& prevWorld,
    const Mat34& currWorld,
    const Vec3& moverAvgVel,
    float invDt,
    float velocityScale)
{
    constexpr float kMaxInternalLinVel = 3.0f; // m/s relativo ao mover
    constexpr float kMaxAngVel         = 6.0f; // rad/s

    // 1. Grava pose exata no segmento
    body.SetLinkWorldTransform(partIdx, currWorld);

    // 2. Calcula velocidade linear no Centro de Massa do segmento
    Vec3 cgLocal = body.GetLinkLocalCG(partIdx);
    Vec3 posPrev = prevWorld.Transform(cgLocal);
    Vec3 posCurr = currWorld.Transform(cgLocal);
    Vec3 linVel  = (posCurr - posPrev) * (invDt * velocityScale);

    // 3. Calcula velocidade angular via rotação delta
    Mat33 deltaRot = currWorld.Rot3x3() * prevWorld.Rot3x3().Transpose();
    Vec3 axis; float angle;
    QuatFromMat33(deltaRot).ToAxisAngle(axis, angle);
    Vec3 angVel = axis * (angle * invDt * velocityScale);

    // 4. Clamp relativo à velocidade do mover (preserva velocidade global em alta velocidade)
    Vec3 relLin = linVel - moverAvgVel;
    linVel = moverAvgVel + ClampMagnitude(relLin, kMaxInternalLinVel);
    angVel = ClampMagnitude(angVel, kMaxAngVel);

    body.SetLinkVelocity(partIdx, linVel, angVel);
}
```

---

## 3. O Momento Exato: Transição Física $\to$ Animação (*Blend From Physics / Get-Up*)

Voltar do ragdoll para a animação é ainda mais delicado: o personagem pode estar de pé (recuperou equilíbrio), de bruços, de costas, de lado, em uma ladeira, ou encostado em uma parede onde a cápsula em pé não cabe.

### 3.1 Critérios de Saída da Física
Existem dois caminhos de saída:
1. **Saída em Pé (Equilíbrio Recuperado)**:
   - O `DynamicBalancer` dispara `BalanceSuccess` **ou** o índice de instabilidade cai abaixo do limiar (`< 1.0` para jogador / IA ágil; `< 0.3` para IA comum) após o tempo mínimo da tarefa.
   - Seleciona o conjunto de saída **`Standing`**.
2. **Saída Caído no Chão (Estabilização por Velocidade + Timer Contínuo)**:
   - Após falha do balanceador e tempo mínimo, monitora a velocidade da raiz (subtraindo a velocidade do veículo se estiver em cima de um):
     $$\|\vec{v}_{\text{root}}\|^2 < v_{\max}^2 \quad \land \quad \|\vec{\omega}_{\text{root}}\|^2 < \omega_{\max}^2$$
   - Inicia um **timer contínuo de estabilização** (`settledStartTime`). Se em qualquer frame a velocidade ultrapassar o limiar, o timer zera. Ao sustentar abaixo do limiar pelo tempo configurado (ex.: $250\text{–}600\text{ ms}$), inicia a saída.

### 3.2 Pré-Blend Ativo Opcional (*Drive-to-Getup*)
Antes mesmo de desligar o ragdoll, quando o personagem está vivo e quase parado no chão, o sistema pode rodar o matching de pose periodicamente e ligar `AnimPose` apontando para o **frame 0 do clipe de levantar**. Assim, os músculos físicos já começam a dobrar braços e pernas na direção da animação de *get-up* **enquanto ainda estão simulados**, reduzindo ainda mais a diferença na troca!

### 3.3 Classificação Em Pé vs. Caído e Matching Exato por Nuvem de Pontos 3D
1. **Classificação Em Pé vs. Caído**: dispara 2 cápsulas verticais de $1{,}25\text{ m}$ para baixo a partir do ponto médio das clavículas (`probe0`) e do ponto médio das coxas (`probe1`). Considera-se "em pé" se `hit0.z - hit1.z > 0.65 m` (ou clavículas $> 0{,}65\text{ m}$ e coxas $> 0{,}40\text{ m}$ do chão); caso contrário, seleciona o banco de clipes de levantar do chão (bruços, costas, laterais, agachado).
2. **Registro Analítico de Nuvem de Pontos 3D (Método de Kovar & Gleicher)**:
   Em vez de regras frágeis com `if/else` de ângulos de Euler ("está de bruços ou de lado?"), cada clipe candidato tem uma nuvem de pontos pré-computada $P_2 = \{\mathbf{p}_{2,i}\}$ (posições dos ossos principais no frame de entrada com pesos normalizados $\tilde{w}_i$, $\sum \tilde{w}_i = 1$).
   Dada a nuvem de pontos atual do esqueleto do ragdoll $P_1 = \{\mathbf{p}_{1,i}\}$, calcula-se em **forma fechada** (sem iteração!) a rotação yaw ótima $\theta$ ao redor do eixo vertical $Z$ e a translação ótima $\mathbf{t}_0 = (u_0, v_0, z_0)$ que sobrepõem perfeitamente o clipe sobre o ragdoll:

   $$\bar{\mathbf{p}}_1 = \sum_i \tilde{w}_i \mathbf{p}_{1,i}, \qquad \bar{\mathbf{p}}_2 = \sum_i \tilde{w}_i \mathbf{p}_{2,i}$$
   $$S_1 = \sum_i \tilde{w}_i (x_{1,i} y_{2,i} - x_{2,i} y_{1,i}) - (\bar{x}_1 \bar{y}_2 - \bar{x}_2 \bar{y}_1)$$
   $$S_2 = \sum_i \tilde{w}_i (x_{1,i} x_{2,i} + y_{1,i} y_{2,i}) - (\bar{x}_1 \bar{x}_2 + \bar{y}_1 \bar{y}_2)$$
   $$\alpha = \text{atan2}(S_1, S_2), \qquad \theta = -\alpha$$
   $$x_0 = \bar{x}_1 - \bar{x}_2 \cos\alpha - \bar{y}_2 \sin\alpha, \qquad y_0 = \bar{y}_1 + \bar{x}_2 \sin\alpha - \bar{y}_2 \cos\alpha, \qquad z_0 = \bar{z}_1 - \bar{z}_2$$

   E o erro ponderado (com *early-out* assim que ultrapassa o melhor erro atual):
   $$D(P_1, P_2) = \beta \sum_i \tilde{w}_i \left\| \mathbf{p}_{1,i} - \big(R_z(\theta)\mathbf{p}_{2,i} + \mathbf{t}_0\big) \right\|^2$$

   O vencedor devolve simultaneamente: o **melhor clipe**, o **tempo inicial exato** no clipe, e a **matriz ótima `animMatrix` $= (R_z(\theta), \mathbf{t}_0)$** do *mover*!

```cpp
struct PoseMatchResult {
    int   clipIndex;
    float startTime;
    float bestError;
    float yawRad;
    Vec3  translation;
};

// Registro analítico 2D (Yaw + Translação 3D) de nuvem de pontos ponderada
float EvaluatePoseCloudDistance(
    const Vec3* ragdollPts,
    const Vec3* clipPts,
    const float* normWeights,
    int numPts,
    float biasMultiplier,
    float currentBestError,
    float& outYaw,
    Vec3& outTrans)
{
    Vec3 mean1{0,0,0}, mean2{0,0,0};
    for (int i = 0; i < numPts; ++i) {
        mean1 = mean1 + ragdollPts[i] * normWeights[i];
        mean2 = mean2 + clipPts[i]    * normWeights[i];
    }

    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < numPts; ++i) {
        s1 += normWeights[i] * (ragdollPts[i].x * clipPts[i].y - clipPts[i].x * ragdollPts[i].y);
        s2 += normWeights[i] * (ragdollPts[i].x * clipPts[i].x + ragdollPts[i].y * clipPts[i].y);
    }
    s1 -= (mean1.x * mean2.y - mean2.x * mean1.y);
    s2 -= (mean1.x * mean2.x + mean1.y * mean2.y);

    float alpha = atan2f(s1, s2);
    float cosA = cosf(alpha), sinA = sinf(alpha);
    outYaw = -alpha;
    outTrans = {
        mean1.x - mean2.x * cosA - mean2.y * sinA,
        mean1.y + mean2.x * sinA - mean2.y * cosA,
        mean1.z - mean2.z
    };

    float sumSq = 0.0f;
    float abortThresh = currentBestError / biasMultiplier;
    for (int i = 0; i < numPts; ++i) {
        // R_z(-alpha) * clipPt + outTrans
        Vec3 rotated = {
            clipPts[i].x * cosA + clipPts[i].y * sinA + outTrans.x,
           -clipPts[i].x * sinA + clipPts[i].y * cosA + outTrans.y,
            clipPts[i].z + outTrans.z
        };
        Vec3 diff = ragdollPts[i] - rotated;
        sumSq += normWeights[i] * Dot(diff, diff);
        if (sumSq >= abortThresh) return FLT_MAX; // Early-out
    }
    return sumSq * biasMultiplier;
}
```

### 3.4 Validação da Cápsula no Terreno (`FixupClipMatrix`)
Antes de desligar a física do ragdoll, garante-se que a cápsula animada cabe em `animMatrix` sem penetrar paredes ou cair de beiradas:
1. Sonda o chão $1{,}2\text{ m}$ para baixo a partir de `animMatrix.d` para ajustar `animMatrix.d.z = groundZ + groundToRootOffset`. Se o impacto estiver deslocado próximo a uma quina/degrau, puxa o XY para cima da área firme.
2. Testa a cápsula de movimento (`TestPedCapsule`) em `animMatrix`.
3. Se bloqueada por parede/carro, busca em um **anel radial de 8 direções** (passo de $45^\circ$, raio igual à meia-largura da cápsula, expandindo até $2\times$), aceitando o primeiro ponto que passe simultaneamente em: (a) cápsula livre, (b) linha de visão da raiz atual até a nova raiz, e (c) linha de visão da nova raiz até o novo mover.
4. Se o personagem estiver realmente preso sob algo baixo, tenta clipes de **engatinhar/rastejar** com cápsula horizontal inclinada e busca saída no NavMesh.

### 3.5 O Frame Exato da Troca Física $\to$ Animação (Zero-Pop Handoff)
Quando `FixupClipMatrix` aprova `animMatrix` e o clipe está carregado na memória, ocorrem **6 operações atômicas no mesmo frame**:

1. **Re-expressão do Esqueleto no Novo Espaço do Mover (Zero-Pop Matemático)**:
   Como `animMatrix` difere da matriz atual `ragdollInstMatrix`, todos os ossos do esqueleto são transformados pela diferença inversa antes de mover a entidade, mantendo **cada osso exatamente no mesmo ponto do espaço mundial**:
   $$M_{\text{ragdollToAnim}} = M_{\text{anim}}^{-1} \cdot M_{\text{ragdollInst}}$$
   - `skeleton.Transform(M_ragdollToAnim)`
   - `character.SetMatrix(M_anim)`
   - `skeleton.InverseUpdateLocalMatrices()` (reconstrói as matrizes locais a partir das novas matrizes de objeto).
2. **Captura do Snapshot da Pose do Ragdoll (`RagdollFrame`)**:
   Extrai todas as rotações/posições dos ossos do esqueleto atual para um buffer de pose estático `m_RagdollSnapshotFrame` (normalizando quatérnions e zerando velocidade extraída).
3. **Ativação do Crossfade no Grafo de Animação**:
   Inicia a transição no grafo de animação saindo do nó `RagdollFrame` para o clipe de *get-up* (no tempo `startTime` encontrado pelo pose matcher) com duração **`ragdollFrameBlendDuration` (padrão `0,25 s`)**, aplicando interpolação SLERP/LERP contínua sobre todos os ossos!
4. **Desativação do Ragdoll e Reativação da Cápsula Animada**:
   - Captura $\vec{v}_{\text{root}}$ do colisor articulado antes de desligá-lo.
   - Limpa *contact manifolds* antigos (evita impulsos fantasmas), desativa o corpo articulado e recicla o agente físico.
   - Ressincroniza os colisores inativos do ragdoll **duas vezes** (`PoseBoundsFromSkeleton` $\times 2$) para que `LastMatrix == CurrentMatrix` (evitando velocidade fantasma caso o personagem tome outro golpe 1 frame depois).
   - Insere a cápsula animada de volta no mundo físico e transfere $\vec{v}_{\text{root}}$.
5. **IK de Inclinação de Terreno (`RootSlopeFixupIK`)**:
   Para levantadas no chão, ativa imediatamente a IK de inclinação de raiz com taxa $1 / \text{blendDuration}$ para que o corpo deitado se molde à rampa do terreno; quando o clipe cruza a tag de evento `BlendOutRootIkSlopeFixup` (pés firmes no chão), faz *blend-out* suave dessa IK.
6. **Correção Suave de Direção (*Mover Fix-Up*) e *Breakout***:
   Durante as janelas marcadas no clipe (`MoverFixUp`), distribui gradualmente a diferença de orientação até a direção desejada pelo jogador/IA e libera saída antecipada (`earlyOutPhase` / `movementBreakOutPhase`) assim que o personagem já está equilibrado em pé.

---

## 4. Modo Híbrido (Física Parcial / *Split-Body*)

Para cenários em que **metade do corpo segue animação e a outra metade simula física** (ex.: pernas correndo/equilibrando enquanto braço atingido fica mole, ou parte superior mirando arma enquanto o tronco cambaleia):

1. **Parcial via Músculos (`AnimPose` + `BodyMask`)**:
   Ativa `AnimPose` com `effectorMask = UpperBody` (ou máscaras granulares: clavículas, braço esq., braço dir., coluna, pescoço, punhos, pernas) e rigidez configurável (`6..16`), deixando `DynamicBalancer` ou comportamentos reativos atuarem nos bits complementares.
2. **Híbrido em 3 Camadas (`SplitBody`)**:
   Permite combinar três máscaras disjuntas no mesmo personagem:
   - `hardConstraintMask`: segmentos travados cinematicamente às matrizes da animação (com colisão opcionalmente desligada).
   - `softConstraintMask`: segmentos guiados por `SoftKeyframe` (rastreamento suave por velocidade).
   - `activePoseMask`: segmentos totalmente dinâmicos guiados por músculos PD (`AnimPose`).
3. **Transferência Automática de Momento ao Soltar Máscara**:
   Sempre que um bit sai de `hardConstraintMask`:
   $$\text{disablingMask} = (\text{lastMask} \oplus \text{currMask}) \land \neg\text{currMask}$$
   o sistema injeta automaticamente um último frame de `SetMatrix(toTM)` + velocidades de diferença finita `(fromTM -> toTM)` apenas nos segmentos recém-liberados — garantindo transição sem cortes do modo cinemático para o dinâmico membro por membro.
