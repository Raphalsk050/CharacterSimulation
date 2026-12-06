# 01 — Física de Corpos Articulados (Camada de Simulação Base)

Este módulo detalha o núcleo físico de baixo nível necessário para implementar um motor de **Active Ragdoll** (estilo Euphoria) do zero. Diferente de sistemas de *ragdoll* baseados apenas em corpos rígidos isolados conectados por restrições iterativas (*maximal coordinates*, que sofrem de esticamento e instabilidade sob forças musculares altas), um sistema robusto utiliza **corpos articulados em coordenadas reduzidas** resolvidos pelo **Algoritmo de Corpo Articulado (ABA — Articulated Body Algorithm) bidirecional em $O(n)$**.

---

## 1. Por que Coordenadas Reduzidas e ABA Bidirecional?

Em um humanoide articulado (~21 segmentos e 20 juntas, totalizando até ~60 graus de liberdade):
- **Coordenadas máximas (corpos rígidos + constraints LCP)**: juntas se separam sob altos impactos ou altos torques musculares (*joint stretching*), exigindo dezenas de iterações de solver.
- **Coordenadas reduzidas (Featherstone ABA Bidirecional)**:
  - As juntas são estruturalmente exatas (sem separação).
  - O custo computacional cresce linearmente $O(n)$ com o número de ossos.
  - A variante **bidirecional** calcula a **inércia articulada completa** $I^B_i$ e sua inversa $(I^B_i)^{-1}$ em **todos** os segmentos (não apenas na raiz). Isso permite aplicar impulsos incrementais de contato, limites de junta e torques musculares em qualquer segmento com custo $O(\text{profundidade})$ sem refazer toda a árvore a cada iteração do solver de contatos.

---

## 2. Convenções Espaciais e Álgebra 6D

### 2.1 Representação de Segmento (`BodyPart`)
Cada segmento rígido da cadeia articulada armazena sua pose relativa à origem do corpo articulado $O$ (normalmente próxima à pelve/raiz), orientada no espaço do mundo:
- **Posição** $p_i \in \mathbb{R}^3$: centro de massa (CoM) do segmento relativo à origem $O$, em orientação de mundo.
- **Orientação** $R_i \in SO(3)$: matriz $3 \times 3$ ortonormal (local $\to$ mundo).
- **Propriedades de inércia local**: massa escalar $m_i$ e tensor de inércia principal $\mathbf{I}_{\text{local},i} = \text{diag}(I_x, I_y, I_z)$ no frame local do segmento.

### 2.2 Vetores Espaciais 6D (`SpatialVector`)
Um vetor espacial 6D agrupa grandezas angulares e lineares referenciadas à origem comum $O$, usando interpretação **dual** para movimento e força:

| Tipo | Componente `a` (`Vec3`) | Componente `b` (`Vec3`) | Interpretação |
| :--- | :--- | :--- | :--- |
| **Velocidade Espacial** $\hat{v}$ | $\omega$ (vel. angular) | $v_O = v_{\text{cm}} - \omega \times p$ | Velocidade do ponto rigidamente preso ao segmento que passa por $O$ |
| **Força / Impulso Espacial** $\hat{f}$ | $f$ (força/impulso linear) | $\tau_O = p \times f + \tau$ | Torque/impulso angular resultante em torno de $O$ |

A velocidade linear de qualquer ponto $q$ (relativo a $O$) pertencente ao segmento é recuperada por:
$$v(q) = v_O + \omega \times q$$

#### Produto Interno Espacial (Dual) e Produto Vetorial Espacial
Como velocidade e força têm os blocos linear/angular trocados, a potência mecânica é calculada por um produto interno cruzado:
$$\hat{u} \odot \hat{v} = u_a \cdot v_b + u_b \cdot v_a \implies \hat{f} \odot \hat{v} = f \cdot v_O + \tau_O \cdot \omega$$

O produto vetorial espacial (usado em acelerações de Coriolis e forças de viés) assume a mesma forma algébrica para ambos os tipos:
$$(\hat{u} \times_s \hat{v})_a = u_a \times v_a$$
$$(\hat{u} \times_s \hat{v})_b = u_a \times v_b + u_b \times v_a$$

```cpp
namespace euphoria::physics {

struct Vec3 {
    float x, y, z;
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
};

inline float Dot(const Vec3& a, const Vec3& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

// Vetor espacial 6D dual:
// - Movimento:  omega = vel. angular, trans = vel. linear na origem O
// - Força/Imp:  omega = força linear, trans = torque em torno da origem O
struct SpatialVector {
    Vec3 omega;
    Vec3 trans;

    // Produto interno espacial dual (potência = f ^ v)
    float SpatialDot(const SpatialVector& other) const {
        return Dot(omega, other.trans) + Dot(trans, other.omega);
    }

    // Produto vetorial espacial: u x_s v
    SpatialVector SpatialCross(const SpatialVector& other) const {
        return {
            Cross(omega, other.omega),
            Cross(omega, other.trans) + Cross(trans, other.omega)
        };
    }

    SpatialVector operator+(const SpatialVector& o) const { return {omega + o.omega, trans + o.trans}; }
    SpatialVector operator-(const SpatialVector& o) const { return {omega - o.omega, trans - o.trans}; }
    SpatialVector operator*(float s) const { return {omega * s, trans * s}; }
};

} // namespace euphoria::physics
```

---

## 3. Tensor de Inércia Espacial $6 \times 6$ e Inversão por Complemento de Schur

Cada segmento (ou subárvore articulada) possui uma matriz simétrica $6 \times 6$ armazenada em três blocos $3 \times 3$:
$$I^A = \begin{bmatrix} H & M \\ I & H^T \end{bmatrix}$$

Onde, para um segmento rígido isolado de massa $m$, inércia principal local $\mathbf{I}_{\text{local}}$, orientação $R$ (local $\to$ mundo) e posição de CoM $p$:
$$M = m \mathbf{I}_3, \qquad H = [m p]_\times, \qquad I = R \, \text{diag}(\mathbf{I}_{\text{local}}) \, R^T - H [p]_\times$$

*(O termo $-H[p]_\times = m([p]_\times^T [p]_\times)$ implementa o Teorema dos Eixos Paralelos transportando a inércia do CoM para a origem $O$.)*

A transformação de uma velocidade espacial $\hat{v} = (\omega, v_O)$ em momento/força espacial $\hat{f} = (f, \tau_O)$ é:
$$f = H \omega + M^T v_O, \qquad \tau_O = H^T v_O + I^T \omega$$

### Inversão em Blocos (Complemento de Schur)
Para mapear impulsos espaciais $\hat{j}$ em variações de velocidade $\Delta \hat{v} = (I^B)^{-1} \hat{j}$ sem inverter uma matriz $6 \times 6$ genérica, usa-se o complemento de Schur simétrico $3 \times 3$:

$$\begin{aligned}
I^{-1} &= \text{InverseSym}(I) \\
K &= I^{-1} H^T \\
S &= M - H K \\
\text{inv.linearBlock} &= S^{-1} \\
\text{inv.crossBlock} &= -K S^{-1} \\
\text{inv.angularBlock} &= (\mathbf{I}_3 + K S^{-1} H) I^{-1}
\end{aligned}$$

> **Atenção crítica de implementação**: Na matriz **direta** $I^A$, o bloco superior-direito é a massa linear ($M$) e o inferior-esquerdo é a inércia rotacional ($I$). Na matriz **inversa** $(I^B)^{-1}$, esses papéis trocam de lugar devido ao mapeamento dual força $\to$ velocidade: o bloco angular inverso ($\tau \to \Delta \omega$) ocupa a posição de $M$, e o bloco linear inverso ($f \to \Delta v$) ocupa a posição de $I$.

```cpp
struct Mat33 {
    Vec3 col[3]; // armazenamento por colunas
    // Operações padrão: Multiply(Mat33), Transpose(), InverseSym(), Skew(Vec3)...
};

struct SpatialInertia {
    Mat33 m_Mass;         // Direta: massa M (3x3)      | Inversa: inv. inércia angular
    Mat33 m_CrossInertia; // Direta: acoplamento H      | Inversa: acoplamento inverso
    Mat33 m_RotInertia;   // Direta: inércia rot. I     | Inversa: inv. massa linear S^-1

    // Mapeia SpatialVector (v -> f na direta, ou j -> dv na inversa)
    SpatialVector Transform(const SpatialVector& src) const {
        return {
            m_CrossInertia * src.omega + m_Mass.Transpose() * src.trans,
            m_CrossInertia.Transpose() * src.trans + m_RotInertia.Transpose() * src.omega
        };
    }

    // Inversão 6x6 por complemento de Schur
    SpatialInertia Inverse() const {
        Mat33 invI = m_RotInertia.InverseSym();
        Mat33 K    = invI * m_CrossInertia.Transpose();
        Mat33 S    = m_Mass - m_CrossInertia * K;
        Mat33 invS = S.InversePositiveDefinite();

        SpatialInertia out;
        out.m_RotInertia   = invS;
        out.m_CrossInertia = -(K * invS);
        out.m_Mass         = (Mat33::Identity() + K * invS * m_CrossInertia) * invI;
        return out;
    }

    // Produto externo escalado: out = alpha * (v * v^S)
    void SubtractOuterProductScaled(const SpatialVector& v, float alpha) {
        // v.omega * v.omega^T -> m_Mass
        // v.omega * v.trans^T -> m_CrossInertia
        // v.trans * v.trans^T -> m_RotInertia
        m_Mass         -= OuterProduct(v.omega, v.omega) * alpha;
        m_CrossInertia -= OuterProduct(v.omega, v.trans) * alpha;
        m_RotInertia   -= OuterProduct(v.trans, v.trans) * alpha;
    }
};
```

---

## 4. Topologia da Árvore Articulada

Um corpo humanoide típico é modelado como uma árvore enraizada na **Pelve** (índice `0`), respeitando a **invariante topológica**:
- O corpo possui $N$ links (ex.: $N = 21$, limite máximo típico $23$) e $N - 1$ juntas (ex.: $20$).
- O link `0` é a raiz.
- Todo link `i` ($1 \le i < N$) é filho direto da junta `j = i - 1`.
- O pai `parent[j]` satisfaz estritamente `parent[j] < i`.

Essa invariante simplifica dramaticamente todos os algoritmos:
- Varredura *bottom-up* (folhas $\to$ raiz): `for (int i = N - 1; i >= 1; --i)`.
- Varredura *top-down* (raiz $\to$ folhas): `for (int i = 1; i < N; ++i)`.
- Ancestral Comum Mais Próximo (*LCA*) entre dois links `a` e `b`: basta subir sempre o índice maior até `a == b`.

```mermaid
graph TD
    P["0: Pelvis (Raiz)"]
    P --> TL["1: ThighLeft"] --> SL["2: ShinLeft"] --> FL["3: FootLeft"]
    P --> TR["4: ThighRight"] --> SR["5: ShinRight"] --> FR["6: FootRight"]
    P --> S0["7: Spine0"] --> S1["8: Spine1"] --> S2["9: Spine2"] --> S3["10: Spine3"]
    S3 --> CL["11: ClavicleLeft"] --> UAL["12: UpperArmLeft"] --> FAL["13: ForearmLeft"] --> HL["14: HandLeft"]
    S3 --> CR["15: ClavicleRight"] --> UAR["16: UpperArmRight"] --> FAR["17: ForearmRight"] --> HR["18: HandRight"]
    S3 --> NK["19: Neck"] --> HD["20: Head"]
```

---

## 5. Algoritmo de Featherstone Bidirecional (ABA)

O algoritmo calcula a inércia articulada completa $I^B_i$ (que inclui a inércia da subárvore abaixo **e** do restante do corpo acima do link $i$) em **4 fases**:

### 5.1 Fluxo do Cálculo de Inércias (`CalculateInertias`)
1. **Fase 0 — Inércias Rígidas Locais**:
   - Para cada link $i \in [0, N-1]$, calcula $I_i \leftarrow I^{\text{RBI}}_i$.
   - Se a raiz estiver fixa no mundo (`rootIsFixed`), multiplica massa e inércia do link `0` por $100\times$ durante a propagação (e zera $(I^B_0)^{-1}$ ao final).
2. **Fase 1 — Passagem *Bottom-Up* ($i = N-1 \dots 1$)**:
   - Armazena $I^A_{\text{down}, j} = I_i$ na junta $j = i - 1$.
   - Pré-computa o operador de propagação *down-up* ($A_{\downarrow, j}$ e $A^S_{\downarrow, j}$).
   - Projeta a inércia através da junta: $I_{\text{trans}} = A^S_{\downarrow, j} (I^A_{\text{down}, j})$.
   - Salva $I_{\text{trans}}$ temporariamente em `joint.upInertia` e acumula no pai: $I_{\text{parent}} \mathrel{+}= I_{\text{trans}}$.
3. **Fase 2 — Passagem *Top-Down* ($i = 1 \dots N-1$)**:
   - Neste ponto, $I_{\text{parent}}$ já é a inércia articulada **total** $I^B_{\text{parent}}$!
   - Recupera a inércia do resto do corpo vista de cima pela junta:
     $$I^A_{\text{up}, j} = I^B_{\text{parent}} - I_{\text{trans,down}, j}$$
   - Pré-computa o operador *up-down* ($A_{\uparrow, j}$ e $A^S_{\uparrow, j}$).
   - Projeta $I^A_{\text{up}, j}$ para baixo através da junta e soma em $I_i$:
     $$I^B_i = I^A_{\text{down}, j} + A^S_{\uparrow, j}(I^A_{\text{up}, j})$$
4. **Fase 3 — Inversão**:
   - Para todo link $i$, calcula $(I^B_i)^{-1} = \text{Inverse}(I^B_i)$.

### 5.2 Operadores de Propagação para Junta 1-DOF (Dobradiça)
Seja o eixo espacial da junta em coordenadas da origem $O$:
$$\hat{s} = \big(\hat{z}_{\text{world}}, \; p_{\text{joint}} \times \hat{z}_{\text{world}}\big)$$
E seja $\sigma \in [0, 0.9999]$ a **rigidez implícita da junta** (*internal joint stiffness*, fundamental para estabilidade numérica dos músculos — detalhada na Seção 7).

- **Pré-cálculo *Down-Up***:
  $$(I^A s)_{\downarrow} = I^A_{\text{down}} \hat{s}, \qquad d_{\downarrow} = \hat{s} \odot (I^A s)_{\downarrow}, \qquad \alpha_{\downarrow} = \frac{1 - \sigma}{d_{\downarrow}}$$
- **Pré-cálculo *Up-Down***:
  $$(I^A s)_{\uparrow} = I^A_{\text{up}} \hat{s}, \qquad d_{\uparrow} = \hat{s} \odot (I^A s)_{\uparrow}, \qquad \alpha_{\uparrow} = \frac{1 - \sigma}{\sigma d_{\downarrow} + (1 - \sigma) d_{\uparrow}}$$
- **Propagação de Velocidade, Força e Inércia** (mesma forma para $\downarrow$ e $\uparrow$):
  $$A \hat{v} = \hat{v} - \alpha \big((I^A s) \odot \hat{v}\big) \hat{s}$$
  $$A^S \hat{f} = \hat{f} - \alpha \big(\hat{s} \odot \hat{f}\big) (I^A s)$$
  $$I_{\text{trans}} = I^A - \alpha \, (I^A s)(I^A s)^S$$

### 5.3 Operadores de Propagação para Junta 3-DOF (Esférica)
Para uma junta esférica (3 graus de liberdade rotacionais em torno da âncora $p_J$), as equações ficam muito mais limpas ao **transladar a inércia para o centro da junta** $p_J$:
$$M_{\text{JC}} = M, \qquad H_{\text{JC}} = H - M [p_J]_\times, \qquad I_{\text{JC}} = I + [p_J]_\times H_{\text{JC}} - H_{\text{JC}}^T [p_J]_\times$$

O termo de rigidez implícita escalar $\gamma$ é calculado uma única vez no passo *down-up* e reaproveitado no *up-down*:
$$\gamma = \frac{1}{3}\,\text{tr}(I_{\text{JC},\downarrow}) \frac{\sigma}{1 - \sigma}$$

Blocos de acoplamento $3 \times 3$ (calculados para $\downarrow$ e $\uparrow$; zerados se $\sigma = 1$):
$$K_I = I_{\text{JC}} (I_{\text{JC}} + \gamma \mathbf{I}_3)^{-1}, \qquad K_H = H_{\text{JC}} (I_{\text{JC}} + \gamma \mathbf{I}_3)^{-1}$$

- **Propagação de Velocidade ($A\hat{v}$)**:
  1. Translada velocidade para a junta: $v_J = v_{\text{in}} + \omega_{\text{in}} \times p_J$.
  2. Remove a parcela rotacional livre absorvida pela junta: $\omega_{\text{out}} = \omega_{\text{in}} - (K_H^T v_J + K_I^T \omega_{\text{in}})$.
  3. Translada de volta para a origem: $v_{\text{out}} = v_J + p_J \times \omega_{\text{out}}$.
- **Propagação de Força ($A^S\hat{f}$)**:
  1. Torque na junta: $\tau_J = \tau_{\text{in}} + f_{\text{in}} \times p_J$.
  2. $\tau_{\text{out},J} = \tau_J - K_I \tau_J$, $\quad f_{\text{out}} = f_{\text{in}} - K_H \tau_J$.
  3. Torque global: $\tau_{\text{out}} = \tau_{\text{out},J} + p_J \times f_{\text{out}}$.
- **Propagação de Inércia ($I_{\text{trans}}$)**:
  $$M' = M_{\text{JC}} - K_H H_{\text{JC}}^T, \qquad I' = I_{\text{JC}} - K_I I_{\text{JC}}, \qquad H' = H_{\text{JC}} - K_H I_{\text{JC}}$$
  Em seguida translada $(M', H', I')$ de volta por $-p_J$. *(Caso especial: se $\sigma = 0$ e o motor de velocidade estiver desligado, $H' = 0$ e $I' = 0$, restando apenas $M'$ transladado).*

---

## 6. Forças de Coriolis e Propagação Incremental Preguiçosa (*Lazy Impulses*)

### 6.1 Forças de Viés (Coriolis e Centrífugas)
Antes do passo de solver, `UpdateVelocities(dt)` subtrai temporariamente a velocidade linear da raiz $v_0$ de todos os links (para estabilidade numérica em alta velocidade, ex.: personagem em cima de um carro) e executa duas passagens de forças de viés:

1. **Coriolis local**: para todo link $i$, $p_i = \hat{v}_i \times_s (I^{\text{RBI}}_i \hat{v}_i)$.
2. **Passagem *Bottom-Up* ($i = N-1 \dots 1$)**:
   $$u_i = A_{\downarrow, i}^S \Big(p_i + I^A_{\text{down}, i} (\hat{v}_{\text{parent}} \times_s \hat{v}_i)\Big), \qquad p_{\text{parent}} \mathrel{+}= u_i$$
3. **Passagem *Top-Down* ($i = 1 \dots N-1$)**:
   $$p_i \mathrel{+}= A_{\uparrow, i}^S \Big(p_{\text{parent}} - u_i - I^A_{\text{up}, i} (\hat{v}_{\text{parent}} \times_s \hat{v}_i)\Big)$$
4. **Integração**: $\hat{v}_i \mathrel{+}= -\Delta t \cdot (I^B_i)^{-1} p_i$, e restaura $v_0$.

### 6.2 Aplicação Incremental de Impulsos em $O(\text{profundidade})$
Durante o solver LCP iterativo (contatos com chão, paredes, colisões entre membros e limites de juntas), dezenas de impulsos são aplicados por frame. Recalcular todas as $N$ velocidades a cada impulso seria $O(K \cdot N)$. A solução é **propagação preguiçosa** mantendo:
- Um único cursor `incrementalBase` (o link que recebeu o último impulso não propagado para cima).
- Um buffer por link `velToPropUp[i]` (velocidade pendente de subida).
- Um cache por junta `velToPropDown[j]` (última velocidade do pai já propagada para o filho).

```cpp
void ArticulatedBody::ApplyIncrementalImpulse(int linkIdx, const SpatialVector& impulse) {
    // 1. Variação imediata exata neste link graças à inércia bidirecional (I^B)^-1
    SpatialVector dv = m_Links[linkIdx].m_InvArticulatedInertia.Transform(impulse);

    // 2. Move o cursor incrementalBase até linkIdx via Ancestral Comum Mais Próximo (LCA)
    if (m_IncrementalBase != -1 && m_IncrementalBase != linkIdx) {
        int lca = FindLeastCommonAncestor(m_IncrementalBase, linkIdx);

        // Sobe de incrementalBase até LCA
        int curr = m_IncrementalBase;
        while (curr != lca) {
            int p = m_ParentIndex[curr - 1];
            PropagateOnceUp(curr, p);
            curr = p;
        }

        // Desce de LCA até linkIdx (empilhando caminho reverso)
        int path[MAX_LINKS], pathLen = 0;
        curr = linkIdx;
        while (curr != lca) {
            path[pathLen++] = curr;
            curr = m_ParentIndex[curr - 1];
        }
        for (int k = pathLen - 1; k >= 0; --k) {
            int c = path[k];
            int p = m_ParentIndex[c - 1];
            PropagateOnceDown(c, p);
        }
    }

    // 3. Registra variação no novo cursor
    m_IncrementalBase = linkIdx;
    m_PartVelocities[linkIdx]   = m_PartVelocities[linkIdx]   + dv;
    m_VelToPropUp[linkIdx]      = m_VelToPropUp[linkIdx]      + dv;
}

void ArticulatedBody::PropagateOnceUp(int child, int parent) {
    Joint& j = m_Joints[child - 1];
    SpatialVector upDelta = j.TransformByAupdown(m_VelToPropUp[child]);
    j.m_VelToPropDown           = j.m_VelToPropDown + upDelta;
    m_PartVelocities[parent]    = m_PartVelocities[parent] + upDelta;
    m_VelToPropUp[parent]       = m_VelToPropUp[parent] + upDelta;
    m_VelToPropUp[child]        = { {0,0,0}, {0,0,0} };
}

void ArticulatedBody::PropagateOnceDown(int child, int parent) {
    Joint& j = m_Joints[child - 1];
    SpatialVector diff = m_PartVelocities[parent] - j.m_VelToPropDown;
    m_PartVelocities[child] = m_PartVelocities[child] + j.TransformByAdownup(diff);
    j.m_VelToPropDown       = m_PartVelocities[parent];
}

void ArticulatedBody::EnsureVelocitiesFullyPropagated() {
    if (m_IncrementalBase == -1) return;
    int curr = m_IncrementalBase;
    while (curr != 0) {
        int p = m_ParentIndex[curr - 1];
        PropagateOnceUp(curr, p);
        curr = p;
    }
    m_VelToPropUp[0] = { {0,0,0}, {0,0,0} };
    for (int i = 1; i < m_NumLinks; ++i) {
        PropagateOnceDown(i, m_ParentIndex[i - 1]);
    }
    m_IncrementalBase = -1;
}
```

### 6.3 Resposta a Torque Unitário (Necessária para os Músculos)
Quando uma junta aplica um torque interno $+\vec{\tau}$ no filho e $-\vec{\tau}$ no pai, a variação resultante na **velocidade angular relativa** $\Delta \omega_{\text{rel}} = \Delta \omega_c - \Delta \omega_p$ é dada exatamente por:
$$\Delta \hat{v}_c^{(0)} = (I^B_c)^{-1}(0, \vec{\tau}), \qquad \Delta \hat{v}_p^{(0)} = (I^B_p)^{-1}(0, \vec{\tau})$$
$$\Delta \omega_{\text{rel}} = \Big(\Delta \hat{v}_c^{(0)} + A_{\downarrow}(-\Delta \hat{v}_p^{(0)})\Big)_\omega - \Big(-\Delta \hat{v}_p^{(0)} + A_{\uparrow}(\Delta \hat{v}_c^{(0)})\Big)_\omega$$

Isso permite mapear diretamente uma aceleração angular desejada $\vec{\alpha}_{\text{alvo}}$ (vinda do controlador PD muscular) para o torque exato $\vec{\tau}$ necessário, considerando a inércia acoplada de **todo o esqueleto**!

---

## 7. Parametrização das Juntas, Limites Elípticos e Motor Muscular (PD)

### 7.1 Junta 1-DOF (Joelho e Cotovelo)
- **Ângulo atual**: $\theta = \text{atan2}\big(\hat{x}_C \cdot (\hat{z}_{\text{axis}} \times \hat{x}_P),\; \hat{x}_C \cdot \hat{x}_P\big) \in [-\pi, \pi]$.
- **Velocidade angular**: $\dot{\theta} = \hat{z}_{\text{axis}} \cdot (\omega_C - \omega_P)$.
- **Limites rígidos**: $[\theta_{\min}, \theta_{\max}]$ contraídos internamente pela penetração angular permitida (se $\theta_{\max} - \theta_{\min} > 1.99\pi$, o limite abre para $[-2\pi, 2\pi]$ permitindo rotação contínua).

### 7.2 Junta 3-DOF (Ombro, Quadril, Coluna, Pescoço, Tornozelo, Punho)
Em vez de ângulos de Euler (que sofrem de *gimbal lock* severo em ombros e quadris), usa-se decomposição **Swing-Twist** em coordenadas **`(lean1, lean2, twist)`**:

Sejam $\hat{z}_P$ o eixo central da junta no pai e $\hat{z}_C$ o eixo central no filho (ambos no espaço do mundo):
1. **Eixo e ângulo de inclinação (*lean*)**:
   $$\vec{l} = \hat{z}_P \times \hat{z}_C, \qquad \hat{l} = \frac{\vec{l}}{\|\vec{l}\|}, \qquad \theta_{\text{lean}} = \text{atan2}(\|\vec{l}\|, \; \hat{z}_P \cdot \hat{z}_C) \in [0, \pi]$$
2. **Eixo e fator de torção (*twist*)**:
   $$\hat{t} = \frac{\hat{z}_P + \hat{z}_C}{\|\hat{z}_P + \hat{z}_C\|}, \qquad f_{\text{twist}} = \frac{2}{\|\hat{z}_P + \hat{z}_C\|} = \frac{1}{\cos(\theta_{\text{lean}}/2)}$$
   *(Se $\theta_{\text{lean}} \approx 0$, escolhe-se qualquer $\hat{l} \perp \hat{z}_P$, $\hat{t} = \hat{z}_P$ e $f_{\text{twist}} = 1$.)*
3. **Ângulo de torção ($\psi$)**: desfaz-se a rotação $-\theta_{\text{lean}}$ em torno de $\hat{l}$ sobre o eixo $\hat{x}_C$ do filho para trazê-lo ao plano XY do pai; projeta-se no frame da junta do pai para obter $\psi = \text{atan2}(x'_y, x'_x) \in [-\pi, \pi]$.
4. **Projeção em `lean1` e `lean2`**:
   Definindo $\hat{l}_1 = +\hat{y}_J$ e $\hat{l}_2 = -\hat{x}_J$, e os coeficientes de base $a = \hat{l} \cdot \hat{l}_1$, $c = \hat{l} \cdot \hat{l}_2$:
   $$\text{lean}_1 = \theta_{\text{lean}} \, a, \qquad \text{lean}_2 = \theta_{\text{lean}} \, c, \qquad \text{twist} = \psi$$
   E com o terceiro eixo ortogonal $\hat{e}_3 = \hat{l} \times \hat{t}$, as velocidades angulares nas coordenadas de junta são:
   $$\dot{\theta}_L = \omega_{\text{rel}} \cdot \hat{l}, \qquad \dot{\theta}_3 = \frac{\omega_{\text{rel}} \cdot \hat{e}_3}{f_{\text{twist}}}, \qquad \dot{\psi} = (\omega_{\text{rel}} \cdot \hat{t}) \, f_{\text{twist}}$$
   $$\dot{\text{lean}}_1 = \dot{\theta}_L a + \dot{\theta}_3 c, \qquad \dot{\text{lean}}_2 = \dot{\theta}_L c - \dot{\theta}_3 a, \qquad \dot{\text{twist}} = \dot{\psi}$$

#### Conversão Quatérnion $\leftrightarrow$ `(lean1, lean2, twist)`
```cpp
Quat LeanAndTwistToQuat(float lean1, float lean2, float twist) {
    // q = q_lean * q_twist
    float halfTw = 0.5f * twist;
    Quat qTwist = { 0.0f, 0.0f, sinf(halfTw), cosf(halfTw) };

    float theta = sqrtf(lean1 * lean1 + lean2 * lean2);
    float alpha = (theta > 1e-6f) ? (sinf(0.5f * theta) / theta) : 0.5f;
    Quat qLean  = { -alpha * lean2, alpha * lean1, 0.0f, cosf(0.5f * theta) };

    return qLean * qTwist;
}

Vec3 QuatToLeanAndTwist(const Quat& q) {
    // Eixo Z rotacionado por q
    Vec3 u = q.Rotate({0.0f, 0.0f, 1.0f});
    float s = sqrtf(u.x * u.x + u.y * u.y);
    float theta = atan2f(s, u.z);

    Quat qUnlean = {0.0f, 0.0f, 0.0f, 1.0f};
    float lean1 = 0.0f, lean2 = 0.0f;
    if (s > 1e-6f) {
        float halfSin = sinf(0.5f * theta);
        qUnlean = { halfSin * (u.y / s), -halfSin * (u.x / s), 0.0f, cosf(0.5f * theta) };
        lean1 = (u.x / s) * theta;
        lean2 = (u.y / s) * theta;
    }
    Quat qTwist = qUnlean * q;
    float twist = 2.0f * atan2f(qTwist.z, qTwist.w);
    return { lean1, lean2, twist };
}
```

#### Limite Cônico Elíptico em 3-DOF
As articulações humanas não têm limites quadrados — o ombro e o quadril se movem dentro de um **cone elíptico** $(L_{1,\max}, L_{2,\max})$ com limite de torção independente $T_{\max}$:
$$F^2 = \theta_{\text{lean}}^2 \left[ \left(\frac{\hat{l} \cdot \hat{y}_J}{L_{1,\max}}\right)^2 + \left(\frac{\hat{l} \cdot \hat{x}_J}{L_{2,\max}}\right)^2 \right]$$
- Se $F^2 \ge 1$, o limite foi violado com excesso $e = \theta_{\text{lean}} - \theta_{\text{lean}} / \sqrt{F^2}$.
- O solver adiciona **2 DOFs de restrição** ao LCP: um ao longo de $\hat{l}$ (com penetração $e$) e outro ao longo de $\hat{e}_3$ (com penetração $0$, para conter deslizamento lateral contra a parede do cone).
- A torção é testada separadamente: $|\psi| \ge T_{\max}$ adiciona 1 DOF ao longo de $\hat{t}$ escalado por $f_{\text{twist}}$.

### 7.3 Controlador Muscular PD com Estabilização Semi-Implícita
Um motor de *Active Ragdoll* **não** aplica torques de mola explícitos diretamente sem amortecimento implícito, pois molas fortes com $\Delta t = 1/60\text{ s}$ explodem numericamente. A solução elegante combina:

1. **Lei PD em aceleração angular** (independente da massa do osso):
   $$\alpha_{\text{alvo}} = k_p (\theta_{\text{alvo}} - \theta) + k_d (\dot{\theta}_{\text{alvo}} - \dot{\theta})$$
   onde $k_p = \omega_n^2 = \text{stiffness}^2$ e $k_d = 2 \zeta \omega_n = 2 \cdot \text{damping} \cdot \text{stiffness}$.
2. **Trava Anti-Overshoot**:
   Prevê o próximo ângulo $\theta_{\text{pred}} = \theta + (\dot{\theta} + \alpha_{\text{alvo}} \Delta t)\Delta t$. Se cruzar o alvo no mesmo passo ($\text{sinal}(\theta_{\text{pred}} - \theta_{\text{alvo}}) \neq \text{sinal}(\theta - \theta_{\text{alvo}})$), zera $\alpha_{\text{alvo}} = 0$.
3. **Estabilidade Semi-Implícita via Rigidez ABA ($\sigma$)**:
   Antes do passo físico, calcula-se a rigidez interna $\sigma$ inserida diretamente nas matrizes de Featherstone:
   ```cpp
   float dtClamped = std::max(dt, 1.0f / 60.0f);
   float f2 = (strength + 8.0f * damping) * 0.5f * muscleStiffness * dtClamped;
   float internalStiffness = std::clamp(f2 / (f2 + 1.0f), 0.1f * dtClamped * 60.0f, 0.9999f);
   ```
   Como $\sigma$ reduz a resposta da junta por $(1 - \sigma)$, o teto máximo de torque muscular é compensado por:
   $$\tau_{\max,\text{efetivo}} = \frac{\tau_{\text{cap}}}{1 - \sigma}$$
4. **Conversão Aceleração $\to$ Torque Exato via Resposta Articulada**:
   - **1-DOF**: consulta $R = \text{ResponseToUnitTorque}(\hat{z}_{\text{axis}})$; então $\tau = \text{clamp}(\alpha_{\text{alvo}} / R,\; -\tau_{\max}, +\tau_{\max})$.
   - **3-DOF**:
     1. Mapeia $(\alpha_{l1}, \alpha_{l2}, \alpha_{\text{tw}})$ para o espaço do mundo:
        $$\alpha_{\text{lean}} = \alpha_{l1} a + \alpha_{l2} c, \qquad \alpha_{\text{third}} = (\alpha_{l1} c - \alpha_{l2} a) f_{\text{twist}}, \qquad \alpha_{\text{twist}} = \alpha_{\text{tw}} / f_{\text{twist}}$$
        $$\vec{\alpha}_{\text{world}} = \alpha_{\text{lean}} \hat{l} + \alpha_{\text{third}} \hat{e}_3 + \alpha_{\text{twist}} \hat{t}$$
     2. Monta a matriz de resposta angular $3 \times 3$ $M_{\text{resp}}$ cujas colunas são `TotalResponseToTorque(e_x)`, `(e_y)` e `(e_z)`.
     3. Resolve o sistema linear $M_{\text{resp}} \vec{\tau} = \vec{\alpha}_{\text{world}}$ via **SVD** (para robustez perto de singularidades).
     4. Projeta $\vec{\tau}$ de volta em `(lean1, lean2, twist)`, aplica clamp por eixo `[minTorque, maxTorque]`, recompõe no mundo e aplica os impulsos angulares $+\vec{\tau}\Delta t$ no filho e $-\vec{\tau}\Delta t$ no pai.

---

## 8. Integração de Posição e Reconexão Conservativa (`JoinBack`)

Ao final do passo de velocidade e LCP, a integração avança posições e orientações de todos os segmentos por $\Delta t$. Devido à integração finita de rotações, pequenas folgas numéricas podem acumular nas âncoras das juntas.

A função **`JoinBackPositionsAndVelocities()`** percorre a árvore *top-down* ajustando a posição de cada link filho para que sua âncora coincida exatamente com a âncora no link pai, e ao final aplica uma **translação uniforme em todos os links** para que o **Centro de Massa total do corpo permaneça exatamente inalterado** (conservação de momento linear). Em seguida, recalcula as matrizes mundiais e invoca `CalculateInertias()` deixando o corpo pronto para o próximo ciclo.
