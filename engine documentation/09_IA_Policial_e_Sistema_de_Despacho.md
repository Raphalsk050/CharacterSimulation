# 09 — IA Policial, Sistema de Procurado e Diretor de Despacho

Um sistema policial convincente em mundo aberto não funciona apenas dando "aggro" em NPCs próximos — ele combina **4 camadas coordenadas**:
1. **Percepção, Crimes e Nível de Procurado (*Wanted & Evasion*)** — testemunhas, cones de visão, camuflagem e compartilhamento de última posição conhecida (LKP).
2. **Diretor de Despacho (*Dispatch Director*)** — orçamentos por nível de alerta, reciclagem de unidades, *spawn* invisível em anel viário de 16 direções e atribuição dinâmica de ordens.
3. **Combate Tático a Pé e Busca em Perímetro** — prisão vs. força letal, diretor de esquadrão, análise tática de NavMesh, flanqueamento e avanço em fila com varredura de esquinas.
4. **Perseguição Veicular Multi-Carro, Bloqueios Dinâmicos e Helicópteros** — coordenação sem engavetamento, *PIT maneuver*, *Ram*, *Blocking*, *J-turn*, faixas de pregos inteligentes, órbita aérea, holofote preditivo e rapel em duas ondas.

---

## 1. Sistema de Crimes, Testemunhas e Nível de Procurado (*Wanted*)

### 1.1 Pipeline de Denúncia de Crimes
- **Crimes Menores e *Parole***: infrações leves (alta velocidade, direção perigosa) não geram estrelas imediatamente — ativam uma janela temporária de *parole* (1 estrela latente); qualquer crime seguinte durante a janela restaura o nível imediatamente.
- **Detecção Imediata vs. Fila de Testemunhas**:
  - Se houver unidade policial dentro do raio de detecção imediata do crime (expandido se o policial estiver na tela) ou se a vítima for um agente da lei, aplica o nível imediatamente (atraso `0 ms` para agressão/tiro contra policial, `1000 ms` para demais) e alerta policiais próximos.
  - Caso contrário, enfileira em um buffer fixo de **16 crimes pendentes** (tempo de vida `15 s`, atraso padrão de denúncia `10 s`).
- **Três Passagens de Observação de Testemunhas (até 8 testemunhas / 3 denunciantes ativos por crime)**:
  1. **Vítima**: testemunha automática se sobreviver.
  2. **Audição** (dentro do 1º segundo): consulta NPCs no raio acústico do crime (armas silenciadas e ataques furtivos têm raio zero ou mínimo).
  3. **Visão** (*time-sliced*: **1 teste de LOS assíncrono por frame**): verifica campo de visão de pedestres ao redor.
- **Ação da Testemunha Civil**:
  - Se um policial testemunhar, denuncia instantaneamente.
  - Civis aguardam `1,0 s` para agregação e executam uma de 3 ações: (a) **ligar pelo celular** (`CallPolice` — se o jogador incapacitar a testemunha antes do fim da ligação, o crime é cancelado!), (b) **correr até um policial próximo** (`SeekLaw`), ou (c) **denúncia simulada em veículo** (timer de `5,0 s`).

### 1.2 Máquina de Estados de Procurado e Evasão por Linha de Visão (*Hidden Evasion*)
```mermaid
stateDiagram-v2
    [*] --> Clean
    Clean --> ActiveSighted: Crime denunciado
    ActiveSighted --> Searching: Saiu da área inicial (20m ou 30s)\nE > 1s sem avistamento
    Searching --> ActiveSighted: Qualquer policial obtém LOS claro\n(zera timer de evasão)
    Searching --> Searching: Novo crime sem LOS\n(reduz progresso de evasão em 3,5s)
    Searching --> Clean: Timer de evasão atingido\n(aplica anistia de 2s)
```
- **Área Inicial (`20 m` / `30 s`)**: impede que o jogador entre em modo de fuga antes de sequer sair do local do crime (quebrada imediatamente se mergulhar fundo na água).
- **Deriva Elástica do Centro de Busca (`CurrentSearchAreaCentre`)**: quando a visão é perdida, as buscas iniciam na **LKP** (*Last Known Position*), mas o centro de busca deriva lentamente na direção real do jogador a **`0,75–0,90 m/s`** limitado a uma distância máxima de atraso (**`60 m` a pé / `30 m` de carro**). Isso mantém patrulhas relevantes e tensas sem "roubar" a posição exata do jogador.

### 1.3 Cones de Visão, Furtividade, Folhagem e Troca de Veículo
- **Envelope de Visão (local à cabeça/veículo)**:
  - **Cone de Foco**: $|\text{azimute}| < 60^\circ$ e $|\text{elevação}| < 60^\circ$ $\implies$ alcance padrão **`60 m`** (escalado pela dificuldade e multiplicado pelo modificador de *stealth* se agachado).
  - **Cone Periférico**: azimute $\pm 90^\circ$, elevação $[-75^\circ, +60^\circ]$ $\implies$ alcance **`5 m`**.
  - **Retrovisor (policial dirigindo)**: cone traseiro de $45^\circ$ até **`45 m`**.
  - **Alvos aéreos/submersos**: helicópteros multiplicam alcance (`~2,5x`); mergulhadores abaixo da profundidade limite e submarinos totalmente submersos são invisíveis para unidades de superfície.
- **Esconder-se em Arbustos (Folhagem Grande)**: quando o jogador sobrepõe um colisor de folhagem com raio $> 0{,}9\text{ m}$ e o policial **não** tinha LOS no frame anterior, o alcance máximo de detecção cai drasticamente para **`20 m`**.
- **Trocar de Carro sem Ser Visto**: entrar em um veículo civil só o marca como "procurado" (`vehicle.isWanted = true`) se o jogador tiver sido avistado nos últimos **`2,0 s`**. Se trocar fora de visão, o veículo permanece "limpo" e policiais sem LOS prévio só reconhecem o jogador dentro dele a menos de **`20 m`**.

### 1.4 Fórmula de Dificuldade Dinâmica (Atualizada a cada `1,0 s`)
```cpp
float ComputeWantedDifficulty(
    int wantedLevel, float distFromLKP, float searchRadius, float timeEvading)
{
    float base = 0.7f * kLevelDifficulty[wantedLevel]
               + 0.2f * (1.0f - std::clamp(distFromLKP / searchRadius, 0.0f, 1.0f))
               + 0.1f * Random01();

    // Decaimento gradual conforme o jogador consegue sustentar a fuga (até 120s)
    float decay = std::clamp(timeEvading / 120.0f, 0.0f, 1.0f);
    return std::clamp(base * (1.0f - decay), 0.0f, 1.0f);
}
```
Esse escalar `difficulty ∈ [0, 1]` interpola linearmente alcance sensorial, cadência de tiro, precisão, velocidade máxima de viaturas/helicópteros, intervalo entre ondas de *spawn* e chance de emboscada.

### 1.5 Escalonamento de Níveis (1 a 5 Estrelas)
| Nível | Comportamento Principal | Serviços Ativos |
| :---: | :--- | :--- |
| **1★** | Tentativa de prisão não-letal (só o policial mais próximo realiza a abordagem; escala para 2★ se resistir ou fugir em veículo $> 10\text{ s}$) | Viaturas padrão, patrulha a pé, barcos se na água |
| **2★** | Combate letal, tiros de dentro de veículos habilitados por dificuldade | Mais viaturas, patrulhas de rodovia/campo |
| **3★** | Apoio aéreo com atiradores + holofote noturno (`19:00–07:00`) + bloqueios de estrada | + **1º Helicóptero Policial** + **Bloqueios / Faixas de Pregos** |
| **4★** | Esquadrões táticos blindados em formação + rapel aéreo se alvo inacessível por rua | + **Viaturas Táticas (SWAT)** + **Helicóptero Tático** |
| **5★** | Densidade máxima, manobras agressivas de PIT/esmagamento, 2 helicópteros simultâneos | + **2º Helicóptero** + orçamento máximo em todos os serviços |

---

## 2. Diretor de Despacho (*Dispatch Director*)

A arquitetura separa **3 gerenciadores com pools fixos**:
- **`IncidentManager`** (até 50 incidentes ativos): cada jogador procurado gera um `WantedIncident` com contadores `[Requested, Allocated, Assigned, Arrived]` por tipo de serviço.
- **`OrderManager`** (até 150 ordens táticas): cada agente recebe exatamente 1 ordem ativa (`GotoLocation`, `SearchOnFoot`, `SearchInVehicle`, `AttemptArrest`, `Combat`, `WaitPulledOver`, `WaitCruising`, `WaitAtRoadBlock`, `GotoDropOff`, `GotoAbseiling`).
- **`DispatchManager`**: coordena cada `DispatchService` (Viatura, Helicóptero, Equipe Tática Terrestre, Helicóptero Tático, Bloqueio, Barco, etc.).

### 2.1 Ciclo em 7 Estágios de Cada `DispatchService`
1. **Ordenar Incidentes**: ordena incidentes por demanda decrescente (maior nível de procurado primeiro).
2. **Realocação Tática Automática**: em níveis $\ge 4$, se o jogador estiver a pé em local inacessível por ruas (falha de spawn rodoviário $> 10\text{ s}$, nó viário $> 150\text{ m}$ ou múltiplos agentes reportando alvo inalcançável), **deduz 2 viaturas táticas (6 agentes) e adiciona 1 helicóptero tático (5 agentes)** para inserção por rapel!
3. **Alocar Orçamentos**: define quantas unidades cada incidente pode ter.
4. **Validar Ordens Existentes**: aplica período de carência de **`20 s`** para unidades recém-criadas; após isso, dispensa unidades que ficaram longe demais além do raio de corte.
5. **Divisão em Multiplayer**: divide o limite global entre jogadores procurados próximos (raio de `100–200 m`).
6. **Streaming de Modelos**: requisita veículos/uniformes adequados à zona atual (cidade, campo, base militar).
7. **Gerenciar Recursos (`needed = Allocated - Assigned`)**:
   - **Passo A — Reciclagem primeiro**: reaproveita unidades ambientes livres (ordem: viaturas próximas $\to$ policiais a pé próximos $\to$ pool).
   - **Passo B — *Spawn* em Ondas Temporizadas**: respeita cooldown por serviço (ex.: viaturas `2 s`, bloqueios `15 s`, helicópteros `30 s` + cooldown de `30 s` após abatido).
   - **Passo C — Atribuição e Reatribuição Dinâmica**: quando uma ordem falha/termina (ex.: chegou à LKP sem ver o alvo, ou zona de pouso do helicóptero ficou obstruída), o agente solicita nova ordem (`Goto -> Search`, `WaitPulledOver -> Combat`, `DropOff -> Abseiling`).

### 2.2 Seleção de Ponto de *Spawn* em 16 Raios Viários (Fora da Visão)
Para que viaturas nunca "apareçam do nada" na frente da câmera e venham sempre de múltiplas direções:
- Mantém **16 raios espaçados a cada $22{,}5^\circ$** ao redor de `CurrentSearchAreaCentre`, atualizados em *time-slicing* (**1 raio por frame**).
- Caminha pelo grafo viário seguindo **arestas de entrada** (garantindo caminho trafegável *até* o alvo) até `IdealSpawnDistance` (ex.: `250 m`).
- **Filtro de Frustum**: rejeita qualquer candidato dentro de `150 m` cuja esfera de raio `5 m` intersecte o frustum da câmera de qualquer jogador.
- **Heurística de Pontuação**:
  $$\text{Score} = w_d \cdot \underbrace{\frac{\min(d_{\text{closestVeh}}^2, (2 R_{\text{ideal}})^2)}{(2 R_{\text{ideal}})^2}}_{\text{espalhamento entre viaturas}} + w_{\text{dir}} \cdot \underbrace{\big(0{,}5 + 0{,}5 (\hat{d}_{\text{spawn}} \cdot \hat{v}_{\text{target}})\big)}_{\text{interceptação à frente se fugindo } \ge 10\text{ m/s}} + w_r \cdot \text{rand}(0,1)$$
- **Emboscadas à Frente (*Wait-In-Front*)**: quando um raio está no cone frontal ($\text{dot} \ge 0{,}707$), pode criar viaturas já **estacionadas no meio-fio** (`WaitPulledOver`, que arrancam com boost ao jogador passar) ou **em cruzeiro à frente** (`WaitCruising`, até `60%` de chance em rodovias quando o jogador passa de `7,5 m/s`).
- **Despawn Dinâmico (a cada `3 s`)**: marca viaturas fora da tela para deleção rápida se o jogador estiver se afastando delas e elas estiverem atrasadas ou aglomeradas umas sobre as outras.

---

## 3. Combate Tático a Pé, Equipes Especiais e Busca em Perímetro

### 3.1 Diretor de Combate de Esquadrão (`CombatDirector`)
Agrupa até **32 agentes aliados** em um raio de `100 m` e avalia a cada `1,0 s` uma máquina de estados situacional que altera as ordens de todo o grupo:
- **`Normal`**: combate padrão.
- **`FallBack` (Recuo, mín. `5 s`)**: dispara se $\ge 25\%$ do esquadrão morreu nos últimos `30 s` **ou** o jogador empunha arma pesada/explosiva; grita `"FALL_BACK"` e muda o alcance de ataque de todos para `VeryFar`.
- **`Lull` (Impasse, máx. `15 s`)**: dispara após `10 s` sem ninguém ter LOS claro; reduz cadência de tiro para `0,5x` e dobra o intervalo entre rajadas.
- **`Escalate` (Avanço Coordenado, máx. `30 s`)**: após `15 s` de impasse, sorteia **1/3 do esquadrão** para **fogo de supressão (`CoverFire`)** e **2/3** para **avanço agressivo/flanqueamento (`AttackRange = Near`)**!

### 3.2 Análise Tática de NavMesh, Cobertura e Flanqueamento
- **64 Pontos Táticos no NavMesh**: mantidos em um anel de `[8 m, 42 m]` ao redor do alvo (espaçamento mínimo `4–7 m`, mutex `Reserve(agent)` para espalhar policiais). Rotas que falham ou passam na linha de tiro direta acumulam penalidade `badRouteValue += 1.0` (contaminando vizinhos em `5 m` e decaindo `-0,02/s`).
- **Pontuação de Cobertura** (fatiada em 128 avaliações/frame): preferência aditiva para manter a cobertura atual (`+5.0`, evita efeito "dança das cadeiras"), distância ótima `[15 m, 25 m]` (`+3.0`), e cobertura em flanco (`1,35x`).
- **Flanqueamento por Esferas de Influência**: injeta esferas de custo penalizado (`raio 20 m`, peso `5.0`) ao longo da linha reta entre o policial e o alvo no A* do NavMesh — forçando o planejador de caminhos a gerar rotas naturais pelos flancos fora do cone de fogo!

### 3.3 Avanço Tático em Fila e Varredura de Esquinas (Equipes Especiais)
Esquadrões táticos avançam em formação linear (`FollowInLine`) com um líder:
- O líder inspeciona os próximos segmentos do NavMesh; se detectar uma **curva acentuada** (`dot < 0.98`) ou transição de interior com sonda de `4 m` bloqueada (esquina cega), para, faz sinal manual (`"freeze"`), agacha e faz varredura de mira (`AimSweep`), depois sinaliza `"come"` para continuar. Ao obter contato visual, propaga o alvo para todo o grupo simultaneamente.

### 3.4 Padrão de Busca em Perímetro (Truque do "Ponto de Fuga Sintético")
Quando perdem visão:
1. O gerador de busca estreita gradualmente o raio de amostragem polar ao redor de `CurrentSearchAreaCentre` conforme o tempo passa (`100 m -> 15 m` ao longo de `120 s`).
2. Ao chegar na LKP com o último rumo conhecido do jogador ($\theta \pm 0{,}75\text{ rad}$), o agente cria um **ponto de repulsão sintético atrás da LKP**:
   $$p_{\text{flee}} = p_{\text{LKP}} - (\sin\theta, \cos\theta, 0) \cdot d_{\text{offset}}$$
   e executa o algoritmo de "fugir" desse ponto no NavMesh ou grafo viário — fazendo os policiais se abrirem em leque para a frente na direção provável da fuga do jogador!

---

## 4. Perseguição Veicular Multi-Carro, Bloqueios e Helicópteros

### 4.1 Coordenador de Perseguição (`VehicleChaseDirector`)
Gerencia até **16 viaturas** perseguindo o mesmo alvo evitando colisões caóticas entre policiais:
- **Travas de Exclusividade**: no máximo **1 viatura** bloqueando à frente (`CruisingInFront`), no máximo **1 viatura** (a mais próxima atrás) fazendo manobra agressiva (`Ram` / `PIT` / `Block`), e no máximo **1** emparelhando ao lado (`PullAlongside`).
- **Sanduíche Coordenado (*Pinch Box*)**: quando há 1 viatura bloqueando na frente, o diretor liga automaticamente `ContinuousRam` na viatura mais próxima atrás para prensar o jogador entre os dois carros!
- **Comboio Escalonado (a cada `0,5 s`)**: transforma todas as viaturas traseiras no espaço local do alvo e atribui slots longitudinais $y_k = k \cdot (L_{\text{veh}} + 5\text{ m})$ minimizando $\text{custo} = 1{,}2 |x| + 1{,}0 |y_k - y|$.

### 4.2 FSM de Perseguição, *Rubber-Banding* e Manobras Individuais
- **Escolha de Estado**: `CloseDistance` ($d \ge 100\text{ m}$), `Pursue` ($\text{dot} \ge -0{,}707$), `Block` ($\text{dot} \le -0{,}707$).
- **Disparo de Manobra Agressiva** (cooldown `3–5 s`, $d \le 25\text{ m}$, $\text{dot} \ge 0{,}707$, volante do alvo reto $|\delta| \le 0{,}1\text{ rad}$):
  - **Timer de Frustração**: após `10 s` apto sem conseguir concluir uma manobra, força `Ram`.
  - Sorteio ponderado: `Ram` (peso `2.0`), `Block` (`1.0`, dobra para `2.0` em baixa velocidade), `SpinOut/PIT` (`1.0`), `PullAlongside` (`1.0`).
- ***Rubber-Banding* (Boost Dinâmico em Retas)**: ativa controle de aderência/tração/estabilidade e, somente quando o volante está reto ($|\delta| \le 0{,}08\text{ rad}$), escala a potência do motor de `1.0x` até `15.0x` (`10.0x` em MP) proporcionalmente a `clamp(vDesired - vCurrent, 1, 50)`.
- **5 Sub-Manobras**:
  1. **`Pursue` (Acompanhamento)**: linha reta $< 20\text{ m}$, linha reta condicional a LOS no NavMesh em `[20, 50 m]`, grafo viário $> 50\text{ m}$. Ajusta velocidade usando distância de Manhattan entre para-choques contra distância ideal `15 m + slotOffset` + *drift* lateral suave para não parecer um trem sobre trilhos.
  2. **`Ram` (Abalroamento)**: desliga desvio do alvo; no modo padrão recua por `5 s` após o impacto; no modo `Continuous` (sanduíche) iguala a velocidade projetada no alvo por `3 s` sem ricochetear.
  3. **`SpinOut` (Manobra PIT)**: transforma o para-choque traseiro do alvo para o frame local da viatura (`bumperOverlap = ourMaxY - targetRearY`, `sidePadding`). Ao emparelhar com `bumperOverlap >= 1,0 m` e `sidePadding < 2,5 m`, executa esterçamento brusco (`Turn`) contra o para-lama traseiro por `1,0 s` (com ajuste temporário de razão de massa inversa para garantir o giro!).
  4. **`Block` (`CruiseInFront` / `BrakeInFront` / `BackAndForth`)**:
     - `CruiseInFront`: projeta sua posição futura no vetor velocidade do alvo para fechar a faixa e reduz para `0,5x–0,75x` da velocidade quando morto à frente (`dot >= 0,98`).
     - `BrakeInFront` (em sentido oposto na mesma rua): resolve analiticamente o tempo de interceptação:
       $$t_{\text{intercept}} = \frac{(p_{\text{me}} - p_{\text{target}}) \cdot v_{\text{target}}}{(v_{\text{target}} - v_{\text{me}}) \cdot v_{\text{target}}}$$
       Quando $t \le 2{,}0\text{ s}$ e $v < 15\text{ m/s}$, puxa **freio de mão + esterçamento total oposto** (cavalo de pau bloqueando a pista atravessado!).
  5. **`PullAlongside`**: emparelha com a janela do motorista (`v = v_target + clamp(localDriverY * 0.75, -5, +5)`) para disparos laterais.

### 4.3 Bloqueios Dinâmicos de Estrada e Faixas de Pregos
- Encontra um segmento de rua à frente do jogador fora da tela e consulta as **bordas exatas das calçadas esquerda e direita** (`FindRoadBoundaries`).
- **Bloqueio de Viaturas**: empacota até **4 viaturas** atravessadas de calçada a calçada (com jitter natural de $\pm \pi/8$ e $\pm 1\text{ m}$), posiciona 1 policial em cobertura atrás de cada carro (esfera defensiva de `3 m`) e cones à frente.
- **Faixa de Pregos (*Spike Strip*)**: posiciona 1 viatura + 1 policial em uma extremidade e preenche o restante da largura da pista com até **5 faixas de pregos**.
  - **Ativação Inteligente de Furo de Pneu**: mantém `popTires = false` até o jogador chegar a **`25 m`** (ou **`50 m` estando na tela**) — impedindo que viaturas policiais perseguidoras furem os próprios pneus fora da visão!

### 4.4 IA de Helicóptero Policial e Tático
- **Troca de Modo (histerese `1,0 s`)**: alvo $\ge 5\text{ m/s} \implies$ **`HeliChase`** (perseguição em offset local `(±15..35 m, 0..20 m, +10..30 m)` com balanço 3D suave); alvo $< 5\text{ m/s} \implies$ **`HeliStrafe`** (órbita a raio `60 m`, altitude `+20 m`, com avanço angular suave de `5°` quando visível e agressivo de `30°` quando atrás ou sem LOS; inverte sentido se sonda de cápsula detectar prédio e recua `+35 m XY / +20 m Z` por `10 s` se sofrer dano).
- **Alinhamento *Broadside* + Proteção de Cauda**: alinha a lateral onde existem atiradores nas portas ($\pm 90^\circ$ em relação ao alvo). Se girar para o novo lado exigir mais de $135^\circ$, gira primeiro o nariz para o alvo para não expor o rotor de cauda.
- **Holofote Noturno Preditivo (`19:00–07:00`, nível $\ge 3$)**:
  - A cada `1,0 s`, empurra $p_{\text{target}} + 2{,}0 \cdot v_{\text{target}}$ em um buffer circular de 3 amostras, interpola linearmente, soma oscilação orgânica amortecida e trava o feixe no primeiro obstáculo via raycast.
  - **Prioridade entre Múltiplos Helicópteros**: apenas 1 helicóptero renderiza o holofote com sombra por frame, escolhido por pontuação favorecendo o dono atual (`0,7x`), feixe desobstruído (`0,5x`) e menor distância ao alvo.
- **Inserção e Rapel em 2 Ondas (Helicóptero Tático)**:
  - Seleciona ponto livre no NavMesh ($\ge 25\text{ m}$ do alvo, raio livre `6,5 m` para pouso ou `2,25 m` para rapel + sonda de céu de `30 m` de altura por `9,25 m` de raio).
  - Se a zona de pouso for obstruída durante a descida, **converte a ordem em voo para rapel** (`DropOff -> Abseiling`) a `30 m` de altura.
  - **2 Ondas**: desce 2 agentes por corda; **`0,5 s`** após iniciarem a descida, gera 2 novos agentes nos assentos traseiros vagos para a segunda onda, e o piloto se retira assim que o último agente se solta da corda.

```cpp
// Cálculo analítico do tempo de interceptação para manobra J-Turn (BrakeInFront)
bool ShouldTriggerJTurnRoadblock(
    const Vec3& myPos, const Vec3& myVel,
    const Vec3& targetPos, const Vec3& targetVel,
    float roadWidth, float mySpeed)
{
    float denom = Dot(targetVel - myVel, targetVel);
    if (denom <= 1e-3f) return false;

    float timeToIntercept = Dot(myPos - targetPos, targetVel) / denom;
    float triggerTime = (roadWidth >= 20.0f) ? 2.5f : 2.0f;

    return (timeToIntercept > 0.0f && timeToIntercept <= triggerTime && mySpeed < 15.0f);
}
```
