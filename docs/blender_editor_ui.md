# Editor de mapas no Blender: interface

O add-on transforma o Blender no editor da engine: cria o workspace `LocoLab`, com as áreas de
um editor de jogo (Hierarchy, Scene, Inspector, Project, Console) e Play no topo, e abre nele.
Tudo usa os editores e widgets do próprio Blender, configurados pelo add-on. Os outros
workspaces (Modeling, Shading...) continuam lá para modelar.

Legenda: `[Botão]`, `[x]` marcado, `[ ]` desmarcado, `[v Opção]` lista suspensa, `(texto)`
campo de texto, `[0.0]` número. **(falta)** = desenhado aqui, ainda não feito. Rótulos em
inglês, como o Blender.

Estado (2026-12-07): layout aprovado e feito. Screenshots do Blender 5.3 com o add-on:
`docs/screenshots/blender_ui_locolab_objeto.png` (Inspector na aba Object) e
`docs/screenshots/blender_ui_locolab_cena.png` (aba Scene). Antes era
`docs/screenshots/blender_ui_hoje.png`: Layout padrão com o add-on numa aba do painel lateral (N).
Checado por `scripts\blender-checks.ps1 -Only ui,layout` (o `layout` abre uma janela real no
monitor 2).

## 1. Workspace LocoLab

```
+------------------------------------------------------------------------------------------+
| File Edit Render Window Help LocoLab | [LocoLab] Layout Modeling Shading ... | Scene     |
+-----------------+--------------------------------------------------+---------------------+
| HIERARCHY       | SCENE                                            | INSPECTOR           |
| (Outliner)      | Object View Select Add  [> Play][||][Stop]       | (Properties)        |
|                 |                  Live: on   Layers v  Overlays v |                     |
| > 00_Spawns     |+--+                                              | aba Object:         |
| > 01_Geometry   ||Q |                                              |   a entidade        |
| > 02_Props      ||W |          viewport                            |   (seção 4)         |
| > 03_NPCs       ||E |          + linhas de debug                   |                     |
| > 04_Vehicles   ||R |          + ferramenta Place/Paint            | aba Scene:          |
| > 05_Markers... ||T |                                              |   mapa e ferramentas|
| > 06_Zones...   ||P |   (P = Place/Paint)                          |   da engine (seç. 5)|
|                 |+--+                                              |                     |
+-----------------+------------------------------------+-------------+                     |
| PROJECT (Asset Browser)                              | CONSOLE     |                     |
| catálogos | (search)              tamanho [===]      | (Info)      |                     |
| All       | [mini] [mini] [mini] [mini] [mini]       | relatórios, |                     |
| Props     | Crate  Barrel Loot   Gold   Cash         | avisos,     |                     |
| Weapons   |               Bag    Bar    Stack        | problemas   |                     |
| ...       |                                          |             |                     |
+------------------------------------------------------+-------------+---------------------+
```

Larguras: Hierarchy 15 %, Inspector 22 %, faixa de baixo 28 % da altura. O usuário pode
arrastar as divisões como em qualquer workspace; o layout fica salvo no `.blend`.

- **Abrir:** ao abrir um mapa (arquivo com dados `loco`) ou importar um `scene.json`, o Blender
  vai para o workspace LocoLab. Num arquivo novo: menu `LocoLab > Editor Layout`. Opção nas
  preferências do add-on para não trocar sozinho.
- **Como é montado:** o add-on traz `layout.blend` com o workspace pronto e o anexa
  (`workspace.append_activate`). O `layout.blend` sai de `editor_layout.layout_template_steps`,
  que divide o Layout do Blender um passo por vez (a área só ganha tamanho quando o Blender
  redesenha); o check `layout` refaz o arquivo e confere as cinco áreas.

## 2. Hierarchy (Outliner)

- Modo View Layer, só objetos e coleções (sem as linhas de malha, material, modificador).
- Coleções do import como pastas: `00_Spawns`, `01_Geometry`, `02_Props`, `03_NPCs`,
  `04_Vehicles`, `05_Markers_and_Labels`, `06_Zones_and_Volumes`.
- Arrastar um objeto sobre outro = parent (o Ctrl+P do Blender vira Play).
- Olho e seta de seleção por linha (do Blender). Duplo clique ou F2 renomeia.

## 3. Scene (3D Viewport)

Cabeçalho, da esquerda para a direita: menus do Blender (Object, View, Select, Add),
`[> Play]` (vira `Stop` com o jogo aberto) `[||]`, estado `Live: on / off / connecting`,
popover `Layers`, popover `Overlays` do Blender com uma seção LocoLab.

Popover Layers:

```
+- Layers --------------------------------------+
| (olho) (cadeado) Geometry          12/12 (sel) |
| (olho) (cadeado) Lights             3/3  (sel) |
| (olho) (cadeado) Cars               1/1  (sel) |
| (olho) (cadeado) Volumes            2/2  (sel) |
|   só os grupos que têm objetos                 |
| Viewport: [Light] [Full]                       |
+------------------------------------------------+
```

Grupos: Geometry, Boxes, Lights, Props & Weapons, NPCs, Cars, Plants, Volumes, Gameplay,
Colliders. Cadeado: o grupo não é selecionado com clique na viewport (o chão, por
exemplo). Light desenha carros, pessoas e plantas como caixa para mapa grande não pesar.

Seção LocoLab no popover Overlays (o "Gizmos" do Unity):

```
| LocoLab                                        |
| [x] Volumes            [x] Spawn Facing        |
| [ ] Collision          [ ] Light Ranges        |
| [ ] Navmesh & Cover    [refresh]  Cell [1.00]  |
```

Barra de ferramentas da esquerda: as do Blender, mais Place/Paint (P) e Hand (Q). Com
Place/Paint ativa, o cabeçalho de ferramenta mostra:

```
 Place/Paint  Barrel | Grid [0.0] | [Random Turn] [Tilt to Surface] | Size +-[0.00] |
              Spacing [2.0] Copies [1] Radius [1.5]
```

O asset é o que está ativo no Project; sem Project na tela, o escolhido na grade antiga do
painel lateral.

O sidebar (N) fica fechado; Item, Tool e View do Blender continuam lá.

## 4. Inspector, aba Object: a entidade selecionada

O Properties fica na aba Object. No workspace LocoLab ele mostra só os painéis do jogo, nesta
ordem; os painéis de objeto do Blender aparecem nos outros workspaces (preferência
"Inspector Shows Game Panels Only").

```
+- Car_00_sports ------------------------------------+
| Role [v Car Spawn             ]                    |
| GUID (3f2a9c1e-...)                     [refresh]  |
+- Transform ----------------------------------------+
| Location [  5.500] [  4.000] [  0.050]             |
| Rotation [   0.0 ] [   0.0 ] [   0.0 ]             |
| Scale    [  1.000] [  1.000] [  1.000]             |
+- Car Spawn ----------------------------------------+
| Car Model [v Sports          ]                     |
| [ ] Driver                                         |
| [ ] Paint   (cor)                                  |
+- Collision  (Instance e Box) ----------------------+
| Collider [v Auto (Mesh @hd)]  Surface [v Concrete] |
| [x] Collide  [ ] Climbable  [x] Cast Shadows       |
+- LOD  (Instance) ----------------------------------+
| LOD Level [v HD]  Distance [25.0]  Bias [1.0]      |
| [Make LOD Chain]                                   |
+----------------------------------------------------+
```

Com vários selecionados, Alt+arrastar num campo muda todos (do Blender).

Campos por Role:

| Role | Campos |
|---|---|
| Static Instance | Archetype, LOD Level, LOD Parent, LOD Distance, LOD Bias, LOD Dist Override, Collider, Surface, Room, Collide, Climbable, Cast Shadows |
| Primitive Box | Colour, Box Shape, Surface, Collide, Climbable, Walkway, Glass, Shade, Friction, Bevel, Glow, Metallic, Roughness |
| Light (objeto luz) | Range, Haze, Intensity Override (cor, potência e cone ficam no painel de luz do Blender) |
| MILO Room | Interior, Room, Timecycle |
| MILO Portal | Interior, Room A, Room B, Fade, Enabled, One Way |
| Breakable Panel | Panel Kind (Glass, Wood, Board), Held, Colour, Strength |
| Car Spawn | Car Model (Hatchback, Sedan, Coupe, Sports, Pickup, Pickup Large, SUV, SUV Large, Truck), Driver, Paint |
| NPC Spawn | Behaviour (Idle, Patrol, Talk, Police), Weapon, Tint, Immortal, Waypoints |
| Physics Prop / Weapon | Prop Preset (Crate, Barrel, Loot Bag (Duffel), Gold Bar, Cash Stack, armas...) |
| Nature Plant / Rock | Plant Role (`model.tree.wide_1`, `model.shrub.round`, `model.rock.boulder`...), Variant, Cast Shadows |
| Teleport Pad | Marker, Target, Radius |
| Lighting / Fog Zone | Zone, Night, Bands, Open Sky, Ambient, Sky Light, Sun, Exposure, Physical Sky; Fog: Density, Falloff, Base, Far, Haze, Dust; Baked Light: Probe Spacing, Light Texel |
| Water Volume | Tint, Clarity, Chop, Density, Current (x, z), Drawn |

Os campos de Zone e Water ficam no JSON extra do objeto: o que nunca foi mexido não vai para o
`scene.json`, e o jogo usa o padrão dele.
| Volumetric Cloud Bank | Bank, Coverage, Density, Billow, Wind, Seed |
| Teleport Marker | Marker |
| 3D Label | Text |

## 5. Inspector, aba Scene: o mapa e as ferramentas da engine

Painéis do jogo no topo da aba Scene (os do Blender ficam abaixo, fechados):

```
+- Problems  (só com problema) ----------------------+
| ! <arquivo ou objeto>: <o que falta>   [Clear]     |
+- Map ----------------------------------------------+
| Map Name (blender_map)   Export Folder (//exported_map)
| [x] Finished Look  [x] Export Textures  Max Tex [1024]
| Sun Angles (Elev, Azim) [45.0] [-35.0]             |
| [Export Scene] [Import scene.json] [Export & Reload]
+- Play & Live Sync ---------------------------------+
| Player Starts [v At 3D Cursor]   Monitor [2]       |
| Live: connected 127.0.0.1:7890 [Disconnect]        |
| [x] Pull Game Edits  [ ] Game Camera Follows View  |
| [Game View Back]                                   |
| > Connection: Game Exe (...)  Host (...)  Port [7890]
+- Light & Bake -------------------------------------+
| Bake Quality [v Normal]   [Bake Light]             |
| light bake (normal): running (12 s)                |
+- Probes -------------------------------------------+
| Zone: Apartment   Spacing [1.0][1.0][1.0]          |
| [Fit Probe Box to Zone]  Probe box 12 x 3 x 9 m    |
| [ ] Show Probes  (falta)                           |
+- LOD & Impostors ----------------------------------+
| [Make LOD Chain] LOD 35 % a 60 m, SLOD1 10 % a 200 m
| [ ] Show LOD Distances  (falta)                    |
| [Report LODs] (se_lod_tool)  (falta)               |
+- Water --------------------------------------------+
| [Add Water Volume]  campos na aba Object           |
+- Ground & Plants ----------------------------------+
| plantas: catálogo Nature do Project + Place/Paint  |
| ground cover (grama, musgo): o scene.json ainda    |
|   não guarda; precisa do formato antes  (falta)    |
+- Police Navmesh & Cover ---------------------------+
| [Show Navmesh & Cover]  Cell (m) [1.00]            |
| <n> walkable cells, <m> cover points (<t> ms)      |
| só Primitive Box entra no navmesh hoje; chão de    |
|   malha não entra                                  |
+- Spawns -------------------------------------------+
| [Player] [NPC] [Car] [Marker]  (cria no cursor 3D) |
| PlayerStart   Player Spawn          [go to]        |
| Guard_01      NPC Spawn  police     [go to]        |
+- Maps & Add-on ------------------------------------+
| [Open Test Level] [Reload Add-on] [Unity Shortcuts: ON]
+----------------------------------------------------+
```

## 6. Project (Asset Browser)

O Asset Browser do Blender, com a biblioteca `LocoLab Assets` que o add-on gera e mantém: um
item por asset do jogo (776 hoje), com a miniatura do modelo real quando ela existe (os 655
FBX de `assets/source` ainda não têm).

- Catálogos (árvore à esquerda): Props, Weapons, Vehicles, Nature (Trees, Shrubs, Rocks,
  Ground), Architecture, NPCs, Lights & VFX, MILO & Gameplay, Primitives, Source FBX.
- Busca e tamanho das miniaturas: os do Asset Browser.
- **Arrastar** uma miniatura para a Scene coloca o asset no ponto da superfície sob o mouse,
  como arrastar do Project no Unity. Chega um empty com o id do asset; logo depois do drop o
  add-on troca pelo modelo real com os dados do jogo (Role, preset, GUID novo), na mesma
  coleção, no mesmo giro.
- **Clicar** escolhe o asset da ferramenta Place/Paint (clique coloca, arrastar pinta).
- A biblioteca fica em `%LOCALAPPDATA%\loco_map_editor\asset_library` e é registrada nas
  preferências do Blender pelo add-on; refaz sozinha quando um asset do jogo muda.

## 7. Console (Info)

O editor Info do Blender: o que cada operação relatou (export, import, play, bake, sincronia)
e os problemas (arquivo faltando, archetype desconhecido) como avisos.

## 8. Menus

Menu `LocoLab` na barra de cima:

```
LocoLab
  Play / Stop                 Ctrl+P
  Pause / Resume              Ctrl+Shift+P
  ---------------------------------------
  Export Scene
  Export & Reload Game
  Import scene.json...
  Open Test Level
  ---------------------------------------
  Bake Light
  Show Navmesh & Cover
  ---------------------------------------
  Editor Layout
  Unity Shortcuts             [x]
  Reload Add-on
```

`Add (Shift+A) > LocoLab`: Player Spawn, NPC Spawn, Police Officer, Car Spawn, Physics Prop,
Primitive Box (floor, wall), Point Light, Spot Light, Lighting / Fog Zone, Water Volume,
Volumetric Cloud Bank, MILO Room, MILO Portal, Occluder, Breakable Panel, Teleport Pad,
Teleport Marker, 3D Label. Plantas e armas vêm do Project.

Menu de contexto da Scene (botão direito clicado sem arrastar), seção LocoLab: Drop to Ground,
Random Turn / Size, Make LOD Chain, Regenerate GUID. **(falta)** Role >, Play From Here.

## 9. Viewport: linhas de debug e Place/Paint

| O quê | Cor | Desenho |
|---|---|---|
| Collision | laranja | caixa do que colide (Box e Instance HD) |
| Zone | amarelo | caixa da zona |
| Room | ciano | caixa da sala |
| Water | azul | caixa do volume |
| Cloud | branco | caixa do banco |
| Occluder | roxo | caixa |
| Light Ranges | amarelo claro | três círculos do alcance; cone do spot |
| Spawn Facing | verde | seta no chão para onde o spawn olha |
| Navmesh | verde | cruz em cada célula andável |
| Cover | vermelho | poste na altura da cobertura e traço para a parede |

Place/Paint sob o mouse **(falta)**: círculo do Radius na superfície, ponto onde o asset cai,
traço da normal, pontos da grade em volta quando Grid > 0. Alt+LMB, roda e botão do meio
continuam mexendo a vista.

## 10. Atalhos estilo Unity

Ligados por padrão; desligam em `LocoLab > Unity Shortcuts` e todas as teclas voltam ao
Blender. Valem no modo objeto; no modo de edição as teclas são as do Blender.

| Tecla | Faz | Blender sem o add-on |
|---|---|---|
| Q | Hand: LMB arrasta a vista | menu Quick Favorites |
| W | Move | troca a ferramenta de seleção |
| E | Rotate | |
| R | Scale | girar |
| T | Rect (Scale Cage) | mostra/esconde a barra de ferramentas |
| P | Place/Paint | |
| F | enquadra a seleção | |
| Ctrl+D | duplica no lugar, GUID novo | |
| Delete | apaga sem perguntar | apaga |
| Ctrl+Shift+F | põe a seleção onde está a câmera da vista | |
| V (segurar) | encaixe em vértice enquanto move | |
| Ctrl (segurar, movendo) | encaixe na grade | inverte o encaixe (igual) |
| Alt+LMB | orbita | |
| RMB + WASD | voa: mouse olha, WASD anda, Q/E desce/sobe, Shift mais rápido, roda muda a velocidade | menu de contexto (clique sem arrastar continua abrindo) |
| Roda | zoom | zoom (igual) |
| F2 | renomear | renomear (igual) |
| Ctrl+P | Play / Stop | Parent (fica no Outliner, arrastando, e em Object > Parent) |
| Ctrl+Shift+P | Pause / Resume | |

Coluna vazia: a tecla não faz nada no modo objeto do Blender.
