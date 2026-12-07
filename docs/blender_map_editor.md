# LocoLab Map Editor (add-on do Blender)

Add-on em `tools/blender/loco_map_editor` que faz do Blender o editor de mapas do jogo. A
interface inteira, painel por painel, está em `docs/blender_editor_ui.md`.

## Instalar

```powershell
scripts\install-blender-addon.ps1
```

Liga o add-on no Blender como link para a pasta do repositório: uma edição no código chega ao
Blender com `LocoLab > Reload Add-on`, sem copiar nada. `-Copy` copia em vez de linkar;
`-Blender <caminho>` aponta outro `blender.exe`. Testado no Blender 5.3.

Preferências do add-on (Edit > Preferences > Add-ons > LocoLab Map Editor):

- Unity Shortcuts: liga os atalhos da tabela abaixo.
- Open Maps in the LocoLab Layout: troca para o workspace LocoLab ao abrir ou importar um mapa.
- Inspector Shows Game Panels Only: no LocoLab, o Properties mostra só os painéis do jogo.

## Abrir um mapa

1. `LocoLab > Import scene.json...` e escolher o `scene.json` do mapa (por exemplo
   `assets/maps/blender_demo/scene.json`), ou `LocoLab > Open Test Level`.
2. O Blender vai para o workspace LocoLab: Hierarchy à esquerda, Scene no meio, Inspector à
   direita, Project e Console embaixo.
3. Num `.blend` já salvo, o workspace volta junto; `LocoLab > Editor Layout` o recria.

Na primeira vez o add-on gera a biblioteca `LocoLab Assets` em
`%LOCALAPPDATA%\loco_map_editor\asset_library` (cerca de 1 s) e a registra nas preferências do
Blender. Ela só é escrita de novo quando um asset ou miniatura do jogo muda.

## Editar

- **Colocar um asset:** arrastar do Project para a Scene. Ou clicar nele no Project, apertar P
  (Place/Paint) e clicar na Scene; arrastar com o botão apertado pinta várias cópias (Spacing,
  Copies e Radius no cabeçalho da ferramenta).
- **Mexer:** W, E, R, T como no Unity; o Inspector mostra Role, GUID, Transform e os campos do
  tipo de objeto (modelo do carro, comportamento do NPC, névoa da zona, cor da água...).
- **Camadas:** `Layers` no cabeçalho da Scene esconde, trava ou seleciona por grupo (Geometry,
  Plants, Cars...). `Light` desenha modelos pesados como caixas.
- **Ver o que o jogo vê:** `Overlays > LocoLab` liga caixas de colisão, volumes, alcance das
  luzes, direção dos spawns, navmesh e cobertura da polícia.
- **Ferramentas da engine:** aba Scene do Inspector: Bake Light, Probes (Fit Probe Box to
  Zone), LOD & Impostors (Make LOD Chain), Water, Police Navmesh & Cover, Spawns.

## Jogar e sincronizar

- `Ctrl+P` (ou Play no cabeçalho) exporta o mapa e abre o `loco_lab.exe` no monitor 2, com o
  jogador no cursor 3D ou na câmera da vista (`Player Starts` no painel Play & Live Sync).
  `Ctrl+P` de novo fecha o jogo; `Ctrl+Shift+P` pausa.
- Com o jogo aberto, `Live` conecta em `127.0.0.1:7890`: mover, criar, apagar ou duplicar no
  Blender aparece no jogo em menos de 100 ms, e o que muda no jogo volta (`Pull Game Edits`).
  A conexão volta sozinha se o jogo reinicia.
- O caminho do jogo fica em `Play & Live Sync > Connection > Game Exe`.

## Atalhos (Unity Shortcuts ligado)

| Tecla | Faz |
|---|---|
| Q / W / E / R / T | Hand, Move, Rotate, Scale, Rect |
| P | Place/Paint |
| F | enquadra a seleção |
| Ctrl+D | duplica no lugar, GUID novo |
| Delete | apaga sem perguntar |
| Ctrl+Shift+F | põe a seleção na câmera da vista |
| V (segurar) | encaixe em vértice |
| Alt+LMB | orbita |
| RMB + WASD | voa (Q/E desce/sobe, Shift mais rápido) |
| Ctrl+P / Ctrl+Shift+P | Play-Stop / Pause |

Desligar `Unity Shortcuts` devolve todas as teclas ao Blender.

## Checar

```powershell
scripts\blender-checks.ps1
```

`roundtrip` (todos os níveis do jogo importados e exportados sem perda), `live` (sincronia contra
`loco_tests serve-scene`), `ui` (operadores, atalhos, biblioteca, drop, campos, painéis, sem
janela) e `layout` (o workspace numa janela real no monitor 2). `-Only ui,layout` roda só esses.
