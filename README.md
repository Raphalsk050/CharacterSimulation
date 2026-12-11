# Locomotion Lab

Third-person sandbox built on Monster Engine, which it uses as a library. One physical character
(motion matching, IK layers, ragdoll, balance), guns, cars, police AI, water and swimming, sound.
Every feature has a headless test.

## Requirements

- Windows, Visual Studio 2022 with MSVC 14.44 or later, CMake.
- Monster Engine, branch `dev`, at `C:\dev\jogos\Monster-Engine-dev`. Other path:
  `-DMONSTER_ENGINE_DIR=<path>`.
- Asset packs that are not in git (see [Not in git](#not-in-git)).

Renderer is Vulkan. `SE_GFX=gl` switches to OpenGL. Sound needs `OpenAL32.dll` beside
`loco_lab.exe`; the build copies it. Without it the game runs silent.

## Run

```powershell
scripts\run.ps1            # build and play
scripts\run.ps1 -NoBuild   # play the last build
```

Build output goes to `C:\dev\_build\gta-loco`, outside OneDrive.
Ready-to-play copy, no compiler needed: `C:\dev\_build\gta-loco-teste\jogar.bat`.

## Levels

`LOCO_LEVEL` picks the map. Unset: the test level.

| Value | What |
|---|---|
| `city` | city streets; realism work goes here, not in the test level |
| `police` | yard with the police squad AI |
| `water` | sea, pool, swimming |
| `forest` | trail through trees and ground cover |
| `islands` | archipelago, shallow bay |
| `range` | shooting range: penetration, breakable panels |
| `gi` | lab for the torch and its bounce light |
| `crowd` | crowd drawn as skinned cluster geometry |
| `clusters` | static cluster geometry stress field |

`LOCO_SCENE=<path>` loads a Blender-exported `scene.json` instead.
`LOCO_TELEPORT=<marker>` starts at a marker; the Camera / Render panel (F1) teleports too.

## Controls

| Action | Keyboard and mouse | Xbox pad |
|---|---|---|
| Move / look | WASD / mouse | sticks |
| Run | Shift (hold) | L3 |
| Crouch | C | B |
| Jump | Space | A |
| Interact, pick up | E | X |
| Drop / throw | G / left button, no gun | D-pad down / LB tap |
| Cover | Q | RB |
| Pistol / rifle / holster | 1 / 2 / 3 or X | D-pad right / D-pad left |
| Weapon wheel | Tab (hold) | LB (hold) |
| Aim / fire | right / left button | LT / RT |
| Reload | R | D-pad up |
| Car in / out | F | Y |
| Car: throttle / brake / handbrake | W / S / Space | RT / LT / A |
| Torch / night vision | L / N | Back (night vision) |
| Pause | P | Start |

Debug keys: H help overlay with every key, F1 panels, F2 skeleton, F3 god mode, F4 endless ammo,
F5 restart level, F8 bag fit editor, F9 cluster view, F12 screenshot, K knock the player down,
V fly, M mute.

## Tests

```powershell
scripts\test.ps1                      # every scenario
scripts\test.ps1 -Filter police       # scenarios whose name contains "police"
scripts\test.ps1 -NoBuild -FailOnly   # failures only
```

Tests run the whole simulation without a window, on scripted input, and check numbers: speed,
foot slide, aim error, hits, joint limits, ragdoll through floor. A scenario that runs past
`LOCO_TEST_LIMIT` seconds (default 900, 0 for no limit) stops the run and names where it hung.

Text reports, no video needed:

```
loco_tests audit [filter] [-top N] [-ascii N]   # motion defects by bone, with ASCII poses
loco_tests clips [filter]                       # each clip alone: loop seams, pops, limits
loco_tests balance [filter]                     # falls and pushes judged as a person would react
```

Watch or record the scripted tour:

```powershell
scripts\run.ps1 -Tour -Segments 2-3
scripts\run.ps1 -Tour -Segments 2-3 -Record C:\full\path\clip.mp4
```

Scripted runs open on the second monitor, without focus or mouse capture. `LOCO_MONITOR=n` picks
another one.

## Animation sets

The default set is `assets/animsets/novo.json`. Each behaviour asks for a slot (`walk_f`,
`pistol_aim`...), and the set maps slots to clips:

```json
"walk_f": { "file": "source/animacoes_fbx/movimentacao/locomotion_style_b/walk.fbx", "hinges": false, "floor": "keep" }
```

Other sets: `LOCO_ANIMSET=animsets/uefn.json` or `scripts\run.ps1 -AnimSet animsets/uefn.json`.
Saving the JSON while the game runs reloads the clips. The Animation Set panel (F1) does the same
and plays any clip on the player.

## Not in git

Left out for licence or size. Copy them in before building.

| Path | Why |
|---|---|
| `assets/packs/` | Epic (UEFN, Lyra), Quaternius, MoCap Online, LAFAN1 clips |
| `assets/characters/` | Mixamo files; Adobe does not allow redistribution |
| `assets/source/` | raw packs: weapons, vehicles, sounds, vegetation, textures |
| `assets/sounds/` | recordings picked from the sound packs (`scripts\sounds.ps1`) |
| `assets/vehicles/*/car.bin` | from Epic's Vehicle Variety Pack (Unreal-only licence); rebuild with `car_bake bake` |
| `assets/weapons/`, `assets/props/` meshes | rebuild with `scripts\bake-weapons.ps1` and `scripts\bake-props.ps1` (Blender) |
| `videos/`, `docs/video/`, `captures/` | size; the tour records them again |

Full original packs live in `C:\dev\_assets`.

## Layout

```
src/core        math, springs, JSON
src/anim        skeleton, clips, retargeting, blend spaces, motion matching, IK
src/physics     Bullet world, character capsule, ragdoll, water
src/character   the character: intent, movement, animation and procedural layers
src/vehicle     cars
src/world       levels, props, sound sources
src/camera      third-person camera
src/sim         Simulation: everything above, runs without a window; police and NPC minds
src/app         rendering, input, HUD, audio device, ImGui panels
tests           scenarios and probe tools (loco_tests)
tools           car_bake and other offline tools
```

`loco_core` has no rendering and is what the tests link. `loco_lab` is the game.

Design notes, plans and the backlog are in `docs/` (Portuguese).
