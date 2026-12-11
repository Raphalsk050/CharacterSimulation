# Backlog

Work left for later, easiest first. An item leaves this file when it is done, with the test that
proves it.

## More camera motion

The camera needs more motion to look real.

State (2026-12-07): first part done. The camera sways slowly, as if hand-held (up to 0.1° standing,
0.2° walking, 0.35° running, 0.02° aiming), dips on each step (9 mm walking, 21 mm running, 26 mm
sprinting) and tilts down on landing (2.2° after a 1.2 m drop, back in 0.45 s). Test
`camera_motion`, tour 96; `LOCO_CAMERA_MOTION=0` turns it off. Still to do: lean into turns (the
camera has no roll), shake from shots and explosions, and the user's verdict on whether it looks
real yet.

## Arm spinning on the rifle (weapon tests)

Two checks fail in the weapon tests (`loco_tests run weapon`, 2026-12-05, default set uefn), both
with the rifle:

- `rifle jogging: upper arm spun about itself in a tick`: 14.2° (max 13°)
- `rifle walking, camera turning: other arm: forearm spun about itself in a tick`: 12.4° (max 12°)

The arm spins about its own axis in a single tick. It does not come from the prop gun (the rifle
model did not change). Look at it together with the sling: same arm holding the same rifle.

Status on 2026-12-05: on the uefn set both pass (`weapon` 2428/2428). On the novo set, now the
default, the rifle still fails 41 checks, among them upper arm and forearm spinning in a tick
(running, walking with the camera turning), the rifle at the hip (muzzle on the ground, muzzle
swaying) and the rifle crouched.

State (2026-12-07): `weapon_draw_holster` fails 15 checks; 4 of them are the spinning arm: forearm
12.4° walking with the camera turning and 12.7° running with it turning (the gun arm, always
0.12 s after the draw starts), the other arm's forearm 15.1° running with the camera turning and
14.2° sprinting (always 0.72 s later, when the support hand takes the rifle). It already failed
before the new camera (same with `LOCO_CAMERA_MOTION=0`). Paused to build the terrain tools.

## Faster, more dynamic cover

Enter, leave and switch cover faster, with less waiting between states.

## Weapon icons

Once the new weapons session (`armas_fbx`) is finished, redo the icons for every weapon. Build a
dedicated tool that poses the weapon, takes the shot and makes the icon in the HUD style (shaded
grey, black outline, transparent background, like the prop gun's and the weapon wheel's). Today
the wheel icons are drawn in code from the model's parts (`DrawWeaponIcon` in
`src/app/GameLayer.cpp`); with the new models they stop matching.

## Bag pick-up animation

## Animation for putting items in the bag

## Object interaction animation

Do the animation for interacting with objects properly.

## Climbing obstacles

Climbing onto obstacles is very poor; it seems not to work any more.

Known so far (2026-12-05): on the novo set (`animsets/novo.json`) only 4 of the 10 `trav_` clips
become motion; the others are refused, and the traversal matrix fails with "no clip fits the
distance and speed" on almost every course (mantle, climb, hurdle). The traversal test now lists
each refused clip and the reason (`not usable: <slot> <reason>`). On the default set (uefn) the
whole matrix passes.

Status on 2026-12-05: `climb_edges` passes in full on both sets (725/725) and the novo matrix
passes 847 of 848 (missing `mantle0_5 walk`, pose acceleration 3960 rad/s² against 3000). Still
missing on novo: the exit from climbs. `traverse_exit_feet` fails 13 times, on the ones that end in
a stop (foot slides up to 0.39 m, ankle accelerates up to 398 m/s²).

## NPC and player interaction

## Mission system

Start with a simple mission. Ask the user before starting.

## Allied NPCs

They follow the player, take cover, shoot enemies and help other allies by throwing them weapons
and ammo.

## Rendering quality

Improve the engine's rendering, above all global illumination.

## Impostors and dense vegetation

Reference (screenshot from 2026-12-07):
`C:\dev\_assets\reference\vegetation\beira_estrada_mato_denso.webp`. A roadside with waist-high
weeds, seeded grass, yellow and purple flowers, low shrubs and trees behind. No soil shows between
the clumps; the ground disappears under the growth. Our maps need that density.

Impostors today (`src/app/NatureRender.cpp`):

- Trees switch to an impostor card from 8-14 m (`LOCO_IMPOSTOR_DEPTH`, default 4), with a 0.3 s
  timed switch (`LOCO_LOD_TIMED`).
- A grass impostor exists, but it is about a tenth darker than the model and its switch band costs
  as much as the models; it is off (`LOCO_COVER_IMPOSTORS=1` turns it on).
- To improve: same colour and light as the model, no flat grey canopy, a switch nobody sees. Check
  with `render_checks.ps1 -Only forest_ghosts`.

Vegetation today (`se::GroundCover`, level `LOCO_LEVEL=forest`):

- 43,164 clumps, +2.2 ms of GPU in the clearing. The grass models are life size (10-30 cm) and go
  in at scale 1.4-2.8.
- The cost comes from the draw batches (one per variant, keep about 12) and from the wide clump's
  6,000 triangles.
- Missing to reach the reference: tall seeded grass (50-100 cm), flowers, low shrubs, species mixed
  in patches, much higher density without blowing the GPU budget, wind in the growth.

Where to start: measure how much ground shows in a low view (fraction of soil pixels) in the
reference and in forest, and the cost per clump. Then decide the distant growth (crossed cards or
shader grass) and the grass impostor with the right colour. All as a generic engine tool
(Monster-Engine-dev); the game only passes the data.

## Mission editor

A complete mission editor.

## Map editor and content pipeline

A complete map editor, on the level of Hammer, for editing the maps. Build the maps in Blender.
Design reference: the Monster Engine documentation (our own formats and tools, not GTA's).

- Asset pipeline and windowless bakers: compile the exported scene into the engine's formats and
  build navmesh, street graph, height map and sound occlusion offline, using the engine's physics.
- Blender as the world editor: geometry, LOD chain (HD, LOD, SLOD), interiors with rooms and
  portals, lights, occluders, references to other files; export of assets and scene.
- Live editing Blender <-> game: an HTTP server in the development build that syncs move, scale,
  remove and LOD both ways.
- Production workbench: 3D map, streaming inspection, live schema-driven metadata editing, remote
  control over TCP, animation state machine editor, dialogue editor.

Do it professionally and completely.

## Virtualized geometry in the engine (Nanite-like)

A native engine system that cuts triangles at run time with no visible loss, without the game
having to handle it: the mesh is split into small clusters with a hierarchy of simplified versions,
and each frame the GPU picks which clusters to draw by their size on screen.

It pays off for scenery with a lot of geometry (city, forest, terrain); for a skinned character the
gain is small, and distance-based automatic LOD (`se::MeshLod`) is enough today. Build it as a
generic engine feature (Monster-Engine-dev), on both backends, measured in its own test scene.
