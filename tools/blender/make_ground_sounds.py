"""Builds assets/maps/ground_sounds: every ground the game has (each nature.json ground.* role,
the kits from scripts/ground_kits.py among them) laid out as a square patch of flat terrain, on a
concrete floor, a label beside each; walked in turn by the tour (segment 100) to hear the step
change with the ground.

Patches of 6 m with 1 m of concrete between, six to a row; rows go back and forth (the file's
order is the walk's), grouped by what the step sounds like: grass and leaves, earth, mud, gravel,
sand, rock and paving, asphalt, snow, puddles. Roles not in GROUPS go last.

Usage: blender -b --factory-startup --python tools/blender/make_ground_sounds.py [-- <out dir>]
"""

import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

TOOLS_BLENDER = Path(__file__).resolve().parent
ROOT = TOOLS_BLENDER.parents[1]
sys.path.insert(0, str(TOOLS_BLENDER))

import loco_map_editor  # noqa: E402
from loco_map_editor import exporter, terrain  # noqa: E402

PATCH, GAP, PER_ROW, SPACING = 6.0, 1.0, 6, 0.5
# The walk's order: by the sound a step makes there (the label says the role).
GROUPS = [
    ("grama e folhas", ["ground.grass", "ground.leafy_grass", "ground.kit.grass", "ground.kit.moss", "ground.forest", "ground.forest_litter",
                        "ground.forest_floor", "ground.kit.forest_floor"]),
    ("terra", ["ground.trail", "ground.forest_soil", "ground.kit.dirt", "ground.kit.dirt_road", "ground.kit.soil_mixed"]),
    ("lama", ["ground.mud", "ground.mud_leaves", "ground.mud_rocks", "ground.kit.mud"]),
    ("cascalho", ["ground.trail_rocks", "ground.seabed_rocks", "ground.kit.gravel", "ground.kit.rubble", "ground.kit.river_rock"]),
    ("areia", ["ground.seabed", "ground.beach", "ground.kit.sand", "ground.kit.desert_sand", "ground.kit.beach_sand"]),
    ("pedra e calcada", ["ground.rock", "ground.mossy_rock", "ground.kit.rock", "ground.kit.cliff_rock", "ground.kit.boulder", "ground.kit.sidewalk"]),
    ("asfalto", ["ground.kit.asphalt_road"]),
    ("neve", ["ground.kit.snow"]),
    ("poca", ["ground.kit.puddle"]),
]
# How many metres one picture covers (rock and road bigger, paving slabs smaller).
TILE = {"ground.kit.rock": 4.0, "ground.kit.cliff_rock": 4.0, "ground.kit.boulder": 4.0, "ground.rock": 6.0, "ground.mossy_rock": 5.0,
        "ground.kit.asphalt_road": 4.0, "ground.kit.sidewalk": 2.0}


def roles_in_order() -> list:
    """(role, group) for every ground.* role of nature.json, in the walk's order."""
    nat = json.loads((ROOT / "assets" / "nature.json").read_text(encoding="utf-8"))
    have = [k for k in nat["roles"] if k.startswith("ground.")]
    out, seen = [], set()
    for group, roles in GROUPS:
        for r in roles:
            if r in have:
                out.append((r, group))
                seen.add(r)
    out += [(r, "outros") for r in have if r not in seen]
    return out


def main():
    out_dir = Path(sys.argv[sys.argv.index("--") + 1]) if "--" in sys.argv else ROOT / "assets" / "maps" / "ground_sounds"
    out_dir.mkdir(parents=True, exist_ok=True)
    loco_map_editor.register()
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    scene = bpy.context.scene
    scene.loco.map_name = "ground_sounds"
    scene.loco.finished_look = True
    scene.loco.project_root = str(ROOT)

    patches = roles_in_order()
    rows = math.ceil(len(patches) / PER_ROW)
    step = PATCH + GAP
    width, depth = PER_ROW * step - GAP, rows * step - GAP
    x0, y0 = -0.5 * width, 0.5 * depth  # the first row's left edge, at the far (+y) side

    # ---- The concrete floor under and round the patches (its top 3 cm under them)
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, -0.28))
    floor = bpy.context.active_object
    floor.name = "Floor"
    floor.scale = (width + 8.0, depth + 8.0, 0.5)
    floor.loco.role, floor.loco.surface = "BOX", "concrete"

    # ---- A patch for each ground, rows back and forth
    centres = []
    for i, (role, group) in enumerate(patches):
        row, col = divmod(i, PER_ROW)
        if row % 2:
            col = PER_ROW - 1 - col
        cx, cy = x0 + col * step + 0.5 * PATCH, y0 - row * step - 0.5 * PATCH
        name = role[len("ground."):]
        t = terrain.make_terrain(bpy.context, (PATCH, PATCH), SPACING, at=Vector((cx - 0.5 * PATCH, cy + 0.5 * PATCH, 0.0)), name=f"Chao_{i:02d}_{name}")
        t.loco.guid = f"0000{i:04d}-9a1d-4c55-b0a7-6d0f00d50000"  # (the same files each time it is made)
        layer = t.loco.terrain_layers.add()
        layer.role, layer.tile = role, TILE.get(role, 3.0)
        terrain.ensure_weights(t)
        w = terrain.weights(t)
        w[...] = 0.0
        w[..., 0] = 1.0
        terrain.set_weights(t, w)
        terrain.refresh_preview(t)
        label = bpy.data.objects.new(f"Label_{i:02d}", None)
        label.location = (cx, cy + 0.5 * PATCH + 0.5 * GAP, 1.2)
        label.loco.role = "LABEL"
        label.loco.label_text = f"{i + 1}. {name} ({group})"
        scene.collection.objects.link(label)
        centres.append((cx, cy))

    # ---- Where one starts: on the concrete before the first patch, facing along the first row
    spawn = bpy.data.objects.new("PlayerSpawn", None)
    sx, sy = centres[0][0] - 0.5 * PATCH - 2.0, centres[0][1]
    spawn.location = (sx, sy, 0.0)
    spawn.rotation_euler.z = math.pi / 2.0  # (a spawn faces its -y: turned so, +x)
    scene.collection.objects.link(spawn)
    spawn.loco.role = "PLAYER_SPAWN"

    res = exporter.export_scene(scene, str(out_dir))
    print(f"## ground sounds: {res['scene_file']}, {len(patches)} grounds, warnings {res['warnings']}", flush=True)
    for i, (role, group) in enumerate(patches):
        print(f"##   {i + 1:2d} {role:28s} {group}", flush=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(out_dir / "ground_sounds.blend"), compress=True)


if __name__ == "__main__":
    main()
