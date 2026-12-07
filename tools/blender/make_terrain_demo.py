"""Builds assets/maps/terrain_demo: a landscape shaped and painted with the add-on's own brushes
(the same calls the Terrain Sculpt and Terrain Paint tools make under the mouse), exported to
scene.json, and saved as terrain_demo.blend to go on editing it.

80 x 80 m, a vertex every 0.5 m: two hills and a ridge, a hollow, a path along the valley floor
flattened into the ground. Layers: grass under all, earth on the path, rock on the steep faces,
mud in the hollow, leaf litter in patches.

Usage: blender -b --factory-startup --python tools/blender/make_terrain_demo.py [-- <out dir>]
"""

import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

TOOLS_BLENDER = Path(__file__).resolve().parent
ROOT = TOOLS_BLENDER.parents[1]
sys.path.insert(0, str(TOOLS_BLENDER))

import loco_map_editor  # noqa: E402
from loco_map_editor import exporter, terrain  # noqa: E402
from loco_map_editor.props import ensure_guid  # noqa: E402

SIZE, SPACING = 80.0, 0.5
# The path along the valley (Blender x, y), start to end.
PATH = [(-34.0, -30.0), (-22.0, -18.0), (-12.0, -12.0), (-2.0, -9.0), (8.0, -2.0), (16.0, 8.0), (22.0, 20.0), (30.0, 32.0)]


def along(points, step):
    out = []
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        out += [(ax + (bx - ax) * i / n, ay + (by - ay) * i / n) for i in range(n)]
    return out + [points[-1]]


def main():
    out_dir = Path(sys.argv[sys.argv.index("--") + 1]) if "--" in sys.argv else ROOT / "assets" / "maps" / "terrain_demo"
    out_dir.mkdir(parents=True, exist_ok=True)
    loco_map_editor.register()
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    scene = bpy.context.scene
    scene.loco.map_name = "terrain_demo"
    scene.loco.finished_look = True
    scene.loco.project_root = str(ROOT)
    scene.cursor.location = (0.0, 0.0, 0.0)

    t = terrain.make_terrain(bpy.context, (SIZE, SIZE), SPACING, name="Valley")
    ensure_guid(t)
    org = t.location
    h = terrain.heights(t)

    def rc(x, y):
        return terrain.to_grid(t, Vector((x, y, 0.0)))

    # ---- Sculpt: the strokes a hand would make
    for (x, y, r, up) in [(-18.0, 16.0, 16.0, 7.0), (20.0, -18.0, 14.0, 5.5), (-28.0, -2.0, 9.0, 3.0), (26.0, 4.0, 8.0, 2.5)]:
        for _ in range(4):
            terrain.apply_brush(h, SPACING, rc(x, y), r, "RAISE", up / 4.0)
    for k in range(9):  # a ridge from the first hill down towards the middle
        terrain.apply_brush(h, SPACING, rc(-18.0 + 2.2 * k, 16.0 - 1.4 * k), 6.0, "RAISE", 1.2, hard=0.3)
    terrain.apply_brush(h, SPACING, rc(-18.0, 16.0), 4.0, "RAISE", 2.0, hard=0.6)  # a crag on top: steep
    for _ in range(3):
        terrain.apply_brush(h, SPACING, rc(8.0, 18.0), 7.0, "RAISE", -0.6)  # the hollow
    for x, y in along(PATH, 1.0):
        terrain.apply_brush(h, SPACING, rc(x, y), 9.0, "SMOOTH", 0.8)
    for x, y in along(PATH, 1.0):
        here = terrain.height_at(t, h, (x, y)) - org.z
        terrain.apply_brush(h, SPACING, rc(x, y), 3.0, "FLATTEN", 0.9, hard=0.4, target=here - 0.05)
    for x in range(-36, 40, 6):
        for y in range(-36, 40, 6):
            terrain.apply_brush(h, SPACING, rc(float(x), float(y)), 7.0, "NOISE", 0.12, origin=(org.x, org.y))
    terrain.set_heights(t, h)

    # ---- Paint: the layers, laid where a hand would put them
    for role, tile in [("ground.leafy_grass", 3.0), ("ground.forest_floor", 3.0), ("ground.mossy_rock", 5.0),
                       ("ground.mud", 3.0), ("ground.forest_litter", 3.0)]:
        layer = t.loco.terrain_layers.add()
        layer.role, layer.tile = role, tile
    terrain.ensure_weights(t)
    w = terrain.weights(t)
    # Rock on the steep faces (the brush laid on every vertex steeper than 35 degrees, softly).
    gy, gx = np.gradient(h, SPACING)
    steep = np.degrees(np.arctan(np.hypot(gx, gy)))
    rows, cols = np.nonzero(steep > 30.0)
    for r_, c_ in zip(rows[::2], cols[::2]):
        terrain.paint_weights(w, SPACING, (float(r_), float(c_)), 1.5, 2, min(1.0, (steep[r_, c_] - 30.0) / 12.0))
    for x, y in [(8.0, 18.0), (6.0, 15.0), (10.5, 20.0)]:
        terrain.paint_weights(w, SPACING, rc(x, y), 5.0, 3, 0.9)  # mud in the hollow
    rng = np.random.default_rng(7)
    for _ in range(40):  # leaf litter in patches on the hills
        x, y = rng.uniform(-36.0, 36.0), rng.uniform(-36.0, 36.0)
        terrain.paint_weights(w, SPACING, rc(x, y), rng.uniform(2.0, 5.0), 4, 0.6)
    for x, y in along(PATH, 0.5):
        terrain.paint_weights(w, SPACING, rc(x, y), 2.2, 1, 0.8, hard=0.5)  # the path's trodden earth
    terrain.set_weights(t, w)
    terrain.refresh_preview(t)

    # ---- Where one starts: on the path at its low end, facing along it
    spawn = bpy.data.objects.new("PlayerSpawn", None)
    sx, sy = PATH[0]
    spawn.location = (sx, sy, terrain.height_at(t, h, (sx, sy)) + 0.05)
    spawn.rotation_euler.z = math.atan2(PATH[1][1] - sy, PATH[1][0] - sx) - math.pi / 2.0
    scene.collection.objects.link(spawn)
    spawn.loco.role = "PLAYER_SPAWN"

    res = exporter.export_scene(scene, str(out_dir))
    print(f"## terrain demo: {res['scene_file']}, terrain {res.get('terrain')}, warnings {res['warnings']}", flush=True)
    print(f"## heights {float(h.min()) + org.z:.2f}..{float(h.max()) + org.z:.2f} m, steepest {float(steep.max()):.0f} deg", flush=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(out_dir / "terrain_demo.blend"), compress=True)


if __name__ == "__main__":
    main()
