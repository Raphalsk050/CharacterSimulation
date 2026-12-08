"""Headless check of the add-on's editing features: Unity keymap, placement with real models,
painting, layers, debug lines, LOD chain, play errors and missing files.

Usage: blender -b --factory-startup --python-exit-code 3 --python tools/blender/tests/ui_ops.py -- <work_dir>
"""

import json
import math
import os
import random
import shutil
import sys
import time
import traceback
from pathlib import Path

import bpy
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

import loco_map_editor  # noqa: E402

FAILS = []


def check(name, ok, detail=""):
    print(f"## {'  ok' if ok else 'FAIL'} {name} {detail}", flush=True)
    if not ok:
        FAILS.append(name)


def item_by(scene, pred):
    for i, it in enumerate(scene.loco_assets):
        if pred(it):
            return i, it
    return -1, None


def ground_checks(check):
    """The terrain's look in Blender against the engine's arithmetic, and its unhappy cases."""
    from loco_map_editor import ground_look, terrain
    import numpy as np

    def engine_stretch(values):
        # LayeredMaterial.cpp Stretch, line by line.
        count = [0] * 256
        for v in values:
            count[v] += 1
        total, acc, lo, hi = len(values), 0, 0, 255
        for v in range(256):
            acc += count[v]
            if acc <= total // 100:
                lo = v
            if acc < total - total // 100:
                hi = v + 1
        return lo, max(hi, lo + 1)

    rng = random.Random(11)
    for label, values in (("a relief with a few outliers each way", [0] * 60 + [255] * 60 + [rng.randint(60, 190) for _ in range(9880)]),
                          ("a flat relief (one value)", [97] * 10000)):
        img = bpy.data.images.new(f"loco_test_relief_{len(values)}_{values[0]}", 100, 100)
        px = []
        for v in values:
            px += [v / 255.0, 0.0, 0.0, 1.0]
        img.pixels.foreach_set(px)
        lo, hi = ground_look.relief_range(img)
        e_lo, e_hi = engine_stretch(values)
        check(f"relief stretched as the engine does: {label}", round(lo * 255) == e_lo and round(hi * 255) == e_hi, f"{round(lo * 255)}..{round(hi * 255)} engine {e_lo}..{e_hi}")
        bpy.data.images.remove(img)
    def engine_noise(x, y, size):
        # LayeredMaterial.cpp NoisePicture at one texel, in plain Python.
        def hsh(a, b, seed):
            h = (a * 374761393 + b * 668265263 + seed * 2246822519) & 0xFFFFFFFF
            h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
            return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0

        def vn(u, v, period, seed):
            i, j = math.floor(u), math.floor(v)
            fu, fv = u - i, v - j
            su, sv = fu * fu * (3 - 2 * fu), fv * fv * (3 - 2 * fv)
            at = lambda a, b: hsh(a % period, b % period, seed)
            x0 = at(i, j) + (at(i + 1, j) - at(i, j)) * su
            x1 = at(i, j + 1) + (at(i + 1, j + 1) - at(i, j + 1)) * su
            return x0 + (x1 - x0) * sv

        u, v = (x + 0.5) / size * 32, (y + 0.5) / size * 32
        out = []
        for c in range(3):
            s_, a, w = 0.0, 0.5, 0.0
            for o in range(3):
                f = 1 << o
                s_ += a * vn(u * f + 0.37 * o, v * f + 0.61 * o, 32 * f, 11 * c + o)
                w, a = w + a, a * 0.5
            out.append(min(max(int(s_ / w * 255 + 0.5), 0), 255))
        out.append(min(max(int(vn(u, v, 32, 97) * 255 + 0.5), 0), 255))
        return out

    img = ground_look.noise_image()
    N = ground_look.NOISE_SIZE
    px = np.empty(N * N * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    px = np.rint(px.reshape(N, N, 4) * 255).astype(int)
    spots = [(0, 0), (N - 1, N - 1), (17, 900), (512, 3), (777, 444)]
    worst = max(int(np.abs(px[y, x] - np.array(engine_noise(x, y, N))).max()) for x, y in spots)
    check("the engine's noise picture made in Blender, texel for texel (rows from v = 0, as uploaded)", tuple(img.size) == (N, N) and worst <= 1, f"worst {worst} of 255")
    def glsl_hash8(x, y, seed):
        # layered.glsl lyHash8, in plain Python.
        h = (x * 374761393 + y * 668265263 + seed * 2246822519) & 0xFFFFFFFF
        h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
        return (h ^ (h >> 16)) & 255

    hx = ground_look.hex_table_image()
    hp = np.empty(64 * 64 * 4, dtype=np.float32)
    hx.pixels.foreach_get(hp)
    hp = np.rint(hp.reshape(64, 64, 4) * 255).astype(int)
    bad = sum(int(hp[y, x, c] != glsl_hash8(x, y, c)) for x, y in ((0, 0), (63, 63), (5, 40), (40, 5), (17, 31)) for c in range(3))
    check("the hexagons' random: the engine's hash, vertex for vertex", tuple(hx.size) == (64, 64) and bad == 0, f"{bad} of 15 differ")
    check("... kept as a file (lost with the .blend otherwise)", ground_look.noise_file().is_file() and img.filepath and img.colorspace_settings.name == "Non-Color" and img.alpha_mode == "CHANNEL_PACKED")
    sets = terrain.ground_sets()
    mat = bpy.data.materials.new("loco_test_ground")
    ground_look.build(mat, [], sets, terrain.W_ATTRS)
    nodes = mat.node_tree.nodes
    check("no layers: one plain colour, no pictures", not any(n.type == "TEX_IMAGE" and not any(x in n.image.name for x in ("ground_noise", "hex_cells")) for n in nodes) and len(nodes) < 12, f"{len(nodes)} nodes")
    ground_look.build(mat, [("ground.not_there", 3.0)], sets, terrain.W_ATTRS)
    bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    check("a set not there: grey, no picture (as the game draws it)", not any(n.type == "TEX_IMAGE" and not any(x in n.image.name for x in ("ground_noise", "hex_cells")) for n in mat.node_tree.nodes) and bsdf.inputs["Base Color"].is_linked)
    have = [r for r in ("ground.leafy_grass", "ground.rock") if ground_look.maps_of(sets.get(r))]
    ground_look.build(mat, [("ground.not_there", 3.0)] + [(r, 4.0) for r in have], sets, terrain.W_ATTRS)
    n1 = len(mat.node_tree.nodes)
    pics = sum(1 for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and not any(x in n.image.name for x in ("ground_noise", "hex_cells")))
    check("... the layers over it still read theirs", pics == sum(3 * len(ground_look.maps_of(sets.get(r))) for r in have), f"{pics}")
    ground_look.build(mat, [("ground.not_there", 3.0)] + [(r, 4.0) for r in have], sets, terrain.W_ATTRS)
    check("built again: the same nodes, none left over", len(mat.node_tree.nodes) == n1, f"{n1} then {len(mat.node_tree.nodes)}")
    many = [(r, 3.0) for r in list(sets)[:10]]
    ground_look.build(mat, many, sets, terrain.W_ATTRS)
    pics = sum(1 for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and not any(x in n.image.name for x in ("ground_noise", "hex_cells")))
    want = sum(3 * len(ground_look.maps_of(sets.get(r))) for r, _ in many[:8])
    check("past 8 layers: the first 8 (the weights hold 8)", len(many) > 8 and pics == want, f"{len(many)} layers, {pics} pictures, want {want}")
    bpy.data.materials.remove(mat)


def brush_tip_checks(work: Path):
    """The brush tips: each pattern's cover, edges and anchoring, laid by paint and sculpt; pictures."""
    import numpy as np

    from loco_map_editor import brush_tips, terrain

    xs = np.arange(-20.0, 20.0, 0.25, dtype=np.float32)
    gx, gy = np.meshgrid(xs, xs)
    inside = gx ** 2 + gy ** 2 < 18.0 ** 2

    def tip(kind, **kw):
        t = brush_tips.Tip(kind, **kw)
        t.dab(18.0)
        return t, t.mask(gx, gy, 0.0, 0.0, 18.0)

    _, m = tip("ROUND")
    check("round tip: the circle alone (as before)", float(m.min()) == 1.0)
    _, m = tip("NO_SUCH_TIP")
    check("... an unknown tip is round", float(m.min()) == 1.0)
    for kind in ("CLOUD", "PATCHES", "SPATTER", "STREAKS", "GRAIN"):
        _, m = tip(kind, size=2.0, density=0.5)
        check(f"{kind.lower()}: 0..1, not all one value", float(m.min()) >= 0.0 and float(m.max()) <= 1.0 and float(m[inside].std()) > 0.15,
              f"mean {float(m[inside].mean()):.2f} sd {float(m[inside].std()):.2f}")
    for kind in ("CLOUD", "PATCHES", "SPATTER", "STREAKS"):
        lo = float((tip(kind, size=2.0, density=0.25)[1][inside] > 0.5).mean())
        hi = float((tip(kind, size=2.0, density=0.75)[1][inside] > 0.5).mean())
        check(f"{kind.lower()}: more cover, more of the circle laid", hi > lo + 0.15, f"{lo:.2f} at cover 0.25, {hi:.2f} at 0.75")
    _, patches = tip("PATCHES", size=2.0, density=0.5)
    _, cloud = tip("CLOUD", size=2.0, density=0.5)
    mid = lambda a: float(((a > 0.1) & (a < 0.9))[inside].mean())
    check("patches have sharp edges, clouds soft ones", mid(patches) < 0.12 and mid(cloud) > 2.0 * mid(patches), f"in between: patches {mid(patches):.2f}, clouds {mid(cloud):.2f}")
    t = brush_tips.Tip("PATCHES", size=2.0, density=0.5, seed=4)
    t.dab(6.0)
    a = t.mask(gx, gy, -3.0, 0.0, 6.0)
    t.dab(6.0)
    b = t.mask(gx, gy, 3.0, 0.0, 6.0)
    check("patches anchored to the ground: two dabs of a stroke lay the same patches (built up, not averaged)", float(np.abs(a - b).max()) < 1e-6)
    other = brush_tips.Tip("PATCHES", size=2.0, density=0.5, seed=5)
    other.dab(6.0)
    check("... another Pattern number, other patches", float(np.abs(other.mask(gx, gy, 0, 0, 6.0) - a).mean()) > 0.1)
    t, s1 = tip("SPATTER", size=2.0, density=0.5, seed=3)
    t.dab(18.0)
    s2 = t.mask(gx, gy, 0.0, 0.0, 18.0)
    check("spatter: new drops each dab", float(np.abs(s1 - s2).mean()) > 0.05)
    check("... all inside the circle (and a drop's width)", float(s1[gx ** 2 + gy ** 2 > (18.0 + 2.0) ** 2].max(initial=0.0)) == 0.0)
    st = brush_tips.Tip("STREAKS", size=1.5, density=0.5, jitter=0.0)
    st.direction = 0.0
    st.dab(18.0)
    m = st.mask(gx, gy, 0.0, 0.0, 18.0)
    along, across = float(np.abs(np.diff(m, axis=1)).mean()), float(np.abs(np.diff(m, axis=0)).mean())
    check("streaks run along the stroke (+x): smoother along it than across", along * 2.5 < across, f"change along {along:.3f}, across {across:.3f}")
    st.direction = math.pi / 2
    m2 = st.mask(gx, gy, 0.0, 0.0, 18.0)
    check("... and turn with it (+y)", float(np.abs(np.diff(m2, axis=0)).mean()) * 2.5 < float(np.abs(np.diff(m2, axis=1)).mean()))

    pic = np.zeros((64, 64), dtype=np.float32)
    pic[:, :32] = 1.0  # white on the left
    t = brush_tips.Tip("IMAGE", jitter=0.0, picture=pic)
    t.dab(10.0)
    m = t.mask(gx, gy, 0.0, 0.0, 10.0)
    left, right = (gx > -8) & (gx < -1) & (np.abs(gy) < 5), (gx < 8) & (gx > 1) & (np.abs(gy) < 5)
    check("picture tip: white lays, black does not, not turned without jitter", float(m[left].mean()) > 0.95 and float(m[right].mean()) < 0.05)
    check("... nothing outside the picture's square", float(m[np.abs(gx) > 10.5].max(initial=0.0)) == 0.0)
    t = brush_tips.Tip("IMAGE", jitter=1.0, picture=pic, seed=9)
    turned = []
    for _ in range(6):
        t.dab(10.0)
        turned.append(float(t.mask(gx, gy, 0.0, 0.0, 10.0)[left].mean()))
    check("... turned at random with jitter", max(turned) - min(turned) > 0.3, f"{[round(v, 2) for v in turned]}")
    check("... no picture: round", float(brush_tips.Tip("IMAGE", picture=None).mask(gx, gy, 0, 0, 10.0).min()) == 1.0)
    png = work / "brush_half.png"
    img = bpy.data.images.new("brush_half", 32, 16, alpha=True)
    px = np.zeros((16, 32, 4), dtype=np.float32)
    px[..., 3] = 1.0
    px[8:, :, :3] = 1.0  # Blender rows from the bottom: the top half white
    img.pixels.foreach_set(px.ravel())
    img.filepath_raw, img.file_format = str(png), "PNG"
    img.save()
    bpy.data.images.remove(img)
    grey = terrain.brush_picture(png)
    check("a brush PNG read top row first (top half white)", grey is not None and grey.shape == (16, 32) and float(grey[:8].mean()) > 0.99 and float(grey[8:].mean()) < 0.01)
    check("... a missing one: None", terrain.brush_picture(work / "nope.png") is None)

    # A 16-bit picture (the relief stamps) keeps its fine steps: no terraces when sculpting with it.
    import struct
    import zlib

    png16 = work / "brush_ramp16.png"
    ramp = (np.linspace(0.0, 1.0, 2048) * 65535.0 + 0.5).astype(">u2")  # one 16-bit grey row, big-endian
    raw = b"".join(b"\x00" + ramp.tobytes() for _ in range(2))

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)

    png16.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 2048, 2, 16, 0, 0, 0, 0))
                      + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))
    sc = bpy.context.scene
    g16 = terrain.brush_picture(png16)
    steps = len(np.unique(np.round(g16[0] * 65535.0))) if g16 is not None else 0
    check("a 16-bit brush PNG read with its fine steps (not cut to 256)", steps > 1000, f"{steps} levels")

    # Pictures in folders of assets/brushes, picked by folder from thumbnails.
    from loco_map_editor import props

    proj = work / "brush_project"
    (proj / "assets" / "weapons").mkdir(parents=True, exist_ok=True)
    for rel in ("loose.png", "pinceladas/b1.png", "pinceladas/b2.png", "relevos/r1.png"):
        p = proj / "assets" / "brushes" / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(png, p)
    names = [n for n, _ in brush_tips.brush_pictures(proj)]
    check("brush pictures in folders, named by their path", names == ["loose", "pinceladas/b1", "pinceladas/b2", "relevos/r1"], f"{names}")
    check("... one folder", [n for n, _ in brush_tips.brush_pictures(proj, "pinceladas")] == ["pinceladas/b1", "pinceladas/b2"])
    check("... the loose ones", [n for n, _ in brush_tips.brush_pictures(proj, "")] == ["loose"])
    check("... the folders", brush_tips.brush_groups(proj) == ["", "pinceladas", "relevos"], f"{brush_tips.brush_groups(proj)}")
    check("... no project, no folder: none", brush_tips.brush_pictures(None) == [] and brush_tips.brush_groups(work / "nothing") == [])
    sp = sc.loco
    keep_root, keep_tip = sp.project_root, sp.terrain_tip
    try:
        sp.project_root = str(proj)
        sp.terrain_tip = "IMAGE"
        groups = [g[0] for g in props._brush_group_items(sp, bpy.context)]
        check("the panel's folders: loose ones as '.', then each folder", groups == [".", "pinceladas", "relevos"], f"{groups}")
        sp.terrain_tip_group = "pinceladas"
        items = props._brush_picture_items(sp, bpy.context)
        # (Without a window Blender gives the thumbnails no icon number yet: loaded is what can be seen.)
        shown = all(i[3] > 0 for i in items) or bpy.app.background
        check("... a folder shows its pictures with thumbnails", [i[0] for i in items] == ["pinceladas/b1", "pinceladas/b2"] and shown
              and all(n in props.brush_previews() for n in ("pinceladas/b1", "pinceladas/b2")), f"{[(i[0], i[3]) for i in items]}")
        check("... picking a folder picks its first picture", sp.terrain_tip_image == "pinceladas/b1", sp.terrain_tip_image)
        sp.terrain_tip_image = "pinceladas/b2"
        check("... the tip reads the picture from its folder", terrain.make_tip(sc).picture is not None and float(terrain.make_tip(sc).picture[:8].mean()) > 0.99)
        sp.terrain_tip_group = "relevos"
        check("... another folder: its own first picture", sp.terrain_tip_image == "relevos/r1", sp.terrain_tip_image)
    finally:
        sp.project_root, sp.terrain_tip = keep_root, keep_tip

    # Laid by paint and sculpt.
    w = np.zeros((81, 81, 8), dtype=np.float32)
    w[..., 0] = 1.0
    t = brush_tips.Tip("PATCHES", size=3.0, density=0.5, seed=2)
    rows, cols = np.meshgrid(np.arange(81, dtype=np.float32), np.arange(81, dtype=np.float32), indexing="ij")
    for _ in range(40):
        t.dab(15.0)
        terrain.paint_weights(w, 0.5, (40, 40), 15.0, 3, 0.2, hard=1.0, tip_mask=lambda gr, gc: t.mask(gc * 0.5, -gr * 0.5, 20.0, -20.0, 15.0))
    m = t.mask(cols * 0.5, -rows * 0.5, 20.0, -20.0, 15.0)
    core = (rows - 40) ** 2 + (cols - 40) ** 2 < 26 ** 2
    on, off = core & (m > 0.99), core & (m < 0.01)
    check("painted with patches: the layer whole in the patches, absent between them (not smeared)",
          on.any() and off.any() and float(w[..., 3][on].min()) > 0.95 and float(w[..., 3][off].max()) < 0.05,
          f"in {float(w[..., 3][on].min()):.2f}, between {float(w[..., 3][off].max()):.2f}")
    check("... every vertex's weights still sum to 1", float(np.abs(w.sum(-1) - 1.0).max()) < 1e-5)
    c = np.zeros((81, 81, 8), dtype=np.float32)
    c[..., 0] = 1.0
    ct = brush_tips.Tip("CLOUD", size=3.0, density=0.5, seed=2)
    for _ in range(60):
        ct.dab(15.0)
        terrain.paint_weights(c, 0.5, (40, 40), 15.0, 1, 0.3, hard=1.0, tip_mask=lambda gr, gc: ct.mask(gc * 0.5, -gr * 0.5, 20.0, -20.0, 15.0))
    cm = ct.mask(cols * 0.5, -rows * 0.5, 20.0, -20.0, 15.0)
    soft = core & (cm > 0.3) & (cm < 0.7)
    check("held, a cloud stays soft: its half-laid edge stays half (not filled in)", soft.any() and float(np.abs(c[..., 1][soft] - cm[soft]).max()) < 0.05)
    g = np.zeros((81, 81, 8), dtype=np.float32)
    g[..., 0] = 1.0
    gt = brush_tips.Tip("GRAIN", density=0.3, seed=8)
    fill = []
    for i in range(30):
        gt.dab(15.0)
        terrain.paint_weights(g, 0.5, (40, 40), 15.0, 2, 0.3, hard=1.0, tip_mask=lambda gr, gc: gt.mask(gc * 0.5, -gr * 0.5, 20.0, -20.0, 15.0))
        if i in (0, 29):
            fill.append(float(g[..., 2][core].mean()))
    check("grain: a first dab dusts, held it fills in (to its grains, 0.6..1 each)", fill[0] < 0.2 and fill[1] > 0.7, f"{fill[0]:.2f} then {fill[1]:.2f}")
    h = np.zeros((81, 81), dtype=np.float32)
    t = brush_tips.Tip("PATCHES", size=3.0, density=0.5, seed=2)
    t.dab(15.0)
    terrain.apply_brush(h, 0.5, (40, 40), 15.0, "RAISE", 1.0, hard=1.0, tip_mask=lambda gr, gc: t.mask(gc * 0.5, -gr * 0.5, 20.0, -20.0, 15.0))
    check("sculpt with patches: raised in the patches only", float(h[on].min()) > 0.9 and float(h[off].max()) < 0.1)
    h2 = np.zeros((81, 81), dtype=np.float32)
    terrain.apply_brush(h2, 0.5, (40, 40), 15.0, "RAISE", 1.0, hard=1.0)
    check("... round as before without a tip", float(h2[core].min()) > 0.99)
    check("a dab of no radius changes nothing, with a tip too", terrain.paint_weights(w, 0.5, (40, 40), 0.0, 3, 1.0, tip_mask=lambda gr, gc: gr * 0) is None)


def terrain_checks(work: Path):
    """Landscape: the grid, every brush, scene.json both ways, and what is refused."""
    import numpy as np

    from loco_map_editor import exporter, ground_look, importer, live_edit, terrain, util

    ctx = bpy.context
    ctx.scene.cursor.location = (10.0, -20.0, 0.0)
    r = bpy.ops.loco.terrain_add(size_x=64.0, size_y=32.0, spacing=0.5)
    t = ctx.view_layer.objects.active
    g = terrain.grid_of(t) if t else None
    check("Add Terrain makes a 129 x 65 grid, a vertex every 0.5 m", r == {"FINISHED"} and g == (129, 65, 0.5), f"{g}")
    check("... centred on the 3D cursor, flat, nothing to fix", t is not None and abs(t.location.x - (10.0 - 32.0)) < 1e-4
          and abs(t.location.y - (-20.0 + 16.0)) < 1e-4 and float(np.abs(terrain.heights(t)).max()) == 0.0 and terrain.check(t) == [],
          f"{tuple(round(v, 3) for v in t.location) if t else None}")
    check("... its faces point up", t is not None and all(p.normal.z > 0.99 for p in list(t.data.polygons)[:50]))
    r = bpy.ops.loco.terrain_add(size_x=2048.0, size_y=10.0, spacing=0.25)
    check("a terrain past 4097 vertices a side is refused", r == {"CANCELLED"})

    # Brushes on a plain array (row, column; 0.5 m).
    h = np.zeros((41, 41), dtype=np.float32)
    terrain.apply_brush(h, 0.5, (20, 20), 4.0, "RAISE", 1.0)
    ring = [h[20, 20 + k] for k in (0, 4, 8, 9)]
    check("Raise: 1 m at the middle, less outwards, nothing at the radius and past it", abs(h[20, 20] - 1.0) < 1e-5
          and ring[0] > ring[1] > ring[2] == 0.0 and ring[3] == 0.0 and float(h[:, :12].max()) == 0.0, f"{[round(float(v), 3) for v in ring]}")
    check("... round: the same at the same distance every way", abs(h[20, 24] - h[24, 20]) < 1e-6 and abs(h[20, 16] - h[16, 20]) < 1e-6)
    terrain.apply_brush(h, 0.5, (20, 20), 4.0, "RAISE", -1.0)
    check("Shift (negative) takes it back to flat", float(np.abs(h).max()) < 1e-5)
    hh = h.copy()
    terrain.apply_brush(hh, 0.5, (20, 20), 4.0, "RAISE", 1.0, hard=1.0)
    check("hardness 1: full strength out to the radius", abs(hh[20, 27] - 1.0) < 1e-5 and hh[20, 29] == 0.0, f"{hh[20, 27]:.3f}")
    spike = np.zeros((41, 41), dtype=np.float32)
    spike[20, 20] = 2.0
    terrain.apply_brush(spike, 0.5, (20, 20), 3.0, "SMOOTH", 1.0)
    check("Smooth: a spike comes down, its neighbours up", spike[20, 20] < 0.6 and spike[20, 21] > 0.05, f"{spike[20, 20]:.3f} / {spike[20, 21]:.3f}")
    slope = np.tile(np.arange(41, dtype=np.float32) * 0.1, (41, 1))
    before = slope.copy()
    terrain.apply_brush(slope, 0.5, (20, 20), 4.0, "SMOOTH", 1.0)
    check("Smooth leaves an even slope as it is", float(np.abs(slope - before).max()) < 1e-4, f"{float(np.abs(slope - before).max()):.5f}")
    bumpy = np.random.default_rng(3).normal(0.0, 0.3, (41, 41)).astype(np.float32)
    keep = bumpy.copy()
    terrain.apply_brush(bumpy, 0.5, (20, 20), 4.0, "FLATTEN", 1.0, target=1.5)
    check("Flatten: the middle goes to the stroke's height", abs(bumpy[20, 20] - 1.5) < 1e-4 and np.array_equal(bumpy[:, :11], keep[:, :11]), f"{bumpy[20, 20]:.3f}")
    n1 = np.zeros((41, 41), dtype=np.float32)
    n2 = np.zeros((41, 41), dtype=np.float32)
    terrain.apply_brush(n1, 0.5, (20, 20), 6.0, "NOISE", 0.5, origin=(3.0, 4.0))
    terrain.apply_brush(n2, 0.5, (20, 20), 6.0, "NOISE", 0.5, origin=(3.0, 4.0))
    check("Noise: bumps up and down inside, none outside, the same in the same place", float(n1.max()) > 0.02 and float(n1.min()) < -0.02
          and float(np.abs(n1[:, :7]).max()) == 0.0 and np.array_equal(n1, n2), f"{float(n1.min()):.3f}..{float(n1.max()):.3f}")
    edge = np.zeros((41, 41), dtype=np.float32)
    w = terrain.apply_brush(edge, 0.5, (0, 0), 4.0, "RAISE", 1.0)
    check("a dab over the corner changes only what is on the grid", w is not None and w[0] == 0 and w[2] == 0 and abs(edge[0, 0] - 1.0) < 1e-5)
    check("a dab off the grid changes nothing", terrain.apply_brush(edge, 0.5, (-50, -50), 4.0, "RAISE", 1.0) is None)

    # On the terrain: write, read back, live sync sees it.
    sc = ctx.scene
    snap0 = live_edit.snapshot(t, live_edit.live_kind(t))
    hm = terrain.heights(t)
    rc = terrain.to_grid(t, Vector((t.location.x + 16.0, t.location.y - 8.0, 0.0)))
    terrain.apply_brush(hm, 0.5, rc, 5.0, "RAISE", 2.0)
    terrain.set_heights(t, hm)
    check("heights written to the mesh read back the same", np.array_equal(terrain.heights(t), hm))
    check("height under a point is the raised ground", abs(terrain.height_at(t, hm, (t.location.x + 16.0, t.location.y - 8.0)) - 2.0) < 1e-4)
    check("live sync reloads the map after a stroke", live_edit.live_kind(t) == "reload" and live_edit.snapshot(t, "reload") != snap0)

    # Materials: layers and their weights.
    w = np.zeros((41, 41, 8), dtype=np.float32)
    w[..., 0] = 1.0
    terrain.paint_weights(w, 0.5, (20, 20), 4.0, 2, 1.0)
    check("Paint: layer 2 wholly at the middle, none past the radius", abs(w[20, 20, 2] - 1.0) < 1e-6 and w[20, 28, 2] == 0.0
          and float(w[:, :12, 2].max()) == 0.0 and 0.0 < w[20, 24, 2] < 1.0, f"{w[20, 24, 2]:.3f} halfway")
    check("... every vertex's weights still sum to 1", float(np.abs(w.sum(-1) - 1.0).max()) < 1e-5)
    half = float(w[20, 24, 2])
    terrain.paint_weights(w, 0.5, (20, 20), 4.0, 2, 1.0, erase=True)
    check("Shift takes it off: the middle back to layer 0, less of it further out", w[20, 20, 2] < 1e-6 and abs(w[20, 20, 0] - 1.0) < 1e-6
          and float(w[20, 24, 2]) < 0.5 * half and float(np.abs(w.sum(-1) - 1.0).max()) < 1e-5, f"{half:.3f} to {float(w[20, 24, 2]):.3f}")
    w2 = np.zeros((41, 41, 8), dtype=np.float32)
    w2[..., 0], w2[..., 3] = 0.25, 0.75
    terrain.paint_weights(w2, 0.5, (20, 20), 4.0, 3, 1.0, erase=True)
    check("taking off a layer gives its ground to the others as they lie", abs(w2[20, 20, 0] - 1.0) < 1e-6 and w2[20, 20, 3] < 1e-6)
    w3 = np.zeros((41, 41, 8), dtype=np.float32)
    w3[..., 0] = 1.0
    terrain.paint_weights(w3, 0.5, (20, 20), 4.0, 0, 1.0, erase=True)
    check("the first layer alone cannot be taken off (nothing to give it to)", float(np.abs(w3[..., 0] - 1.0).max()) < 1e-6)
    check("a dab on a layer past 8 changes nothing", terrain.paint_weights(w3, 0.5, (20, 20), 4.0, 9, 1.0) is None)
    rnd = np.random.default_rng(5).random((30, 30, 8)).astype(np.float32)
    rnd /= rnd.sum(-1, keepdims=True)
    b = terrain.weight_bytes(rnd).reshape(30, 30, 8).astype(np.float32)
    check("weights as bytes: 255 a vertex, each within one of its share", np.all(b.sum(-1) == 255) and float(np.abs(b / 255.0 - rnd).max()) <= 1.0 / 255.0 + 1e-6)
    zero = terrain.weight_bytes(np.zeros((2, 2, 8), dtype=np.float32), 3).reshape(-1, 8)
    check("... none painted: all on the first layer", np.all(zero[:, 0] == 255))

    ctx.view_layer.objects.active = t
    roles = list(terrain.ground_sets().keys())
    check("ground sets read from nature.json", len(roles) >= 8 and "ground.leafy_grass" in roles, f"{len(roles)}")
    for role in ("ground.leafy_grass", "ground.forest_soil", "ground.rock"):
        r = bpy.ops.loco.terrain_layer_add("EXEC_DEFAULT", role=role, tile=3.0)
    lp = t.loco
    check("three layers added, the last picked", r == {"FINISHED"} and [l.role for l in lp.terrain_layers] == ["ground.leafy_grass", "ground.forest_soil", "ground.rock"]
          and lp.terrain_layer_index == 2)
    wt = terrain.weights(t)
    check("weights start all on the first layer", terrain.has_weights(t) and float(np.abs(wt[..., 0] - 1.0).max()) == 0.0)
    mat = t.data.materials[0] if t.data.materials else None
    pics = [n for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and not any(x in n.image.name for x in ("ground_noise", "hex_cells"))] if mat else []
    want = sum(3 * len(ground_look.maps_of(terrain.ground_sets().get(r_))) for r_ in ("ground.leafy_grass", "ground.forest_soil", "ground.rock"))
    check("Blender reads each layer's pictures three times as the game does (hex tiled)", mat is not None and len(pics) == want and want > 0, f"{len(pics)} of {want}")
    check("... as stored (no colour change: the game mixes the stored colours, then makes them linear)", all(n.image.colorspace_settings.name == "Non-Color" for n in pics))
    check("... laid by the painted weights", any(n.type == "ATTRIBUTE" and n.attribute_name == "loco_w1" for n in mat.node_tree.nodes))
    check("... their edges wandering by the engine's noise, not Blender's", not any(n.type == "TEX_NOISE" for n in mat.node_tree.nodes)
          and sum(1 for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and "ground_noise" in n.image.name) == 3 + 2 + 1)
    check("... each layer hex tiled: three hexagons round each point", sum(1 for n in mat.node_tree.nodes if n.type == "TEX_IMAGE" and "hex_cells" in n.image.name
                                                                         and n.interpolation == "Closest") == 3 * 3)
    bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None) if mat else None
    check("... with the relief's normal and the ARM's roughness, as in the game", bsdf is not None and bsdf.inputs["Normal"].is_linked and bsdf.inputs["Roughness"].is_linked)
    ground_checks(check)
    mat["loco_look"] = 1
    check("a terrain built by an older add-on is built again (on load)", terrain.refresh_outdated() >= 1 and t.data.materials[0].get("loco_look") == ground_look.LOOK)
    check("... once", terrain.refresh_outdated() == 0)
    snap1 = live_edit.snapshot(t, "reload")
    lp.terrain_layers[1].tile = 7.0
    check("live sync reloads when a layer changes", live_edit.snapshot(t, "reload") != snap1)
    wt = terrain.weights(t)
    terrain.paint_weights(wt, 0.5, (30, 60), 3.0, 2, 1.0)   # rock round (30, 60)
    terrain.paint_weights(wt, 0.5, (30, 20), 3.0, 1, 0.5)   # half soil round (30, 20)
    terrain.set_weights(t, wt)
    check("painted weights written to the mesh read back the same", float(np.abs(terrain.weights(t) - wt).max()) < 1e-6)
    lp.terrain_layer_index = 1
    r = bpy.ops.loco.terrain_layer_remove()
    after = terrain.weights(t)
    check("removing layer 1: its ground to layer 0, rock moves to 1", r == {"FINISHED"} and [l.role for l in lp.terrain_layers] == ["ground.leafy_grass", "ground.rock"]
          and abs(after[30, 60, 1] - 1.0) < 1e-6 and abs(after[30, 20, 0] - 1.0) < 1e-5 and float(after[..., 2:].max()) == 0.0)
    r = bpy.ops.loco.terrain_layer_add("EXEC_DEFAULT", role="ground.forest_soil", tile=4.0)
    terrain.paint_weights(after, 0.5, (30, 20), 3.0, 2, 0.5)
    terrain.set_weights(t, after)
    for k in range(5):
        bpy.ops.loco.terrain_layer_add("EXEC_DEFAULT", role="ground.mud")
    check("at most 8 layers", len(lp.terrain_layers) == 8 and not bpy.ops.loco.terrain_layer_add.poll())
    while len(lp.terrain_layers) > 3:
        lp.terrain_layer_index = len(lp.terrain_layers) - 1
        bpy.ops.loco.terrain_layer_remove()
    painted = terrain.weights(t)

    # scene.json and back, in a scene of its own.
    ts = bpy.data.scenes.new("TerrainOnly")
    t.location.z = 1.25
    ts.collection.objects.link(t)
    res = exporter.export_scene(ts, str(work / "terrain_out"))
    out = json.loads(Path(res["scene_file"]).read_text())
    te = (out.get("terrain") or [None])[0]
    raw = np.fromfile(str(work / "terrain_out" / te["heights"]), dtype="<f4") if te else np.zeros(0)
    check("export writes the terrain entry and its heights file", te is not None and te["columns"] == 129 and te["rows"] == 65
          and te["spacing"] == 0.5 and raw.size == 129 * 65, f"{raw.size}")
    wraw = np.fromfile(str(work / "terrain_out" / te["weights"]), dtype=np.uint8).reshape(65, 129, 8) if te and te.get("weights") else None
    check("export writes the layers and their weights, 8 bytes a vertex summing to 255", te is not None and [l["role"] for l in te.get("layers", [])]
          == ["ground.leafy_grass", "ground.rock", "ground.forest_soil"] and wraw is not None and np.all(wraw.astype(int).sum(-1) == 255)
          and wraw[30, 60, 1] == 255 and abs(int(wraw[30, 20, 2]) - 128) <= 1, f"{te.get('layers') if te else None}")
    check("... corner in game axes, heights with the object's height", te is not None and abs(te["corner"][0] - t.location.x) < 1e-4
          and abs(te["corner"][1] + t.location.y) < 1e-4 and abs(float(raw.max()) - 3.25) < 1e-4 and abs(te["range"][0] - 1.25) < 1e-4,
          f"{te['corner'] if te else None} max {float(raw.max()) if raw.size else 0:.3f}")
    imp = bpy.data.scenes.new("TerrainImport")
    importer.import_scene_json_to_blender(imp, res["scene_file"], clear_scene=True)
    back = next((o for o in imp.objects if o.loco.role == "TERRAIN"), None)
    check("import into a second scene leaves the first one alone", not any(o.loco.role == "TERRAIN" and o != t for o in sc.objects))
    check("import gives the same terrain back", back is not None and terrain.grid_of(back) == (129, 65, 0.5)
          and float(np.abs(terrain.heights(back) + back.location.z - raw.reshape(65, 129)).max()) < 1e-4
          and abs(back.location.x - t.location.x) < 1e-4 and abs(back.location.y - t.location.y) < 1e-4 and back.loco.guid == te["guid"])
    check("... with its layers and weights (to a 255th)", back is not None and [l.role for l in back.loco.terrain_layers] == [l.role for l in t.loco.terrain_layers]
          and float(np.abs(terrain.weights(back) - painted).max()) <= 1.0 / 255.0 + 1e-6 and back.data.materials and back.data.materials[0].name.startswith("LocoTerrain_"))
    util.clear_problems()
    nw = terrain.import_terrain(ctx, dict(te, weights="terrain/none.w8"), work / "terrain_out", imp.collection)
    check("weights file missing: terrain and layers kept, all on the first, a problem line", nw is not None and len(nw.loco.terrain_layers) == 3
          and float(np.abs(terrain.weights(nw)[..., 0] - 1.0).max()) == 0.0 and any("weights" in p for p in util.problem_lines()))

    # Refused: turned, scaled, cut, missing or wrong file.
    t.rotation_euler.z = 0.3
    warns = exporter.export_scene(ts, str(work / "terrain_turned"))["warnings"]
    out = json.loads((work / "terrain_turned" / "scene.json").read_text())
    check("a turned terrain is not exported, with a warning", out["terrain"] == [] and any("turned" in x for x in warns), f"{warns[:1]}")
    t.rotation_euler.z = 0.0
    t.scale.x = 2.0
    check("a scaled terrain is named as scaled", any("scaled" in x for x in terrain.check(t)))
    t.scale.x = 1.0
    cut = back.data
    import bmesh
    bm = bmesh.new()
    bm.from_mesh(cut)
    bm.verts.ensure_lookup_table()
    bmesh.ops.delete(bm, geom=[bm.verts[5]], context="VERTS")
    bm.to_mesh(cut)
    bm.free()
    check("a terrain with a vertex removed is no longer a grid", terrain.grid_of(back) is None and any("not the grid" in x for x in terrain.check(back)))
    util.clear_problems()
    bad = dict(te, heights="terrain/nothing.r32")
    check("missing heights file: no terrain, a problem line", terrain.import_terrain(ctx, bad, work / "terrain_out", imp.collection) is None
          and any("missing" in p for p in util.problem_lines()))
    (work / "terrain_out" / "terrain" / "short.r32").write_bytes(b"\0" * 400)
    check("heights file of the wrong size: no terrain, a problem line", terrain.import_terrain(ctx, dict(te, heights="terrain/short.r32"), work / "terrain_out", imp.collection) is None
          and any("100 heights" in p for p in util.problem_lines()))
    for s in (imp, ts):
        bpy.data.scenes.remove(s)
    bpy.data.objects.remove(t, do_unlink=True)


def thumb_checks(work: Path):
    """Thumbnails rendered by Blender: the dropped object, framed, on a clear background; what
    is no mesh, or broken, does not stop the rest; the drawn ones never overwrite them."""
    import numpy as np

    from loco_map_editor import assets_browser, thumb_render, thumbs

    scene = bpy.context.scene
    if len(scene.loco_assets) == 0:
        assets_browser.scan_project_assets(scene, build_thumbs=False)
    out = work / "thumbs"
    shutil.rmtree(out, ignore_errors=True)
    picks = [it for it in (item_by(scene, lambda i: i.asset_id == a)[1] for a in ("barrel", "weapon_rifle", "sedan", "light_point")) if it]
    broken = scene.loco_assets.add()
    broken.asset_id, broken.label, broken.category, broken.kind = "thumb_check_missing", "Missing", "ARCH", "wmesh"
    broken.path = str(work / "no_such_model.wmesh")
    n_objects, n_scenes = len(bpy.data.objects), len(bpy.data.scenes)
    res = thumb_render.render_items(ROOT, picks + [scene.loco_assets[-1]], out_dir=out, force=True, log=lambda s: None)
    scene.loco_assets.remove(len(scene.loco_assets) - 1)
    check("thumbnails: barrel, rifle and sedan rendered", res["rendered"] == 3, f"{res}")
    check("... a light (no mesh) skipped, its drawn icon kept", res["skipped"] == 1 and not (out / "light_point.png").exists())
    check("... a missing model fails alone, the rest go on", res["failed"] == 1)
    junk = work / "broken_model.wmesh"
    junk.write_bytes(b"not a model")
    bad = scene.loco_assets.add()
    bad.asset_id, bad.label, bad.category, bad.kind, bad.path = "thumb_check_broken", "Broken", "ARCH", "wmesh", str(junk)
    bad = scene.loco_assets[-1]
    first = thumb_render.render_items(ROOT, [bad], out_dir=out, log=lambda s: None)
    check("a model that cannot be read: failed, and remembered", first["failed"] == 1 and (out / "thumb_check_broken.failed").is_file())
    check("... not tried again at the next start (89 weapons were, each time)", not thumb_render.wanted(ROOT, bad, out))
    later = time.time() + 5.0
    os.utime(junk, (later, later))
    check("... tried again once its file changes", thumb_render.wanted(ROOT, bad, out))
    scene.loco_assets.remove(len(scene.loco_assets) - 1)
    check("... the open scene untouched (own scene, removed after)", len(bpy.data.objects) == n_objects and len(bpy.data.scenes) == n_scenes,
          f"objects {n_objects}->{len(bpy.data.objects)}, scenes {n_scenes}->{len(bpy.data.scenes)}")
    for aid in ("barrel", "weapon_rifle", "sedan"):
        png = out / f"{aid}.png"
        if not png.is_file():
            check(f"{aid}: thumbnail written", False)
            continue
        img = bpy.data.images.load(str(png))
        w, h = img.size
        px = np.array(img.pixels[:], dtype=np.float32).reshape(h, w, 4)
        bpy.data.images.remove(img)
        alpha = px[..., 3] > 0.5
        cover = float(alpha.mean())
        ys, xs = np.nonzero(alpha)
        span = max(xs.max() - xs.min(), ys.max() - ys.min()) / w if len(xs) else 0.0
        mid = ((xs.max() + xs.min()) / 2 / w - 0.5, (ys.max() + ys.min()) / 2 / h - 0.5) if len(xs) else (1.0, 1.0)
        shade = float(px[..., :3][alpha].std()) if len(xs) else 0.0
        check(f"{aid}: {w} x {h}, clear background, the asset {cover:.0%} of it", (w, h) == (thumb_render.SIZE,) * 2 and 0.03 < cover < 0.85)
        check(f"... fills the frame ({span:.0%} on its long side), centred", 0.7 < span <= 1.0 and abs(mid[0]) < 0.06 and abs(mid[1]) < 0.06,
              f"centre off by {mid[0]:+.2f}, {mid[1]:+.2f}")
        check("... shaded, not one flat colour", shade > 0.03, f"spread {shade:.3f}")
    # What needs rendering, and the drawn ones never over a rendered one.
    sample = item_by(scene, lambda i: i.asset_id == "barrel")[1]
    check("a rendered thumbnail is not rendered again", not thumb_render.wanted(ROOT, sample, out))
    drawn = work / "thumbs_drawn"
    shutil.rmtree(drawn, ignore_errors=True)
    thumbs._render_triangles_to_png(*thumbs._procedural_icon_tris("prop", "barrel", {}), drawn / "barrel.png")
    check("a drawn one (128 px) is", thumb_render.wanted(ROOT, sample, drawn) and thumbs.png_width(drawn / "barrel.png") == thumbs.THUMB_SIZE)
    check("... and a light never is", not thumb_render.wanted(ROOT, item_by(scene, lambda i: i.asset_id == "light_point")[1], drawn))
    real = thumbs.thumb_path_for(ROOT, "barrel")
    saved = real.read_bytes() if real.is_file() else None
    try:
        real.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(out / "barrel.png", real)
        thumbs.generate_thumbnail(ROOT, sample, force=True)
        check("a forced redraw keeps a rendered thumbnail", thumbs.png_width(real) == thumb_render.SIZE, f"{thumbs.png_width(real)} px")
    finally:
        if saved is not None:
            real.write_bytes(saved)
    check("no rendering Blender started from a headless one", not thumb_render.running())


def foliage_checks(work: Path):
    """Vegetation: kinds, the brush filling and thinning, scene.json both ways, bad files."""
    import numpy as np

    from loco_map_editor import exporter, foliage, importer, live_edit, terrain, util

    ctx = bpy.context
    ctx.scene.cursor.location = (0.0, 200.0, 0.0)
    bpy.ops.loco.terrain_add(size_x=40.0, size_y=40.0, spacing=0.5)
    t = ctx.view_layer.objects.active
    h = terrain.heights(t)
    terrain.apply_brush(h, 0.5, terrain.to_grid(t, Vector((0.0, 200.0, 0.0))), 12.0, "RAISE", 3.0)
    terrain.set_heights(t, h)
    check("a new terrain has no foliage; Remove Plant Kind cannot run", foliage.foliage_of(t) is None and not bpy.ops.loco.foliage_kind_remove.poll())
    roles = list(foliage.model_sets().keys())
    check("plant models read from nature.json", len(roles) >= 20 and "model.tree.slim" in roles, f"{len(roles)}")
    for role in ("model.ground.grass_tuft", "model.tree.slim", "model.rock.boulder"):
        r = bpy.ops.loco.foliage_kind_add("EXEC_DEFAULT", role=role)
    f = foliage.foliage_of(t)
    kinds = list(f.loco.foliage_kinds) if f else []
    check("the first kind makes the terrain's foliage object, painted on it", r == {"FINISHED"} and f is not None and f.loco.foliage_ground == t.loco.guid
          and len(f.data.vertices) == 0 and f.loco.role == "FOLIAGE")
    check("grass is ground cover (6 a m²), the tree and the boulder plants (0.02, 0.08)", [k.cover for k in kinds] == [True, False, False]
          and [round(k.density, 3) for k in kinds] == [6.0, 0.02, 0.08] and f.loco.foliage_kind_index == 2, f"{[(k.role, k.density) for k in kinds]}")
    mod = f.modifiers.get("LocoFoliage") if f else None
    coll = bpy.data.collections.get(f"LocoFoliage_{f.name}") if f else None
    check("Blender shows the models on the points: a node modifier, one model a kind in kind order", mod is not None and mod.node_group is not None
          and coll is not None and sorted(o.name for o in coll.objects) == [f"LocoFoliage_{f.name}_{k:02d}" for k in range(3)])
    check("... the real models, not the stand-in", coll is not None and all(o.data.name != "LocoFoliage_Stand_in" for o in coll.objects),
          f"{[o.data.name for o in coll.objects] if coll else None}")

    # The brush, on its own.
    rng = np.random.default_rng(11)
    grass = kinds[0]
    want = grass.density * math.pi * 9.0
    p = foliage.Points()
    for _ in range(6):
        p = p.add(foliage.fill(p, t, h, (2.0, 198.0), 3.0, 0, grass, 1.0, rng))
    d = np.hypot(p.xyz[:, 0] - 2.0, p.xyz[:, 1] - 198.0)
    gaps = [float(np.min(np.delete(np.hypot(p.xyz[:, 0] - x, p.xyz[:, 1] - y), i))) for i, (x, y, _) in enumerate(p.xyz)]
    check("a full dab: about the density's count in the circle", 0.8 * want <= len(p) <= want + 1, f"{len(p)} for {want:.0f} wanted")
    check("... all inside it, none closer than the density allows", float(d.max()) <= 3.0 and min(gaps) >= 0.75 / math.sqrt(6.0) - 1e-4,
          f"closest {min(gaps):.3f} m")
    zs = np.array([terrain.height_at(t, h, (float(x), float(y))) for x, y, _ in p.xyz])
    check("... each on the ground, turned and sized at random within the kind's sizes", float(np.abs(p.xyz[:, 2] - zs).max()) < 1e-4
          and float(p.scale.min()) >= grass.scale_min - 1e-5 and float(p.scale.max()) <= grass.scale_max + 1e-5 and float(np.std(p.yaw)) > 1.0
          and np.all(p.kind == 0) and np.all(p.variant == 0))
    n_full = len(p)
    p = p.add(foliage.fill(p, t, h, (2.0, 198.0), 3.0, 0, grass, 1.0, rng))
    check("filling a full circle again adds hardly any", len(p) - n_full <= 3, f"{len(p) - n_full}")
    q = foliage.fill(foliage.Points(), t, h, (10.0, 198.0), 3.0, 0, grass, 0.25, rng)
    check("strength a quarter: about a quarter of the count", abs(len(q) - want / 4.0) <= 3, f"{len(q)}")
    org = t.matrix_world.translation
    corner = foliage.fill(foliage.Points(), t, h, (org.x, org.y), 3.0, 0, grass, 1.0, rng)
    check("a dab over the terrain's corner puts copies only on the terrain", len(corner) > 10 and float(corner.xyz[:, 0].min()) >= org.x
          and float(corner.xyz[:, 1].max()) <= org.y, f"{len(corner)}")
    check("a dab off the terrain puts none", len(foliage.fill(foliage.Points(), t, h, (500.0, 500.0), 3.0, 0, grass, 1.0, rng)) == 0)
    tree = foliage.fill(p, t, h, (2.0, 198.0), 3.0, 1, kinds[1], 1.0, rng)
    check("a tree (0.02 a m²) in a 3 m circle: one, the grass under it no matter", len(tree) == 1 and tree.kind[0] == 1)
    many = p.add(tree)
    thinned = foliage.thin(many, (2.0, 198.0), 3.0, 0, 0.5, rng)
    check("Shift: half the grass in the circle taken away, the tree kept", abs((len(many) - len(thinned)) - n_full / 2.0) <= 2
          and int(np.count_nonzero(thinned.kind == 1)) == 1, f"{len(many) - len(thinned)} of {n_full}")
    check("... at least one goes even at the lightest touch", len(foliage.thin(many, (2.0, 198.0), 3.0, 0, 0.0, rng)) == len(many) - 1)
    check("... and none where there are none", len(foliage.thin(many, (15.0, 190.0), 3.0, 0, 1.0, rng)) == len(many))

    # On the object: written, read back, live sync.
    snap = live_edit.snapshot(f, live_edit.live_kind(f))
    rocks = foliage.fill(many, t, h, (-6.0, 205.0), 6.0, 2, kinds[2], 1.0, rng)
    allp = many.add(rocks)
    foliage.write_points(f, allp)
    back = foliage.read_points(f)
    check("copies written to the mesh read back the same", len(back) == len(allp) and float(np.abs(back.xyz - allp.xyz).max()) < 1e-4
          and np.array_equal(back.kind, allp.kind) and np.allclose(back.yaw, allp.yaw) and np.allclose(back.scale, allp.scale))
    check("live sync reloads the map after a stroke", live_edit.live_kind(f) == "reload" and live_edit.snapshot(f, "reload") != snap)
    snap = live_edit.snapshot(f, "reload")
    kinds[0].cover = False
    check("... and when a kind changes", live_edit.snapshot(f, "reload") != snap)
    kinds[0].cover = True

    # scene.json and back, in a scene of its own.
    fs_ = bpy.data.scenes.new("FoliageOnly")
    fs_.collection.objects.link(t)
    fs_.collection.objects.link(f)
    res = exporter.export_scene(fs_, str(work / "foliage_out"))
    out = json.loads(Path(res["scene_file"]).read_text())
    fe = (out.get("foliage") or [None])[0]
    raw = np.fromfile(str(work / "foliage_out" / fe["points"]), dtype="<f4").reshape(-1, 7) if fe else np.zeros((0, 7))
    check("export writes the foliage entry and its points, 7 numbers a copy", fe is not None and len(raw) == len(allp) and fe["count"] == len(allp)
          and fe["ground"] == t.loco.guid and [k["role"] for k in fe["kinds"]] == ["model.ground.grass_tuft", "model.tree.slim", "model.rock.boulder"]
          and [k["cover"] for k in fe["kinds"]] == [True, False, False], f"{len(raw)} rows")
    check("... in the game's axes (x, up, -y)", len(raw) == len(allp) and float(np.abs(raw[:, 0] - allp.xyz[:, 0]).max()) < 1e-4
          and float(np.abs(raw[:, 1] - allp.xyz[:, 2]).max()) < 1e-4 and float(np.abs(raw[:, 2] + allp.xyz[:, 1]).max()) < 1e-4
          and np.array_equal(raw[:, 5].astype(int), allp.kind))
    imp = bpy.data.scenes.new("FoliageImport")
    importer.import_scene_json_to_blender(imp, res["scene_file"], clear_scene=True)
    fb = next((o for o in imp.objects if o.loco.role == "FOLIAGE"), None)
    tb = next((o for o in imp.objects if o.loco.role == "TERRAIN"), None)
    pb = foliage.read_points(fb) if fb else foliage.Points()
    check("import gives the same foliage back, on the same terrain", fb is not None and tb is not None and fb.loco.foliage_ground == tb.loco.guid
          and len(pb) == len(allp) and float(np.abs(pb.xyz - allp.xyz).max()) < 1e-3 and np.array_equal(pb.kind, allp.kind)
          and [k.role for k in fb.loco.foliage_kinds] == [k.role for k in kinds] and fb.modifiers.get("LocoFoliage") is not None)
    foliage.save_light()
    check("saved light: every model shown as the stand-in (the file stays small)", len(foliage._proxies(fb)) == 3
          and all(o.data.name == foliage.STAND_IN for o in foliage._proxies(f) + foliage._proxies(fb)))
    foliage.restore_models()
    check("... the real models back when the file opens", len(foliage._proxies(fb)) == 3
          and all(o.data.name != foliage.STAND_IN for o in foliage._proxies(f) + foliage._proxies(fb)), f"{[o.data.name for o in foliage._proxies(fb)]}")

    # Removing a kind: its copies go, the later kinds move down one.
    ctx.view_layer.objects.active = t
    f.loco.foliage_kind_index = 1
    r = bpy.ops.loco.foliage_kind_remove()
    after = foliage.read_points(f)
    check("removing the tree: its copy gone, the boulders now kind 1", r == {"FINISHED"} and len(after) == len(allp) - 1
          and int(np.count_nonzero(after.kind == 1)) == len(rocks) and int(after.kind.max()) == 1 and len(f.loco.foliage_kinds) == 2)

    # Refused or left out.
    lone = foliage.make_foliage(ctx, t)
    check("foliage with no kinds is not exported", foliage.export_foliage(lone, work / "foliage_out", "x", []) is None)
    warns = []
    bad = foliage.Points(np.array([[0.0, 200.0, 0.0], [1.0, 200.0, 0.0]]), np.array([0, 5]))
    foliage.write_points(f, bad)
    e = foliage.export_foliage(f, work / "foliage_bad", "bad", warns)
    check("a copy of a kind not there: left out of the export, with a warning", e is not None and e["count"] == 1 and any("no kind" in w for w in warns), f"{warns}")
    util.clear_problems()
    check("points file missing: no foliage, a problem line", foliage.import_foliage(ctx, dict(fe, points="foliage/none.f32"), work / "foliage_out", imp.collection) is None
          and any("missing" in p_ for p_ in util.problem_lines()))
    (work / "foliage_out" / "foliage" / "short.f32").write_bytes(b"\0" * 30)
    check("points file not whole copies: no foliage, a problem line", foliage.import_foliage(ctx, dict(fe, points="foliage/short.f32"), work / "foliage_out", imp.collection) is None
          and any("7 numbers" in p_ for p_ in util.problem_lines()))
    for s in (imp, fs_):
        bpy.data.scenes.remove(s)
    for o in (lone, f, t):
        bpy.data.objects.remove(o, do_unlink=True)


def main():
    work = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    loco_map_editor.register()
    from loco_map_editor import asset_library, assets_browser, editor_layout, exporter, importer, keymap, overlay, place_tool, play, tools_panel, util

    scene = bpy.context.scene
    ctx = bpy.context

    # ---------------- keymap
    n = keymap.apply_keymap()
    items = keymap.keymap_items()
    have = {(i[2], i[3], i[4], i[5], i[6]) for i in items}
    want = {
        "Q hand": ("Q", "PRESS", False, False, False), "W move": ("W", "PRESS", False, False, False),
        "E rotate": ("E", "PRESS", False, False, False), "R scale": ("R", "PRESS", False, False, False),
        "T rect": ("T", "PRESS", False, False, False), "F frame": ("F", "PRESS", False, False, False),
        "Ctrl+D duplicate": ("D", "PRESS", True, False, False), "Delete": ("DEL", "PRESS", False, False, False),
        "Ctrl+Shift+F align": ("F", "PRESS", True, True, False), "V hold": ("V", "PRESS", False, False, False),
        "V release": ("V", "RELEASE", False, False, False), "Alt+LMB orbit": ("LEFTMOUSE", "PRESS", False, False, True),
        "RMB fly": ("RIGHTMOUSE", "PRESS", False, False, False), "Ctrl+P play": ("P", "PRESS", True, False, False),
        "Ctrl+Shift+P pause": ("P", "PRESS", True, True, False), "P place tool": ("P", "PRESS", False, False, False),
    }
    if n == 0:
        check("keymap registers (no key configuration in background mode)", True, "skipped")
    else:
        for label, key in want.items():
            check(f"keymap has {label}", key in have)
        keymap._enabled = False
        off = keymap.apply_keymap()
        check("Unity keys off removes every binding", off == 0 and not keymap.keymap_items())
        keymap._enabled = True
        check("Unity keys on again", keymap.apply_keymap() == len(keymap.BINDINGS))

    # ---------------- vertex snap hold restores the user's settings
    ts = scene.tool_settings
    ts.use_snap = False
    ts.snap_elements = {"INCREMENT"}
    keymap.set_vertex_snap(ts, True)
    on = ts.use_snap and ts.snap_elements == {"VERTEX"}
    keymap.set_vertex_snap(ts, True)  # a repeated press keeps the first saved state
    keymap.set_vertex_snap(ts, False)
    check("V hold snaps to vertices and gives the settings back", on and not ts.use_snap and ts.snap_elements == {"INCREMENT"})

    # ---------------- ground for placement tests
    bpy.ops.mesh.primitive_plane_add(size=60.0, location=(0, 0, 0))
    ground = ctx.active_object
    ground.name = "Ground"
    ground.loco.role = "BOX"
    bpy.ops.mesh.primitive_cube_add(size=2.0, location=(10, 0, 1))
    block = ctx.active_object
    block.name = "Block"
    block.loco.role = "BOX"
    bpy.context.view_layer.update()

    # ---------------- catalog and placing every kind with real models
    count = assets_browser.scan_project_assets(scene, build_thumbs=False)
    check("asset catalog scanned", count > 30, f"{count} assets")
    kinds = {}
    for it in scene.loco_assets:
        kinds.setdefault(it.kind, it)
    rng = random.Random(7)
    real_prefix = {"vehicle": "LocoCarReal_", "npc": "LocoYBotReal", "nature": "LocoPlantReal_"}
    for kind in ("prop", "weapon", "vehicle", "nature", "npc", "light", "gameplay", "primitive", "wmesh"):
        it = kinds.get(kind)
        if it is None:
            check(f"catalog has a {kind}", False)
            continue
        idx = list(scene.loco_assets).index(it)
        scene.loco.asset_index = idx
        before = len(scene.objects)
        obj = place_tool.place_at(ctx, it, Vector((rng.uniform(-20, 20), rng.uniform(-20, -5), 0.0)), Vector((0, 0, 1)), rng)
        ok = obj is not None and len(scene.objects) > before
        detail = f"{it.label}: {obj.loco.role if obj else '-'}"
        if ok and kind in real_prefix:
            mname = obj.data.name if obj.type == "MESH" else ""
            ok = mname.startswith(real_prefix[kind]) and len(obj.data.polygons) > 200
            detail += f", mesh {mname} {len(obj.data.polygons) if obj.type == 'MESH' else 0} tris"
        if ok and kind in ("prop", "weapon", "vehicle", "npc", "primitive", "wmesh") and obj.type == "MESH":
            bpy.context.view_layer.update()
            bottom = min((obj.matrix_world @ Vector(c)).z for c in obj.bound_box)
            ok = abs(bottom) < 0.02
            detail += f", bottom z {bottom:.3f}"
        check(f"place {kind}", ok, detail)

    # duffel bag, gold and cash are in the catalog
    for aid in ("loot_bag", "gold_bar", "cash"):
        i, it = item_by(scene, lambda x, a=aid: x.asset_id == a)
        check(f"catalog has {aid}", it is not None)

    # ---------------- grid snap, random turn, paint sharing one mesh
    i, tree = item_by(scene, lambda x: x.kind == "nature")
    scene.loco.place_grid = 1.0
    o = place_tool.place_at(ctx, tree, Vector((3.4, 7.6, 0.0)), Vector((0, 0, 1)), rng)
    check("grid step snaps the placed position", o is not None and abs(o.location.x - 3.0) < 1e-4 and abs(o.location.y - 8.0) < 1e-4, f"{tuple(round(v, 3) for v in o.location)}")
    scene.loco.place_grid = 0.0
    scene.loco.place_random_yaw = True
    scene.loco.paint_count = 25
    scene.loco.paint_radius = 4.0
    painted = place_tool.paint_at(ctx, tree, Vector((-15.0, 15.0, 0.0)), Vector((0, 0, 1)), rng)
    meshes = {p.data.name for p in painted}
    inside = all((Vector((p.location.x, p.location.y, 0)) - Vector((-15, 15, 0))).length <= 4.0 + 1e-3 for p in painted)
    yaws = {round(p.rotation_quaternion.to_euler().z, 2) for p in painted}
    check("paint makes 25 copies in the radius", len(painted) == 25 and inside)
    check("painted copies share one mesh", len(meshes) == 1, f"{meshes}")
    check("random turn varies", len(yaws) > 20)
    scene.loco.place_random_yaw = False

    # ---------------- drop to ground
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(10, 0, 9))
    c = ctx.active_object
    c.loco.role = "BOX"
    bpy.context.view_layer.update()
    place_tool.drop_to_ground(ctx, [c])
    bpy.context.view_layer.update()
    check("drop to ground rests on what is below (the block)", abs(c.location.z - 2.5) < 1e-3, f"z {c.location.z:.3f}")

    # ---------------- align with view
    view = Matrix.LocRotScale(Vector((1, 2, 3)), Quaternion((0, 0, 1), 0.5), None)
    keymap.align_objects_to_view([c], view)
    check("align with view takes the view's place and rotation", (c.matrix_world.translation - Vector((1, 2, 3))).length < 1e-4)

    # ---------------- duplicate in place and delete
    bpy.ops.object.select_all(action="DESELECT")
    block.select_set(True)
    ctx.view_layer.objects.active = block
    g0 = block.loco.guid or "x"
    n0 = len(scene.objects)
    r = bpy.ops.loco.duplicate_in_place()
    dup = ctx.active_object
    check("Ctrl+D duplicates in place with its own GUID", r == {"FINISHED"} and len(scene.objects) == n0 + 1 and dup.loco.guid != g0 and (dup.location - block.location).length < 1e-6)
    r = bpy.ops.loco.delete_now()
    check("Delete removes without asking", r == {"FINISHED"} and len(scene.objects) == n0)

    # ---------------- layers and viewport detail
    groups = {g[0]: tools_panel.objects_in_group(scene, g[1]) for g in tools_panel.ROLE_GROUPS}
    plants = groups["Plants"]
    for o in plants:
        o.hide_set(True)
    check("layer hide hides every plant", plants and all(o.hide_get() for o in plants), f"{len(plants)} plants")
    for o in plants:
        o.hide_set(False)
    n = tools_panel.set_viewport_detail(scene, "LIGHT")
    heavy = [o for o in scene.objects if o.type == "MESH" and o.data.name.startswith(tools_panel.HEAVY_PREFIXES)]
    check("light viewport draws heavy models as boxes", n == len(heavy) and all(o.display_type == "BOUNDS" for o in heavy), f"{n} models")
    tools_panel.set_viewport_detail(scene, "FULL")

    # ---------------- debug lines
    scene.loco.show_collision = True
    scene.loco.show_spawns = True
    lines = overlay.build_lines(scene)
    check("collision lines for colliding boxes", len(lines["collision"]) >= 24 * 2, f"{len(lines['collision']) // 2} segments")
    check("spawn facing arrows", len(lines["spawn"]) >= 6, f"{len(lines['spawn']) // 2} segments")
    overlay.NAV["cells"] = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    overlay.NAV["cover"] = [{"pos": [0, 0, 0], "wall": [1, 0, 0], "height": 1.2}]
    scene.loco.show_nav = True
    lines = overlay.build_lines(scene)
    check("navmesh and cover lines from game data", len(lines["nav"]) == 8 and len(lines["cover"]) == 4)

    # ---------------- LOD chain export
    bpy.ops.mesh.primitive_uv_sphere_add(radius=1.0, location=(0, -25, 1))
    sph = ctx.active_object
    sph.name = "LodSphere"
    sph.loco.role = "INSTANCE"
    made = tools_panel.make_lod_chain(ctx, sph)
    res = exporter.export_scene(scene, str(work / "lod"))
    data = json.loads(Path(res["scene_file"]).read_text())
    arch = next((a for a in data["archetypes"] if a["id"] == exporter._archetype_key(sph)), None)
    levels = [l["level"] for l in arch["lods"]] if arch else []
    check("LOD chain exports HD, LOD, SLOD1", levels == ["HD", "LOD", "SLOD1"], f"{levels}")
    tri = [json.loads((work / "lod" / l["mesh"]).with_suffix(".json").read_text()) and (work / "lod" / l["mesh"]).stat().st_size for l in arch["lods"]] if arch else []
    check("each LOD is smaller than the one before", len(tri) == 3 and tri[0] > tri[1] > tri[2], f"{tri}")
    res2 = exporter.export_scene(scene, str(work / "lod"))
    check("second export reuses unchanged meshes, LOD chain too", res2.get("reused_meshes", 0) == res2.get("archetypes", -1), f"{res2.get('reused_meshes')} of {res2.get('archetypes')} reused")
    made[0].modifiers["LocoLODDecimate"].ratio = 0.5
    res3 = exporter.export_scene(scene, str(work / "lod"))
    check("changing a LOD's decimate re-exports that chain only", res3.get("reused_meshes", 0) == res3.get("archetypes", 0) - 1, f"{res3.get('reused_meshes')} of {res3.get('archetypes')} reused")

    # ---------------- play without a game exe: an error message, no exception
    scene.loco.game_exe = str(work / "no_such_loco_lab.exe")
    ok, msg = play.start(scene, ctx)
    check("play with a missing exe reports it", not ok and "not found" in msg, msg)
    scene.cursor.location = (2.0, -3.0, 0.5)
    sp_ = play._spawn_point(scene, ctx, "CURSOR")
    check("play spawn at the 3D cursor in game axes", sp_ is not None and abs(sp_[0] - 2.0) < 1e-4 and abs(sp_[2] - 3.0) < 1e-4 and abs(sp_[1] - 0.52) < 1e-4, f"{sp_}")
    check("play spawn MAP leaves the map's own", play._spawn_point(scene, ctx, "MAP") is None)

    # ---------------- importing over the scene empties it in place, the session stays as it was
    # (it used to reload factory settings: add-ons off, keymap and preferences gone, timers dead)
    def sentinel():
        return 60.0

    bpy.app.timers.register(sentinel, first_interval=60.0)
    keys_before = len(keymap.keymap_items())
    bpy.context.preferences.view.ui_scale = 1.25
    other = bpy.data.scenes.new("Other")
    keep_obj = bpy.data.objects.new("KeptInOther", None)
    other.collection.objects.link(keep_obj)
    bpy.context.scene.collection.objects.link(keep_obj)
    scene_before = bpy.context.scene.name
    importer.import_scene_json_to_blender(bpy.context.scene, str(ROOT / "assets/maps/blender_demo/scene.json"), clear_scene=True)
    check("import keeps timers running", bpy.app.timers.is_registered(sentinel))
    check("import keeps the Unity keymap", len(keymap.keymap_items()) == keys_before and keys_before > 0, f"{len(keymap.keymap_items())} of {keys_before}")
    check("import keeps preferences", abs(bpy.context.preferences.view.ui_scale - 1.25) < 1e-6)
    check("import keeps the scene and the add-on's data on it", bpy.context.scene.name == scene_before and hasattr(bpy.context.scene, "loco"))
    check("import leaves other scenes' objects", "KeptInOther" in other.objects and "KeptInOther" not in bpy.context.scene.objects)
    check("import replaced the scene's contents", "Car_00_sports" in bpy.context.scene.objects and "Block" not in bpy.context.scene.objects)
    bpy.app.timers.unregister(sentinel)
    bpy.context.preferences.view.ui_scale = 1.0
    bpy.data.scenes.remove(other)

    # ---------------- missing files are problems, not exceptions
    util.clear_problems()
    broken = work / "broken"
    broken.mkdir()
    (broken / "scene.json").write_text(json.dumps({
        "name": "broken", "archetypes": [{"id": "gone", "boundsMin": [-1, 0, -1], "boundsMax": [1, 2, 1], "lods": [{"level": "HD", "mesh": "meshes/gone_hd.wmesh"}], "collider": {"kind": "mesh", "mesh": "@hd"}}],
        "instances": [{"guid": "g1", "name": "Gone", "archetype": "gone", "pos": [0, 0, 0]}, {"guid": "g2", "name": "Orphan", "archetype": "nope", "pos": [1, 0, 0]}],
    }))
    st = importer.import_scene_json_to_blender(bpy.context.scene, str(broken / "scene.json"), clear_scene=True)
    probs = util.problem_lines()
    gone = bpy.context.scene.objects.get("Gone")
    check("missing mesh file: stand-in box and a problem line", gone is not None and any("mesh file missing" in p for p in probs), f"{len(probs)} problems")
    check("unknown archetype: skipped with a problem line", any("'nope'" in p for p in probs))
    res = exporter.export_scene(bpy.context.scene, str(work / "broken_out"))
    out = json.loads(Path(res["scene_file"]).read_text())
    keep = next((a for a in out["archetypes"] if a["id"] == "gone"), None)
    check("export keeps pointing at the missing mesh (nothing lost)", keep is not None and keep["lods"][0]["mesh"] == "meshes/gone_hd.wmesh")
    try:
        importer.import_scene_json_to_blender(bpy.context.scene, str(work / "nothing_here.json"))
        check("import of a missing file raises a clear error", False)
    except FileNotFoundError as exc:
        check("import of a missing file raises a clear error", "not found" in str(exc), str(exc)[:80])
    (broken / "bad.json").write_text("{ not json")
    try:
        importer.import_scene_json_to_blender(bpy.context.scene, str(broken / "bad.json"))
        check("import of broken JSON says where", False)
    except ValueError as exc:
        check("import of broken JSON says where", "line" in str(exc), str(exc)[:80])

    # ---------------- the Project area: game assets as a Blender asset library
    lib_dir = work / "asset_lib"
    if len(bpy.context.scene.loco_assets) == 0:
        assets_browser.scan_project_assets(bpy.context.scene, build_thumbs=False)
    n_items = len(bpy.context.scene.loco_assets)
    t0 = time.perf_counter()
    res = asset_library.build_library(bpy.context.scene, out_dir=lib_dir)
    built_s = time.perf_counter() - t0
    check("asset library written with every catalog entry", res.get("written") and res["assets"] == n_items and n_items > 100, f"{res.get('assets')} of {n_items}, {built_s:.2f} s")
    cats = (lib_dir / "blender_assets.cats.txt").read_text(encoding="utf-8")
    check("asset catalogs file lists the categories", all(f":{c}:" in cats for c in ("Props", "Vehicles", "Nature", "Weapons")), f"{cats.count(chr(10))} lines")
    again = asset_library.build_library(bpy.context.scene, out_dir=lib_dir)
    check("asset library not written again when nothing changed", again.get("written") is False)
    sample = bpy.context.scene.loco_assets[0]
    check("asset id survives the description", asset_library.asset_id_of(asset_library.describe(sample)) == sample.asset_id, sample.asset_id)
    check("no id in a foreign description", asset_library.asset_id_of("a chair (from somewhere)") is None)
    blend = lib_dir / asset_library.LIB_FILE
    with bpy.data.libraries.load(str(blend), assets_only=True) as (src, dst):
        names = list(src.objects)
    check("library .blend holds one asset per entry", len(names) == n_items, f"{len(names)}")
    lib_ids = {}
    with bpy.data.libraries.load(str(blend), assets_only=True) as (src, dst):
        dst.objects = names[:5]
    for o in dst.objects:
        lib_ids[o.name] = o.get("loco_asset_id")
        bpy.data.objects.remove(o)
    check("library assets carry their catalog id", all(lib_ids.values()) and len(lib_ids) == 5, f"{list(lib_ids.values())[:2]}")

    # ---------------- dropping an asset from the Project area makes the real thing
    drop_item = next(it for it in bpy.context.scene.loco_assets if it.category == "VEHICLES")
    with bpy.data.libraries.load(str(blend), assets_only=True) as (src, dst):
        dst.objects = [drop_item.label]
    dropped = dst.objects[0]
    target = bpy.data.collections.new("DropHere")
    bpy.context.scene.collection.children.link(target)
    target.objects.link(dropped)
    dropped.location = (7.0, -3.0, 0.0)
    dropped.rotation_euler = (0.0, 0.0, 0.6)
    bpy.context.view_layer.update()
    if not asset_library._pending:
        asset_library.on_depsgraph(bpy.context.scene, None)
    check("dropped asset waits for the timer (no removal in the depsgraph handler)", dropped.name in asset_library._pending and dropped.name in bpy.data.objects)
    before = set(bpy.data.objects.keys())
    asset_library.convert_pending()
    bpy.context.view_layer.update()
    made = [bpy.data.objects[n] for n in set(bpy.data.objects.keys()) - before]
    real = made[0] if made else None
    check("dropped empty is gone", not any(o.get("loco_asset_id") == drop_item.asset_id and o.type == "EMPTY" for o in bpy.context.scene.objects))
    check("dropped asset becomes the real object", real is not None and real.loco.role == "CAR_SPAWN", f"{real.name if real else None} {real.loco.role if real else ''}")
    check("dropped asset lands where it was dropped", real is not None and abs(real.location.x - 7.0) < 1e-3 and abs(real.location.y + 3.0) < 1e-3)
    check("dropped asset keeps the drop turn", real is not None and abs(real.matrix_world.to_euler().z - 0.6) < 1e-3, f"{real.matrix_world.to_euler().z if real else None:.3f}")
    check("dropped asset goes to the drop collection, selected", real is not None and real.name in target.objects and real.select_get())
    util.clear_problems()
    ghost = bpy.data.objects.new("Ghost", None)
    ghost["loco_asset_id"] = "no.such.asset"
    bpy.context.scene.collection.objects.link(ghost)
    asset_library.on_depsgraph(bpy.context.scene, None)
    asset_library.convert_pending()
    check("dropped asset missing from the catalog: problem line, empty kept", ghost.name in bpy.data.objects and ghost.get("loco_converted") and any("no.such.asset" in p for p in util.problem_lines()))
    asset_library.on_depsgraph(bpy.context.scene, None)
    check("a marked empty is not queued again", ghost.name not in asset_library._pending)
    bpy.data.objects.remove(ghost)

    # ---------------- Place / Paint tool picks the Project area's asset, else the sidebar grid's
    idx = next(i for i, it in enumerate(bpy.context.scene.loco_assets) if it.category == "PROPS")
    bpy.context.scene.loco.asset_index = idx
    picked = asset_library.picked_item(bpy.context)
    check("place tool without a Project area uses the grid pick", picked is not None and picked.asset_id == bpy.context.scene.loco_assets[idx].asset_id)
    check("place tool header names that asset", place_tool.picked_label(bpy.context) == bpy.context.scene.loco_assets[idx].label)
    bpy.context.scene.loco.asset_index = len(bpy.context.scene.loco_assets) + 5
    check("place tool with nothing picked places nothing", asset_library.picked_item(bpy.context) is None and place_tool.picked_label(bpy.context) == "")

    # ---------------- Inspector: Blender's object/scene panels hidden only in the LocoLab workspace
    patched = editor_layout._patched
    names_p = {getattr(c, "bl_idname", c.__name__) for c in patched}
    check("Blender's object and scene panels are wrapped", {"OBJECT_PT_transform", "OBJECT_PT_relations", "SCENE_PT_unit"} <= names_p, f"{len(patched)} panels")
    check("child panels go with their parent", "OBJECT_PT_delta_transform" in names_p and bpy.types.OBJECT_PT_delta_transform.is_registered)
    check("the object name row stays", "OBJECT_PT_context_object" not in names_p and not any(n.startswith("LOCO_") for n in names_p))
    from types import SimpleNamespace as NS
    tr = bpy.types.OBJECT_PT_transform
    check("hidden in the LocoLab workspace", tr.poll(NS(workspace=NS(name="LocoLab"), object=None)) is False)
    check("shown in any other workspace", tr.poll(NS(workspace=NS(name="Layout"), object=bpy.context.object)) is True)
    editor_layout.restore_blender_panels()
    check("add-on off: panels back as they were", not editor_layout._patched and bpy.types.OBJECT_PT_transform.is_registered and bpy.types.OBJECT_PT_delta_transform.is_registered
          and "poll" not in bpy.types.OBJECT_PT_transform.__dict__)
    editor_layout.hide_blender_panels()
    check("panels wrapped again", len(editor_layout._patched) == len(patched) and len(patched) > 10)
    check("layout template ships with the add-on", editor_layout.TEMPLATE.is_file())
    with bpy.data.libraries.load(str(editor_layout.TEMPLATE)) as (src, dst):
        check("layout template holds the LocoLab workspace", editor_layout.WS_NAME in list(src.workspaces), f"{list(src.workspaces)}")
    check("open after import does nothing headless", editor_layout.open_after_import(bpy.context) is None)

    # ---------------- Zone and Water fields in the Inspector go to scene.json, untouched keys stay out
    sc = bpy.context.scene
    by_id = {it.asset_id: it for it in sc.loco_assets}
    zone = assets_browser.place_asset(bpy.context, by_id["zone"])
    water = assets_browser.place_asset(bpy.context, by_id["vfx_water"])
    check("Add > Lighting / Fog Zone makes a zone with a GUID", zone is not None and zone.loco.role == "ZONE" and zone.loco.guid)
    check("zone fields show the game's defaults", abs(zone.loco.zone_fog_far - 600.0) < 1e-6 and zone.loco.zone_sky_physical and zone.loco.extra_json in ("", "{}"))
    zone.loco.zone_fog_density = 0.03
    zone.loco.zone_probe_spacing = (2.0, 1.5, 2.0)
    zone.loco.zone_sky_physical = False
    water.loco.water_chop = 2.5
    water.loco.water_current = (1.0, -0.5)
    water.loco.water_tint = (0.2, 0.3, 0.4)
    water.loco.water_drawn = False
    bpy.context.view_layer.objects.active = zone
    r = bpy.ops.loco.fit_probe_box()
    res = exporter.export_scene(sc, str(work / "fields_out"))
    out = json.loads(Path(res["scene_file"]).read_text())
    zj = next((z for z in out["zones"] if z["name"] == zone.loco.zone_name), None)
    wj = out["water"][-1] if out.get("water") else None
    check("zone fog, probe spacing and sky reach scene.json", zj is not None and abs(zj.get("fogDensity", 0) - 0.03) < 1e-6
          and zj.get("probeSpacing") == [2.0, 1.5, 2.0] and zj.get("skyPhysical") is False, str({k: zj[k] for k in ("fogDensity", "probeSpacing", "skyPhysical") if zj and k in zj}))
    check("zone keys never edited stay out (game default)", zj is not None and "fogFar" not in zj and "haze" not in zj)
    check("Fit Probe Box sets the probe box to the zone's box", r == {"FINISHED"} and zj is not None
          and all(abs(a - b) < 1e-3 for a, b in zip(zj.get("probeMin", []) + zj.get("probeMax", []), zj["min"] + zj["max"])) and len(zj.get("probeMin", [])) == 3)
    check("water chop, current, tint, drawn reach scene.json", wj is not None and abs(wj.get("chop", 0) - 2.5) < 1e-6 and wj.get("current") == [1.0, -0.5]
          and wj.get("drawn") is False and all(abs(a - b) < 1e-6 for a, b in zip(wj.get("tint", []), (0.2, 0.3, 0.4))), str(wj)[:120])
    check("water keys never edited stay out", wj is not None and "clarity" not in wj and "density" not in wj)
    water.loco.extra_json = "{ broken"
    check("broken extra JSON reads as defaults, no exception", abs(water.loco.water_clarity - 18.0) < 1e-6)
    water.loco.water_clarity = 9.0
    check("editing a field over broken extra JSON writes valid JSON", json.loads(water.loco.extra_json).get("clarity") == 9.0)
    bpy.context.view_layer.objects.active = water
    check("Fit Probe Box only for zones", bpy.ops.loco.fit_probe_box.poll() is False)
    for o in (zone, water):
        bpy.data.objects.remove(o, do_unlink=True)

    terrain_checks(work)
    brush_tip_checks(work)
    foliage_checks(work)
    thumb_checks(work)

    # ---------------- operators never raise into Blender
    r = bpy.ops.loco.import_scene("EXEC_DEFAULT", filepath=str(work / "nothing_here.json"))
    check("import operator on a missing file is CANCELLED with a problem", r == {"CANCELLED"} and any("Import" in p for p in util.problem_lines()))

    print(f"## UI {'FAILED ' + str(len(FAILS)) if FAILS else 'OK'}", flush=True)
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception:
        traceback.print_exc()
        print("## UI FAILED (exception)", flush=True)
        sys.exit(1)
