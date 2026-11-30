"""Bakes the weapon meshes in Blender from the recipes the game writes.

    blender -b --factory-startup --python tools/blender/bake_weapons.py -- <recipe dir> <out dir> [id ...]

The game keeps every weapon as code (world/Weapons.cpp): side outlines extruded across, tubes,
which piece each moves with, what it is made of, and which shapes are cut out of the ones before
them. `loco_tests weapons recipe <dir>` writes that as one JSON per model. Here each shape is
built, its own edges rounded by its chamfer, the shapes of each moving piece are joined and the
cuts taken out of them (exact booleans, in their order), the seams rounded once more, and the
normals weighted by face area so that flat faces stay flat and the rounds catch the light. Out
comes <out dir>/<id>.wmesh: per (piece, material) a list of vertices (position, normal; metres,
the weapon's frame) and triangles, with the recipe's hash so the game can tell a stale bake.

Blender works here at 100 units per metre: its merge distances and boolean epsilons are made for
things bigger than a millimetre.
"""
import json
import math
import struct
import sys
import time
from pathlib import Path

import bmesh
import bpy

S = 100.0
PIECES = 5
MATS = 10


def log(text):
    print(f"## {text}", flush=True)


def material(index):
    name = f"wmat_{index}"
    return bpy.data.materials.get(name) or bpy.data.materials.new(name)


def link(obj, collection=None):
    (collection or bpy.context.scene.collection).objects.link(obj)
    return obj


def block_mesh(shape, name):
    x, hw = shape["x"], shape["hw"]
    bm = bmesh.new()
    left = [bm.verts.new(((x + hw) * S, y * S, z * S)) for z, y in shape["outline"]]
    right = [bm.verts.new(((x - hw) * S, y * S, z * S)) for z, y in shape["outline"]]
    n = len(left)
    bm.faces.new(left)
    bm.faces.new(list(reversed(right)))
    for i in range(n):
        j = (i + 1) % n
        bm.faces.new([left[i], left[j], right[j], right[i]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    return me


def tube_mesh(shape, name):
    ax, ay = shape["axis"]
    z0, z1, r0, r1 = shape["z0"], shape["z1"], shape["r0"], shape["r1"]
    r = max(r0, r1)
    seg = int(min(72, max(24, math.ceil(2.0 * math.pi * r / 0.0012))))
    bm = bmesh.new()
    rings = []
    for z, rr in ((z0, r0), (z1, r1)):
        ring = []
        for k in range(seg):
            a = 2.0 * math.pi * k / seg
            ring.append(bm.verts.new(((ax + rr * math.cos(a)) * S, (ay + rr * math.sin(a)) * S, z * S)))
        rings.append(ring)
    bm.faces.new(rings[0])
    bm.faces.new(list(reversed(rings[1])))
    for k in range(seg):
        j = (k + 1) % seg
        bm.faces.new([rings[0][k], rings[0][j], rings[1][j], rings[1][k]])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    return me


def smooth_with_sharp(me, degrees=35.0):
    for p in me.polygons:
        p.use_smooth = True
    try:
        me.set_sharp_from_angle(angle=math.radians(degrees))
    except AttributeError:
        pass


def bake_modifiers(obj):
    """Applies the object's modifiers: its mesh becomes what they make of it."""
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
    old = obj.data
    obj.modifiers.clear()
    obj.data = me
    bpy.data.meshes.remove(old)


def bevel(obj, width, segments, degrees):
    mod = obj.modifiers.new("round", "BEVEL")
    mod.width = width
    mod.segments = segments
    mod.limit_method = "ANGLE"
    mod.angle_limit = math.radians(degrees)
    mod.profile = 0.5
    mod.use_clamp_overlap = True
    mod.harden_normals = False
    return mod


def shape_object(shape, index, model_id):
    name = f"{model_id}_{index}"
    me = block_mesh(shape, name) if shape["kind"] == "block" else tube_mesh(shape, name)
    me.materials.append(material(shape["mat"]))
    obj = link(bpy.data.objects.new(name, me))
    # Its own edges rounded by its chamfer (a little at least: no edge in metal is a knife).
    width = max(shape["chamfer"], 0.00025) * S
    if shape["kind"] == "block":
        width = min(width, shape["hw"] * S * 0.9)
    bevel(obj, width, 3 if width >= 0.08 else 2, 30.0)
    bake_modifiers(obj)
    smooth_with_sharp(obj.data)
    return obj


def boolean(base, collection, op):
    mod = base.modifiers.new(op.lower(), "BOOLEAN")
    mod.operation = op
    mod.operand_type = "COLLECTION"
    mod.collection = collection
    try:
        mod.solver = "EXACT"
    except TypeError:
        pass
    for attr, value in (("material_mode", "TRANSFER"), ("use_hole_tolerant", True), ("use_self", False)):
        if hasattr(mod, attr):
            setattr(mod, attr, value)


def build_piece(model_id, piece, shapes):
    """The shapes of one moving piece joined, the cuts taken out, in the recipe's order."""
    objs = [(shape_object(s, i, model_id), s["cut"]) for i, s in shapes]
    first = next((k for k, (_, cut) in enumerate(objs) if not cut), None)
    if first is None:
        return None
    base = objs[first][0]
    groups = []
    for obj, cut in objs[first + 1 :]:
        op = "DIFFERENCE" if cut else "UNION"
        if not groups or groups[-1][0] != op:
            coll = bpy.data.collections.new(f"{model_id}_p{piece}_g{len(groups)}")
            bpy.context.scene.collection.children.link(coll)
            groups.append((op, coll))
        bpy.context.scene.collection.objects.unlink(obj)
        groups[-1][1].objects.link(obj)
    for op, coll in groups:
        boolean(base, coll, op)
    bake_modifiers(base)
    for op, coll in groups:
        coll.hide_viewport = True
        coll.hide_render = True
    if len(base.data.polygons) == 0:
        return None
    # The seams where shapes meet and the rims of the cuts: rounded a little too.
    smooth_with_sharp(base.data)
    bevel(base, 0.025, 2, 40.0)
    bake_modifiers(base)
    smooth_with_sharp(base.data, 32.0)
    wn = base.modifiers.new("weighted", "WEIGHTED_NORMAL")
    wn.mode = "FACE_AREA"
    wn.weight = 50
    wn.keep_sharp = True
    bake_modifiers(base)
    return base


def export_piece(obj, piece):
    """[(piece, mat, vertices, indices)] from the baked object: metres, the weapon's frame."""
    me = obj.data
    me.calc_loop_triangles()
    normals = [n.vector.copy() for n in me.corner_normals]
    mat_of = []
    for m in me.materials:
        try:
            mat_of.append(int(m.name.split("_")[1].split(".")[0]))
        except (AttributeError, IndexError, ValueError):
            mat_of.append(0)
    chunks = {}
    for tri in me.loop_triangles:
        if tri.area < 1e-6:  # slivers left by the rounding and the cuts (cm^2, 0.0001 mm^2): nothing to see
            continue
        mat = mat_of[tri.material_index] if tri.material_index < len(mat_of) else 0
        verts, index, keys = chunks.setdefault(mat, ([], [], {}))
        corner = []
        for loop in tri.loops:
            v = me.loops[loop].vertex_index
            n = normals[loop]
            key = (v, round(n.x, 4), round(n.y, 4), round(n.z, 4))
            if key not in keys:
                keys[key] = len(verts)
                co = me.vertices[v].co
                verts.append((co.x / S, co.y / S, co.z / S, n.x, n.y, n.z))
            corner.append(keys[key])
        index.extend(corner)
    return [(piece, mat, verts, index) for mat, (verts, index, _) in sorted(chunks.items())]


def bake(recipe_path, out_dir):
    recipe = json.loads(Path(recipe_path).read_text())
    model_id = recipe["id"]
    started = time.time()
    by_piece = {}
    for i, s in enumerate(recipe["shapes"]):
        by_piece.setdefault(s["piece"], []).append((i, s))
    chunks = []
    for piece in sorted(by_piece):
        obj = build_piece(model_id, piece, by_piece[piece])
        if obj is None:
            log(f"{model_id}: piece {piece} came out empty")
            continue
        got = export_piece(obj, piece)
        tris = sum(len(c[3]) // 3 for c in got)
        log(f"{model_id}: piece {piece}: {len(by_piece[piece])} shapes -> {tris} triangles in {len(got)} materials")
        chunks.extend(got)
    out = Path(out_dir) / f"{model_id}.wmesh"
    with open(out, "wb") as f:
        f.write(b"WMSH")
        f.write(struct.pack("<III", 1, recipe["hash"], len(chunks)))
        for piece, mat, verts, index in chunks:
            f.write(struct.pack("<BBHII", piece, mat, 0, len(verts), len(index)))
            f.write(struct.pack(f"<{len(verts) * 6}f", *[c for v in verts for c in v]))
            f.write(struct.pack(f"<{len(index)}I", *index))
    log(f"{model_id}: {sum(len(c[3]) // 3 for c in chunks)} triangles -> {out} ({time.time() - started:.1f} s)")


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    if len(args) < 2:
        log("usage: blender -b --factory-startup --python bake_weapons.py -- <recipe dir> <out dir> [id ...]")
        sys.exit(1)
    src, out = Path(args[0]), Path(args[1])
    only = set(args[2:])
    out.mkdir(parents=True, exist_ok=True)
    for path in sorted(src.glob("*.json")):
        if only and path.stem not in only:
            continue
        bpy.ops.wm.read_factory_settings(use_empty=True)
        bake(path, out)


main()
