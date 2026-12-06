"""Bakes the props drawn from a model file (the loot bag...) into the meshes the game draws.

    blender -b --factory-startup --python tools/blender/bake_props.py -- <recipes.json> <model dir> <out dir> [id ...]

assets/props/recipes.json names, for each prop model, the file under <model dir> it is drawn from and
how it sits in the prop's frame. Each is written as:

  <out dir>/<id>.wmesh   its triangles per (piece, material) in the weapons' format
                         (src/world/WeaponBake.h): position, normal, uv; metres, the prop's frame.
                         Piece 0 is its body; piece 1 its strap: the shells of the model that reach
                         past the recipe's `strapBeyond` [y, z] (a bag's sling, shaped for a body
                         that is not the game's: the game draws its own over the shoulder)
  <out dir>/<id>.json    its materials (colour, metal, roughness and the texture files)
  <out dir>/<id>/*.png   the textures as they come, at most 1024 pixels a side

Blender reads the model files with +Z up. The prop's frame has +y up and +z toward whoever wears
it: a point (X, Y, Z) of a file whose wearer side is -Y is (X, Z, -Y), then moved by the recipe's
`offset` (metres, the prop's frame) so that the prop's box (Props.cpp) sits round the body of it.
"""
import json
import struct
import sys
import time
from pathlib import Path

import bpy
import numpy as np

MAX_TEXTURE = 1024


def log(text):
    print(f"## {text}", flush=True)


def principled(mat):
    if not mat or not mat.node_tree:
        return None
    return next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)


def linked_image(socket):
    if socket is None or not socket.links:
        return None
    node = socket.links[0].from_node
    if node.type == "NORMAL_MAP":
        return linked_image(node.inputs.get("Color"))
    if node.type == "TEX_IMAGE":
        return node.image
    return None


def save_image(image, out_dir, model_id, name, colour):
    """Writes the image as <out>/<id>/<name>.png (scaled down past MAX_TEXTURE); returns that path from <out>."""
    if image is None or image.size[0] == 0 or image.size[1] == 0:
        return ""
    w, h = image.size
    copy = image.copy()
    scale = min(1.0, MAX_TEXTURE / max(w, h))
    if scale < 1.0:
        copy.scale(max(1, int(round(w * scale))), max(1, int(round(h * scale))))
    w, h = copy.size
    data = np.empty(w * h * 4, dtype=np.float32)
    copy.pixels.foreach_get(data)
    bpy.data.images.remove(copy)
    folder = Path(out_dir) / model_id
    folder.mkdir(parents=True, exist_ok=True)
    img = bpy.data.images.new(name, w, h, alpha=True)
    img.colorspace_settings.name = "Non-Color"  # the bytes as they came (an sRGB map stays sRGB)
    img.pixels.foreach_set(np.clip(data, 0.0, 1.0).astype(np.float32))
    img.filepath_raw = str(folder / f"{name}.png")
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)
    return f"{model_id}/{name}.png"


def material_of(mat, index, out_dir, model_id, recipe):
    entry = {"name": mat.name if mat else f"material_{index}", "albedo": "", "normal": "", "arm": "", "cutoff": 0.0,
             "color": [0.05, 0.05, 0.05, 1.0], "metallic": recipe.get("metallic", 0.0), "roughness": recipe.get("roughness", 0.8)}
    bsdf = principled(mat)
    if bsdf is None:
        return entry
    entry["albedo"] = save_image(linked_image(bsdf.inputs.get("Base Color")), out_dir, model_id, f"{index}_albedo", True)
    if entry["albedo"]:
        entry["color"] = [1.0, 1.0, 1.0, 1.0]
    entry["normal"] = save_image(linked_image(bsdf.inputs.get("Normal")), out_dir, model_id, f"{index}_normal", False)
    return entry


def bake(recipe, model_dir, out_dir):
    model_id = recipe["id"]
    started = time.time()
    source = Path(model_dir) / recipe["source"]
    if not source.exists():
        log(f"FAIL {model_id}: no model file {source}")
        return False
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.fbx(filepath=str(source))
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    if not meshes:
        log(f"FAIL {model_id}: no mesh in {source.name}")
        return False
    offset = recipe.get("offset", [0.0, 0.0, 0.0])

    def game(v):
        return (float(v[0]) + offset[0], float(v[2]) + offset[1], -float(v[1]) + offset[2])

    def turn(v):
        return (float(v[0]), float(v[2]), -float(v[1]))

    beyond = recipe.get("strapBeyond")
    materials, mat_index = [], {}
    chunks = {}  # (piece, material) -> (vertices, indices, keys)
    lo, hi = [1e9] * 3, [-1e9] * 3
    for obj in meshes:
        me = obj.data
        me.calc_loop_triangles()
        normals = [n.vector.copy() for n in me.corner_normals]
        uv = me.uv_layers.active.data if me.uv_layers.active else None
        world = obj.matrix_world
        rot = world.to_3x3().inverted().transposed()
        for slot, m in enumerate(me.materials):
            key = m.name if m else f"{obj.name}_{slot}"
            if key not in mat_index:
                mat_index[key] = len(materials)
                materials.append(material_of(m, len(materials), out_dir, model_id, recipe))
        if not me.materials:
            mat_index.setdefault(f"{obj.name}_0", len(materials))
            if len(materials) <= mat_index[f"{obj.name}_0"]:
                materials.append(material_of(None, len(materials), out_dir, model_id, recipe))
        # The shells (vertices joined by edges) and how far up and toward the wearer each reaches.
        parent = list(range(len(me.vertices)))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        for e in me.edges:
            a, b = find(e.vertices[0]), find(e.vertices[1])
            if a != b:
                parent[a] = b
        reach = {}
        for v in me.vertices:
            g = game(world @ v.co)
            r = reach.setdefault(find(v.index), [-1e9, -1e9])
            r[0], r[1] = max(r[0], g[1]), max(r[1], g[2])
        for tri in me.loop_triangles:
            mslot = me.materials[tri.material_index] if tri.material_index < len(me.materials) else None
            mat = mat_index.get(mslot.name if mslot else f"{obj.name}_{tri.material_index}", 0)
            r = reach[find(me.loops[tri.loops[0]].vertex_index)]
            piece = 1 if beyond and (r[0] > beyond[0] or r[1] > beyond[1]) else 0
            verts, index, keys = chunks.setdefault((piece, mat), ([], [], {}))
            for loop in tri.loops:
                vi = me.loops[loop].vertex_index
                p = game(world @ me.vertices[vi].co)
                n = turn((rot @ normals[loop]).normalized())
                t = (uv[loop].uv[0], uv[loop].uv[1]) if uv else (0.0, 0.0)
                k = (id(obj), vi, round(n[0], 4), round(n[1], 4), round(n[2], 4), round(t[0], 5), round(t[1], 5))
                if k not in keys:
                    keys[k] = len(verts)
                    verts.append((*p, *n, t[0], t[1]))
                    if piece == 0:
                        for i in range(3):
                            lo[i], hi[i] = min(lo[i], p[i]), max(hi[i], p[i])
                index.append(keys[k])

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ordered = sorted(chunks.items())
    with open(out / f"{model_id}.wmesh", "wb") as f:
        f.write(b"WMSH")
        f.write(struct.pack("<III", 2, 0, len(ordered)))
        for (piece, mat), (verts, index, _) in ordered:
            f.write(struct.pack("<BBHII", piece, mat, 0, len(verts), len(index)))
            f.write(struct.pack(f"<{len(verts) * 8}f", *[c for v in verts for c in v]))
            f.write(struct.pack(f"<{len(index)}I", *index))
    meta = {"id": model_id, "source": recipe["source"], "credit": recipe.get("credit", ""), "materials": materials, "bones": {}}
    (out / f"{model_id}.json").write_text(json.dumps(meta, indent=1))
    body = sum(len(c[1]) // 3 for (pc, _), c in chunks.items() if pc == 0)
    strap = sum(len(c[1]) // 3 for (pc, _), c in chunks.items() if pc == 1)
    log(f"{model_id}: {body} triangles of body, {strap} of strap, {len(materials)} materials from {recipe['source']}  body "
        f"x {lo[0]:+.3f}..{hi[0]:+.3f}  y {lo[1]:+.3f}..{hi[1]:+.3f}  z {lo[2]:+.3f}..{hi[2]:+.3f} ({time.time() - started:.1f} s)")
    return True


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    if len(args) < 3:
        log("usage: blender -b --factory-startup --python bake_props.py -- <recipes.json> <model dir> <out dir> [id ...]")
        sys.exit(1)
    recipes, models, out = Path(args[0]), Path(args[1]), Path(args[2])
    only = set(args[3:])
    failed = 0
    for recipe in json.loads(recipes.read_text())["props"]:
        if only and recipe["id"] not in only:
            continue
        failed += 0 if bake(recipe, models, out) else 1
    sys.exit(3 if failed else 0)


main()
