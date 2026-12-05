"""Bakes the weapon models (rigged FBX files) into the meshes and points the game reads.

    blender -b --factory-startup --python tools/blender/bake_weapons.py -- <recipe dir> <model dir> <out dir> [id ...]

`loco_tests weapons recipe <recipe dir>` writes one JSON per weapon: which file under <model dir>
it is drawn from and which bone moves which piece. Here each file is imported and written as:

  <out dir>/<id>.wmesh   per (piece, material): vertices (position, normal, uv; metres, the game's
                         weapon frame) and triangles, with the recipe's hash (a bake made for
                         another recipe is stale)
  <out dir>/<id>.json    the bones (where each is and its axes, in the same frame) and the materials
                         (colour, metal, roughness and the texture files)
  <out dir>/<id>/*.png   the textures, at most 1024 pixels a side

The model files have +X out of the muzzle, +Y to the weapon's left and +Z up; the game's weapon frame
has +x to the left, +y up and +z out of the muzzle: (x, y, z) = (Y, Z, X), a turn, so the triangles
keep their winding. Each triangle goes with the piece of the bone that weighs most on its corners.

The colour maps come light grey, to be tinted, their alpha marking the furniture (grip panels,
stock) off the metal. They are written tinted (the recipe's `metal` and `furniture` colours, by the
alpha), with an AO / roughness / metal map made from the same alpha. A map with see-through pixels
is a decal over the rest: written as it is, drawn cut at half alpha.
"""
import json
import struct
import sys
import time
from pathlib import Path

import bpy
import numpy as np

PIECES = {"body": 0, "slide": 1, "charger": 2, "magazine": 3, "trigger": 4}
# Bones whose vertices move as a piece, unless the recipe says otherwise.
DEFAULT_PIECES = {"bolt_slide": "slide", "breech": "slide", "trigger": "trigger", "trigger_alt": "trigger", "socket_magazine": "magazine"}
MAX_TEXTURE = 1024
METAL = (0.30, 0.30, 0.31)      # what the light maps are multiplied by (sRGB): blued or black steel
FURNITURE = (0.27, 0.27, 0.27)  # and where the alpha marks furniture: black polymer
PLAIN = [0.045, 0.046, 0.048, 1.0]  # a material that came without a map: dark steel (linear)


def log(text):
    print(f"## {text}", flush=True)


def game(v):
    """A point or direction of the model file in the game's weapon frame."""
    return (float(v[1]), float(v[2]), float(v[0]))


def rounded(v, digits=6):
    return [round(c, digits) for c in v]


def principled(mat):
    if not mat or not mat.node_tree:
        return None
    return next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)


def linked_image(socket):
    """The image that feeds a socket, through a normal map node if there is one."""
    if socket is None or not socket.links:
        return None
    node = socket.links[0].from_node
    if node.type == "NORMAL_MAP":
        return linked_image(node.inputs.get("Color"))
    if node.type == "TEX_IMAGE":
        return node.image
    return None


def pixels(image):
    """The image's pixels as stored (rows bottom up, RGBA 0..1), scaled down to MAX_TEXTURE."""
    if image is None or image.size[0] == 0 or image.size[1] == 0:
        return None
    w, h = image.size
    copy = image.copy()
    scale = min(1.0, MAX_TEXTURE / max(w, h))
    if scale < 1.0:
        copy.scale(max(1, int(round(w * scale))), max(1, int(round(h * scale))))
    w, h = copy.size
    data = np.empty(w * h * 4, dtype=np.float32)
    copy.pixels.foreach_get(data)
    bpy.data.images.remove(copy)
    return data.reshape(h, w, 4)


def write_png(data, out_dir, model_id, name):
    """Writes RGBA pixels (rows bottom up) as <out>/<id>/<name>.png; returns that path from <out>."""
    folder = Path(out_dir) / model_id
    folder.mkdir(parents=True, exist_ok=True)
    h, w = data.shape[:2]
    img = bpy.data.images.new(name, w, h, alpha=True)
    img.colorspace_settings.name = "Non-Color"
    img.pixels.foreach_set(np.clip(data, 0.0, 1.0).astype(np.float32).ravel())
    img.filepath_raw = str(folder / f"{name}.png")
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)
    return f"{model_id}/{name}.png"


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def material_of(mat, index, out_dir, model_id, tints):
    entry = {"name": mat.name if mat else f"material_{index}", "albedo": "", "normal": "", "arm": "", "cutoff": 0.0, "color": PLAIN, "metallic": 0.6, "roughness": 0.45}
    bsdf = principled(mat)
    if bsdf is None:
        return entry
    colour = pixels(linked_image(bsdf.inputs.get("Base Color")))
    if colour is not None:
        alpha = colour[..., 3]
        if alpha.min() < 0.05:
            # A decal: as it is, cut where it is see-through.
            entry["cutoff"] = 0.5
            entry["metallic"], entry["roughness"] = 0.3, 0.55
        else:
            furniture = smoothstep(0.28, 0.48, alpha)[..., None]
            metal = 1.0 - furniture
            # Worn edges (the lightest lines of the map) are bare, smoother metal.
            worn = smoothstep(0.82, 0.95, colour[..., :3].mean(axis=2))
            colour[..., :3] *= np.asarray(tints["metal"], np.float32) * metal + np.asarray(tints["furniture"], np.float32) * furniture
            arm = np.ones_like(colour)
            arm[..., 1] = 0.48 * metal[..., 0] + 0.78 * furniture[..., 0] - 0.18 * worn * metal[..., 0]
            arm[..., 2] = 0.85 * metal[..., 0]
            entry["arm"] = write_png(arm, out_dir, model_id, f"{index}_arm")
            colour[..., 3] = 1.0
            entry["metallic"], entry["roughness"] = 1.0, 1.0  # the map holds both
        entry["albedo"] = write_png(colour, out_dir, model_id, f"{index}_albedo")
        entry["color"] = [1.0, 1.0, 1.0, 1.0]
    normal = pixels(linked_image(bsdf.inputs.get("Normal")))
    if normal is not None:
        normal[..., 3] = 1.0
        entry["normal"] = write_png(normal, out_dir, model_id, f"{index}_normal")
    return entry


def bones_of(arm):
    out = {}
    for b in arm.data.bones:
        m = arm.matrix_world @ b.matrix_local
        out[b.name] = {
            "pos": rounded(game(m.translation)),
            "x": rounded(game(m.col[0][:3])),
            "y": rounded(game(m.col[1][:3])),
            "z": rounded(game(m.col[2][:3])),
            "parent": b.parent.name if b.parent else "",
        }
    return out


def bake(recipe, model_dir, out_dir):
    model_id = recipe["id"]
    started = time.time()
    source = Path(model_dir) / recipe["source"]
    if not source.exists():
        log(f"FAIL {model_id}: no model file {source}")
        return False
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.fbx(filepath=str(source))
    arms = [o for o in bpy.data.objects if o.type == "ARMATURE"]
    meshes = [o for o in bpy.data.objects if o.type == "MESH"]
    if len(arms) != 1 or not meshes:
        log(f"FAIL {model_id}: {len(arms)} armatures, {len(meshes)} meshes in {source.name}")
        return False
    arm = arms[0]
    piece_of = dict(DEFAULT_PIECES)
    piece_of.update(recipe.get("pieces", {}))
    tints = {"metal": recipe.get("metal", METAL), "furniture": recipe.get("furniture", FURNITURE)}

    materials, mat_index = [], {}
    chunks = {}  # (piece, material) -> (vertices, indices, keys)
    piece_boxes = {}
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
                materials.append(material_of(m, len(materials), out_dir, model_id, tints))
        names = [g.name for g in obj.vertex_groups]
        vertex_piece = []
        for v in me.vertices:
            if v.groups:
                g = max(v.groups, key=lambda g: g.weight)
                vertex_piece.append(PIECES[piece_of.get(names[g.group], "body")])
            else:
                vertex_piece.append(0)
        for tri in me.loop_triangles:
            corners = [me.loops[l].vertex_index for l in tri.loops]
            votes = [vertex_piece[c] for c in corners]
            piece = max(set(votes), key=votes.count)
            mslot = me.materials[tri.material_index] if tri.material_index < len(me.materials) else None
            mat = mat_index.get(mslot.name if mslot else f"{obj.name}_{tri.material_index}", 0)
            verts, index, keys = chunks.setdefault((piece, mat), ([], [], {}))
            for loop in tri.loops:
                vi = me.loops[loop].vertex_index
                p = game(world @ me.vertices[vi].co)
                n = (rot @ normals[loop]).normalized()
                n = game(n)
                t = (uv[loop].uv[0], uv[loop].uv[1]) if uv else (0.0, 0.0)
                k = (vi, round(n[0], 4), round(n[1], 4), round(n[2], 4), round(t[0], 5), round(t[1], 5))
                if k not in keys:
                    keys[k] = len(verts)
                    verts.append((*p, *n, t[0], t[1]))
                    lo, hi = piece_boxes.setdefault(piece, ([1e9] * 3, [-1e9] * 3))
                    for i in range(3):
                        lo[i], hi[i] = min(lo[i], p[i]), max(hi[i], p[i])
                index.append(keys[k])

    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ordered = sorted(chunks.items())
    with open(out / f"{model_id}.wmesh", "wb") as f:
        f.write(b"WMSH")
        f.write(struct.pack("<III", 2, recipe["hash"], len(ordered)))
        for (piece, mat), (verts, index, _) in ordered:
            f.write(struct.pack("<BBHII", piece, mat, 0, len(verts), len(index)))
            f.write(struct.pack(f"<{len(verts) * 8}f", *[c for v in verts for c in v]))
            f.write(struct.pack(f"<{len(index)}I", *index))
    meta = {"id": model_id, "hash": recipe["hash"], "source": recipe["source"], "materials": materials, "bones": bones_of(arm)}
    (out / f"{model_id}.json").write_text(json.dumps(meta, indent=1))
    names = {v: k for k, v in PIECES.items()}
    for piece, (lo, hi) in sorted(piece_boxes.items()):
        tris = sum(len(c[1]) // 3 for (p, _), c in chunks.items() if p == piece)
        log(f"{model_id}: {names[piece]:8s} {tris:6d} triangles  x {lo[0]:+.3f}..{hi[0]:+.3f}  y {lo[1]:+.3f}..{hi[1]:+.3f}  z {lo[2]:+.3f}..{hi[2]:+.3f}")
    total = sum(len(c[1]) // 3 for c in chunks.values())
    log(f"{model_id}: {total} triangles, {len(materials)} materials from {recipe['source']} ({time.time() - started:.1f} s)")
    return True


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    if len(args) < 3:
        log("usage: blender -b --factory-startup --python bake_weapons.py -- <recipe dir> <model dir> <out dir> [id ...]")
        sys.exit(1)
    recipes, models, out = Path(args[0]), Path(args[1]), Path(args[2])
    only = set(args[3:])
    failed = 0
    for path in sorted(recipes.glob("*.json")):
        if only and path.stem not in only:
            continue
        failed += 0 if bake(json.loads(path.read_text()), models, out) else 1
    sys.exit(3 if failed else 0)


main()
