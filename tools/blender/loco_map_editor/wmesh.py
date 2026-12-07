"""Binary .wmesh v2 + sidecar .json material/texture writer for LocoLab.

Matches src/world/WeaponBake.cpp and src/world/SceneFormat.cpp byte-for-byte:
  Header: "WMSH" | uint32 version=2 | uint32 hash=0 | uint32 chunkCount
  Chunk:  uint8 piece=0 | uint8 matIdx | uint16 pad=0 | uint32 nv | uint32 ni
          float[nv * 8] (px, py, pz, nx, ny, nz, u, v)
          uint32[ni]
"""

import json
import re
import struct
from pathlib import Path

import bpy
import bmesh
import numpy as np

from .coords import dir_to_game, pos_to_blender, pos_to_game


def sanitize_id(name: str) -> str:
    clean = re.sub(r"[^A-Za-z0-9_\-]+", "_", name.strip())
    return clean.strip("_") or "mesh"


def _principled(mat):
    if not mat or not mat.node_tree:
        return None
    return next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)


def _linked_image(socket):
    if socket is None or not socket.links:
        return None
    node = socket.links[0].from_node
    if node.type == "NORMAL_MAP":
        return _linked_image(node.inputs.get("Color"))
    if node.type == "TEX_IMAGE":
        return node.image
    return None


def _save_image(image, tex_dir: Path, prefix: str, max_size: int) -> str:
    if image is None or image.size[0] == 0 or image.size[1] == 0:
        return ""
    w, h = image.size
    copy = image.copy()
    scale = min(1.0, max_size / max(w, h))
    if scale < 1.0:
        copy.scale(max(1, int(round(w * scale))), max(1, int(round(h * scale))))
    w, h = copy.size
    data = np.empty(w * h * 4, dtype=np.float32)
    copy.pixels.foreach_get(data)
    bpy.data.images.remove(copy)

    tex_dir.mkdir(parents=True, exist_ok=True)
    out_file = tex_dir / f"{prefix}.png"
    img = bpy.data.images.new(prefix, w, h, alpha=True)
    img.colorspace_settings.name = "Non-Color"
    img.pixels.foreach_set(np.clip(data, 0.0, 1.0).astype(np.float32))
    img.filepath_raw = str(out_file)
    img.file_format = "PNG"
    img.save()
    bpy.data.images.remove(img)
    return f"textures/{out_file.name}"


def _extract_material(mat, index: int, meshes_dir: Path, mesh_id: str, export_textures: bool, max_tex: int) -> dict:
    entry = {
        "name": mat.name if mat else f"material_{index}",
        "albedo": "",
        "normal": "",
        "arm": "",
        "cutoff": 0.0,
        "color": [0.65, 0.65, 0.65, 1.0],
        "metallic": 0.0,
        "roughness": 0.65,
    }
    bsdf = _principled(mat)
    if bsdf is None:
        if mat and hasattr(mat, "diffuse_color"):
            c = mat.diffuse_color
            entry["color"] = [float(c[0]), float(c[1]), float(c[2]), float(c[3]) if len(c) > 3 else 1.0]
        return entry

    base_sock = bsdf.inputs.get("Base Color")
    if base_sock is not None:
        img = _linked_image(base_sock) if export_textures else None
        if img:
            entry["albedo"] = _save_image(img, meshes_dir / "textures", f"{mesh_id}_{index}_albedo", max_tex)
            entry["color"] = [1.0, 1.0, 1.0, 1.0]
        else:
            c = base_sock.default_value
            entry["color"] = [float(c[0]), float(c[1]), float(c[2]), float(c[3])]

    if export_textures:
        norm_img = _linked_image(bsdf.inputs.get("Normal"))
        if norm_img:
            entry["normal"] = _save_image(norm_img, meshes_dir / "textures", f"{mesh_id}_{index}_normal", max_tex)

    metal_sock = bsdf.inputs.get("Metallic")
    if metal_sock is not None:
        entry["metallic"] = float(metal_sock.default_value)
    rough_sock = bsdf.inputs.get("Roughness")
    if rough_sock is not None:
        entry["roughness"] = float(rough_sock.default_value)
    alpha_sock = bsdf.inputs.get("Alpha")
    if alpha_sock is not None and float(alpha_sock.default_value) < 0.99:
        entry["cutoff"] = 0.5

    return entry


def export_object_wmesh(obj, out_wmesh: Path, export_textures: bool = True, max_tex: int = 1024):
    """Exports a Blender MESH object in its local space (converted to LocoLab Y-up) to .wmesh + .json.

    Returns (bounds_min, bounds_max, triangle_count).
    """
    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = obj.evaluated_get(depsgraph)
    mesh = eval_obj.to_mesh()
    if mesh is None:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0

    try:
        mesh.calc_loop_triangles()
        normals = [n.vector.copy() for n in mesh.corner_normals]
        uv_layer = mesh.uv_layers.active.data if mesh.uv_layers.active else None

        mesh_id = sanitize_id(out_wmesh.stem)
        meshes_dir = out_wmesh.parent
        meshes_dir.mkdir(parents=True, exist_ok=True)

        materials = []
        mat_map = {}
        for slot_idx, mat in enumerate(mesh.materials):
            key = mat.name if mat else f"slot_{slot_idx}"
            if key not in mat_map:
                mat_map[key] = len(materials)
                materials.append(_extract_material(mat, len(materials), meshes_dir, mesh_id, export_textures, max_tex))
        if not materials:
            materials.append(_extract_material(None, 0, meshes_dir, mesh_id, False, max_tex))

        chunks = {}  # mat_idx -> (verts, indices, dedup_map)
        lo = [1e30, 1e30, 1e30]
        hi = [-1e30, -1e30, -1e30]

        for tri in mesh.loop_triangles:
            mslot = mesh.materials[tri.material_index] if tri.material_index < len(mesh.materials) else None
            mkey = mslot.name if mslot else f"slot_{tri.material_index}"
            midx = mat_map.get(mkey, 0)
            verts, indices, keys = chunks.setdefault(midx, ([], [], {}))
            for loop_idx in tri.loops:
                vi = mesh.loops[loop_idx].vertex_index
                p = pos_to_game(mesh.vertices[vi].co)
                n = dir_to_game(normals[loop_idx])
                uv = (float(uv_layer[loop_idx].uv[0]), float(uv_layer[loop_idx].uv[1])) if uv_layer else (0.0, 0.0)
                k = (vi, round(n[0], 4), round(n[1], 4), round(n[2], 4), round(uv[0], 5), round(uv[1], 5))
                if k not in keys:
                    keys[k] = len(verts)
                    verts.append((*p, *n, uv[0], uv[1]))
                    for axis in range(3):
                        lo[axis] = min(lo[axis], p[axis])
                        hi[axis] = max(hi[axis], p[axis])
                indices.append(keys[k])

        if not chunks:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0

        ordered = sorted(chunks.items())
        with open(out_wmesh, "wb") as f:
            f.write(b"WMSH")
            f.write(struct.pack("<III", 2, 0, len(ordered)))
            for midx, (verts, indices, _) in ordered:
                f.write(struct.pack("<BBHII", 0, midx, 0, len(verts), len(indices)))
                f.write(struct.pack(f"<{len(verts) * 8}f", *[c for v in verts for c in v]))
                f.write(struct.pack(f"<{len(indices)}I", *indices))

        meta = {
            "id": mesh_id,
            "source": obj.library.filepath if obj.library else (bpy.data.filepath or obj.name),
            "materials": materials,
            "bones": {},
        }
        out_meta = out_wmesh.with_suffix(".json")
        out_meta.write_text(json.dumps(meta, indent=2), encoding="utf-8")

        tri_count = sum(len(indices) // 3 for _, (_, indices, _) in ordered)
        return lo, hi, tri_count
    finally:
        eval_obj.to_mesh_clear()


def _build_material_from_meta(mat_entry: dict, base_dir: Path, prefix: str):
    name = f"{prefix}_{mat_entry.get('name', 'mat')}"
    existing = bpy.data.materials.get(name)
    if existing is not None:
        return existing
    mat = bpy.data.materials.new(name=name)
    col = mat_entry.get("color", [0.65, 0.65, 0.65, 1.0])
    if len(col) == 3:
        col = [col[0], col[1], col[2], 1.0]
    mat.diffuse_color = (float(col[0]), float(col[1]), float(col[2]), float(col[3]))
    if mat.node_tree:
        bsdf = _principled(mat)
        if bsdf is not None:
            if "Base Color" in bsdf.inputs:
                bsdf.inputs["Base Color"].default_value = tuple(float(c) for c in col[:4])
            if "Metallic" in bsdf.inputs:
                bsdf.inputs["Metallic"].default_value = float(mat_entry.get("metallic", 0.0))
            if "Roughness" in bsdf.inputs:
                bsdf.inputs["Roughness"].default_value = float(mat_entry.get("roughness", 0.65))
            albedo_rel = mat_entry.get("albedo", "")
            if albedo_rel:
                tex_path = (base_dir / albedo_rel)
                if not tex_path.is_file():
                    tex_path = base_dir / Path(albedo_rel).name
                if tex_path.is_file():
                    try:
                        img = bpy.data.images.load(str(tex_path), check_existing=True)
                        tex_node = mat.node_tree.nodes.new("ShaderNodeTexImage")
                        tex_node.image = img
                        mat.node_tree.links.new(tex_node.outputs["Color"], bsdf.inputs["Base Color"])
                    except Exception:
                        pass
            norm_rel = mat_entry.get("normal", "")
            if norm_rel and "Normal" in bsdf.inputs:
                norm_path = base_dir / norm_rel
                if not norm_path.is_file():
                    norm_path = base_dir / Path(norm_rel).name
                if norm_path.is_file():
                    try:
                        nimg = bpy.data.images.load(str(norm_path), check_existing=True)
                        nimg.colorspace_settings.name = "Non-Color"
                        ntex = mat.node_tree.nodes.new("ShaderNodeTexImage")
                        ntex.image = nimg
                        nmap = mat.node_tree.nodes.new("ShaderNodeNormalMap")
                        mat.node_tree.links.new(ntex.outputs["Color"], nmap.inputs["Color"])
                        mat.node_tree.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
                    except Exception:
                        pass
    return mat


def import_wmesh_object(wmesh_path: Path, name: str = "", location=(0.0, 0.0, 0.0), collection=None):
    """Reads a binary .wmesh v2 (+ optional sidecar .json) and returns a new Blender MESH Object."""
    wmesh_path = Path(wmesh_path)
    raw = wmesh_path.read_bytes()
    if len(raw) < 16 or raw[:4] != b"WMSH":
        raise ValueError(f"Invalid wmesh header: {wmesh_path}")
    version, _hash, chunk_count = struct.unpack_from("<III", raw, 4)
    if version != 2:
        raise ValueError(f"Unsupported wmesh version {version}: {wmesh_path}")

    meta_path = wmesh_path.with_suffix(".json")
    meta = {}
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:
            meta = {}

    mesh_name = name or sanitize_id(wmesh_path.stem)
    materials_meta = meta.get("materials", [])

    offset = 16
    bm = bmesh.new()
    uv_layer = bm.loops.layers.uv.new("UVMap")
    used_mats = []
    mat_idx_map = {}

    for _ in range(chunk_count):
        if offset + 12 > len(raw):
            break
        _piece, mat_idx, _pad, nv, ni = struct.unpack_from("<BBHII", raw, offset)
        offset += 12
        vbytes = nv * 8 * 4
        ibytes = ni * 4
        if offset + vbytes + ibytes > len(raw):
            break
        vfloats = struct.unpack_from(f"<{nv * 8}f", raw, offset)
        offset += vbytes
        indices = struct.unpack_from(f"<{ni}I", raw, offset)
        offset += ibytes

        if mat_idx not in mat_idx_map:
            mat_idx_map[mat_idx] = len(used_mats)
            entry = materials_meta[mat_idx] if mat_idx < len(materials_meta) else {}
            used_mats.append(_build_material_from_meta(entry, wmesh_path.parent, mesh_name))
        local_slot = mat_idx_map[mat_idx]

        bm_verts = []
        uvs = []
        for vi in range(nv):
            base = vi * 8
            p_b = pos_to_blender((vfloats[base], vfloats[base + 1], vfloats[base + 2]))
            bm_verts.append(bm.verts.new(p_b))
            uvs.append((vfloats[base + 6], vfloats[base + 7]))

        for t in range(0, ni, 3):
            a, b, c = indices[t], indices[t + 1], indices[t + 2]
            if a >= nv or b >= nv or c >= nv or a == b or b == c or a == c:
                continue
            try:
                face = bm.faces.new((bm_verts[a], bm_verts[b], bm_verts[c]))
                face.material_index = local_slot
                face.loops[0][uv_layer].uv = uvs[a]
                face.loops[1][uv_layer].uv = uvs[b]
                face.loops[2][uv_layer].uv = uvs[c]
            except ValueError:
                pass  # duplicate triangle in source bake

    me = bpy.data.meshes.new(mesh_name)
    bm.to_mesh(me)
    bm.free()
    for m in used_mats:
        me.materials.append(m)

    obj = bpy.data.objects.new(mesh_name, me)
    obj.location = location
    target_col = collection or bpy.context.collection or bpy.context.scene.collection
    target_col.objects.link(obj)
    return obj


def mesh_signature(me) -> str:
    """Hash of what an export of this mesh depends on: vertices, faces, UVs and material settings.

    Used to skip re-exporting meshes that did not change (incremental export) and to keep the
    archetype record of an imported mesh (LOD chain, collider) while it stays the same.
    """
    import hashlib

    h = hashlib.blake2b(digest_size=16)
    if me is None:
        return ""
    nv = len(me.vertices)
    co = np.empty(nv * 3, dtype=np.float32)
    me.vertices.foreach_get("co", co)
    h.update(np.round(co, 5).tobytes())
    nl = len(me.loops)
    vi = np.empty(nl, dtype=np.int32)
    me.loops.foreach_get("vertex_index", vi)
    h.update(vi.tobytes())
    np_ = len(me.polygons)
    mi = np.empty(np_, dtype=np.int32)
    me.polygons.foreach_get("material_index", mi)
    h.update(mi.tobytes())
    if me.uv_layers.active is not None and nl:
        uv = np.empty(nl * 2, dtype=np.float32)
        me.uv_layers.active.data.foreach_get("uv", uv)
        h.update(np.round(uv, 5).tobytes())
    for mat in me.materials:
        if mat is None:
            h.update(b"none")
            continue
        h.update(mat.name.encode("utf-8"))
        bsdf = _principled(mat)
        if bsdf is not None:
            for key in ("Base Color", "Metallic", "Roughness", "Alpha"):
                sock = bsdf.inputs.get(key)
                if sock is None:
                    continue
                img = _linked_image(sock)
                if img is not None:
                    h.update(f"{key}:{img.name}:{img.size[0]}x{img.size[1]}".encode("utf-8"))
                else:
                    dv = sock.default_value
                    vals = list(dv) if hasattr(dv, "__len__") else [dv]
                    h.update(np.round(np.array(vals, dtype=np.float32), 4).tobytes())
            nimg = _linked_image(bsdf.inputs.get("Normal"))
            if nimg is not None:
                h.update(f"N:{nimg.name}".encode("utf-8"))
    return h.hexdigest()


def copy_mesh_files(src_dir: Path, dst_dir: Path, rel: str) -> bool:
    """Copies <src>/<rel> (.wmesh) with its .json and the textures the .json names into <dst>.

    Returns False when the source .wmesh is missing.
    """
    import shutil

    src = Path(src_dir) / rel
    dst = Path(dst_dir) / rel
    if not src.is_file():
        return False
    try:
        if src.resolve() == dst.resolve():
            return True
    except OSError:
        pass
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)
    sj = src.with_suffix(".json")
    if sj.is_file():
        shutil.copy2(sj, dst.with_suffix(".json"))
        try:
            meta = json.loads(sj.read_text(encoding="utf-8"))
            for m in meta.get("materials", []):
                for key in ("albedo", "normal", "arm"):
                    t = m.get(key, "")
                    if t:
                        ts = src.parent / t
                        if ts.is_file():
                            td = dst.parent / t
                            td.parent.mkdir(parents=True, exist_ok=True)
                            shutil.copy2(ts, td)
        except Exception:
            pass
    return True
