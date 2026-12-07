"""Real 3D model loaders for Blender viewport preview (Vehicles, Y-Bot Characters, Nature glTFs).

Loads the actual in-game 3D geometry only for asset types that have real model files in the project:
- Vehicles (assets/vehicles/<id>/car.bin + car.json + tex_*.png) via vectorized NumPy foreach_set
- Characters (assets/characters/ybot/Y_Bot.fbx) baked into a shared static mesh with per-object tint
- Nature models (assets/nature.json -> .gltf) imported with real PBR textures & shared datablock cache
"""

import json
from pathlib import Path

import bpy
import numpy as np

from .wmesh import sanitize_id


def _make_pbr_mat(name: str, color=(0.6, 0.6, 0.6), metallic=0.0, roughness=0.55, alpha=1.0, albedo_path: Path = None):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        return mat
    mat = bpy.data.materials.new(name=name)
    mat.diffuse_color = (float(color[0]), float(color[1]), float(color[2]), float(alpha))
    if mat.node_tree:
        bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf is not None:
            if "Base Color" in bsdf.inputs:
                bsdf.inputs["Base Color"].default_value = (float(color[0]), float(color[1]), float(color[2]), 1.0)
            if "Metallic" in bsdf.inputs:
                bsdf.inputs["Metallic"].default_value = float(metallic)
            if "Roughness" in bsdf.inputs:
                bsdf.inputs["Roughness"].default_value = float(roughness)
            if "Alpha" in bsdf.inputs and alpha < 0.99:
                bsdf.inputs["Alpha"].default_value = float(alpha)
            if albedo_path and albedo_path.is_file():
                try:
                    img = bpy.data.images.load(str(albedo_path), check_existing=True)
                    tex = mat.node_tree.nodes.new("ShaderNodeTexImage")
                    tex.image = img
                    mat.node_tree.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
                except Exception:
                    pass
    return mat


# ------------------------------------------------------------------
# Disk cache: a model built once (glTF/FBX import is slow) is saved to
# %LOCALAPPDATA%/loco_map_editor/cache/<mesh>.blend (outside OneDrive: it holds hundreds of MB)
# and appended next time, while its source file is unchanged.
# ------------------------------------------------------------------

def _cache_dir() -> Path:
    import os

    base = os.environ.get("LOCO_MODEL_CACHE") or os.path.join(os.environ.get("LOCALAPPDATA", str(Path.home())), "loco_map_editor", "cache")
    return Path(base)


def _stamp(src: Path) -> str:
    try:
        st = src.stat()
        return f"{st.st_size}:{int(st.st_mtime)}:v2"
    except OSError:
        return ""


def cache_load(mesh_name: str, src: Path):
    try:
        blend = _cache_dir() / f"{mesh_name}.blend"
        stamp_file = blend.with_suffix(".stamp")
        if not blend.is_file() or not stamp_file.is_file() or stamp_file.read_text() != _stamp(src):
            return None
        with bpy.data.libraries.load(str(blend), link=False) as (src_data, dst_data):
            if mesh_name not in src_data.meshes:
                return None
            dst_data.meshes = [mesh_name]
        me = bpy.data.meshes.get(mesh_name)
        if me is not None:
            me.use_fake_user = False
        return me
    except Exception:
        return None


def cache_save(me, src: Path):
    try:
        d = _cache_dir()
        d.mkdir(parents=True, exist_ok=True)
        blend = d / f"{me.name}.blend"
        bpy.data.libraries.write(str(blend), {me}, fake_user=True, compress=True)
        blend.with_suffix(".stamp").write_text(_stamp(src))
    except Exception:
        pass


# ------------------------------------------------------------------
# 1. Real 3D Vehicles (car.bin + car.json + tex_*.png)
# ------------------------------------------------------------------

def load_car_mesh(project_root: Path, car_id: str):
    """Loads a real vehicle mesh from assets/vehicles/<car_id>/car.bin into a cached bpy.data.meshes datablock.

    Returns (mesh, paint_slot_indices) or (None, []) if files are missing.
    """
    mesh_name = f"LocoCarReal_{car_id}"
    cached = bpy.data.meshes.get(mesh_name)
    if cached is not None:
        paint_slots = list(cached.get("loco_paint_slots", []))
        return cached, paint_slots

    car_dir = project_root / "assets" / "vehicles" / car_id
    cjson = car_dir / "car.json"
    cbin = car_dir / "car.bin"
    if not cjson.is_file() or not cbin.is_file():
        return None, []

    data = json.loads(cjson.read_text(encoding="utf-8"))
    raw = cbin.read_bytes()
    mats_meta = data.get("materials", [])

    all_pos = []
    all_uv = []
    all_idx = []
    all_mat = []
    vbase = 0
    off = 0

    for part in data.get("parts", []):
        pkind = part.get("kind", "body")
        pivot = np.array(part.get("pivot", [0.0, 0.0, 0.0]), dtype=np.float32) if pkind in ("wheel", "steering") else None
        for mesh in part.get("meshes", []):
            nv = int(mesh.get("vertices", 0))
            ni = int(mesh.get("indices", 0))
            mi = int(mesh.get("material", 0))
            vbytes = nv * 8 * 4
            ibytes = ni * 4
            if off + vbytes + ibytes > len(raw):
                break
            vf = np.frombuffer(raw, dtype=np.float32, count=nv * 8, offset=off).reshape(nv, 8)
            off += vbytes
            idx = np.frombuffer(raw, dtype=np.uint32, count=ni, offset=off).reshape(-1, 3)
            off += ibytes
            if nv == 0 or len(idx) == 0:
                continue

            # Game Y-up (x, y, z) -> Blender Z-up (x, -z, y); wheel & steering parts offset by pivot
            pos_g = vf[:, :3] + pivot if pivot is not None else vf[:, :3]
            pos_b = np.empty((nv, 3), dtype=np.float32)
            pos_b[:, 0] = pos_g[:, 0]
            pos_b[:, 1] = -pos_g[:, 2]
            pos_b[:, 2] = pos_g[:, 1]

            # Filter degenerate triangles cleanly
            good = (idx[:, 0] < nv) & (idx[:, 1] < nv) & (idx[:, 2] < nv) & (idx[:, 0] != idx[:, 1]) & (idx[:, 1] != idx[:, 2]) & (idx[:, 0] != idx[:, 2])
            idx = idx[good]
            if len(idx) == 0:
                continue

            all_pos.append(pos_b)
            all_uv.append(vf[:, 6:8])
            all_idx.append(idx.astype(np.int32) + vbase)
            all_mat.append(np.full(len(idx), min(mi, max(0, len(mats_meta) - 1)), dtype=np.int32))
            vbase += nv

    if not all_pos:
        return None, []

    verts = np.concatenate(all_pos, axis=0)
    uvs = np.concatenate(all_uv, axis=0)
    tris = np.concatenate(all_idx, axis=0)
    mat_indices = np.concatenate(all_mat, axis=0)

    nv_tot = len(verts)
    nt_tot = len(tris)
    loops_flat = tris.ravel()

    me = bpy.data.meshes.new(mesh_name)
    me.vertices.add(nv_tot)
    me.vertices.foreach_set("co", verts.ravel())
    me.loops.add(nt_tot * 3)
    me.loops.foreach_set("vertex_index", loops_flat)
    me.polygons.add(nt_tot)
    me.polygons.foreach_set("loop_start", np.arange(0, nt_tot * 3, 3, dtype=np.int32))
    me.polygons.foreach_set("loop_total", np.full(nt_tot, 3, dtype=np.int32))
    me.polygons.foreach_set("material_index", mat_indices)
    me.polygons.foreach_set("use_smooth", np.ones(nt_tot, dtype=bool))

    uv_layer = me.uv_layers.new(name="UVMap")
    uv_layer.data.foreach_set("uv", uvs[loops_flat].ravel())

    default_paint = {
        "sedan": (0.18, 0.36, 0.68),
        "sports": (0.82, 0.14, 0.14),
        "coupe": (0.86, 0.56, 0.12),
        "hatchback": (0.18, 0.62, 0.38),
        "pickup": (0.62, 0.24, 0.14),
        "pickup_large": (0.25, 0.30, 0.38),
        "suv": (0.22, 0.42, 0.48),
        "suv_large": (0.18, 0.19, 0.22),
        "truck": (0.78, 0.78, 0.80),
    }.get(car_id, (0.76, 0.18, 0.18))

    paint_slots = []
    for mi, m in enumerate(mats_meta):
        is_paint = bool(m.get("paint", False))
        is_glass = bool(m.get("glass", False))
        if is_paint:
            paint_slots.append(mi)
            col = default_paint
        elif is_glass:
            col = (0.10, 0.18, 0.24)
        else:
            mc = m.get("color", [0.55, 0.56, 0.58])
            col = (float(mc[0]), float(mc[1]), float(mc[2]))
        albedo_rel = m.get("albedo", "")
        albedo_p = (car_dir / albedo_rel) if albedo_rel else None
        mat = _make_pbr_mat(
            f"LocoCarMat_{car_id}_{mi}_{m.get('name', mi)}",
            color=col,
            metallic=float(m.get("metallic", 0.2 if is_paint else 0.0)),
            roughness=float(m.get("roughness", 0.18 if is_paint else 0.08 if is_glass else 0.55)),
            alpha=0.38 if is_glass else 1.0,
            albedo_path=None if is_paint else albedo_p,
        )
        me.materials.append(mat)

    if not mats_meta:
        me.materials.append(_make_pbr_mat(f"LocoCarMat_{car_id}_default", default_paint, metallic=0.2, roughness=0.22))
        paint_slots = [0]

    me["loco_paint_slots"] = paint_slots
    me.update()
    return me, paint_slots


def apply_car_paint(obj, paint_rgb):
    """Applies a custom per-object paint tint onto the car's paint material slot(s) while sharing mesh geometry."""
    if not paint_rgb or paint_rgb[0] < 0.0 or not obj.data:
        return
    paint_slots = list(obj.data.get("loco_paint_slots", []))
    if not paint_slots:
        return
    r, g, b = float(paint_rgb[0]), float(paint_rgb[1]), float(paint_rgb[2])
    mname = f"LocoCarPaint_{int(r*255)}_{int(g*255)}_{int(b*255)}"
    pmat = _make_pbr_mat(mname, (r, g, b), metallic=0.25, roughness=0.18)
    for slot_idx in paint_slots:
        if 0 <= slot_idx < len(obj.material_slots):
            obj.material_slots[slot_idx].link = "OBJECT"
            obj.material_slots[slot_idx].material = pmat


# ------------------------------------------------------------------
# 2. Real 3D Character Model (assets/characters/ybot/Y_Bot.fbx)
# ------------------------------------------------------------------

def load_ybot_mesh(project_root: Path):
    """Imports Y_Bot.fbx once and bakes Alpha_Surface + Alpha_Joints into a clean shared static mesh.

    Slot 0 = body surface, Slot 1 = joints trim (both link='OBJECT' per NPC for exact outfit tinting).
    """
    mesh_name = "LocoYBotReal"
    cached = bpy.data.meshes.get(mesh_name)
    if cached is not None:
        return cached

    fbx_path = project_root / "assets" / "characters" / "ybot" / "Y_Bot.fbx"
    if not fbx_path.is_file():
        return None
    disk = cache_load(mesh_name, fbx_path)
    if disk is not None:
        return disk

    before_objs = set(bpy.data.objects.keys())
    before_meshes = set(bpy.data.meshes.keys())
    before_arms = set(bpy.data.armatures.keys())
    before_mats = set(bpy.data.materials.keys())
    before_actions = set(bpy.data.actions.keys())

    all_pos = []
    all_idx = []
    all_mat = []
    vbase = 0
    try:
        bpy.ops.import_scene.fbx(filepath=str(fbx_path))
        bpy.context.view_layer.update()
        added = [bpy.data.objects[n] for n in bpy.data.objects.keys() if n not in before_objs]
        for o in added:
            if o.type != "MESH" or not o.data:
                continue
            me_src = o.data
            me_src.calc_loop_triangles()
            if not me_src.loop_triangles:
                continue
            mw = np.array(o.matrix_world, dtype=np.float32)
            nv = len(me_src.vertices)
            co = np.empty(nv * 3, dtype=np.float32)
            me_src.vertices.foreach_get("co", co)
            co = co.reshape(nv, 3)
            # Bake world transform (rotation + scale + translation) directly into static vertices
            co_w = co @ mw[:3, :3].T + mw[:3, 3]

            nt = len(me_src.loop_triangles)
            tris = np.empty(nt * 3, dtype=np.int32)
            me_src.loop_triangles.foreach_get("vertices", tris)
            tris = tris.reshape(nt, 3)

            slot = 1 if "joint" in o.name.lower() else 0
            all_pos.append(co_w)
            all_idx.append(tris + vbase)
            all_mat.append(np.full(nt, slot, dtype=np.int32))
            vbase += nv
    finally:
        for n in list(bpy.data.objects.keys()):
            if n not in before_objs:
                bpy.data.objects.remove(bpy.data.objects[n], do_unlink=True)
        for n in list(bpy.data.meshes.keys()):
            if n not in before_meshes:
                bpy.data.meshes.remove(bpy.data.meshes[n], do_unlink=True)
        for n in list(bpy.data.armatures.keys()):
            if n not in before_arms:
                bpy.data.armatures.remove(bpy.data.armatures[n], do_unlink=True)
        for n in list(bpy.data.materials.keys()):
            if n not in before_mats:
                bpy.data.materials.remove(bpy.data.materials[n], do_unlink=True)
        for n in list(bpy.data.actions.keys()):
            if n not in before_actions:
                bpy.data.actions.remove(bpy.data.actions[n], do_unlink=True)

    if not all_pos:
        return None

    verts = np.concatenate(all_pos, axis=0)
    # Rest feet cleanly at Z = 0
    min_z = float(verts[:, 2].min())
    verts[:, 2] -= min_z
    tris = np.concatenate(all_idx, axis=0)
    mat_indices = np.concatenate(all_mat, axis=0)

    me = bpy.data.meshes.new(mesh_name)
    me.vertices.add(len(verts))
    me.vertices.foreach_set("co", verts.ravel())
    me.loops.add(len(tris) * 3)
    me.loops.foreach_set("vertex_index", tris.ravel())
    me.polygons.add(len(tris))
    me.polygons.foreach_set("loop_start", np.arange(0, len(tris) * 3, 3, dtype=np.int32))
    me.polygons.foreach_set("loop_total", np.full(len(tris), 3, dtype=np.int32))
    me.polygons.foreach_set("material_index", mat_indices)
    me.polygons.foreach_set("use_smooth", np.ones(len(tris), dtype=bool))
    me.materials.append(_make_pbr_mat("LocoYBot_BodyDefault", (0.80, 0.79, 0.76), roughness=0.55))
    me.materials.append(_make_pbr_mat("LocoYBot_JointDefault", (0.36, 0.35, 0.34), metallic=0.2, roughness=0.45))
    me.update()
    cache_save(me, fbx_path)
    return me


def apply_ybot_tint(obj, body_rgb, trim_rgb=None):
    """Applies exact body & joints trim colors onto a Y-Bot object via per-object material slots."""
    r, g, b = float(body_rgb[0]), float(body_rgb[1]), float(body_rgb[2])
    if trim_rgb is None:
        tr, tg, tb = r * 0.45, g * 0.45, b * 0.45
    else:
        tr, tg, tb = float(trim_rgb[0]), float(trim_rgb[1]), float(trim_rgb[2])
    body_mat = _make_pbr_mat(f"LocoYBot_Body_{int(r*255)}_{int(g*255)}_{int(b*255)}", (r, g, b), roughness=0.55)
    trim_mat = _make_pbr_mat(f"LocoYBot_Trim_{int(tr*255)}_{int(tg*255)}_{int(tb*255)}", (tr, tg, tb), metallic=0.2, roughness=0.45)
    if len(obj.material_slots) >= 1:
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = body_mat
    if len(obj.material_slots) >= 2:
        obj.material_slots[1].link = "OBJECT"
        obj.material_slots[1].material = trim_mat


# ------------------------------------------------------------------
# 3. Real 3D Nature Models (assets/nature.json -> .gltf)
# ------------------------------------------------------------------

def load_nature_mesh(gltf_path: Path, role: str):
    """Imports a real nature glTF model once into a shared bpy.data.meshes datablock with its real PBR materials."""
    short = sanitize_id(role.replace("model.", ""))
    mesh_name = f"LocoPlantReal_{short}"
    cached = bpy.data.meshes.get(mesh_name)
    if cached is not None:
        return cached
    if not gltf_path or not gltf_path.is_file():
        return None
    disk = cache_load(mesh_name, gltf_path)
    if disk is not None:
        return disk

    before_objs = set(bpy.data.objects.keys())
    before_meshes = set(bpy.data.meshes.keys())

    all_pos = []
    all_uv = []
    all_idx = []
    all_mat = []
    merged_mats = []
    mat_map = {}
    vbase = 0
    try:
        bpy.ops.import_scene.gltf(filepath=str(gltf_path))
        bpy.context.view_layer.update()
        added = [bpy.data.objects[n] for n in bpy.data.objects.keys() if n not in before_objs]
        for o in added:
            if o.type != "MESH" or not o.data:
                continue
            me_src = o.data
            me_src.calc_loop_triangles()
            if not me_src.loop_triangles:
                continue
            mw = np.array(o.matrix_world, dtype=np.float32)
            nv = len(me_src.vertices)
            co = np.empty(nv * 3, dtype=np.float32)
            me_src.vertices.foreach_get("co", co)
            co_w = co.reshape(nv, 3) @ mw[:3, :3].T + mw[:3, 3]

            nt = len(me_src.loop_triangles)
            tris = np.empty(nt * 3, dtype=np.int32)
            me_src.loop_triangles.foreach_get("vertices", tris)
            tris = tris.reshape(nt, 3)

            # Extract per-loop UVs from active UV layer if present
            uv_layer = me_src.uv_layers.active
            if uv_layer is not None:
                l_idx = np.empty(nt * 3, dtype=np.int32)
                me_src.loop_triangles.foreach_get("loops", l_idx)
                all_loop_uvs = np.empty(len(me_src.loops) * 2, dtype=np.float32)
                uv_layer.data.foreach_get("uv", all_loop_uvs)
                tri_uvs = all_loop_uvs.reshape(-1, 2)[l_idx]
            else:
                tri_uvs = np.zeros((nt * 3, 2), dtype=np.float32)

            src_mat_idx = np.empty(nt, dtype=np.int32)
            me_src.loop_triangles.foreach_get("material_index", src_mat_idx)
            remap = {}
            for smi in np.unique(src_mat_idx):
                mat = me_src.materials[smi] if smi < len(me_src.materials) and me_src.materials[smi] else None
                key = mat.name if mat else "__default__"
                if key not in mat_map:
                    mat_map[key] = len(merged_mats)
                    merged_mats.append(mat or _make_pbr_mat("LocoNat_Default", (0.24, 0.48, 0.20), roughness=0.85))
                remap[int(smi)] = mat_map[key]
            mapped_mats = np.array([remap[int(x)] for x in src_mat_idx], dtype=np.int32)

            all_pos.append(co_w)
            all_uv.append(tri_uvs)
            all_idx.append(tris + vbase)
            all_mat.append(mapped_mats)
            vbase += nv
    finally:
        for n in list(bpy.data.objects.keys()):
            if n not in before_objs:
                bpy.data.objects.remove(bpy.data.objects[n], do_unlink=True)
        for n in list(bpy.data.meshes.keys()):
            if n not in before_meshes:
                bpy.data.meshes.remove(bpy.data.meshes[n], do_unlink=True)

    if not all_pos:
        return None

    verts = np.concatenate(all_pos, axis=0)
    tris = np.concatenate(all_idx, axis=0)
    uvs_loop = np.concatenate(all_uv, axis=0)
    mat_indices = np.concatenate(all_mat, axis=0)

    me = bpy.data.meshes.new(mesh_name)
    me.vertices.add(len(verts))
    me.vertices.foreach_set("co", verts.ravel())
    me.loops.add(len(tris) * 3)
    me.loops.foreach_set("vertex_index", tris.ravel())
    me.polygons.add(len(tris))
    me.polygons.foreach_set("loop_start", np.arange(0, len(tris) * 3, 3, dtype=np.int32))
    me.polygons.foreach_set("loop_total", np.full(len(tris), 3, dtype=np.int32))
    me.polygons.foreach_set("material_index", mat_indices)
    me.polygons.foreach_set("use_smooth", np.ones(len(tris), dtype=bool))
    uv_layer = me.uv_layers.new(name="UVMap")
    uv_layer.data.foreach_set("uv", uvs_loop.ravel())
    for m in merged_mats:
        me.materials.append(m)
    me.update()
    cache_save(me, gltf_path)
    return me
