"""Unreal-style Project Asset Catalog & 1-Click Placer for Blender (LocoLab Map Editor)."""

import json
import math
import os
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Vector

from . import real_models, thumbs
from .coords import pos_to_blender, scale_to_blender
from .props import ensure_guid
from .wmesh import import_wmesh_object, sanitize_id

# Complete PropLibrary catalog matching src/world/Props.cpp
PROP_SPECS = [
    ("crate", "Crate (Wood 9kg)", "box", [0.22, 0.18, 0.18], [0.55, 0.40, 0.22]),
    ("big_crate", "Big Crate (Heavy 55kg)", "box", [0.45, 0.45, 0.45], [0.42, 0.33, 0.20]),
    ("small_box", "Small Box", "box", [0.09, 0.09, 0.09], [0.72, 0.58, 0.38]),
    ("barrel", "Oil Barrel (28kg)", "cylinder", [0.29, 0.44, 0.29], [0.15, 0.30, 0.55]),
    ("cone", "Traffic Cone", "box", [0.16, 0.25, 0.16], [0.95, 0.38, 0.05]),
    ("ball", "Ball (Bouncy)", "sphere", [0.11, 0.11, 0.11], [0.90, 0.35, 0.10]),
    ("brick", "Brick", "box", [0.10, 0.03, 0.05], [0.62, 0.25, 0.18]),
    ("can", "Soda Can", "cylinder", [0.033, 0.06, 0.033], [0.75, 0.10, 0.12]),
    ("bottle", "Glass Bottle", "cylinder", [0.038, 0.13, 0.038], [0.12, 0.45, 0.22]),
    ("mug", "Coffee Mug", "cylinder", [0.040, 0.048, 0.040], [0.86, 0.85, 0.82]),
    ("loot_bag", "Loot Bag (Duffel)", "wmesh", [0.31, 0.20, 0.145], [0.10, 0.13, 0.10]),
    ("gold_bar", "Gold Bar ($5000)", "box", [0.085, 0.022, 0.04], [0.83, 0.62, 0.18]),
    ("cash", "Cash Stack ($1000)", "box", [0.078, 0.02, 0.035], [0.36, 0.50, 0.34]),
    ("watch", "Luxury Watch ($2500)", "cylinder", [0.026, 0.008, 0.026], [0.78, 0.78, 0.80]),
]

NPC_SPECS = [
    ("npc_idle", "NPC Idle", "idle", False, "none", [0.60, 0.58, 0.56]),
    ("npc_patrol", "NPC Patrol", "patrol", False, "none", [0.30, 0.62, 0.36]),
    ("npc_talk", "NPC Bystander (Talk)", "talk", False, "none", [0.70, 0.58, 0.24]),
    ("npc_police", "Police Officer (Pistol)", "police", False, "pistol", [0.16, 0.28, 0.58]),
    ("npc_immortal", "Immortal Target Dummy", "idle", True, "none", [0.88, 0.72, 0.20]),
]

LIGHT_VFX_SPECS = [
    ("light_point", "Point Light", "LIGHT_POINT"),
    ("light_spot", "Spot Light", "LIGHT_SPOT"),
    ("vfx_cloud", "Volumetric Cloud Bank", "OUTLINER_OB_VOLUME"),
    ("vfx_sky_clouds", "Sky Cloud Layer", "OUTLINER_OB_VOLUME"),
    ("vfx_water", "Water Volume", "MATFLUID"),
]

GAMEPLAY_SPECS = [
    ("zone", "Lighting / Fog Zone", "LIGHTPROBE_VOLUME"),
    ("milo_room", "MILO Room Volume", "HOME"),
    ("milo_portal", "MILO Portal Quad", "MESH_PLANE"),
    ("occluder", "Static Occluder Box", "MOD_MASK"),
    ("panel_glass", "Breakable Glass Pane", "MOD_EXPLODE"),
    ("panel_wood", "Breakable Wood Planks", "MOD_EXPLODE"),
    ("panel_board", "Breakable Plywood Board", "MOD_EXPLODE"),
    ("teleport_pad", "Teleport Pad", "CON_LOCLIKE"),
    ("player_spawn", "Player Spawn", "ARMATURE_DATA"),
    ("marker", "Teleport Marker", "EMPTY_AXIS"),
    ("label", "3D Text Label", "FONT_DATA"),
]

PRIMITIVE_SPECS = [
    ("prim_floor", "Floor Tile (10x10m)", "box", [5.0, 0.25, 5.0], "floor", [0.36, 0.37, 0.39]),
    ("prim_wall", "Wall (4x2.6m)", "box", [2.0, 1.3, 0.15], "concrete", [0.55, 0.55, 0.54]),
    ("prim_cover", "Cover Wall (1.2m)", "box", [1.4, 0.6, 0.18], "concrete", [0.86, 0.52, 0.16]),
    ("prim_climb", "Climb Block (1.5m)", "box", [1.2, 0.75, 1.2], "concrete", [0.22, 0.48, 0.80]),
    ("prim_ramp", "Ramp (20 deg)", "ramp", [1.6, 1.0, 2.8], "concrete", [0.58, 0.58, 0.56]),
    ("prim_stairs", "Stairs (10 steps)", "stairs", [1.5, 0.9, 1.5], "concrete", [0.58, 0.58, 0.56]),
    ("prim_cylinder", "Cylinder Pillar", "cylinder", [0.5, 1.5, 0.5], "concrete", [0.56, 0.58, 0.62]),
    ("prim_sphere", "Sphere Primitive", "sphere", [0.6, 0.6, 0.6], "paint", [0.56, 0.66, 0.78]),
]

FBX_SOURCE_SUBDIRS = (
    "veiculos_fbx",
    "armas_fbx",
    "mochilas_fbx",
    "barras_de_ouro_fbx",
    "dinheiro_fbx",
    "vegetacao_fbx",
)


def find_project_root(scene=None) -> Path:
    """Locates the LocoLab workspace root containing assets/."""
    candidates = []
    if scene is not None and getattr(scene, "loco", None) and scene.loco.project_root.strip():
        candidates.append(Path(bpy.path.abspath(scene.loco.project_root)))
    if bpy.data.filepath:
        p = Path(bpy.data.filepath).resolve()
        candidates.extend(p.parents)
    if scene is not None and getattr(scene, "loco", None) and scene.loco.export_dir.strip():
        ep = Path(bpy.path.abspath(scene.loco.export_dir)).resolve()
        candidates.append(ep)
        candidates.extend(ep.parents)
    env_root = os.environ.get("LOCO_PROJECT_ROOT", "")
    if env_root:
        candidates.append(Path(env_root))
    here = Path(__file__).resolve()
    candidates.extend(here.parents)
    candidates.append(Path(r"c:\Users\rapha\OneDrive\Documentos\_PROJECTS\ai_projects\gta"))

    for c in candidates:
        try:
            if (c / "assets").is_dir() and ((c / "assets" / "vehicles").is_dir() or (c / "assets" / "weapons").is_dir()):
                return c.resolve()
        except Exception:
            continue
    return Path.cwd()


def _pretty_name(raw: str) -> str:
    return raw.replace("_", " ").replace(".", " ").strip().title()


def scan_project_assets(scene, build_thumbs: bool = True, force_thumbs: bool = False) -> int:
    """Scans ALL available project assets and populates scene.loco_assets (+ generates 3D thumbnails)."""
    root = find_project_root(scene)
    if not scene.loco.project_root.strip():
        scene.loco.project_root = str(root)

    coll = scene.loco_assets
    coll.clear()

    def add(asset_id, label, category, kind, path="", meta="", icon="OBJECT_DATA"):
        it = coll.add()
        it.asset_id = asset_id
        it.label = label
        it.category = category
        it.kind = kind
        it.path = str(path) if path else ""
        it.meta = meta if isinstance(meta, str) else json.dumps(meta)
        it.icon = icon
        return it

    assets_dir = root / "assets"

    # 1. Interactive Physics Props (PropLibrary)
    for pid, label, shape, half, col in PROP_SPECS:
        wpath = assets_dir / "props" / "duffel_heavy_black.wmesh" if pid == "loot_bag" else ""
        meta = {"shape": shape, "half": half, "radius": half[0], "half_h": half[1], "color": col}
        add(pid, label, "PROPS", "prop", wpath, meta, "CUBE")

    # 2. Weapons (assets/weapons/*.wmesh)
    weapons_dir = assets_dir / "weapons"
    if weapons_dir.is_dir():
        for wf in sorted(weapons_dir.glob("*.wmesh")):
            wid = wf.stem
            add(f"weapon_{wid}", _pretty_name(wid), "WEAPONS", "weapon", wf, {"preset": wid}, "OBJECT_DATA")

    # 3. Vehicles (assets/vehicles/*/car.json)
    veh_dir = assets_dir / "vehicles"
    if veh_dir.is_dir():
        for cdir in sorted(p for p in veh_dir.iterdir() if p.is_dir()):
            cjson = cdir / "car.json"
            if not cjson.is_file():
                continue
            info = {"model": cdir.name}
            try:
                jd = json.loads(cjson.read_text(encoding="utf-8"))
                info["boundsMin"] = jd.get("boundsMin", [-0.9, 0.0, -2.2])
                info["boundsMax"] = jd.get("boundsMax", [0.9, 1.45, 2.2])
                info["wheels"] = jd.get("wheels", [])
                info["wheelRadius"] = jd.get("wheelRadiusFront", 0.34)
                info["triangles"] = jd.get("triangles", 0)
            except Exception:
                pass
            add(cdir.name, _pretty_name(cdir.name), "VEHICLES", "vehicle", cdir, info, "AUTO")

    # 4. Nature Models (assets/nature.json -> model.*)
    nat_json = assets_dir / "nature.json"
    if nat_json.is_file():
        try:
            nd = json.loads(nat_json.read_text(encoding="utf-8"))
            nat_root = Path(os.environ.get("LOCO_NATURE_DIR") or nd.get("root", ""))
            for role, rel in sorted(nd.get("roles", {}).items()):
                if not role.startswith("model."):
                    continue
                gltf = (nat_root / rel) if nat_root else Path(rel)
                short = role.replace("model.", "")
                add(f"nat_{sanitize_id(short)}", _pretty_name(short), "NATURE", "nature", gltf, {"role": role}, "OUTLINER_OB_CURVES")
        except Exception:
            pass

    # 5. Architecture & Furniture (.wmesh under assets/maps/*/meshes/*_hd.wmesh)
    maps_dir = assets_dir / "maps"
    if maps_dir.is_dir():
        seen_arch = set()
        for wf in sorted(maps_dir.glob("*/meshes/*.wmesh")):
            stem = wf.stem
            if any(stem.endswith(suf) for suf in ("_lod", "_slod1", "_slod2", "_slod3", "_slod4", "_col")):
                continue
            arch_id = stem[:-3] if stem.endswith("_hd") else stem
            if arch_id.startswith("Cube_") or arch_id in seen_arch:
                continue
            seen_arch.add(arch_id)
            map_name = wf.parent.parent.name
            add(
                f"arch_{arch_id}",
                _pretty_name(arch_id),
                "ARCH",
                "wmesh",
                wf,
                {"archetype": arch_id, "map": map_name},
                "MESH_DATA",
            )

    # 6. NPCs
    for nid, label, beh, imm, weap, tint in NPC_SPECS:
        add(nid, label, "NPCS", "npc", "", {"behaviour": beh, "immortal": imm, "weapon": weap, "tint": tint}, "OUTLINER_OB_ARMATURE")

    # 7. Lighting & VFX
    for lid, label, icon in LIGHT_VFX_SPECS:
        add(lid, label, "LIGHTING", "light", "", {}, icon)

    # 8. MILO & Gameplay
    for gid, label, icon in GAMEPLAY_SPECS:
        add(gid, label, "GAMEPLAY", "gameplay", "", {}, icon)

    # 9. Primitives
    for prid, label, shape, half, surf, col in PRIMITIVE_SPECS:
        add(prid, label, "PRIMITIVES", "primitive", "", {"shape": shape, "half": half, "surface": surf, "color": col}, "MESH_CUBE")

    # 10. Source FBX Models (assets/source/{veiculos,armas,mochilas,barras_de_ouro,dinheiro,vegetacao}_fbx)
    src_dir = assets_dir / "source"
    if src_dir.is_dir():
        for sub in FBX_SOURCE_SUBDIRS:
            sdir = src_dir / sub
            if not sdir.is_dir():
                continue
            group_label = sub.replace("_fbx", "")
            for fbx in sorted(sdir.rglob("*.fbx")):
                aid = f"fbx_{sanitize_id(group_label + '_' + fbx.stem)}"
                add(aid, f"{fbx.stem} ({group_label})", "FBX", "fbx", fbx, {"group": group_label}, "FILE_3D")

    if build_thumbs:
        for it in coll:
            if it.kind == "fbx":
                continue  # FBX thumbs are rendered on demand via button to keep refresh instant
            thumbs.generate_thumbnail(root, it, force=force_thumbs)

    if scene.loco.asset_index >= len(coll):
        scene.loco.asset_index = 0
    return len(coll)


def filtered_asset_indices(scene) -> list:
    cat = scene.loco.asset_category
    q = scene.loco.asset_search.strip().lower()
    out = []
    for idx, it in enumerate(scene.loco_assets):
        if cat != "ALL" and it.category != cat:
            continue
        if q:
            hay = f"{it.label} {it.asset_id} {it.category} {it.kind}".lower()
            if q not in hay:
                continue
        out.append(idx)
    return out


# ------------------------------------------------------------------
# Material & proxy mesh helpers for instant 1-click placement
# ------------------------------------------------------------------

def get_or_make_material(name: str, color=(0.6, 0.6, 0.6), metallic=0.0, roughness=0.65, alpha=1.0, glow=(0.0, 0.0, 0.0)):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        return mat
    mat = bpy.data.materials.new(name=name)
    mat.diffuse_color = (float(color[0]), float(color[1]), float(color[2]), float(alpha))
    if mat.node_tree:
        bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf:
            if "Base Color" in bsdf.inputs:
                bsdf.inputs["Base Color"].default_value = (float(color[0]), float(color[1]), float(color[2]), 1.0)
            if "Metallic" in bsdf.inputs:
                bsdf.inputs["Metallic"].default_value = float(metallic)
            if "Roughness" in bsdf.inputs:
                bsdf.inputs["Roughness"].default_value = float(roughness)
            if "Alpha" in bsdf.inputs and alpha < 0.99:
                bsdf.inputs["Alpha"].default_value = float(alpha)
            if max(glow) > 1e-3 and "Emission Color" in bsdf.inputs:
                bsdf.inputs["Emission Color"].default_value = (float(glow[0]), float(glow[1]), float(glow[2]), 1.0)
                if "Emission Strength" in bsdf.inputs:
                    bsdf.inputs["Emission Strength"].default_value = float(max(glow))
    return mat


def use_object_color(mat):
    """Feeds the object's own colour (obj.color) into the material's base colour."""
    if mat is None or not mat.node_tree or mat.get("loco_object_color"):
        return mat
    bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None or "Base Color" not in bsdf.inputs:
        return mat
    info = mat.node_tree.nodes.new("ShaderNodeObjectInfo")
    info.location = (bsdf.location.x - 260, bsdf.location.y)
    mat.node_tree.links.new(info.outputs["Color"], bsdf.inputs["Base Color"])
    mat["loco_object_color"] = True
    return mat


def build_car_proxy_object(car_id: str, meta: dict, location, collection=None, name="", project_root: Path = None):
    """Creates a CAR_SPAWN object using the REAL 3D car.bin model (falling back to box proxy if missing)."""
    root = project_root or find_project_root(getattr(bpy.context, "scene", None))
    real_me, _ = real_models.load_car_mesh(root, car_id)
    if real_me is not None:
        obj = bpy.data.objects.new(name or f"Car_{car_id}", real_me)
        obj.location = location
        (collection or bpy.context.collection or bpy.context.scene.collection).objects.link(obj)
        obj.loco.role = "CAR_SPAWN"
        obj.loco.car_model = car_id
        paint = meta.get("paint") if isinstance(meta, dict) else None
        if paint and paint[0] >= 0.0:
            real_models.apply_car_paint(obj, paint)
        ensure_guid(obj)
        return obj

    bmin = meta.get("boundsMin", [-0.92, 0.0, -2.2])
    bmax = meta.get("boundsMax", [0.92, 1.45, 2.2])
    wheels = meta.get("wheels", [])
    wr = float(meta.get("wheelRadius", 0.34))

    w = bmax[0] - bmin[0]
    h = bmax[1] - bmin[1]
    l = bmax[2] - bmin[2]
    cx = 0.5 * (bmin[0] + bmax[0])
    cz_g = 0.5 * (bmin[2] + bmax[2])

    bm = bmesh.new()

    def add_game_box(gx0, gx1, gy0, gy1, gz0, gz1, midx=0):
        bx0, bx1 = min(gx0, gx1), max(gx0, gx1)
        by0, by1 = min(-gz0, -gz1), max(-gz0, -gz1)
        bz0, bz1 = min(gy0, gy1), max(gy0, gy1)
        vs = [
            bm.verts.new((bx0, by0, bz0)), bm.verts.new((bx1, by0, bz0)),
            bm.verts.new((bx1, by1, bz0)), bm.verts.new((bx0, by1, bz0)),
            bm.verts.new((bx0, by0, bz1)), bm.verts.new((bx1, by0, bz1)),
            bm.verts.new((bx1, by1, bz1)), bm.verts.new((bx0, by1, bz1)),
        ]
        for f in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)):
            face = bm.faces.new([vs[i] for i in f])
            face.material_index = midx

    # Lower body chassis
    add_game_box(bmin[0], bmax[0], wr * 0.65, h * 0.58, bmin[2], bmax[2], 0)
    # Cabin / roof (set slightly back from hood)
    add_game_box(bmin[0] + 0.08, bmax[0] - 0.08, h * 0.58, bmax[1], bmin[2] + l * 0.14, bmax[2] - l * 0.28, 1)
    # Forward hood direction chevron (+Z in game = -Y in Blender)
    add_game_box(cx - 0.18, cx + 0.18, h * 0.59, h * 0.63, bmax[2] - 0.45, bmax[2] - 0.05, 2)
    # 4 Wheels
    if not wheels:
        wheels = [
            [w * 0.44, wr, l * 0.30], [-w * 0.44, wr, l * 0.30],
            [w * 0.44, wr, -l * 0.30], [-w * 0.44, wr, -l * 0.30],
        ]
    for wp in wheels[:4]:
        add_game_box(wp[0] - 0.14, wp[0] + 0.14, max(0.0, wp[1] - wr), wp[1] + wr, wp[2] - wr, wp[2] + wr, 3)

    me = bpy.data.meshes.new(f"CarProxy_{car_id}")
    bm.to_mesh(me)
    bm.free()

    paint = meta.get("paint", [0.76, 0.18, 0.18])
    if paint[0] < 0.0:
        paint = [0.76, 0.18, 0.18]
    me.materials.append(get_or_make_material(f"LocoCar_{car_id}", paint, metallic=0.25, roughness=0.25))
    me.materials.append(get_or_make_material("LocoCar_Glass", (0.14, 0.22, 0.30), metallic=0.1, roughness=0.1))
    me.materials.append(get_or_make_material("LocoCar_Arrow", (0.98, 0.85, 0.15), roughness=0.4))
    me.materials.append(get_or_make_material("LocoCar_Tire", (0.08, 0.08, 0.09), roughness=0.88))

    obj = bpy.data.objects.new(name or f"Car_{car_id}", me)
    obj.location = location
    (collection or bpy.context.collection or bpy.context.scene.collection).objects.link(obj)
    obj.loco.role = "CAR_SPAWN"
    obj.loco.car_model = car_id
    ensure_guid(obj)
    return obj


def build_npc_proxy_object(name: str, tint, location, collection=None, project_root: Path = None, trim=None, role: str = "NPC_SPAWN"):
    """Creates an NPC or PlayerSpawn object using the REAL 3D Y-Bot character model (fallback to proxy if missing)."""
    root = project_root or find_project_root(getattr(bpy.context, "scene", None))
    real_me = real_models.load_ybot_mesh(root)
    if real_me is not None:
        obj = bpy.data.objects.new(name, real_me)
        obj.location = location
        (collection or bpy.context.collection or bpy.context.scene.collection).objects.link(obj)
        real_models.apply_ybot_tint(obj, tint, trim)
        obj.loco.role = role
        if role == "NPC_SPAWN":
            obj.loco.npc_tint = (float(tint[0]), float(tint[1]), float(tint[2]))
        ensure_guid(obj)
        return obj

    bm = bmesh.new()

    def add_box(x0, x1, y0, y1, z0, z1, midx=0):
        vs = [
            bm.verts.new((x0, y0, z0)), bm.verts.new((x1, y0, z0)),
            bm.verts.new((x1, y1, z0)), bm.verts.new((x0, y1, z0)),
            bm.verts.new((x0, y0, z1)), bm.verts.new((x1, y0, z1)),
            bm.verts.new((x1, y1, z1)), bm.verts.new((x0, y1, z1)),
        ]
        for f in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (1, 2, 6, 5), (3, 0, 4, 7)):
            face = bm.faces.new([vs[i] for i in f])
            face.material_index = midx

    # Legs, torso, arms, head, facing beak (-Y = forward)
    add_box(-0.18, -0.02, -0.09, 0.09, 0.0, 0.85, 1)
    add_box(0.02, 0.18, -0.09, 0.09, 0.0, 0.85, 1)
    add_box(-0.21, 0.21, -0.11, 0.11, 0.85, 1.44, 0)
    add_box(-0.32, -0.21, -0.07, 0.07, 0.86, 1.40, 0)
    add_box(0.21, 0.32, -0.07, 0.07, 0.86, 1.40, 0)
    add_box(-0.11, 0.11, -0.11, 0.11, 1.48, 1.74, 2)
    add_box(-0.04, 0.04, -0.28, -0.11, 1.56, 1.64, 3)  # facing pointer

    me = bpy.data.meshes.new(f"NpcProxy_{name}")
    bm.to_mesh(me)
    bm.free()
    tkey = f"LocoNpc_{int(tint[0]*255)}_{int(tint[1]*255)}_{int(tint[2]*255)}"
    me.materials.append(get_or_make_material(tkey, tint, roughness=0.75))
    me.materials.append(get_or_make_material("LocoNpc_Pants", (0.20, 0.22, 0.26), roughness=0.85))
    me.materials.append(get_or_make_material("LocoNpc_Head", (0.82, 0.70, 0.58), roughness=0.65))
    me.materials.append(get_or_make_material("LocoNpc_Fwd", (0.98, 0.84, 0.15), roughness=0.4))

    obj = bpy.data.objects.new(name, me)
    obj.location = location
    (collection or bpy.context.collection or bpy.context.scene.collection).objects.link(obj)
    obj.loco.role = "NPC_SPAWN"
    obj.loco.npc_tint = (float(tint[0]), float(tint[1]), float(tint[2]))
    ensure_guid(obj)
    return obj


def _gltf_bounds_game(gltf_path: Path):
    if not gltf_path or not gltf_path.is_file():
        return [-1.0, 0.0, -1.0], [1.0, 3.0, 1.0]
    try:
        doc = json.loads(gltf_path.read_text(encoding="utf-8"))
        lo = [1e30, 1e30, 1e30]
        hi = [-1e30, -1e30, -1e30]
        for acc in doc.get("accessors", []):
            if acc.get("type") == "VEC3" and "min" in acc and "max" in acc:
                for i in range(3):
                    lo[i] = min(lo[i], float(acc["min"][i]))
                    hi[i] = max(hi[i], float(acc["max"][i]))
        if lo[0] < hi[0]:
            return lo, hi
    except Exception:
        pass
    return [-1.0, 0.0, -1.0], [1.0, 3.0, 1.0]


def _build_nature_proxy(role: str, gltf_path: Path, location, collection=None):
    short = sanitize_id(role.replace("model.", ""))
    real_me = real_models.load_nature_mesh(gltf_path, role)
    if real_me is not None:
        obj = bpy.data.objects.new(f"Plant_{short}", real_me)
        obj.location = location
        (collection or bpy.context.collection or bpy.context.scene.collection).objects.link(obj)
        obj.loco.role = "PLANT"
        obj.loco.plant_role = role
        ensure_guid(obj)
        return obj

    lo, hi = _gltf_bounds_game(gltf_path)
    sx = max(0.3, hi[0] - lo[0])
    sy = max(0.3, hi[1] - lo[1])  # height in game Y
    sz = max(0.3, hi[2] - lo[2])
    r = 0.25 * (sx + sz)

    bm = bmesh.new()
    if "tree" in role:
        # Trunk + crown canopy proxy matching exact glTF height & spread
        bmesh.ops.create_cone(
            bm, cap_ends=True, cap_tris=False, segments=10,
            radius1=max(0.12, r * 0.16), radius2=max(0.08, r * 0.10), depth=sy * 0.55,
            matrix=Matrix.Translation((0.0, 0.0, sy * 0.275)),
        )
        for f in bm.faces:
            f.material_index = 0
        before = set(bm.faces)
        bmesh.ops.create_icosphere(
            bm, subdivisions=2, radius=1.0,
            matrix=Matrix.Translation((0.0, 0.0, sy * 0.68)) @ Matrix.Diagonal((r * 0.95, r * 0.95, sy * 0.34, 1.0)),
        )
        for f in bm.faces:
            if f not in before:
                f.material_index = 1
        mats = [
            get_or_make_material("LocoNat_Bark", (0.36, 0.24, 0.15), roughness=0.9),
            get_or_make_material("LocoNat_Foliage", (0.20, 0.46, 0.16), roughness=0.8),
        ]
    elif "rock" in role:
        bmesh.ops.create_icosphere(
            bm, subdivisions=2, radius=1.0,
            matrix=Matrix.Translation((0.0, 0.0, sy * 0.45)) @ Matrix.Diagonal((sx * 0.5, sz * 0.5, sy * 0.48, 1.0)),
        )
        mats = [get_or_make_material("LocoNat_Rock", (0.48, 0.46, 0.44), roughness=0.9)]
    elif "wood" in role:
        bmesh.ops.create_cone(
            bm, cap_ends=True, cap_tris=False, segments=10,
            radius1=max(0.12, sy * 0.35), radius2=max(0.10, sy * 0.28), depth=max(sx, sz),
            matrix=Matrix.Translation((0.0, 0.0, sy * 0.35)) @ Matrix.Rotation(math.pi * 0.5, 4, "Y"),
        )
        mats = [get_or_make_material("LocoNat_Bark", (0.36, 0.24, 0.15), roughness=0.9)]
    else:
        bmesh.ops.create_icosphere(
            bm, subdivisions=1, radius=1.0,
            matrix=Matrix.Translation((0.0, 0.0, sy * 0.5)) @ Matrix.Diagonal((sx * 0.5, sz * 0.5, sy * 0.5, 1.0)),
        )
        mats = [get_or_make_material("LocoNat_Shrub", (0.24, 0.52, 0.20), roughness=0.82)]

    short = sanitize_id(role.replace("model.", ""))
    me = bpy.data.meshes.new(f"Plant_{short}")
    bm.to_mesh(me)
    bm.free()
    for m in mats:
        me.materials.append(m)

    obj = bpy.data.objects.new(f"Plant_{short}", me)
    obj.location = location
    (collection or bpy.context.collection or bpy.context.scene.collection).objects.link(obj)
    obj.loco.role = "PLANT"
    obj.loco.plant_role = role
    ensure_guid(obj)
    return obj


def _snap_object_bottom_to_z(obj, target_z: float):
    bpy.context.view_layer.update()
    if obj.type != "MESH" or not obj.bound_box:
        return
    min_z = min((obj.matrix_world @ Vector(c)).z for c in obj.bound_box)
    obj.location.z += target_z - min_z


def place_asset(context, item):
    """Places the chosen Asset Browser entry at the 3D cursor and returns the created Object."""
    scene = context.scene
    cursor = scene.cursor.location.copy()
    col = context.collection or scene.collection
    meta = {}
    if item.meta and item.meta.startswith("{"):
        try:
            meta = json.loads(item.meta)
        except Exception:
            meta = {}

    kind = item.kind
    obj = None

    if kind == "wmesh":
        wpath = Path(item.path)
        obj = import_wmesh_object(wpath, name=_pretty_name(meta.get("archetype", wpath.stem)).replace(" ", "_"), location=cursor, collection=col)
        obj.loco.role = "INSTANCE"
        obj.loco.archetype_id = meta.get("archetype", sanitize_id(wpath.stem))
        obj.loco.collider = "MESH"
        ensure_guid(obj)

    elif kind == "weapon":
        wpath = Path(item.path)
        preset = meta.get("preset", wpath.stem)
        obj = import_wmesh_object(wpath, name=f"Weapon_{preset}", location=cursor, collection=col)
        obj.loco.role = "PROP_SPAWN"
        obj.loco.prop_preset = preset
        ensure_guid(obj)

    elif kind == "prop":
        preset = item.asset_id
        wpath = Path(item.path) if item.path else None
        if wpath and wpath.is_file() and wpath.suffix == ".wmesh":
            obj = import_wmesh_object(wpath, name=f"Prop_{preset}", location=cursor, collection=col)
        else:
            shape = meta.get("shape", "box")
            half = meta.get("half", [0.15, 0.15, 0.15])
            color = meta.get("color", [0.65, 0.50, 0.30])
            bm = bmesh.new()
            if shape == "sphere":
                bmesh.ops.create_uvsphere(bm, u_segments=16, v_segments=10, radius=float(half[0]))
            elif shape == "cylinder":
                bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=16, radius1=float(half[0]), radius2=float(half[0]), depth=2.0 * float(half[1]))
            else:
                bmesh.ops.create_cube(bm, size=2.0, matrix=Matrix.Diagonal((float(half[0]), float(half[2]), float(half[1]), 1.0)))
            me = bpy.data.meshes.new(f"PropMesh_{preset}")
            bm.to_mesh(me)
            bm.free()
            me.materials.append(get_or_make_material(f"LocoProp_{preset}", color))
            obj = bpy.data.objects.new(f"Prop_{preset}", me)
            obj.location = cursor
            col.objects.link(obj)
        obj.loco.role = "PROP_SPAWN"
        obj.loco.prop_preset = preset
        ensure_guid(obj)

    elif kind == "vehicle":
        obj = build_car_proxy_object(item.asset_id, meta, cursor, collection=col)

    elif kind == "nature":
        role = meta.get("role", "model.tree.wide_1")
        obj = _build_nature_proxy(role, Path(item.path) if item.path else None, cursor, collection=col)

    elif kind == "npc":
        obj = build_npc_proxy_object(item.label.replace(" ", "_"), meta.get("tint", [0.6, 0.6, 0.6]), cursor, collection=col)
        obj.loco.npc_behaviour = meta.get("behaviour", "idle")
        obj.loco.npc_immortal = bool(meta.get("immortal", False))
        obj.loco.npc_weapon = meta.get("weapon", "none")

    elif kind == "light":
        if item.asset_id == "light_point":
            ld = bpy.data.lights.new("PointLight", type="POINT")
            ld.energy = 240.0
            ld.color = (1.0, 0.92, 0.78)
            obj = bpy.data.objects.new("Light_Point", ld)
            obj.location = cursor + Vector((0.0, 0.0, 2.5))
            col.objects.link(obj)
            obj.loco.light_range = 12.0
            ensure_guid(obj)
        elif item.asset_id == "light_spot":
            ld = bpy.data.lights.new("SpotLight", type="SPOT")
            ld.energy = 450.0
            ld.spot_size = math.radians(55.0)
            obj = bpy.data.objects.new("Light_Spot", ld)
            obj.location = cursor + Vector((0.0, 0.0, 4.0))
            col.objects.link(obj)
            obj.loco.light_range = 18.0
            ensure_guid(obj)
        elif item.asset_id == "vfx_cloud":
            bpy.ops.mesh.primitive_cube_add(size=2.0, location=cursor + Vector((0.0, 0.0, 8.0)))
            obj = context.active_object
            obj.name = "CloudBank_New"
            obj.scale = (14.0, 14.0, 9.0)
            obj.display_type = "WIRE"
            obj.hide_render = True
            obj.loco.role = "CLOUD"
            obj.loco.cloud_bank = True
            obj.loco.cloud_coverage = 0.95
            obj.loco.cloud_density = 0.14
            obj.loco.cloud_billow = 55.0
            obj.loco.cloud_wind = (0.8, 0.0, 0.3)
            obj.loco.cloud_seed = -1.0
            ensure_guid(obj)
        elif item.asset_id == "vfx_sky_clouds":
            bpy.ops.mesh.primitive_cube_add(size=2.0, location=cursor + Vector((0.0, 0.0, 15.0)))
            obj = context.active_object
            obj.name = "SkyClouds_Layer"
            obj.scale = (8.0, 8.0, 1.5)
            obj.display_type = "WIRE"
            obj.hide_render = True
            obj.loco.role = "CLOUD"
            obj.loco.cloud_bank = False
            obj.loco.cloud_coverage = 0.48
            obj.loco.cloud_density = 0.045
            obj.loco.cloud_billow = 5200.0
            obj.loco.cloud_wind = (6.0, 0.0, 2.5)
            obj.loco.cloud_seed = -1.0
            ensure_guid(obj)
        elif item.asset_id == "vfx_water":
            bpy.ops.mesh.primitive_cube_add(size=2.0, location=cursor)
            obj = context.active_object
            obj.name = "WaterVolume_New"
            obj.scale = (8.0, 8.0, 0.5)
            obj.display_type = "SOLID"
            obj.data.materials.append(get_or_make_material("LocoWater", (0.10, 0.48, 0.56), roughness=0.1, alpha=0.55))
            obj.loco.role = "WATER"
            ensure_guid(obj)

    elif kind == "gameplay":
        aid = item.asset_id
        if aid == "zone":
            bpy.ops.mesh.primitive_cube_add(size=2.0, location=cursor + Vector((0.0, 0.0, 2.0)))
            obj = context.active_object
            obj.name = "Zone_New"
            obj.scale = (6.0, 6.0, 2.0)
            obj.display_type = "WIRE"
            obj.hide_render = True
            obj.loco.role = "ZONE"
            obj.loco.zone_name = obj.name
        elif aid == "milo_room":
            bpy.ops.mesh.primitive_cube_add(size=6.0, location=cursor + Vector((0.0, 0.0, 1.6)))
            obj = context.active_object
            obj.name = "Room_New"
            obj.scale = (1.0, 1.0, 0.53)
            obj.display_type = "WIRE"
            obj.hide_render = True
            obj.loco.role = "ROOM"
            obj.loco.interior_name = "Interior_01"
            obj.loco.room_name = obj.name
        elif aid == "milo_portal":
            bpy.ops.mesh.primitive_plane_add(size=2.2, location=cursor + Vector((0.0, 0.0, 1.1)), rotation=(math.pi * 0.5, 0.0, 0.0))
            obj = context.active_object
            obj.name = "Portal_New"
            obj.display_type = "WIRE"
            obj.hide_render = True
            obj.loco.role = "PORTAL"
            obj.loco.interior_name = "Interior_01"
        elif aid == "occluder":
            bpy.ops.mesh.primitive_cube_add(size=2.0, location=cursor + Vector((0.0, 0.0, 1.5)))
            obj = context.active_object
            obj.name = "Occluder_New"
            obj.scale = (2.0, 0.25, 1.5)
            obj.display_type = "WIRE"
            obj.hide_render = True
            obj.loco.role = "OCCLUDER"
        elif aid.startswith("panel_"):
            pkind = aid.split("_", 1)[1]
            bpy.ops.mesh.primitive_cube_add(size=2.0, location=cursor + Vector((0.0, 0.0, 1.2)))
            obj = context.active_object
            obj.name = f"Panel_{pkind.title()}"
            obj.scale = (1.0, 0.015, 0.8)
            pcol = (0.45, 0.82, 0.95) if pkind == "glass" else (0.58, 0.38, 0.20)
            obj.data.materials.append(get_or_make_material(f"LocoPanel_{pkind}", pcol, alpha=0.45 if pkind == "glass" else 1.0))
            obj.loco.role = "PANEL"
            obj.loco.panel_kind = pkind
            obj.loco.panel_color = pcol
        elif aid == "teleport_pad":
            bpy.ops.mesh.primitive_cylinder_add(radius=0.55, depth=0.06, location=cursor + Vector((0.0, 0.0, 0.03)))
            obj = context.active_object
            obj.name = "Pad_Teleport"
            obj.data.materials.append(get_or_make_material("LocoTeleportPad", (0.25, 0.82, 1.0), glow=(0.4, 0.9, 1.2)))
            obj.loco.role = "TELEPORT_PAD"
            obj.loco.portal_target = "spawn"
            obj.loco.portal_radius = 0.55
        elif aid == "player_spawn":
            obj = build_npc_proxy_object(
                "PlayerSpawn",
                (0.80, 0.79, 0.76),
                cursor,
                collection=col,
                trim=(0.92, 0.44, 0.08),
                role="PLAYER_SPAWN",
            )
        elif aid == "marker":
            bpy.ops.object.empty_add(type="ARROWS", radius=0.6, location=cursor)
            obj = context.active_object
            obj.name = "Marker_New"
            obj.loco.role = "MARKER"
            obj.loco.marker_name = "marker_new"
        elif aid == "label":
            bpy.ops.object.empty_add(type="PLAIN_AXES", radius=0.4, location=cursor + Vector((0.0, 0.0, 2.0)))
            obj = context.active_object
            obj.name = "Label_New"
            obj.loco.role = "LABEL"
            obj.loco.label_text = "NEW AREA"
        if obj:
            ensure_guid(obj)

    elif kind == "primitive":
        shape = meta.get("shape", "box")
        half = meta.get("half", [1.0, 0.5, 1.0])
        surf = meta.get("surface", "concrete")
        color = meta.get("color", [0.55, 0.55, 0.55])
        if shape == "ramp":
            bm = bmesh.new()
            hw, hh, hd = half[0], half[1], half[2]
            vs = [
                bm.verts.new((-hw, -hd, 0.0)), bm.verts.new((hw, -hd, 0.0)),
                bm.verts.new((hw, hd, 0.0)), bm.verts.new((-hw, hd, 0.0)),
                bm.verts.new((-hw, -hd, 2.0 * hh)), bm.verts.new((hw, -hd, 2.0 * hh)),
            ]
            for f in ((0, 1, 2, 3), (3, 2, 5, 4), (0, 4, 5, 1), (0, 3, 4), (1, 5, 2)):
                bm.faces.new([vs[i] for i in f])
            me = bpy.data.meshes.new("PrimRamp")
            bm.to_mesh(me)
            bm.free()
            me.materials.append(get_or_make_material("LocoPrim_Ramp", color))
            obj = bpy.data.objects.new("Ramp_20deg", me)
            obj.location = cursor
            col.objects.link(obj)
            obj.loco.role = "INSTANCE"
            obj.loco.collider = "MESH"
            obj.loco.surface = surf
        elif shape == "stairs":
            bm = bmesh.new()
            steps = 10
            sw, sh, sd = half[0] * 2.0, 0.18, 0.30
            for i in range(steps):
                h_i = (i + 1) * sh
                bmesh.ops.create_cube(
                    bm, size=1.0,
                    matrix=Matrix.Translation((0.0, -i * sd, h_i * 0.5)) @ Matrix.Diagonal((sw, sd, h_i, 1.0)),
                )
            me = bpy.data.meshes.new("PrimStairs")
            bm.to_mesh(me)
            bm.free()
            me.materials.append(get_or_make_material("LocoPrim_Stairs", color))
            obj = bpy.data.objects.new("Stairs_10", me)
            obj.location = cursor
            col.objects.link(obj)
            obj.loco.role = "INSTANCE"
            obj.loco.collider = "MESH"
            obj.loco.surface = surf
        else:
            bm = bmesh.new()
            if shape == "cylinder":
                bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=24, radius1=1.0, radius2=1.0, depth=2.0)
            elif shape == "sphere":
                bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=14, radius=1.0)
            else:
                bmesh.ops.create_cube(bm, size=2.0)
            me = bpy.data.meshes.new(f"PrimBox_{item.asset_id}")
            bm.to_mesh(me)
            bm.free()
            me.materials.append(get_or_make_material(f"LocoPrim_{item.asset_id}", color))
            obj = bpy.data.objects.new(item.label.split("(")[0].strip().replace(" ", "_"), me)
            obj.location = cursor
            obj.scale = scale_to_blender(half)
            col.objects.link(obj)
            obj.loco.role = "BOX"
            obj.loco.box_shape = shape if shape in ("box", "cylinder", "sphere") else "box"
            obj.loco.surface = surf
        ensure_guid(obj)

    elif kind == "fbx":
        fbx_path = Path(item.path)
        if fbx_path.is_file():
            before = set(bpy.data.objects.keys())
            bpy.ops.import_scene.fbx(filepath=str(fbx_path))
            added = [bpy.data.objects[n] for n in bpy.data.objects.keys() if n not in before]
            meshes = [o for o in added if o.type == "MESH"]
            for o in added:
                if o.parent is None:
                    o.location += cursor
            for m in meshes:
                m.loco.role = "INSTANCE"
                m.loco.archetype_id = sanitize_id(fbx_path.stem + "_" + m.name) if len(meshes) > 1 else sanitize_id(fbx_path.stem)
                m.loco.collider = "MESH"
                ensure_guid(m)
            obj = meshes[0] if meshes else (added[0] if added else None)

    if obj is not None:
        if scene.loco.asset_snap_floor and kind not in ("light", "gameplay"):
            _snap_object_bottom_to_z(obj, cursor.z)
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        context.view_layer.objects.active = obj

    return obj


def upgrade_scene_proxies_to_real(scene) -> dict:
    """Replaces proxy meshes on CAR_SPAWN, NPC_SPAWN, PLAYER_SPAWN, and PLANT objects with real 3D models in-place."""
    root = find_project_root(scene)
    nature_map = {}
    nat_json = root / "assets" / "nature.json"
    if nat_json.is_file():
        try:
            nd = json.loads(nat_json.read_text(encoding="utf-8"))
            nat_root = Path(os.environ.get("LOCO_NATURE_DIR") or nd.get("root", ""))
            for rkey, rrel in nd.get("roles", {}).items():
                if rkey.startswith("model."):
                    nature_map[rkey] = (nat_root / rrel) if nat_root else Path(rrel)
        except Exception:
            pass

    counts = {"cars": 0, "npcs": 0, "plants": 0}
    ybot_me = None
    for obj in list(scene.objects):
        role = obj.loco.role
        if role == "CAR_SPAWN":
            me, _ = real_models.load_car_mesh(root, obj.loco.car_model)
            if me is None:
                continue
            if obj.type == "MESH":
                obj.data = me
                if obj.loco.car_use_paint:
                    real_models.apply_car_paint(obj, obj.loco.car_paint)
                counts["cars"] += 1
            else:
                # Replace Empty car spawn with real 3D mesh keeping transform & properties
                col = obj.users_collection[0] if obj.users_collection else scene.collection
                new_obj = bpy.data.objects.new(obj.name, me)
                new_obj.matrix_world = obj.matrix_world.copy()
                col.objects.link(new_obj)
                new_obj.loco.guid = obj.loco.guid
                new_obj.loco.role = "CAR_SPAWN"
                new_obj.loco.car_model = obj.loco.car_model
                new_obj.loco.car_driver = obj.loco.car_driver
                new_obj.loco.car_use_paint = obj.loco.car_use_paint
                new_obj.loco.car_paint = obj.loco.car_paint
                if obj.loco.car_use_paint:
                    real_models.apply_car_paint(new_obj, obj.loco.car_paint)
                bpy.data.objects.remove(obj, do_unlink=True)
                counts["cars"] += 1
        elif role in ("NPC_SPAWN", "PLAYER_SPAWN"):
            if ybot_me is None:
                ybot_me = real_models.load_ybot_mesh(root)
            if ybot_me is None:
                continue
            tint = (0.80, 0.79, 0.76) if role == "PLAYER_SPAWN" else tuple(obj.loco.npc_tint)
            trim = (0.92, 0.44, 0.08) if role == "PLAYER_SPAWN" else None
            if obj.type == "MESH":
                obj.data = ybot_me
                real_models.apply_ybot_tint(obj, tint, trim)
                counts["npcs"] += 1
            else:
                col = obj.users_collection[0] if obj.users_collection else scene.collection
                new_obj = bpy.data.objects.new(obj.name, ybot_me)
                new_obj.matrix_world = obj.matrix_world.copy()
                col.objects.link(new_obj)
                new_obj.loco.guid = obj.loco.guid
                new_obj.loco.role = role
                if role == "NPC_SPAWN":
                    new_obj.loco.npc_behaviour = obj.loco.npc_behaviour
                    new_obj.loco.npc_immortal = obj.loco.npc_immortal
                    new_obj.loco.npc_weapon = obj.loco.npc_weapon
                    new_obj.loco.npc_tint = obj.loco.npc_tint
                    new_obj.loco.npc_waypoints_json = obj.loco.npc_waypoints_json
                real_models.apply_ybot_tint(new_obj, tint, trim)
                bpy.data.objects.remove(obj, do_unlink=True)
                counts["npcs"] += 1
        elif role == "PLANT":
            prole = obj.loco.plant_role.strip()
            gpath = nature_map.get(prole)
            me = real_models.load_nature_mesh(gpath, prole) if gpath else None
            if me is not None and obj.type == "MESH":
                obj.data = me
                counts["plants"] += 1
    return counts
