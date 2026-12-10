"""Lossless scene.json -> Blender importer with smart Collections & shared unit meshes.

Converts any LocoLab scene.json (including dumps from C++ BuildAnimationTestLevel, BuildCityLevel, etc.)
into an organized, fast, fully editable .blend scene where every box, mesh, light, car, NPC, prop,
zone, cloud, fixture, decal, teleport pad, marker, and label is directly selectable and round-trips cleanly.
"""

import json
import math
from pathlib import Path

import bmesh
import bpy
from mathutils import Matrix, Quaternion, Vector

from . import foliage, real_models, terrain
from .assets_browser import (
    PROP_SPECS,
    build_car_proxy_object,
    build_npc_proxy_object,
    find_project_root,
    get_or_make_material,
    use_object_color,
)
from .coords import (
    blender_light_rot_from_game_dir,
    blender_rot_from_game_yaw,
    dir_to_blender,
    pos_to_blender,
    quat_to_blender,
    scale_to_blender,
)
from .props import PROP_PRESET_ITEMS, ensure_guid
from .util import problem
from .wmesh import import_wmesh_object, mesh_signature, sanitize_id

_PROP_LOOKUP = {p[0]: p for p in PROP_SPECS}
_VALID_PROP_PRESETS = {p[0] for p in PROP_PRESET_ITEMS}


_SURFACES = {"concrete", "asphalt", "brick", "wood", "metal", "stone", "plaster", "paint", "floor", "slab", "grain", "fabric", "rubber", "cast", "grass", "water"}


def _bounds_box_mesh(name: str, lo_g, hi_g):
    """A box mesh in archetype-local space spanning the game-space bounds (stand-in for a missing mesh)."""
    lo_b = pos_to_blender(lo_g)
    hi_b = pos_to_blender(hi_g)
    mn = Vector((min(lo_b.x, hi_b.x), min(lo_b.y, hi_b.y), min(lo_b.z, hi_b.z)))
    mx = Vector((max(lo_b.x, hi_b.x), max(lo_b.y, hi_b.y), max(lo_b.z, hi_b.z)))
    size = mx - mn
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Translation((mn + mx) * 0.5) @ Matrix.Diagonal((max(size.x, 0.01), max(size.y, 0.01), max(size.z, 0.01), 1.0)))
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(get_or_make_material("LocoMissingMesh", (0.9, 0.1, 0.6), roughness=0.9))
    return me


def _get_or_create_collection(parent_col, name: str):
    # Only this scene's own: one of that name in another scene would take the import there.
    existing = parent_col.children.get(name)
    if existing is not None:
        return existing
    col = bpy.data.collections.new(name)
    parent_col.children.link(col)
    return col


def _unit_mesh(shape: str):
    """Returns a shared unit-radius / [-1..1] mesh datablock with 1 per-object material slot."""
    mname = f"LocoUnit_{shape}"
    me = bpy.data.meshes.get(mname)
    if me is not None:
        return me
    bm = bmesh.new()
    if shape == "cylinder":
        bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=24, radius1=1.0, radius2=1.0, depth=2.0)
    elif shape == "sphere":
        bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=14, radius=1.0)
    else:
        bmesh.ops.create_cube(bm, size=2.0)
    me = bpy.data.meshes.new(mname)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(None)  # allows per-object material assignment on shared geometry
    return me


def _shared_box_material(b: dict):
    """One material per surface/glass/glow; the box's own colour lives in obj.color (exact, per object)."""
    glow = b.get("glow", [0.0, 0.0, 0.0])
    glass = bool(b.get("glass", False))
    surf = b.get("surface", "concrete")
    met = float(b.get("metallic", -1.0))
    rough = float(b.get("roughness", -1.0))
    g_key = f"{glow[0]:.2f}_{glow[1]:.2f}_{glow[2]:.2f}"
    mname = f"LocoBox_{surf}_{g_key}_{'G' if glass else 'S'}_{met:.2f}_{rough:.2f}"
    mat = bpy.data.materials.get(mname)
    if mat is not None:
        return mat
    eff_met = met if met >= 0.0 else (0.85 if surf == "metal" else 0.0)
    eff_rough = rough if rough >= 0.0 else (0.12 if glass else 0.38 if surf == "metal" else 0.72)
    mat = get_or_make_material(mname, (0.8, 0.8, 0.8), metallic=eff_met, roughness=eff_rough, alpha=0.35 if glass else 1.0, glow=glow)
    use_object_color(mat)
    return mat


def _classify_test_level_area(pos_g, is_test_level: bool, cols: dict):
    """Routes objects into logical Collections for BuildAnimationTestLevel (or default collection)."""
    if not is_test_level:
        return cols["root"]
    x, y, z = float(pos_g[0]), float(pos_g[1]), float(pos_g[2])
    if x >= 47.0:
        return cols["proving"]
    if x <= -240.0:
        return cols["night_yard"]
    if z <= -200.0:
        return cols["labs"]
    if x <= -60.0:
        return cols["apartment"]
    return cols["gym"]


def _load_car_meta_cache(project_root: Path) -> dict:
    cache = {}
    veh_dir = project_root / "assets" / "vehicles"
    if not veh_dir.is_dir():
        return cache
    for cdir in veh_dir.iterdir():
        cj = cdir / "car.json"
        if cj.is_file():
            try:
                jd = json.loads(cj.read_text(encoding="utf-8"))
                cache[cdir.name] = {
                    "boundsMin": jd.get("boundsMin", [-0.9, 0.0, -2.2]),
                    "boundsMax": jd.get("boundsMax", [0.9, 1.45, 2.2]),
                    "wheels": jd.get("wheels", []),
                    "wheelRadius": jd.get("wheelRadiusFront", 0.34),
                }
            except Exception:
                pass
    return cache


def clear_scene_contents(scene):
    """Empties this scene in place: its objects and collections go, unused data is purged.

    Not a file reload (wm.read_factory_settings): that reset the session to factory settings,
    turning add-ons off (this one too), dropping the keymap and preferences and killing timers.
    Objects and collections also used by another scene stay there.
    """
    others = [s for s in bpy.data.scenes if s != scene]
    in_other = {o.name for s in others for o in s.objects}
    for coll in list(scene.collection.children_recursive):
        if any(coll.name in {c.name for c in s.collection.children_recursive} for s in others):
            continue
        bpy.data.collections.remove(coll)
    for obj in list(scene.collection.objects) + [o for o in bpy.data.objects if o.users == 0]:
        if obj.name in in_other:
            if obj.name in scene.collection.objects:
                scene.collection.objects.unlink(obj)
        else:
            bpy.data.objects.remove(obj, do_unlink=True)
    bpy.data.orphans_purge(do_local_ids=True, do_linked_ids=False, do_recursive=True)


def import_scene_json_to_blender(scene, json_path: str, clear_scene: bool = True) -> dict:
    """Imports a LocoLab scene.json file into the given Blender scene."""
    jpath = Path(bpy.path.abspath(json_path)).resolve()
    if not jpath.is_file():
        raise FileNotFoundError(f"scene file not found: {jpath}")
    try:
        data = json.loads(jpath.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise ValueError(f"{jpath.name} is not valid JSON (line {exc.lineno}: {exc.msg})")
    base_dir = jpath.parent
    project_root = find_project_root(scene)

    if clear_scene:
        clear_scene_contents(scene)

    map_name = data.get("name", jpath.stem) or "imported_map"
    is_test_level = map_name in ("test_level", "animation")

    # Configure scene.loco properties
    sp = scene.loco
    sp.map_name = map_name
    sp.export_dir = str(base_dir)
    sp.project_root = str(project_root)
    sp.finished_look = bool(data.get("finished", False))
    sun = data.get("sunAngles", [0.0, 0.0])
    sp.sun_angles = (float(sun[0]), float(sun[1]))
    if "sunIntensity" in data:
        sp.sun_intensity = float(data["sunIntensity"])
    sp.physical_sky = bool(data.get("physicalSky", False))
    day = data.get("dayCycle") or {}
    sp.day_cycle = bool(day.get("on", False))
    sp.day_hour = float(day.get("hour", 12.0))
    sp.day_minutes = float(day.get("dayMinutes", 24.0))

    # Build organized Collections
    root_col = scene.collection
    if is_test_level:
        cols = {
            "root": root_col,
            "player": _get_or_create_collection(root_col, "00_Player_and_Pads"),
            "gym": _get_or_create_collection(root_col, "01_Gym_Arena"),
            "proving": _get_or_create_collection(root_col, "02_Proving_Ground"),
            "apartment": _get_or_create_collection(root_col, "03_Apartment"),
            "night_yard": _get_or_create_collection(root_col, "04_Night_Yard"),
            "labs": _get_or_create_collection(root_col, "05_PBR_and_Bake_Labs"),
            "props": _get_or_create_collection(root_col, "06_Gameplay_Props"),
            "npcs": _get_or_create_collection(root_col, "07_Gameplay_NPCs"),
            "cars": _get_or_create_collection(root_col, "08_Gameplay_Vehicles"),
            "markers": _get_or_create_collection(root_col, "09_Markers_and_Labels"),
            "volumes": _get_or_create_collection(root_col, "10_Zones_and_Volumes"),
        }
    else:
        c_geo = _get_or_create_collection(root_col, "01_Geometry")
        cols = {
            "root": c_geo,
            "player": _get_or_create_collection(root_col, "00_Spawns"),
            "gym": c_geo,
            "proving": c_geo,
            "apartment": c_geo,
            "night_yard": c_geo,
            "labs": c_geo,
            "props": _get_or_create_collection(root_col, "02_Props"),
            "npcs": _get_or_create_collection(root_col, "03_NPCs"),
            "cars": _get_or_create_collection(root_col, "04_Vehicles"),
            "markers": _get_or_create_collection(root_col, "05_Markers_and_Labels"),
            "volumes": _get_or_create_collection(root_col, "06_Zones_and_Volumes"),
        }

    # 1. Player Spawn (real 3D Y-Bot in player white/orange trim so human scale is immediate!)
    ps = data.get("playerSpawn", [0.0, 0.0, 0.0])
    pyaw = float(data.get("playerYaw", 0.0))
    ps_obj = build_npc_proxy_object(
        "PlayerSpawn",
        (0.80, 0.79, 0.76),
        pos_to_blender(ps),
        collection=cols["player"],
        project_root=project_root,
        trim=(0.92, 0.44, 0.08),
        role="PLAYER_SPAWN",
    )
    ps_obj.rotation_mode = "QUATERNION"
    ps_obj.rotation_quaternion = blender_rot_from_game_yaw(pyaw)

    # 2. Static Archetype Instances (.wmesh)
    # The archetype record (LOD chain, collider, distances) is kept on the mesh datablock and reused
    # by the exporter while the mesh stays as imported, so nothing the editor does not show is lost.
    arch_map = {a["id"]: a for a in data.get("archetypes", []) if a.get("id")}
    arch_mesh_cache = {}
    inst_count = 0
    for inst in data.get("instances", []):
        aid = inst.get("archetype", "")
        arch = arch_map.get(aid)
        iname = inst.get("name", aid) or aid or "instance"
        if not arch:
            problem(f"instance '{iname}': archetype '{aid}' is not in the file; skipped")
            continue
        tcol = _classify_test_level_area(inst.get("pos", [0, 0, 0]), is_test_level, cols)
        if aid not in arch_mesh_cache:
            hd_rel = arch["lods"][0].get("mesh", "") if arch.get("lods") else ""
            wpath = base_dir / hd_rel if hd_rel else None
            me = None
            if wpath is not None and wpath.is_file():
                try:
                    o_tmp = import_wmesh_object(wpath, name=aid, collection=tcol)
                    me = o_tmp.data
                    bpy.data.objects.remove(o_tmp, do_unlink=True)
                except Exception as exc:
                    problem(f"archetype '{aid}': could not read {wpath.name} ({exc}); using its bounds as a box")
            else:
                problem(f"archetype '{aid}': mesh file missing ({wpath or 'no LOD'}); using its bounds as a box")
            if me is None:
                me = _bounds_box_mesh(f"Missing_{aid}", arch.get("boundsMin", [-0.5, 0, -0.5]), arch.get("boundsMax", [0.5, 1, 0.5]))
            me["loco_arch"] = json.dumps(arch)
            me["loco_src_dir"] = str(base_dir)
            me["loco_sig"] = mesh_signature(me)
            arch_mesh_cache[aid] = me
        o = bpy.data.objects.new(iname, arch_mesh_cache[aid])
        o.location = pos_to_blender(inst.get("pos", [0, 0, 0]))
        tcol.objects.link(o)
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = quat_to_blender(inst.get("rot", [0, 0, 0, 1]))
        o.scale = scale_to_blender(inst.get("scale", [1, 1, 1]))
        o.loco.guid = inst.get("guid", "") or ensure_guid(o)
        o.loco.role = "INSTANCE"
        o.loco.archetype_id = aid
        o.loco.lod_bias = float(inst.get("lodBias", 1.0))
        o.loco.lod_dist_override = float(inst.get("lodDistOverride", 0.0))
        o.loco.room_name = inst.get("room", "")
        o.loco.collide = bool(inst.get("collide", True))
        o.loco.climbable = bool(inst.get("climbable", True))
        o.loco.cast_shadows = bool(inst.get("castShadows", True))
        o.loco.surface = arch.get("surface", "concrete") if arch.get("surface", "concrete") in _SURFACES else "concrete"
        if arch.get("lods"):
            o.loco.lod_distance = float(arch["lods"][0].get("distance", 0.0))
        o.hide_render = not bool(inst.get("visible", True))
        inst_count += 1

    # 2b. Occluders
    for oi, oc in enumerate(data.get("occluders", [])):
        obj = bpy.data.objects.new(oc.get("name", f"Occluder_{oi:03d}"), _unit_mesh("box"))
        obj.location = pos_to_blender(oc.get("center", [0, 0, 0]))
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = quat_to_blender(oc.get("rot", [0, 0, 0, 1]))
        obj.scale = scale_to_blender(oc.get("half", [0.5, 0.5, 0.5]))
        obj.display_type = "WIRE"
        obj.hide_render = True
        cols["volumes"].objects.link(obj)
        obj.loco.role = "OCCLUDER"
        obj.loco.guid = oc.get("guid", "") or ensure_guid(obj)

    # 3. Primitive Boxes (LevelBox) — shared unit meshes + per-object materials!
    box_count = 0
    for bi, b in enumerate(data.get("boxes", [])):
        shape = b.get("shape", "box")
        if shape not in ("box", "cylinder", "sphere"):
            shape = "box"
        me = _unit_mesh(shape)
        tcol = _classify_test_level_area(b.get("center", [0, 0, 0]), is_test_level, cols)
        obj = bpy.data.objects.new(f"Box_{bi:04d}_{b.get('surface', 'concrete')}", me)
        obj.location = pos_to_blender(b.get("center", [0, 0, 0]))
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = quat_to_blender(b.get("rot", [0, 0, 0, 1]))
        obj.scale = scale_to_blender(b.get("half", [0.5, 0.5, 0.5]))
        tcol.objects.link(obj)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = _shared_box_material(b)
        bc = b.get("color", [0.55, 0.55, 0.55])
        obj.color = (float(bc[0]), float(bc[1]), float(bc[2]), 1.0)

        lp = obj.loco
        lp.guid = b.get("guid", "") or f"box_{bi}"
        lp.role = "BOX"
        lp.box_shape = shape
        lp.surface = b.get("surface", "concrete")
        lp.collide = bool(b.get("collide", True))
        lp.climbable = bool(b.get("climbable", True))
        lp.box_walkway = bool(b.get("walkway", False))
        lp.box_friction = float(b.get("friction", 0.9))
        lp.box_glass = bool(b.get("glass", False))
        lp.box_shade = bool(b.get("shade", False))
        lp.box_bevel = float(b.get("bevel", 0.0))
        glow = b.get("glow", [0.0, 0.0, 0.0])
        lp.box_glow = (float(glow[0]), float(glow[1]), float(glow[2]))
        lp.box_metallic = float(b.get("metallic", -1.0))
        lp.box_roughness = float(b.get("roughness", -1.0))
        lp.box_clear_coat = float(b.get("clearCoat", 0.0))
        lp.box_clear_coat_roughness = float(b.get("clearCoatRoughness", 0.05))
        lp.box_anisotropy = float(b.get("anisotropy", 0.0))
        sheen = b.get("sheen", [0.0, 0.0, 0.0])
        lp.box_sheen = (float(sheen[0]), float(sheen[1]), float(sheen[2]))
        lp.box_porosity = float(b.get("porosity", 0.0))
        if not bool(b.get("visible", True)):
            obj.hide_render = True
            obj.display_type = "WIRE"
        box_count += 1

    # 4. Lights
    light_count = 0
    for li, l in enumerate(data.get("lights", [])):
        cone = float(l.get("cone", 0.0))
        ltype = "SPOT" if cone > 1e-4 else "POINT"
        ld = bpy.data.lights.new(f"Light_{li:02d}", type=ltype)
        col = l.get("color", [1.0, 1.0, 1.0])
        ld.color = (float(col[0]), float(col[1]), float(col[2]))
        intensity = float(l.get("intensity", 6.0))
        ld.energy = intensity * 40.0
        if ltype == "SPOT":
            ld.spot_size = min(math.pi, math.radians(2.0 * cone))  # the game's cone is the half angle in degrees
        obj = bpy.data.objects.new(f"Light_{li:02d}_{ltype}", ld)
        obj.location = pos_to_blender(l.get("pos", [0, 0, 0]))
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = blender_light_rot_from_game_dir(l.get("dir", [0.0, -1.0, 0.0]))
        tcol = _classify_test_level_area(l.get("pos", [0, 0, 0]), is_test_level, cols)
        tcol.objects.link(obj)
        obj.loco.guid = l.get("guid", "") or f"light_{li}"
        obj.loco.light_range = float(l.get("range", 8.0))
        obj.loco.light_haze = float(l.get("haze", 1.0))
        obj.loco.light_intensity_override = intensity
        light_count += 1

    # 5. Zones
    for zi, z in enumerate(data.get("zones", [])):
        zmin = z.get("min", [0, 0, 0])
        zmax = z.get("max", [1, 1, 1])
        mid = [0.5 * (zmin[i] + zmax[i]) for i in range(3)]
        half = [max(0.5 * (zmax[i] - zmin[i]), 0.05) for i in range(3)]
        obj = bpy.data.objects.new(f"Zone_{z.get('name', zi)}", _unit_mesh("box"))
        obj.location = pos_to_blender(mid)
        obj.scale = scale_to_blender(half)
        obj.display_type = "WIRE"
        obj.hide_render = True
        cols["volumes"].objects.link(obj)
        lp = obj.loco
        lp.role = "ZONE"
        lp.zone_name = z.get("name", f"zone_{zi}")
        lp.zone_night = bool(z.get("night", False))
        lp.zone_bands = bool(z.get("bands", True))
        lp.zone_open_sky = bool(z.get("openSky", False))
        lp.zone_ambient = float(z.get("ambient", 1.0))
        extra = {k: v for k, v in z.items() if k not in ("name", "min", "max", "night", "bands", "openSky", "ambient")}
        lp.extra_json = json.dumps(extra)
        ensure_guid(obj)

    # 6. Teleport Portals (LevelPortal)
    for pi, p in enumerate(data.get("portals", [])):
        obj = bpy.data.objects.new(f"Pad_{p.get('name', pi)}", _unit_mesh("cylinder"))
        rad = float(p.get("radius", 0.55))
        obj.location = pos_to_blender(p.get("pos", [0, 0, 0]))
        obj.scale = (rad, rad, 0.03)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = get_or_make_material("LocoTeleportPad", (0.25, 0.82, 1.0), glow=(0.4, 0.9, 1.2))
        tcol = cols["player"] if not is_test_level or abs(p.get("pos", [0])[0]) < 45.0 else _classify_test_level_area(p.get("pos", [0, 0, 0]), is_test_level, cols)
        tcol.objects.link(obj)
        obj.loco.role = "TELEPORT_PAD"
        obj.loco.marker_name = p.get("name", f"pad_{pi}")
        obj.loco.portal_target = p.get("to", "")
        obj.loco.portal_radius = rad
        ensure_guid(obj)

    # 7. MILO Interiors (Rooms & Portals)
    for interior in data.get("interiors", []):
        iname = interior.get("name", "Interior")
        for rm in interior.get("rooms", []):
            rmin, rmax = rm.get("min", [0, 0, 0]), rm.get("max", [1, 1, 1])
            mid = [0.5 * (rmin[i] + rmax[i]) for i in range(3)]
            half = [max(0.5 * (rmax[i] - rmin[i]), 0.05) for i in range(3)]
            obj = bpy.data.objects.new(f"Room_{rm.get('name', 'room')}", _unit_mesh("box"))
            obj.location = pos_to_blender(mid)
            obj.scale = scale_to_blender(half)
            obj.display_type = "WIRE"
            obj.hide_render = True
            cols["volumes"].objects.link(obj)
            obj.loco.guid = rm.get("guid", "") or ensure_guid(obj)
            obj.loco.role = "ROOM"
            obj.loco.interior_name = iname
            obj.loco.room_name = rm.get("name", "")
            obj.loco.timecycle = rm.get("timecycle", "")
        for pt in interior.get("portals", []):
            cs = pt.get("corners", [])
            if len(cs) >= 4:
                bm = bmesh.new()
                vs = [bm.verts.new(pos_to_blender(c)) for c in cs[:4]]
                bm.faces.new(vs)
                me = bpy.data.meshes.new(f"Portal_{pt.get('name', 'p')}")
                bm.to_mesh(me)
                bm.free()
                obj = bpy.data.objects.new(pt.get("name", "Portal"), me)
                obj.display_type = "WIRE"
                obj.hide_render = True
                cols["volumes"].objects.link(obj)
                obj.loco.guid = pt.get("guid", "") or ensure_guid(obj)
                obj.loco.role = "PORTAL"
                obj.loco.interior_name = iname
                obj.loco.portal_room_a = pt.get("roomA", "")
                obj.loco.portal_room_b = pt.get("roomB", "")
                obj.loco.portal_fade = float(pt.get("fadeDistance", 60.0))
                obj.loco.portal_enabled = bool(pt.get("enabled", True))
                obj.loco.portal_one_way = bool(pt.get("oneWay", False))

    # 8. Fixtures (LevelFixture — interactive doors & dispensers rendered as real multi-part meshes!)
    for fxi, fx in enumerate(data.get("fixtures", [])):
        bm = bmesh.new()
        parts = fx.get("parts", [])
        for part in parts:
            pc = pos_to_blender(part.get("center", [0, 0, 0]))
            ph = scale_to_blender(part.get("half", [0.1, 0.1, 0.1]))
            bmesh.ops.create_cube(bm, size=2.0, matrix=Matrix.Translation(pc) @ Matrix.Diagonal((ph.x, ph.y, ph.z, 1.0)))
        if not parts:
            bmesh.ops.create_cube(bm, size=0.5)
        me = bpy.data.meshes.new(f"Fixture_{fx.get('name', fxi)}")
        bm.to_mesh(me)
        bm.free()
        pcol = parts[0].get("color", [0.7, 0.7, 0.72]) if parts else [0.7, 0.7, 0.72]
        me.materials.append(get_or_make_material(f"LocoFixture_{fx.get('name', fxi)}", pcol, roughness=0.4))
        obj = bpy.data.objects.new(f"Fixture_{fx.get('name', fxi)}", me)
        obj.location = pos_to_blender(fx.get("pos", [0, 0, 0]))
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = quat_to_blender(fx.get("rot", [0, 0, 0, 1]))
        tcol = _classify_test_level_area(fx.get("pos", [0, 0, 0]), is_test_level, cols)
        tcol.objects.link(obj)
        obj.loco.role = "FIXTURE"
        obj.loco.extra_json = json.dumps(fx)
        ensure_guid(obj)

    # 9. Decals
    for di, d in enumerate(data.get("decals", [])):
        obj = bpy.data.objects.new(f"Decal_{di:02d}", _unit_mesh("cylinder"))
        rad = float(d.get("radius", 0.4))
        obj.location = pos_to_blender(d.get("pos", [0, 0, 0]))
        n_b = dir_to_blender(d.get("normal", [0, 1, 0]))
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = Vector((0.0, 0.0, 1.0)).rotation_difference(n_b)
        obj.scale = (rad, rad, 0.005)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = get_or_make_material(f"LocoDecal_{di}", d.get("color", [0.05, 0.05, 0.05]))
        tcol = _classify_test_level_area(d.get("pos", [0, 0, 0]), is_test_level, cols)
        tcol.objects.link(obj)
        obj.loco.role = "DECAL"
        obj.loco.extra_json = json.dumps(d)
        ensure_guid(obj)

    # 10. Volumetric Clouds
    for ci, cl in enumerate(data.get("clouds", [])):
        cmin, cmax = cl.get("min", [0, 0, 0]), cl.get("max", [10, 10, 10])
        mid = [0.5 * (cmin[i] + cmax[i]) for i in range(3)]
        half = [max(0.5 * (cmax[i] - cmin[i]), 0.5) for i in range(3)]
        obj = bpy.data.objects.new(f"Cloud_{ci:02d}", _unit_mesh("box"))
        obj.location = pos_to_blender(mid)
        obj.scale = scale_to_blender(half)
        obj.display_type = "WIRE"
        obj.hide_render = True
        cols["volumes"].objects.link(obj)
        lp = obj.loco
        lp.guid = cl.get("guid", "") or f"cloud_{ci}"
        lp.role = "CLOUD"
        lp.cloud_bank = bool(cl.get("bank", True))
        lp.cloud_coverage = float(cl.get("coverage", 0.5))
        lp.cloud_density = float(cl.get("density", 0.045))
        lp.cloud_billow = float(cl.get("billow", 60.0))
        cw = cl.get("wind", [0.8, 0.0, 0.3])
        lp.cloud_wind = (float(cw[0]), float(cw[1]), float(cw[2]))
        lp.cloud_seed = float(cl.get("seed", -1.0))

    # 11. Breakable Panels
    for pni, pn in enumerate(data.get("panels", [])):
        sz = pn.get("size", [1.0, 1.0])
        thick = float(pn.get("thickness", 0.006))
        obj = bpy.data.objects.new(pn.get("name", f"Panel_{pni}"), _unit_mesh("box"))
        obj.location = pos_to_blender(pn.get("center", [0, 0, 0]))
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = quat_to_blender(pn.get("rot", [0, 0, 0, 1]))
        obj.scale = scale_to_blender([0.5 * sz[0], 0.5 * sz[1], 0.5 * thick])
        tcol = _classify_test_level_area(pn.get("center", [0, 0, 0]), is_test_level, cols)
        tcol.objects.link(obj)
        obj.material_slots[0].link = "OBJECT"
        pcol = pn.get("color", [0.45, 0.32, 0.2])
        obj.material_slots[0].material = get_or_make_material(f"LocoPanel_{pn.get('kind', 'glass')}", pcol, alpha=0.45 if pn.get("kind") == "glass" else 1.0)
        obj.loco.role = "PANEL"
        obj.loco.panel_kind = pn.get("kind", "glass")
        obj.loco.panel_held = int(pn.get("held", 15))
        obj.loco.panel_color = (float(pcol[0]), float(pcol[1]), float(pcol[2]))
        obj.loco.panel_strength = float(pn.get("strength", 0.0))
        ensure_guid(obj)

    # 12. Water Volumes
    for wi, w in enumerate(data.get("water", [])):
        wmin, wmax = w.get("min", [-5, -5]), w.get("max", [5, 5])
        lvl = float(w.get("level", 0.0))
        cx, cz = 0.5 * (wmin[0] + wmax[0]), 0.5 * (wmin[1] + wmax[1])
        hx, hz = max(0.5 * (wmax[0] - wmin[0]), 0.5), max(0.5 * (wmax[1] - wmin[1]), 0.5)
        obj = bpy.data.objects.new(f"Water_{wi:02d}", _unit_mesh("box"))
        obj.location = pos_to_blender([cx, lvl - 0.5, cz])
        obj.scale = scale_to_blender([hx, 0.5, hz])
        cols["volumes"].objects.link(obj)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = get_or_make_material("LocoWater", w.get("tint", [0.1, 0.45, 0.42]), alpha=0.5)
        obj.loco.role = "WATER"
        obj.loco.extra_json = json.dumps({k: v for k, v in w.items() if k not in ("min", "max", "level")})
        ensure_guid(obj)

    # 13. Dynamic Physics Props & Weapons (PropSpawn)
    weapon_mesh_cache = {}
    prop_count = 0
    for pri, pr in enumerate(data.get("props", [])):
        pdef = pr.get("def", pr)
        preset = pdef.get("preset") or pdef.get("name", "crate")
        pos_b = pos_to_blender(pr.get("pos", [0, 0, 0]))
        rot_b = quat_to_blender(pr.get("rot", [0, 0, 0, 1]))

        wpath = project_root / "assets" / "weapons" / f"{preset}.wmesh"
        if preset == "loot_bag":
            wpath = project_root / "assets" / "props" / "duffel_heavy_black.wmesh"

        if wpath.is_file():
            if preset not in weapon_mesh_cache:
                o = import_wmesh_object(wpath, name=f"Prop_{pri:02d}_{preset}", location=pos_b, collection=cols["props"])
                weapon_mesh_cache[preset] = o.data
            else:
                o = bpy.data.objects.new(f"Prop_{pri:02d}_{preset}", weapon_mesh_cache[preset])
                o.location = pos_b
                cols["props"].objects.link(o)
        else:
            spec = _PROP_LOOKUP.get(preset)
            shape = spec[2] if spec else pdef.get("shape", "box")
            if shape not in ("box", "cylinder", "sphere"):
                shape = "box"
            half = spec[3] if spec else pdef.get("half", [0.15, 0.15, 0.15])
            col = pdef.get("color", spec[4] if spec else [0.65, 0.50, 0.30])
            o = bpy.data.objects.new(f"Prop_{pri:02d}_{preset}", _unit_mesh(shape))
            o.location = pos_b
            o.scale = scale_to_blender(half)
            cols["props"].objects.link(o)
            o.material_slots[0].link = "OBJECT"
            o.material_slots[0].material = get_or_make_material(f"LocoProp_{preset}", col)

        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = rot_b
        o.loco.role = "PROP_SPAWN"
        if preset in _VALID_PROP_PRESETS:
            o.loco.prop_preset = preset
            overrides = {k: v for k, v in pdef.items() if k not in ("preset", "name")}
            if overrides:
                o.loco.extra_json = json.dumps(pdef)
        else:
            o.loco.prop_preset = "custom"
            o.loco.extra_json = json.dumps(pdef)
        ensure_guid(o)
        prop_count += 1

    # 14. NPCs
    npc_count = 0
    for ni, n in enumerate(data.get("npcs", [])):
        tint = n.get("tint", [0.6, 0.6, 0.6])
        beh = n.get("behaviour", "idle")
        o = build_npc_proxy_object(f"NPC_{ni:02d}_{beh}", tint, pos_to_blender(n.get("pos", [0, 0, 0])), collection=cols["npcs"])
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = blender_rot_from_game_yaw(float(n.get("yaw", 0.0)))
        o.loco.npc_behaviour = beh if beh in ("idle", "patrol", "talk", "police") else "idle"
        o.loco.npc_immortal = bool(n.get("immortal", False))
        weap = n.get("weapon", "none")
        if weap:
            try:
                o.loco.npc_weapon = weap
            except Exception:
                o.loco.npc_weapon = "none"
        wps = n.get("waypoints", [])
        if wps:
            o.loco.npc_waypoints_json = json.dumps(wps)
        npc_count += 1

    # 15. Vehicles (CarSpawn)
    car_meta_cache = _load_car_meta_cache(project_root)
    car_count = 0
    for ci, c in enumerate(data.get("cars", [])):
        cid = c.get("car", "hatchback")
        cmeta = dict(car_meta_cache.get(cid, {}))
        if "paint" in c:
            cmeta["paint"] = c["paint"]
        o = build_car_proxy_object(cid, cmeta, pos_to_blender(c.get("pos", [0, 0, 0])), collection=cols["cars"], name=f"Car_{ci:02d}_{cid}")
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = blender_rot_from_game_yaw(float(c.get("yaw", 0.0)))
        o.loco.car_driver = bool(c.get("driver", False))
        if "paint" in c:
            pt = c["paint"]
            o.loco.car_use_paint = True
            o.loco.car_paint = (float(pt[0]), float(pt[1]), float(pt[2]))
        car_count += 1

    # 16. Markers & Labels
    for mi, m in enumerate(data.get("markers", [])):
        o = bpy.data.objects.new(f"Marker_{m.get('name', mi)}", None)
        o.empty_display_type = "ARROWS"
        o.empty_display_size = 0.45
        o.location = pos_to_blender(m.get("pos", [0, 0, 0]))
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = blender_rot_from_game_yaw(float(m.get("yaw", 0.0)))
        cols["markers"].objects.link(o)
        o.loco.role = "MARKER"
        o.loco.marker_name = m.get("name", f"marker_{mi}")
        ensure_guid(o)

    for lbi, lb in enumerate(data.get("labels", [])):
        o = bpy.data.objects.new(f"Label_{lbi:03d}", None)
        o.empty_display_type = "PLAIN_AXES"
        o.empty_display_size = 0.25
        o.location = pos_to_blender(lb.get("pos", [0, 0, 0]))
        cols["markers"].objects.link(o)
        o.loco.role = "LABEL"
        o.loco.label_text = lb.get("text", "")
        ensure_guid(o)

    # 17. Nature Plants (real 3D glTF models from assets/nature.json when available)
    nature_map = {}
    nat_json = project_root / "assets" / "nature.json"
    if nat_json.is_file():
        try:
            nd = json.loads(nat_json.read_text(encoding="utf-8"))
            nat_root = Path(nd.get("root", ""))
            for rkey, rrel in nd.get("roles", {}).items():
                if rkey.startswith("model."):
                    nature_map[rkey] = (nat_root / rrel) if nat_root else Path(rrel)
        except Exception:
            pass
    for pli, pl in enumerate(data.get("plants", [])):
        role = pl.get("role", "")
        sc = float(pl.get("scale", 1.0))
        real_me = real_models.load_nature_mesh(nature_map.get(role), role) if role in nature_map else None
        if real_me is not None:
            o = bpy.data.objects.new(f"Plant_{pli:03d}_{sanitize_id(role)}", real_me)
            o.scale = (sc, sc, sc)
        else:
            o = bpy.data.objects.new(f"Plant_{pli:03d}_{sanitize_id(role or 'plant')}", _unit_mesh("cylinder"))
            o.scale = (0.6 * sc, 0.6 * sc, 1.5 * sc)
            o.material_slots[0].link = "OBJECT"
            o.material_slots[0].material = get_or_make_material("LocoNat_Foliage", (0.20, 0.46, 0.16))
        o.location = pos_to_blender(pl.get("pos", [0, 0, 0]))
        o.rotation_mode = "QUATERNION"
        o.rotation_quaternion = blender_rot_from_game_yaw(float(pl.get("yaw", 0.0)))
        cols["root"].objects.link(o)
        o.loco.role = "PLANT"
        o.loco.plant_role = role
        o.loco.plant_variant = int(pl.get("variant", 0))
        o.loco.cast_shadows = bool(pl.get("shadows", True))
        ensure_guid(o)

    # 18. Terrain (height map + the grid it was shaped on)
    for te in data.get("terrain", []):
        terrain.import_terrain(bpy.context, te, base_dir, cols["root"])
    for fe in data.get("foliage", []):
        foliage.import_foliage(bpy.context, fe, base_dir, cols["root"])

    return {
        "map_name": map_name,
        "terrain": len(data.get("terrain", [])),
        "instances": inst_count,
        "boxes": box_count,
        "lights": light_count,
        "props": prop_count,
        "npcs": npc_count,
        "cars": car_count,
        "markers": len(data.get("markers", [])),
        "labels": len(data.get("labels", [])),
    }
