"""4-stage REX-inspired map exporter: Filter -> Convert -> Process -> Serialize.

Exports a Blender scene into LocoLab's scene.json + meshes/*.wmesh + textures/:
- Archetypes with XRef source tracking (Blender Library Linking) and HD..SLOD4 LOD chains
- Persistent-GUID Instances with world transforms and room assignment
- Bullet colliders (TriangleMesh @hd, custom Mesh, Box, Compound from child Collider proxies)
- MILO Interiors (Rooms and 4-vertex Portals)
- Full Level primitives: Boxes (with PBR overrides), Lights, Zones, Teleport Pads, Fixtures,
  Decals, Breakable Panels, Water Volumes, Volumetric Clouds, Nature Plants, Props, Cars,
  NPCs (with weapons & patrol waypoints), Markers, and 3D Labels.
"""

import json
import math
import time
from pathlib import Path

import bpy
from mathutils import Vector

from .coords import (
    blender_light_dir_to_game,
    game_yaw_from_blender_rot,
    matrix_to_game_trs,
    pos_to_game,
)
from . import foliage, terrain
from .props import deduplicate_guids, ensure_guid
from .util import problem
from .wmesh import copy_mesh_files, export_object_wmesh, mesh_signature, sanitize_id

LOD_ORDER = {"HD": 0, "LOD": 1, "SLOD1": 2, "SLOD2": 3, "SLOD3": 4, "SLOD4": 5}


def _world_bounds_game(obj):
    lo = [1e30, 1e30, 1e30]
    hi = [-1e30, -1e30, -1e30]
    for corner in obj.bound_box:
        p = pos_to_game(obj.matrix_world @ Vector(corner))
        for i in range(3):
            lo[i] = min(lo[i], p[i])
            hi[i] = max(hi[i], p[i])
    return lo, hi


def _local_half_extents_game(obj):
    lo = [1e30, 1e30, 1e30]
    hi = [-1e30, -1e30, -1e30]
    for corner in obj.bound_box:
        p = pos_to_game(Vector(corner))
        for i in range(3):
            lo[i] = min(lo[i], p[i])
            hi[i] = max(hi[i], p[i])
    return [max(0.5 * (hi[i] - lo[i]), 0.002) for i in range(3)]


def _object_base_color(obj, fallback=(0.55, 0.55, 0.55)):
    mat = None
    slot_mat = obj.material_slots[0].material if obj.material_slots else None
    if slot_mat is not None and slot_mat.get("loco_object_color"):
        return [float(obj.color[0]), float(obj.color[1]), float(obj.color[2])]
    if obj.material_slots and obj.material_slots[0].material:
        mat = obj.material_slots[0].material
    elif obj.type == "MESH" and obj.data and obj.data.materials and obj.data.materials[0]:
        mat = obj.data.materials[0]
    if mat is not None:
        if mat.node_tree:
            bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
            if bsdf and bsdf.inputs.get("Base Color"):
                c = bsdf.inputs["Base Color"].default_value
                return [float(c[0]), float(c[1]), float(c[2])]
        if hasattr(mat, "diffuse_color"):
            c = mat.diffuse_color
            return [float(c[0]), float(c[1]), float(c[2])]
    return [float(fallback[0]), float(fallback[1]), float(fallback[2])]


def _parse_extra_json(obj) -> dict:
    raw = obj.loco.extra_json.strip()
    if not raw:
        return {}
    try:
        parsed = json.loads(raw)
        return parsed if isinstance(parsed, dict) else {}
    except Exception:
        return {}


def _archetype_key(obj) -> str:
    if obj.loco.archetype_id.strip():
        return sanitize_id(obj.loco.archetype_id)
    if obj.data and getattr(obj.data, "library", None):
        lib = Path(obj.data.library.filepath).stem
        return sanitize_id(f"{lib}_{obj.data.name}")
    if obj.type == "MESH" and obj.data:
        return sanitize_id(obj.data.name)
    return sanitize_id(obj.name)


def _portal_corners_game(obj):
    if obj.type == "MESH" and obj.data and len(obj.data.polygons) > 0:
        poly = obj.data.polygons[0]
        if len(poly.vertices) >= 4:
            return [pos_to_game(obj.matrix_world @ obj.data.vertices[vi].co) for vi in poly.vertices[:4]]
    lo, hi = _world_bounds_game(obj)
    return [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], lo[2]],
    ]


def _auto_room_for_point(pos_g, rooms_list):
    for room in rooms_list:
        rmin, rmax = room["min"], room["max"]
        if (
            rmin[0] <= pos_g[0] <= rmax[0]
            and rmin[1] <= pos_g[1] <= rmax[1]
            and rmin[2] <= pos_g[2] <= rmax[2]
        ):
            return room["guid"] or room["name"]
    return ""


def _eval_sig(obj) -> str:
    """Signature of the mesh as evaluated (modifiers applied): a LOD made by Decimate changes with its ratio."""
    depsgraph = bpy.context.evaluated_depsgraph_get()
    ev = obj.evaluated_get(depsgraph)
    me = ev.to_mesh()
    try:
        return mesh_signature(me)
    finally:
        ev.to_mesh_clear()


def _lod_sigs(lod_objs) -> dict:
    return {o.loco.lod_level: [_eval_sig(o), round(float(o.loco.lod_distance), 3)] for o in lod_objs if o.type == "MESH"}


def _reuse_archetype(obj, arch_id, out_dir, lod_children, collider_children):
    """Returns the stored archetype record of obj's mesh when the mesh is unchanged, else None.

    Imported meshes carry the record from the file (LOD chain, collider, distances); meshes this
    exporter wrote carry the record of that export. Either way the files are copied to out_dir when
    they live elsewhere, so an unchanged mesh is never exported again.
    """
    me = obj.data if obj.type == "MESH" else None
    if me is None or "loco_arch" not in me or collider_children.get(obj.name):
        return None
    try:
        stored_lods = json.loads(me.get("loco_lod_sigs", "{}"))
    except Exception:
        stored_lods = {}
    if stored_lods != _lod_sigs(lod_children.get(obj.name, [])):
        return None
    mode = me.get("loco_collider_mode", "AUTO")
    if obj.loco.collider != mode:
        return None
    try:
        if me.get("loco_sig", "") != mesh_signature(me):
            return None
        arch = json.loads(me["loco_arch"])
    except Exception:
        return None
    src_dir = Path(me.get("loco_src_dir", "") or out_dir)
    rels = [l.get("mesh", "") for l in arch.get("lods", []) if l.get("mesh")]
    col = arch.get("collider", {})
    if col.get("mesh") and col.get("mesh") != "@hd":
        rels.append(col["mesh"])
    for rel in rels:
        if not copy_mesh_files(src_dir, out_dir, rel) and not (out_dir / rel).is_file():
            if me.name.startswith("Missing_"):
                problem(f"archetype '{arch_id}': {rel} is still missing; the scene keeps pointing at it")
                continue
            return None
    arch["id"] = arch_id
    arch["surface"] = obj.loco.surface
    arch["climbable"] = bool(obj.loco.climbable)
    if arch.get("lods"):
        arch["lods"][0]["distance"] = float(obj.loco.lod_distance)
    return arch


def export_scene(scene, out_dir_path: str) -> dict:
    """Runs the full REX export pipeline and writes scene.json + meshes/*.wmesh."""
    started = time.time()
    # World matrices of objects made through bpy.data are stale until the view layer updates.
    try:
        bpy.context.view_layer.update()
    except Exception:
        pass
    deduplicate_guids(scene)

    out_dir = Path(bpy.path.abspath(out_dir_path)).resolve()
    meshes_dir = out_dir / "meshes"
    out_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir.mkdir(parents=True, exist_ok=True)

    sc_props = scene.loco
    export_textures = bool(sc_props.export_textures)
    max_tex = int(sc_props.max_texture_size)

    # ------------------------------------------------------------------
    # Stage 1: Filter — partition scene objects by role & LOD hierarchy
    # ------------------------------------------------------------------
    lod_children = {}
    collider_children = {}
    instances_src = []
    boxes_src = []
    occluders_src = []
    rooms_src = []
    portals_src = []
    panels_src = []
    water_src = []
    lights_src = []
    zones_src = []
    pads_src = []
    fixtures_src = []
    decals_src = []
    clouds_src = []
    plants_src = []
    terrain_src = []
    foliage_src = []
    props_src = []
    cars_src = []
    npcs_src = []
    markers_src = []
    labels_src = []
    player_spawn_obj = None

    for obj in scene.objects:
        role = obj.loco.role
        if role == "IGNORE":
            continue
        ensure_guid(obj)

        if obj.type == "LIGHT":
            lights_src.append(obj)
            continue

        if role == "INSTANCE":
            if obj.loco.lod_level != "HD" and obj.loco.lod_parent is not None:
                lod_children.setdefault(obj.loco.lod_parent.name, []).append(obj)
            elif obj.type == "MESH":
                instances_src.append(obj)
        elif role == "COLLIDER":
            if obj.parent is not None:
                collider_children.setdefault(obj.parent.name, []).append(obj)
        elif role == "BOX":
            boxes_src.append(obj)
        elif role == "OCCLUDER":
            occluders_src.append(obj)
        elif role == "ROOM":
            rooms_src.append(obj)
        elif role == "PORTAL":
            portals_src.append(obj)
        elif role == "PANEL":
            panels_src.append(obj)
        elif role == "WATER":
            water_src.append(obj)
        elif role == "ZONE":
            zones_src.append(obj)
        elif role == "TELEPORT_PAD":
            pads_src.append(obj)
        elif role == "FIXTURE":
            fixtures_src.append(obj)
        elif role == "DECAL":
            decals_src.append(obj)
        elif role == "CLOUD":
            clouds_src.append(obj)
        elif role == "PLANT":
            plants_src.append(obj)
        elif role == "TERRAIN":
            if obj.type == "MESH":
                terrain_src.append(obj)
        elif role == "FOLIAGE":
            if obj.type == "MESH":
                foliage_src.append(obj)
        elif role == "PROP_SPAWN":
            props_src.append(obj)
        elif role == "PLAYER_SPAWN":
            player_spawn_obj = obj
        elif role == "CAR_SPAWN":
            cars_src.append(obj)
        elif role == "NPC_SPAWN":
            npcs_src.append(obj)
        elif role == "MARKER":
            markers_src.append(obj)
        elif role == "LABEL":
            labels_src.append(obj)

    # ------------------------------------------------------------------
    # Stage 2: Convert — MILO interiors (rooms & portals)
    # ------------------------------------------------------------------
    interiors_map = {}
    all_rooms_flat = []

    def get_interior(name: str):
        key = name.strip() or "Interior_Default"
        if key not in interiors_map:
            interiors_map[key] = {
                "guid": f"int_{sanitize_id(key)}",
                "name": key,
                "min": [1e30, 1e30, 1e30],
                "max": [-1e30, -1e30, -1e30],
                "rooms": [],
                "portals": [],
            }
        return interiors_map[key]

    for obj in rooms_src:
        lo, hi = _world_bounds_game(obj)
        iname = obj.loco.interior_name.strip() or (obj.parent.name if obj.parent else "Interior_Default")
        interior = get_interior(iname)
        room = {
            "guid": ensure_guid(obj),
            "name": obj.loco.room_name.strip() or obj.name,
            "min": lo,
            "max": hi,
        }
        if obj.loco.timecycle.strip():
            room["timecycle"] = obj.loco.timecycle.strip()
        interior["rooms"].append(room)
        all_rooms_flat.append(room)
        for i in range(3):
            interior["min"][i] = min(interior["min"][i], lo[i])
            interior["max"][i] = max(interior["max"][i], hi[i])

    for obj in portals_src:
        iname = obj.loco.interior_name.strip() or (obj.parent.name if obj.parent else "Interior_Default")
        interior = get_interior(iname)
        portal = {
            "guid": ensure_guid(obj),
            "name": obj.name,
            "roomA": obj.loco.portal_room_a.strip(),
            "roomB": obj.loco.portal_room_b.strip(),
            "corners": _portal_corners_game(obj),
            "fadeDistance": float(obj.loco.portal_fade),
            "enabled": bool(obj.loco.portal_enabled),
            "oneWay": bool(obj.loco.portal_one_way),
        }
        interior["portals"].append(portal)

    interiors_out = []
    for interior in interiors_map.values():
        if interior["min"][0] > interior["max"][0]:
            interior["min"] = [0.0, 0.0, 0.0]
            interior["max"] = [0.0, 0.0, 0.0]
        interiors_out.append(interior)

    # ------------------------------------------------------------------
    # Stage 3: Process — Archetypes, LOD chains, Colliders, Instances
    # ------------------------------------------------------------------
    archetypes_map = {}
    instances_out = []
    warnings = []
    total_tris = 0

    reused = 0
    for obj in instances_src:
        arch_id = _archetype_key(obj)
        if arch_id not in archetypes_map:
            kept = _reuse_archetype(obj, arch_id, out_dir, lod_children, collider_children)
            if kept is not None:
                archetypes_map[arch_id] = kept
                reused += 1
        if arch_id not in archetypes_map:
            hd_rel = f"meshes/{arch_id}_hd.wmesh"
            lo, hi, tris = export_object_wmesh(obj, out_dir / hd_rel, export_textures, max_tex)
            total_tris += tris
            lods = [{
                "level": obj.loco.lod_level,
                "mesh": hd_rel,
                "distance": float(obj.loco.lod_distance),
            }]

            for lod_obj in lod_children.get(obj.name, []):
                if lod_obj.type != "MESH":
                    continue
                lv = lod_obj.loco.lod_level
                lod_rel = f"meshes/{arch_id}_{lv.lower()}.wmesh"
                _, _, ltris = export_object_wmesh(lod_obj, out_dir / lod_rel, export_textures, max_tex)
                total_tris += ltris
                lods.append({
                    "level": lv,
                    "mesh": lod_rel,
                    "distance": float(lod_obj.loco.lod_distance),
                })

            lods.sort(key=lambda e: LOD_ORDER.get(e["level"], 0))

            col_mode = obj.loco.collider
            proxies = collider_children.get(obj.name, [])
            collider = {"kind": "none"}
            if col_mode == "NONE" or not obj.loco.collide:
                collider = {"kind": "none"}
            elif col_mode == "COMPOUND" or (col_mode == "AUTO" and proxies):
                parts = []
                inv_parent = obj.matrix_world.inverted()
                for pr in proxies:
                    rel_mat = inv_parent @ pr.matrix_world
                    p_pos, p_rot, p_sc = matrix_to_game_trs(rel_mat)
                    half = _local_half_extents_game(pr)
                    half = [half[i] * p_sc[i] for i in range(3)]
                    parts.append({"kind": "box", "pos": p_pos, "rot": p_rot, "half": half})
                if parts:
                    collider = {"kind": "compound", "parts": parts}
                else:
                    warnings.append(f"{arch_id}: COMPOUND collider has no child Role=Collider proxies; falling back to @hd mesh")
                    collider = {"kind": "mesh", "mesh": "@hd"}
            elif col_mode == "BOX":
                mid = [0.5 * (lo[i] + hi[i]) for i in range(3)]
                half = [max(0.5 * (hi[i] - lo[i]), 0.01) for i in range(3)]
                has_offset = any(abs(c) > 1e-4 for c in mid)
                collider = {
                    "kind": "compound" if has_offset else "box",
                    "parts": [{"kind": "box", "pos": mid, "rot": [0.0, 0.0, 0.0, 1.0], "half": half}],
                }
            else:
                if proxies and proxies[0].type == "MESH":
                    col_rel = f"meshes/{arch_id}_col.wmesh"
                    export_object_wmesh(proxies[0], out_dir / col_rel, False, max_tex)
                    collider = {"kind": "mesh", "mesh": col_rel}
                else:
                    collider = {"kind": "mesh", "mesh": "@hd"}

            source_ref = ""
            if obj.library:
                source_ref = obj.library.filepath
            elif obj.data and getattr(obj.data, "library", None):
                source_ref = obj.data.library.filepath

            archetypes_map[arch_id] = {
                "id": arch_id,
                "source": source_ref,
                "surface": obj.loco.surface,
                "climbable": bool(obj.loco.climbable),
                "boundsMin": lo,
                "boundsMax": hi,
                "lods": lods,
                "collider": collider,
            }
            if tris <= 0:
                problem(f"'{obj.name}': mesh has no triangles; exported empty")
            elif not proxies and obj.data is not None and obj.data.library is None:
                # Remember what was written so the next export can skip this mesh while it is unchanged.
                try:
                    obj.data["loco_arch"] = json.dumps(archetypes_map[arch_id])
                    obj.data["loco_src_dir"] = str(out_dir)
                    obj.data["loco_sig"] = mesh_signature(obj.data)
                    obj.data["loco_collider_mode"] = obj.loco.collider
                    obj.data["loco_lod_sigs"] = json.dumps(_lod_sigs(lod_children.get(obj.name, [])))
                except Exception:
                    pass

        pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
        room = obj.loco.room_name.strip()
        if not room and all_rooms_flat:
            room = _auto_room_for_point(pos, all_rooms_flat)

        inst = {
            "guid": ensure_guid(obj),
            "name": obj.name,
            "archetype": arch_id,
            "pos": pos,
            "rot": rot,
            "scale": scale,
            "lodBias": float(obj.loco.lod_bias),
            "lodDistOverride": float(obj.loco.lod_dist_override),
            "visible": not obj.hide_render,
            "collide": bool(obj.loco.collide),
            "climbable": bool(obj.loco.climbable),
            "castShadows": bool(obj.loco.cast_shadows),
        }
        if room:
            inst["room"] = room
        instances_out.append(inst)

    # Primitive boxes (LevelBox)
    boxes_out = []
    for obj in boxes_src:
        lp = obj.loco
        pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
        half = _local_half_extents_game(obj)
        half = [half[i] * scale[i] for i in range(3)]
        b_out = {
            "guid": ensure_guid(obj),
            "center": pos,
            "half": half,
            "rot": rot,
            "color": _object_base_color(obj),
            "surface": lp.surface,
            "collide": bool(lp.collide),
            "walkway": bool(lp.box_walkway),
            "friction": float(lp.box_friction),
            "climbable": bool(lp.climbable),
            "visible": not obj.hide_render,
            "glass": bool(lp.box_glass),
            "glow": [float(lp.box_glow[0]), float(lp.box_glow[1]), float(lp.box_glow[2])],
            "shape": lp.box_shape,
            "shade": bool(lp.box_shade),
            "bevel": float(lp.box_bevel),
        }
        if lp.box_metallic >= 0.0:
            b_out["metallic"] = float(lp.box_metallic)
        if lp.box_roughness >= 0.0:
            b_out["roughness"] = float(lp.box_roughness)
        if lp.box_clear_coat > 0.0:
            b_out["clearCoat"] = float(lp.box_clear_coat)
        if abs(lp.box_clear_coat_roughness - 0.05) > 1e-4:
            b_out["clearCoatRoughness"] = float(lp.box_clear_coat_roughness)
        if lp.box_anisotropy != 0.0:
            b_out["anisotropy"] = float(lp.box_anisotropy)
        if any(abs(c) > 1e-4 for c in lp.box_sheen):
            b_out["sheen"] = [float(lp.box_sheen[0]), float(lp.box_sheen[1]), float(lp.box_sheen[2])]
        if lp.box_porosity > 0.0:
            b_out["porosity"] = float(lp.box_porosity)
        boxes_out.append(b_out)

    # Occluders
    occluders_out = []
    for obj in occluders_src:
        pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
        half = _local_half_extents_game(obj)
        half = [half[i] * scale[i] for i in range(3)]
        occluders_out.append({
            "guid": ensure_guid(obj),
            "name": obj.name,
            "kind": "box",
            "center": pos,
            "half": half,
            "rot": rot,
        })

    # Lights
    lights_out = []
    for obj in lights_src:
        ld = obj.data
        pos, _, _ = matrix_to_game_trs(obj.matrix_world)
        rot_b = obj.matrix_world.to_quaternion()
        cone_rad = 0.0
        if ld.type == "SPOT":
            cone_rad = math.degrees(float(ld.spot_size) * 0.5)  # the game reads the half angle in degrees
        elif ld.type == "SUN":
            continue
        ovr = float(obj.loco.light_intensity_override)
        if ovr > 0.0 and abs(float(ld.energy) - ovr * 40.0) < 0.05:
            intensity = ovr
        else:
            intensity = max(0.05, float(ld.energy) / 40.0)
        lights_out.append({
            "guid": ensure_guid(obj),
            "pos": pos,
            "color": [float(ld.color[0]), float(ld.color[1]), float(ld.color[2])],
            "intensity": intensity,
            "range": float(obj.loco.light_range),
            "dir": blender_light_dir_to_game(rot_b),
            "cone": cone_rad,
            "haze": float(obj.loco.light_haze),
        })

    # Zones
    zones_out = []
    for obj in zones_src:
        lo, hi = _world_bounds_game(obj)
        z = _parse_extra_json(obj)
        z["name"] = obj.loco.zone_name.strip() or obj.name
        z["min"] = lo
        z["max"] = hi
        z["night"] = bool(obj.loco.zone_night)
        z["bands"] = bool(obj.loco.zone_bands)
        z["openSky"] = bool(obj.loco.zone_open_sky)
        z["ambient"] = float(obj.loco.zone_ambient)
        zones_out.append(z)

    # Teleport pads (LevelPortal)
    pads_out = []
    for obj in pads_src:
        pos, _, _ = matrix_to_game_trs(obj.matrix_world)
        pads_out.append({
            "name": obj.loco.marker_name.strip() or obj.name,
            "pos": pos,
            "radius": float(obj.loco.portal_radius),
            "to": obj.loco.portal_target.strip(),
        })

    # Fixtures
    fixtures_out = []
    for obj in fixtures_src:
        fx = _parse_extra_json(obj)
        pos, rot, _ = matrix_to_game_trs(obj.matrix_world)
        fx["pos"] = pos
        fx["rot"] = rot
        if not fx.get("name"):
            fx["name"] = obj.name
        fixtures_out.append(fx)

    # Decals
    decals_out = []
    for obj in decals_src:
        d = _parse_extra_json(obj)
        pos, _, sc = matrix_to_game_trs(obj.matrix_world)
        d["pos"] = pos
        if "radius" not in d:
            d["radius"] = max(sc[0], sc[2])
        decals_out.append(d)

    # Volumetric clouds
    clouds_out = []
    for obj in clouds_src:
        lo, hi = _world_bounds_game(obj)
        lp = obj.loco
        cl = _parse_extra_json(obj)
        cl["guid"] = ensure_guid(obj)
        cl["bank"] = bool(lp.cloud_bank)
        cl["min"] = lo if lp.cloud_bank else [0.0, float(lo[1]) if lo[1] > 100.0 else 950.0, 0.0]
        cl["max"] = hi if lp.cloud_bank else [0.0, float(hi[1]) if hi[1] > 200.0 else 2100.0, 0.0]
        cl["coverage"] = float(lp.cloud_coverage)
        cl["density"] = float(lp.cloud_density)
        cl["billow"] = float(lp.cloud_billow)
        cl["wind"] = [float(lp.cloud_wind[0]), float(lp.cloud_wind[1]), float(lp.cloud_wind[2])]
        cl["seed"] = float(lp.cloud_seed)
        clouds_out.append(cl)

    # Nature plants
    plants_out = []
    for obj in plants_src:
        pos, _, sc = matrix_to_game_trs(obj.matrix_world)
        role = obj.loco.plant_role.strip()
        if not role:
            continue
        plants_out.append({
            "role": role,
            "variant": int(obj.loco.plant_variant),
            "pos": pos,
            "yaw": game_yaw_from_blender_rot(obj.matrix_world.to_quaternion()),
            "scale": float(max(0.05, (sc[0] + sc[1] + sc[2]) / 3.0)),
            "shadows": bool(obj.loco.cast_shadows),
        })

    # Breakable panels
    panels_out = []
    for obj in panels_src:
        pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
        half = _local_half_extents_game(obj)
        panels_out.append({
            "name": obj.name,
            "center": pos,
            "rot": rot,
            "size": [max(2.0 * half[0] * scale[0], 0.1), max(2.0 * half[1] * scale[1], 0.1)],
            "thickness": max(2.0 * half[2] * scale[2], 0.006),
            "kind": obj.loco.panel_kind,
            "color": [float(obj.loco.panel_color[0]), float(obj.loco.panel_color[1]), float(obj.loco.panel_color[2])],
            "held": int(obj.loco.panel_held),
            "strength": float(obj.loco.panel_strength),
        })

    # Water volumes
    water_out = []
    for obj in water_src:
        lo, hi = _world_bounds_game(obj)
        w = _parse_extra_json(obj)
        w["min"] = [lo[0], lo[2]]
        w["max"] = [hi[0], hi[2]]
        w["level"] = hi[1]
        water_out.append(w)

    # Dynamic props & weapon pickups
    props_out = []
    for obj in props_src:
        pos, rot, _ = matrix_to_game_trs(obj.matrix_world)
        extra = _parse_extra_json(obj)
        if obj.loco.prop_preset != "custom":
            pdef = dict(extra)
            pdef["preset"] = obj.loco.prop_preset
            if "name" not in pdef:
                pdef["name"] = obj.loco.prop_preset
        else:
            pdef = extra or {"name": obj.name}
        props_out.append({"def": pdef, "pos": pos, "rot": rot})

    # Player, Cars, NPCs, Markers, Labels
    player_spawn = [0.0, 0.05, 0.0]
    player_yaw = 0.0
    if player_spawn_obj is not None:
        player_spawn, _, _ = matrix_to_game_trs(player_spawn_obj.matrix_world)
        player_yaw = game_yaw_from_blender_rot(player_spawn_obj.matrix_world.to_quaternion())

    cars_out = []
    for obj in cars_src:
        pos, _, _ = matrix_to_game_trs(obj.matrix_world)
        c_out = {
            "car": obj.loco.car_model,
            "pos": pos,
            "yaw": game_yaw_from_blender_rot(obj.matrix_world.to_quaternion()),
            "driver": bool(obj.loco.car_driver),
        }
        if obj.loco.car_use_paint:
            c_out["paint"] = [float(obj.loco.car_paint[0]), float(obj.loco.car_paint[1]), float(obj.loco.car_paint[2])]
        cars_out.append(c_out)

    npcs_out = []
    for obj in npcs_src:
        pos, _, _ = matrix_to_game_trs(obj.matrix_world)
        n_out = {
            "pos": pos,
            "yaw": game_yaw_from_blender_rot(obj.matrix_world.to_quaternion()),
            "behaviour": obj.loco.npc_behaviour,
            "tint": [float(obj.loco.npc_tint[0]), float(obj.loco.npc_tint[1]), float(obj.loco.npc_tint[2])],
            "immortal": bool(obj.loco.npc_immortal),
        }
        if obj.loco.npc_weapon and obj.loco.npc_weapon != "none":
            n_out["weapon"] = obj.loco.npc_weapon
        if obj.loco.npc_waypoints_json.strip():
            try:
                wps = json.loads(obj.loco.npc_waypoints_json)
                if isinstance(wps, list) and wps:
                    n_out["waypoints"] = wps
            except Exception:
                pass
        npcs_out.append(n_out)

    markers_out = []
    for obj in markers_src:
        pos, _, _ = matrix_to_game_trs(obj.matrix_world)
        markers_out.append({
            "name": obj.loco.marker_name.strip() or obj.name,
            "pos": pos,
            "yaw": game_yaw_from_blender_rot(obj.matrix_world.to_quaternion()),
        })

    terrain_out = []
    for obj in terrain_src:
        entry = terrain.export_terrain(obj, out_dir, ensure_guid(obj), warnings)
        if entry is not None:
            terrain_out.append(entry)
    foliage_out = []
    for obj in foliage_src:
        entry = foliage.export_foliage(obj, out_dir, ensure_guid(obj), warnings)
        if entry is not None:
            foliage_out.append(entry)

    labels_out = []
    for obj in labels_src:
        pos, _, _ = matrix_to_game_trs(obj.matrix_world)
        txt = obj.loco.label_text.strip() or obj.name
        labels_out.append({"pos": pos, "text": txt})

    # ------------------------------------------------------------------
    # Stage 4: Serialize — write scene.json
    # ------------------------------------------------------------------
    # The sun's strength, the physical sky and the day's clock, written only where they differ
    # from a map without them (the game's own sun, the photographed sky, no clock).
    sky_fields = {}
    if abs(float(sc_props.sun_intensity) - 3.6) > 1e-4:
        sky_fields["sunIntensity"] = float(sc_props.sun_intensity)
    if sc_props.physical_sky:
        sky_fields["physicalSky"] = True
    if sc_props.day_cycle or abs(sc_props.day_hour - 12.0) > 1e-4 or abs(sc_props.day_minutes - 24.0) > 1e-4:
        sky_fields["dayCycle"] = {
            "on": bool(sc_props.day_cycle),
            "hour": float(sc_props.day_hour),
            "dayMinutes": float(sc_props.day_minutes),
        }
    payload = {
        "formatVersion": 1,
        "name": sc_props.map_name.strip() or "blender_map",
        "source": bpy.data.filepath or "",
        "finished": bool(sc_props.finished_look),
        "playerSpawn": player_spawn,
        "playerYaw": player_yaw,
        "sunAngles": [float(sc_props.sun_angles[0]), float(sc_props.sun_angles[1])],
        **sky_fields,
        "archetypes": list(archetypes_map.values()),
        "instances": instances_out,
        "interiors": interiors_out,
        "occluders": occluders_out,
        "boxes": boxes_out,
        "lights": lights_out,
        "zones": zones_out,
        "portals": pads_out,
        "fixtures": fixtures_out,
        "decals": decals_out,
        "clouds": clouds_out,
        "plants": plants_out,
        "terrain": terrain_out,
        "foliage": foliage_out,
        "panels": panels_out,
        "water": water_out,
        "props": props_out,
        "cars": cars_out,
        "npcs": npcs_out,
        "markers": markers_out,
        "labels": labels_out,
    }

    scene_file = out_dir / "scene.json"
    scene_file.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    return {
        "scene_file": str(scene_file),
        "archetypes": len(archetypes_map),
        "instances": len(instances_out),
        "interiors": len(interiors_out),
        "occluders": len(occluders_out),
        "boxes": len(boxes_out),
        "lights": len(lights_out),
        "props": len(props_out),
        "cars": len(cars_out),
        "npcs": len(npcs_out),
        "plants": len(plants_out),
        "terrain": len(terrain_out),
        "foliage": sum(f["count"] for f in foliage_out),
        "triangles": total_tris,
        "reused_meshes": reused,
        "warnings": warnings,
        "seconds": round(time.time() - started, 3),
    }
