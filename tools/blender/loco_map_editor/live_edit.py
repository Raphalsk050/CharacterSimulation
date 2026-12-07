"""MapLiveEdit bidirectional HTTP REST client (Blender <-> loco_lab on port 7890).

Uses only Python standard library (urllib.request / json) and Blender's non-blocking
depsgraph_update_post handler + 20 Hz bpy.app.timers full-diff loop so:
- Moving, rotating, or scaling objects never drops the final resting position on mouse release.
- Hiding/unhiding (H), Undo/Redo (Ctrl+Z), Duplicating (Shift+D), Adding new meshes (Shift+A),
  editing mesh geometry in Edit Mode, Deleting (X), Lights, and MILO Portals all sync live!
"""

import json
import math
import os
import subprocess
import urllib.error
import urllib.request
from pathlib import Path

import bpy
from mathutils import Vector

from .coords import (
    blender_light_dir_to_game,
    matrix_to_game_trs,
    pos_to_blender,
    pos_to_game,
    quat_to_blender,
    scale_to_blender,
)
from .exporter import _archetype_key, _local_half_extents_game, _object_base_color, _world_bounds_game
from .props import deduplicate_guids, ensure_guid
from .wmesh import export_object_wmesh

_last_sent = {}          # guid -> last synced state snapshot
_server_guids = set()    # instance guids currently known on the game server
_server_box_guids = set()  # box guids currently known on the game server
_server_cloud_guids = set()  # cloud guids currently known on the game server
_server_archetypes = set()
_server_base_dir = ""
_dirty_geometry = set()  # object names whose mesh geometry changed in Edit Mode
_suppress_push = False
_timer_running = False
_last_cam_sent = None
_tick_counter = 0


def _base_url(scene) -> str:
    return f"http://{scene.loco.live_host}:{int(scene.loco.live_port)}"


def http_json(scene, method: str, path: str, payload=None, timeout: float = 0.5):
    url = _base_url(scene) + path
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8")
        return json.loads(raw) if raw.strip() else {}


def test_connection(scene) -> tuple:
    global _server_base_dir
    try:
        res = http_json(scene, "GET", "/health", timeout=0.6)
        _server_base_dir = res.get("baseDir", "") or ""
        scene.loco.live_status = f"Connected ({res.get('level', 'ok')})"
        return True, res
    except Exception as exc:
        scene.loco.live_status = f"Offline: {exc}"
        return False, None


def _round_list(vals, digits=4):
    return tuple(round(float(v), digits) for v in vals)


def _is_synced_instance(obj) -> bool:
    return obj.type == "MESH" and obj.loco.role == "INSTANCE" and obj.loco.lod_level == "HD"


def _is_object_visible(obj) -> bool:
    return bool(obj.visible_get() and not obj.hide_render)


def _snapshot_object(obj):
    pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
    if obj.type == "LIGHT":
        ld = obj.data
        return (
            "light",
            _round_list(pos),
            _round_list(ld.color, 3),
            round(max(0.5, float(ld.energy) / 40.0), 3),
            round(float(obj.loco.light_range), 3),
            _round_list(blender_light_dir_to_game(obj.matrix_world.to_quaternion()), 3),
        )
    if obj.loco.role == "PORTAL":
        return (
            "portal",
            bool(obj.loco.portal_enabled),
            round(float(obj.loco.portal_fade), 2),
            bool(obj.loco.portal_one_way),
        )
    if obj.loco.role == "CLOUD":
        lo, hi = _world_bounds_game(obj)
        lp = obj.loco
        return (
            "cloud",
            bool(lp.cloud_bank),
            _round_list(lo, 3),
            _round_list(hi, 3),
            round(float(lp.cloud_coverage), 3),
            round(float(lp.cloud_density), 4),
            round(float(lp.cloud_billow), 2),
            _round_list(lp.cloud_wind, 3),
            round(float(lp.cloud_seed), 3),
            bool(obj.visible_get()),
        )
    if obj.loco.role == "BOX":
        lh = _local_half_extents_game(obj)
        half = [lh[i] * scale[i] for i in range(3)]
        return (
            "box",
            _round_list(pos),
            _round_list(rot),
            _round_list(half),
            _round_list(_object_base_color(obj), 3),
            _is_object_visible(obj),
            bool(obj.loco.collide),
            bool(obj.loco.climbable),
        )
    return (
        obj.loco.role,
        _archetype_key(obj) if obj.type == "MESH" else "",
        _round_list(pos),
        _round_list(rot),
        _round_list(scale),
        round(float(obj.loco.lod_bias), 3),
        round(float(obj.loco.lod_dist_override), 3),
        _is_object_visible(obj),
        bool(obj.loco.collide),
        bool(obj.loco.cast_shadows),
        obj.loco.room_name.strip(),
    )


def _build_update_payload(obj):
    guid = ensure_guid(obj)
    pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
    if obj.type == "LIGHT":
        ld = obj.data
        return {
            "kind": "light",
            "guid": guid,
            "pos": pos,
            "color": [float(ld.color[0]), float(ld.color[1]), float(ld.color[2])],
            "intensity": max(0.5, float(ld.energy) / 40.0),
            "range": float(obj.loco.light_range),
            "dir": blender_light_dir_to_game(obj.matrix_world.to_quaternion()),
        }
    if obj.loco.role == "PORTAL":
        return {
            "kind": "portal",
            "guid": guid,
            "enabled": bool(obj.loco.portal_enabled),
            "fadeDistance": float(obj.loco.portal_fade),
            "oneWay": bool(obj.loco.portal_one_way),
        }
    if obj.loco.role == "CLOUD":
        lo, hi = _world_bounds_game(obj)
        lp = obj.loco
        return {
            "kind": "cloud",
            "guid": guid,
            "bank": bool(lp.cloud_bank),
            "min": lo if lp.cloud_bank else [0.0, float(lo[1]) if lo[1] > 100.0 else 950.0, 0.0],
            "max": hi if lp.cloud_bank else [0.0, float(hi[1]) if hi[1] > 200.0 else 2100.0, 0.0],
            "coverage": float(lp.cloud_coverage),
            "density": float(lp.cloud_density),
            "billow": float(lp.cloud_billow),
            "wind": [float(lp.cloud_wind[0]), float(lp.cloud_wind[1]), float(lp.cloud_wind[2])],
            "seed": float(lp.cloud_seed),
            "visible": bool(obj.visible_get()),
        }
    if obj.loco.role == "BOX":
        lh = _local_half_extents_game(obj)
        half = [lh[i] * scale[i] for i in range(3)]
        return {
            "kind": "box",
            "guid": guid,
            "pos": pos,
            "rot": rot,
            "half": half,
            "color": _object_base_color(obj),
            "visible": _is_object_visible(obj),
            "collide": bool(obj.loco.collide),
            "climbable": bool(obj.loco.climbable),
        }
    return {
        "kind": "instance",
        "guid": guid,
        "name": obj.name,
        "pos": pos,
        "rot": rot,
        "scale": scale,
        "lodBias": float(obj.loco.lod_bias),
        "lodDistOverride": float(obj.loco.lod_dist_override),
        "visible": _is_object_visible(obj),
        "collide": bool(obj.loco.collide),
        "castShadows": bool(obj.loco.cast_shadows),
        "room": obj.loco.room_name.strip(),
    }


def _export_dir_for_live(scene) -> Path:
    if _server_base_dir:
        return Path(_server_base_dir)
    return Path(bpy.path.abspath(scene.loco.export_dir)).resolve()


def _register_archetype_live(scene, obj) -> str:
    """Exports obj's mesh to <baseDir>/meshes/<arch>_hd.wmesh and registers it via POST /scene/archetype."""
    arch_id = _archetype_key(obj)
    out_dir = _export_dir_for_live(scene)
    rel_mesh = f"meshes/{arch_id}_hd.wmesh"
    lo, hi, tris = export_object_wmesh(
        obj, out_dir / rel_mesh, bool(scene.loco.export_textures), int(scene.loco.max_texture_size)
    )
    if tris <= 0:
        return ""
    payload = {
        "id": arch_id,
        "source": obj.library.filepath if obj.library else "",
        "surface": obj.loco.surface,
        "climbable": bool(obj.loco.climbable),
        "boundsMin": lo,
        "boundsMax": hi,
        "lods": [{"level": "HD", "mesh": rel_mesh, "distance": float(obj.loco.lod_distance)}],
        "collider": {"kind": "none" if not obj.loco.collide else "mesh", "mesh": "@hd"},
    }
    http_json(scene, "POST", "/scene/archetype", payload, timeout=2.0)
    _server_archetypes.add(arch_id)
    return arch_id


def _spawn_instance_live(scene, obj):
    guid = ensure_guid(obj)
    arch_id = _archetype_key(obj)
    if arch_id not in _server_archetypes:
        if not _register_archetype_live(scene, obj):
            return False
    pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
    payload = {
        "guid": guid,
        "name": obj.name,
        "archetype": arch_id,
        "pos": pos,
        "rot": rot,
        "scale": scale,
        "lodBias": float(obj.loco.lod_bias),
        "lodDistOverride": float(obj.loco.lod_dist_override),
        "room": obj.loco.room_name.strip(),
        "visible": _is_object_visible(obj),
        "collide": bool(obj.loco.collide),
        "climbable": bool(obj.loco.climbable),
        "castShadows": bool(obj.loco.cast_shadows),
    }
    http_json(scene, "POST", "/scene/spawn", payload, timeout=1.0)
    _server_guids.add(guid)
    _last_sent[guid] = _snapshot_object(obj)
    return True


def _refresh_server_catalog(scene):
    global _server_guids, _server_box_guids, _server_cloud_guids, _server_archetypes
    data = http_json(scene, "GET", "/scene", timeout=1.5)
    _server_guids = {inst.get("guid", "") for inst in data.get("instances", []) if inst.get("guid")}
    _server_box_guids = {b.get("guid", "") for b in data.get("boxes", []) if b.get("guid")}
    _server_cloud_guids = {c.get("guid", "") for c in data.get("clouds", []) if c.get("guid")}
    _server_archetypes = {a.get("id", "") for a in data.get("archetypes", []) if a.get("id")}


def push_all_transforms(scene) -> int:
    """Syncs scene objects with the running game (spawns missing instances, seeds baseline for boxes)."""
    deduplicate_guids(scene)
    _refresh_server_catalog(scene)
    updates = []
    spawned = 0
    for obj in scene.objects:
        if _is_synced_instance(obj):
            guid = ensure_guid(obj)
            if guid not in _server_guids:
                if _spawn_instance_live(scene, obj):
                    spawned += 1
                continue
            _last_sent[guid] = _snapshot_object(obj)
            updates.append(_build_update_payload(obj))
        elif obj.type == "LIGHT" or obj.loco.role in ("PORTAL", "CLOUD"):
            guid = ensure_guid(obj)
            if obj.loco.role == "CLOUD":
                _server_cloud_guids.add(guid)
            _last_sent[guid] = _snapshot_object(obj)
            updates.append(_build_update_payload(obj))
        elif obj.loco.role == "BOX":
            guid = ensure_guid(obj)
            _last_sent[guid] = _snapshot_object(obj)
    if updates:
        http_json(scene, "POST", "/scene/update", {"updates": updates}, timeout=1.5)
    return len(updates) + spawned


def trigger_reload(scene, keep_player: bool = False):
    path = "/scene/reload?keepPlayer=1" if keep_player else "/scene/reload"
    res = http_json(scene, "POST", path, {}, timeout=5.0)
    _refresh_server_catalog(scene)
    _last_sent.clear()
    for obj in scene.objects:
        if _is_synced_instance(obj) or obj.type == "LIGHT" or obj.loco.role in ("BOX", "PORTAL", "CLOUD"):
            _last_sent[ensure_guid(obj)] = _snapshot_object(obj)
    return res


def _push_viewport_camera(scene):
    global _last_cam_sent
    for area in bpy.context.screen.areas if bpy.context.screen else []:
        if area.type != "VIEW_3D":
            continue
        rv3d = area.spaces.active.region_3d
        if rv3d is None:
            continue
        inv = rv3d.view_matrix.inverted()
        eye_b = inv.translation
        fwd_b = (inv.to_3x3() @ Vector((0.0, 0.0, -1.0))).normalized()
        eye_g = pos_to_game(eye_b)
        fwd_g = pos_to_game(fwd_b)
        yaw = math.atan2(fwd_g[0], fwd_g[2])
        pitch = math.asin(max(-0.99, min(0.99, fwd_g[1])))
        sig = (*_round_list(eye_g, 3), round(yaw, 4), round(pitch, 4))
        if sig == _last_cam_sent:
            return
        _last_cam_sent = sig
        http_json(scene, "POST", "/camera", {"pos": eye_g, "yaw": yaw, "pitch": pitch}, timeout=0.25)
        return


def _pull_outgoing(scene):
    global _suppress_push
    res = http_json(scene, "GET", "/scene/outgoing", timeout=0.25)
    changes = res.get("changes", [])
    if not changes:
        return
    by_guid = {obj.loco.guid: obj for obj in scene.objects if obj.loco.guid}
    _suppress_push = True
    try:
        for ch in changes:
            guid = ch.get("guid", "")
            obj = by_guid.get(guid)
            if obj is None:
                continue
            if "pos" in ch:
                obj.location = pos_to_blender(ch["pos"])
            if "rot" in ch:
                obj.rotation_mode = "QUATERNION"
                obj.rotation_quaternion = quat_to_blender(ch["rot"])
            if "scale" in ch:
                obj.scale = scale_to_blender(ch["scale"])
            _last_sent[guid] = _snapshot_object(obj)
    finally:
        _suppress_push = False


def _sync_diff_tick(scene):
    """Full diff pass executed at 20 Hz on Blender's main thread. Never drops final gizmo positions."""
    global _dirty_geometry
    deduplicate_guids(scene)

    # 1. Re-export any meshes whose geometry was edited (e.g. leaving Edit Mode).
    if _dirty_geometry and bpy.context.mode == "OBJECT":
        names = list(_dirty_geometry)
        _dirty_geometry.clear()
        for name in names:
            obj = scene.objects.get(name)
            if obj and _is_synced_instance(obj):
                _register_archetype_live(scene, obj)

    # 2. Diff all live objects: spawn newly added/duplicated ones, update changed ones.
    updates = []
    present_instance_guids = set()
    present_box_guids = set()
    present_cloud_guids = set()
    for obj in scene.objects:
        if _is_synced_instance(obj):
            guid = ensure_guid(obj)
            present_instance_guids.add(guid)
            if guid not in _server_guids:
                _spawn_instance_live(scene, obj)
                continue
            snap = _snapshot_object(obj)
            if _last_sent.get(guid) != snap:
                _last_sent[guid] = snap
                updates.append(_build_update_payload(obj))
        elif obj.type == "LIGHT" or obj.loco.role in ("BOX", "PORTAL", "CLOUD"):
            guid = ensure_guid(obj)
            if obj.loco.role == "BOX":
                present_box_guids.add(guid)
            elif obj.loco.role == "CLOUD":
                present_cloud_guids.add(guid)
            snap = _snapshot_object(obj)
            if _last_sent.get(guid) != snap:
                _last_sent[guid] = snap
                if obj.loco.role == "CLOUD":
                    _server_cloud_guids.add(guid)
                updates.append(_build_update_payload(obj))

    # 3. Delete instances, boxes, or clouds that vanished from the Blender scene (X / Delete).
    deleted = [g for g in list(_server_guids) if g not in present_instance_guids]
    deleted_boxes = [g for g in list(_server_box_guids) if g not in present_box_guids]
    deleted_clouds = [g for g in list(_server_cloud_guids) if g not in present_cloud_guids]

    if updates:
        http_json(scene, "POST", "/scene/update", {"updates": updates}, timeout=0.5)
    for g in deleted:
        try:
            http_json(scene, "DELETE", f"/scene/entity/{g}", timeout=0.35)
        except urllib.error.HTTPError:
            pass
        _server_guids.discard(g)
        _last_sent.pop(g, None)
    for g in deleted_boxes:
        try:
            http_json(scene, "DELETE", f"/scene/entity/{g}", timeout=0.35)
        except urllib.error.HTTPError:
            pass
        _server_box_guids.discard(g)
        _last_sent.pop(g, None)
    for g in deleted_clouds:
        try:
            http_json(scene, "DELETE", f"/scene/entity/{g}", timeout=0.35)
        except urllib.error.HTTPError:
            pass
        _server_cloud_guids.discard(g)
        _last_sent.pop(g, None)

    if updates or deleted or deleted_boxes or deleted_clouds:
        scene.loco.live_status = f"Live ({len(_server_guids)}m / {len(_server_box_guids)}b)"


def on_depsgraph_update(scene, depsgraph):
    deduplicate_guids(scene)
    if _suppress_push or not scene.loco.live_enabled:
        return
    for upd in depsgraph.updates:
        if upd.is_updated_geometry and isinstance(upd.id, bpy.types.Object):
            _dirty_geometry.add(upd.id.name)


def _live_timer():
    global _timer_running, _tick_counter
    scene = bpy.context.scene
    if scene is None or not scene.loco.live_enabled:
        _timer_running = False
        return None
    _tick_counter += 1
    try:
        if not _suppress_push:
            _sync_diff_tick(scene)
        if scene.loco.live_sync_camera:
            _push_viewport_camera(scene)
        if scene.loco.live_pull_outgoing and (_tick_counter % 3 == 0):
            _pull_outgoing(scene)
    except Exception as exc:
        scene.loco.live_status = f"Sync error: {exc}"
    return 0.05  # 20 Hz live sync


def start_live_edit(scene) -> bool:
    global _timer_running
    ok, _ = test_connection(scene)
    if not ok:
        scene.loco.live_enabled = False
        return False
    scene.loco.live_enabled = True
    try:
        push_all_transforms(scene)
        scene.loco.live_status = f"Live ({len(_server_guids)} insts synced)"
    except Exception as exc:
        scene.loco.live_status = f"Sync error: {exc}"
    if not _timer_running:
        _timer_running = True
        bpy.app.timers.register(_live_timer, first_interval=0.05)
    return True


def stop_live_edit(scene):
    scene.loco.live_enabled = False
    scene.loco.live_status = "Disconnected"


_game_proc = None
_wait_connect_tries = 0


def _auto_connect_timer():
    global _wait_connect_tries
    scene = bpy.context.scene
    if scene is None:
        return None
    if scene.loco.live_enabled:
        return None
    _wait_connect_tries += 1
    ok, _ = test_connection(scene)
    if ok:
        start_live_edit(scene)
        return None
    if _wait_connect_tries > 90:  # ~45 s max wait for initial load
        scene.loco.live_status = "Timed out waiting for game"
        return None
    scene.loco.live_status = f"Starting game... ({_wait_connect_tries})"
    return 0.5


def launch_game_with_map(scene, scene_json_path: str) -> tuple:
    """Launches loco_lab.exe on the exported scene.json and auto-connects MapLiveEdit."""
    global _game_proc, _wait_connect_tries
    exe = Path(bpy.path.abspath(scene.loco.game_exe))
    if not exe.is_file():
        return False, f"loco_lab.exe not found at {exe}"

    # Working directory is <build_root>/run (beside RelWithDebInfo/) so engine assets resolve cleanly.
    run_dir = exe.parent.parent / "run"
    if not run_dir.is_dir():
        run_dir = exe.parent

    env = os.environ.copy()
    env["LOCO_SCENE"] = str(Path(scene_json_path).resolve())
    env["LOCO_DEV_SERVER"] = "1"
    env["LOCO_DEV_PORT"] = str(int(scene.loco.live_port))

    # Stop previous live connection while the new instance boots.
    stop_live_edit(scene)
    _game_proc = subprocess.Popen([str(exe)], cwd=str(run_dir), env=env)
    _wait_connect_tries = 0
    scene.loco.live_status = "Launching loco_lab..."
    bpy.app.timers.register(_auto_connect_timer, first_interval=1.0)
    return True, f"Launched {exe.name} with {Path(scene_json_path).name}"


def register():
    if on_depsgraph_update not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(on_depsgraph_update)


def unregister():
    if on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(on_depsgraph_update)
