"""Live sync Blender <-> loco_lab (dev server, port 7890).

What the main thread does each tick (every 30 ms while connected):
- reads finished replies from the network thread (netsync.LINK);
- builds updates only for objects Blender reported as changed (depsgraph handler), plus a cheap
  presence pass when the number of objects changes (create, duplicate, delete);
- sends them in one batch. Instances, boxes, lights, clouds and portals change in place in the
  game; everything else (spawns, NPCs, cars, props, zones...) is exported and the game reloads the
  map keeping the player where it is, 0.4 s after the last such edit.

Game -> Blender: GET /scene/outgoing every 100 ms (transforms other tools pushed to the game) and
"Bring Game View Back" (game camera and player to the viewport and the 3D cursor).
"""

import math
import time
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
from .netsync import LINK
from .props import ensure_guid, new_guid
from .util import guarded, problem
from .wmesh import export_object_wmesh

LIVE_KINDS = ("BOX", "PORTAL", "CLOUD")
# Roles the game cannot change in place yet: an edit exports the map and reloads it.
RELOAD_ROLES = {
    "PROP_SPAWN", "NPC_SPAWN", "CAR_SPAWN", "PLAYER_SPAWN", "PLANT", "ZONE", "WATER", "PANEL",
    "MARKER", "LABEL", "TELEPORT_PAD", "FIXTURE", "DECAL", "OCCLUDER", "ROOM", "TERRAIN", "FOLIAGE",
}
RELOAD_DELAY = 0.4
TICK = 0.03


class _State:
    def __init__(self):
        self.reset()

    def reset(self):
        self.known = {}  # guid -> snapshot last sent
        self.kind_of = {}  # guid -> "instance" | "box" | "light" | "cloud" | "portal"
        self.server_inst = set()
        self.server_box = set()
        self.server_cloud = set()
        self.server_light = set()
        self.server_arch = set()
        self.base_dir = ""
        self.dirty = set()  # object names changed since the last tick
        self.geom_dirty = set()
        self.full_scan = True
        self.obj_count = -1
        self.present = set()
        self.reload_at = 0.0
        self.reload_busy = False
        self.catalog_ok = False
        self.suppress = False
        self.timer = False
        self.next_outgoing = 0.0
        self.last_cam = None
        self.lat_ms = []  # recent edit -> applied latencies
        self.batches = 0
        self.catalogs = 0  # game maps read (one after connecting, one after each reload)
        self.tick_ms = 0.0
        self.sky_sent = None  # the sun, sky and clock last sent (sky_snapshot)


S = _State()


# ---------------------------------------------------------------- snapshots and payloads

def _r(vals, digits=4):
    return tuple(round(float(v), digits) for v in vals)


def _val(v):
    if isinstance(v, (bool, int, float, str)):
        return v
    try:
        return tuple(round(float(x), 4) for x in v)
    except Exception:
        return getattr(v, "name", str(v))


def _visible(obj) -> bool:
    try:
        return bool(obj.visible_get() and not obj.hide_render)
    except Exception:
        return not obj.hide_render


def live_kind(obj) -> str:
    """'instance', 'box', 'light', 'cloud', 'portal', 'reload' (role edited by reloading) or ''."""
    role = obj.loco.role
    if role == "IGNORE":
        return ""
    if obj.type == "LIGHT":
        return "light" if obj.data.type != "SUN" else ""
    if role == "INSTANCE":
        return "instance" if obj.type == "MESH" and obj.loco.lod_level == "HD" else ""
    if role == "BOX":
        return "box"
    if role == "CLOUD":
        return "cloud"
    if role == "PORTAL":
        return "portal"
    if role in RELOAD_ROLES:
        return "reload"
    return ""


def snapshot(obj, kind):
    pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
    lp = obj.loco
    if kind == "light":
        ld = obj.data
        cone = math.degrees(float(ld.spot_size) * 0.5) if ld.type == "SPOT" else 0.0
        return ("light", _r(pos), _r(ld.color, 3), round(float(ld.energy), 2), round(float(lp.light_range), 3),
                _r(blender_light_dir_to_game(obj.matrix_world.to_quaternion()), 3), round(cone, 2), round(float(lp.light_haze), 2))
    if kind == "portal":
        return ("portal", bool(lp.portal_enabled), round(float(lp.portal_fade), 2), bool(lp.portal_one_way))
    if kind == "cloud":
        lo, hi = _world_bounds_game(obj)
        return ("cloud", bool(lp.cloud_bank), _r(lo, 3), _r(hi, 3), round(float(lp.cloud_coverage), 3),
                round(float(lp.cloud_density), 4), round(float(lp.cloud_billow), 2), _r(lp.cloud_wind, 3),
                round(float(lp.cloud_seed), 3), bool(obj.visible_get()))
    if kind == "box":
        lh = _local_half_extents_game(obj)
        half = [lh[i] * scale[i] for i in range(3)]
        return ("box", _r(pos), _r(rot), _r(half), _r(_object_base_color(obj), 3), _visible(obj),
                bool(lp.collide), bool(lp.climbable), lp.surface, bool(lp.box_walkway))
    if kind == "instance":
        return ("instance", _archetype_key(obj), _r(pos), _r(rot), _r(scale), round(float(lp.lod_bias), 3),
                round(float(lp.lod_dist_override), 3), _visible(obj), bool(lp.collide), bool(lp.cast_shadows),
                lp.room_name.strip())
    # reload roles: transform plus every property the exporter reads
    props = tuple((k, _val(getattr(lp, k))) for k in type(lp).__annotations__.keys() if k != "guid")
    shape = 0
    if lp.role == "TERRAIN" and obj.type == "MESH":
        shape = (int(obj.data.get("loco_rev", 0)), tuple((l.role, round(float(l.tile), 3)) for l in lp.terrain_layers))
    elif lp.role == "FOLIAGE" and obj.type == "MESH":
        shape = (int(obj.data.get("loco_rev", 0)), tuple((k.role, k.cover, k.variants) for k in lp.foliage_kinds))
    return ("reload", lp.role, _r(pos), _r(rot), _r(scale), props, shape)


def payload(obj, kind):
    guid = ensure_guid(obj)
    pos, rot, scale = matrix_to_game_trs(obj.matrix_world)
    lp = obj.loco
    if kind == "light":
        ld = obj.data
        ovr = float(lp.light_intensity_override)
        intensity = ovr if ovr > 0.0 and abs(float(ld.energy) - ovr * 40.0) < 0.05 else max(0.05, float(ld.energy) / 40.0)
        return {
            "kind": "light", "guid": guid, "pos": pos,
            "color": [float(ld.color[0]), float(ld.color[1]), float(ld.color[2])],
            "intensity": intensity, "range": float(lp.light_range),
            "dir": blender_light_dir_to_game(obj.matrix_world.to_quaternion()),
            "cone": math.degrees(float(ld.spot_size) * 0.5) if ld.type == "SPOT" else 0.0,
            "haze": float(lp.light_haze),
        }
    if kind == "portal":
        return {"kind": "portal", "guid": guid, "enabled": bool(lp.portal_enabled),
                "fadeDistance": float(lp.portal_fade), "oneWay": bool(lp.portal_one_way)}
    if kind == "cloud":
        lo, hi = _world_bounds_game(obj)
        return {
            "kind": "cloud", "guid": guid, "bank": bool(lp.cloud_bank),
            "min": lo if lp.cloud_bank else [0.0, float(lo[1]) if lo[1] > 100.0 else 950.0, 0.0],
            "max": hi if lp.cloud_bank else [0.0, float(hi[1]) if hi[1] > 200.0 else 2100.0, 0.0],
            "coverage": float(lp.cloud_coverage), "density": float(lp.cloud_density),
            "billow": float(lp.cloud_billow), "wind": [float(x) for x in lp.cloud_wind],
            "seed": float(lp.cloud_seed), "visible": bool(obj.visible_get()),
        }
    if kind == "box":
        lh = _local_half_extents_game(obj)
        return {
            "kind": "box", "guid": guid, "pos": pos, "rot": rot,
            "half": [lh[i] * scale[i] for i in range(3)], "color": _object_base_color(obj),
            "visible": _visible(obj), "collide": bool(lp.collide), "climbable": bool(lp.climbable),
            "surface": lp.surface, "walkway": bool(lp.box_walkway),
        }
    return {
        "kind": "instance", "guid": guid, "name": obj.name, "pos": pos, "rot": rot, "scale": scale,
        "lodBias": float(lp.lod_bias), "lodDistOverride": float(lp.lod_dist_override),
        "visible": _visible(obj), "collide": bool(lp.collide), "castShadows": bool(lp.cast_shadows),
        "room": lp.room_name.strip(),
    }


# ---------------------------------------------------------------- archetypes and spawns

def _export_dir(scene) -> Path:
    if S.base_dir:
        return Path(S.base_dir)
    return Path(bpy.path.abspath(scene.loco.export_dir)).resolve()


def _send_archetype(scene, obj) -> str:
    arch_id = _archetype_key(obj)
    rel = f"meshes/{arch_id}_hd.wmesh"
    lo, hi, tris = export_object_wmesh(obj, _export_dir(scene) / rel, bool(scene.loco.export_textures), int(scene.loco.max_texture_size))
    if tris <= 0:
        problem(f"'{obj.name}': mesh has no triangles; not sent to the game")
        return ""
    LINK.send("POST", "/scene/archetype", {
        "id": arch_id, "source": obj.library.filepath if obj.library else "", "surface": obj.loco.surface,
        "climbable": bool(obj.loco.climbable), "boundsMin": lo, "boundsMax": hi,
        "lods": [{"level": "HD", "mesh": rel, "distance": float(obj.loco.lod_distance)}],
        "collider": {"kind": "none" if not obj.loco.collide else "mesh", "mesh": "@hd"},
    }, tag="archetype", timeout=3.0)
    S.server_arch.add(arch_id)
    return arch_id


def _send_spawn(scene, obj, t0):
    arch_id = _archetype_key(obj)
    if arch_id not in S.server_arch and not _send_archetype(scene, obj):
        return
    body = payload(obj, "instance")
    body.pop("kind", None)
    body["archetype"] = arch_id
    body["climbable"] = bool(obj.loco.climbable)
    LINK.send("POST", "/scene/spawn", body, tag="spawn", context=(t0, 1))
    S.server_inst.add(body["guid"])


# ---------------------------------------------------------------- the tick

def _presence_pass(scene):
    """Runs when the object count changed: finds new, duplicated and deleted objects."""
    seen = {}
    present = set()
    sel = set()
    try:
        sel = {o.name for o in bpy.context.selected_objects}
    except Exception:
        pass
    for obj in scene.objects:
        kind = live_kind(obj)
        if not kind:
            continue
        g = obj.loco.guid
        if not g or (g in seen and (obj.name in sel or seen[g] not in sel)):
            # Shift+D / Ctrl+D copies the GUID: the copy (the selected one) gets its own.
            g = obj.loco.guid = new_guid()
        elif g in seen:
            other = scene.objects.get(seen[g])
            if other is not None:
                other.loco.guid = new_guid()
                S.dirty.add(other.name)
        seen[g] = obj.name
        present.add(g)
        if g not in S.known:
            S.dirty.add(obj.name)
    deleted = [g for g in S.present if g not in present]
    S.present = present
    return deleted


def _apply_replies(scene):
    for rep in LINK.poll():
        if rep.tag == "connected":
            S.catalog_ok = False
            LINK.send("GET", "/scene", tag="catalog", timeout=5.0)
            scene.loco.live_status = "Connected, reading the game's map..."
        elif rep.tag == "disconnected":
            S.catalog_ok = False
            scene.loco.live_status = "Game closed or not answering; reconnecting..."
        elif rep.tag == "catalog" and rep.ok:
            d = rep.data
            S.server_inst = {i.get("guid", "") for i in d.get("instances", []) if i.get("guid")}
            S.server_box = {b.get("guid", "") for b in d.get("boxes", []) if b.get("guid")}
            S.server_cloud = {c.get("guid", "") for c in d.get("clouds", []) if c.get("guid")}
            S.server_light = {l.get("guid", "") for l in d.get("lights", []) if l.get("guid")}
            S.server_arch = {a.get("id", "") for a in d.get("archetypes", []) if a.get("id")}
            S.base_dir = LINK.last_health.get("baseDir", "") or ""
            S.known.clear()
            S.full_scan = True
            S.catalog_ok = True
            S.catalogs += 1
            S.sky_sent = None  # (a game started again has its scene.json's sun: the editor's sent again)
        elif rep.tag == "outgoing" and rep.ok:
            _apply_outgoing(scene, rep.data.get("changes", []))
        elif rep.tag == "reload":
            S.reload_busy = False
            if rep.ok:
                LINK.send("GET", "/scene", tag="catalog", timeout=5.0)
            else:
                problem(f"game reload failed: {rep.error}")
        elif rep.tag in ("update", "spawn", "sky") and rep.context:
            t0, n = rep.context
            if rep.ok:
                S.lat_ms.append((rep.done_at - t0) * 1000.0)
                S.lat_ms = S.lat_ms[-50:]
            elif rep.status:
                problem(f"game refused {rep.tag}: {rep.error}")
        elif not rep.ok and rep.status and rep.tag not in ("health",):
            problem(f"game refused {rep.tag}: {rep.error}")


def _apply_outgoing(scene, changes):
    if not changes:
        return
    by_guid = {o.loco.guid: o for o in scene.objects if o.loco.guid}
    S.suppress = True
    try:
        for ch in changes:
            obj = by_guid.get(ch.get("guid", ""))
            if obj is None:
                continue
            if "pos" in ch:
                obj.location = pos_to_blender(ch["pos"])
            if "rot" in ch:
                obj.rotation_mode = "QUATERNION"
                obj.rotation_quaternion = quat_to_blender(ch["rot"])
            if "scale" in ch:
                obj.scale = scale_to_blender(ch["scale"])
            kind = live_kind(obj)
            if kind:
                bpy.context.view_layer.update()
                S.known[obj.loco.guid] = snapshot(obj, kind)
    finally:
        S.suppress = False


def sky_snapshot(scene):
    sp = scene.loco
    return (
        round(float(sp.sun_angles[0]), 3),
        round(float(sp.sun_angles[1]), 3),
        round(float(sp.sun_intensity), 4),
        bool(sp.physical_sky),
        bool(sp.day_cycle),
        round(float(sp.day_hour), 4),
        round(float(sp.day_minutes), 4),
    )


def sky_payload(scene):
    sp = scene.loco
    return {
        "sunAngles": [float(sp.sun_angles[0]), float(sp.sun_angles[1])],
        "sunIntensity": float(sp.sun_intensity),
        "physicalSky": bool(sp.physical_sky),
        "dayCycle": {"on": bool(sp.day_cycle), "hour": float(sp.day_hour), "dayMinutes": float(sp.day_minutes)},
    }


def tick(scene, now=None):
    """One sync pass. Public so the headless checks can drive it without Blender's timers."""
    now = time.perf_counter() if now is None else now
    t_start = time.perf_counter()
    _apply_replies(scene)
    if not LINK.online or not S.catalog_ok:
        S.dirty.clear()
        return
    deleted = []
    count = len(scene.objects)
    if S.full_scan or count != S.obj_count:
        deleted = _presence_pass(scene)
        S.obj_count = count
    if S.full_scan:
        S.dirty.update(o.name for o in scene.objects if live_kind(o))
        S.full_scan = False
    # The selected objects looked at every tick: a change made in a panel (a light's power, a
    # zone's numbers kept in custom properties) does not always reach the depsgraph handler.
    try:
        S.dirty.update(o.name for o in bpy.context.view_layer.objects.selected)
    except (AttributeError, RuntimeError):
        pass

    # Mesh edits: re-send the archetype (all instances using it change in the game).
    if S.geom_dirty and bpy.context.mode == "OBJECT":
        for name in list(S.geom_dirty):
            obj = scene.objects.get(name)
            if obj is not None and live_kind(obj) == "instance":
                _send_archetype(scene, obj)
        S.geom_dirty.clear()

    updates = []
    needs_reload = False
    names = list(S.dirty)
    S.dirty.clear()
    for name in names:
        obj = scene.objects.get(name)
        if obj is None:
            continue
        kind = live_kind(obj)
        if not kind:
            continue
        guid = ensure_guid(obj)
        snap = snapshot(obj, kind)
        if S.known.get(guid) == snap:
            continue
        first = guid not in S.known
        S.known[guid] = snap
        S.kind_of[guid] = kind
        if kind == "reload":
            if not first:
                needs_reload = True
            continue
        if kind == "instance" and guid not in S.server_inst:
            _send_spawn(scene, obj, now)
            continue
        updates.append(payload(obj, kind))
        if kind == "box":
            S.server_box.add(guid)
        elif kind == "cloud":
            S.server_cloud.add(guid)
        elif kind == "light":
            S.server_light.add(guid)

    if updates:
        LINK.send("POST", "/scene/update", {"updates": updates}, tag="update", context=(now, len(updates)))
        S.batches += 1

    # The sun, the sky and the day's clock (Scene > Map): straight into the game, no reload.
    sky = sky_snapshot(scene)
    if sky != S.sky_sent:
        S.sky_sent = sky
        LINK.send("POST", "/scene/sky", sky_payload(scene), tag="sky", coalesce="sky", context=(now, 1))

    for g in deleted:
        kind = S.kind_of.pop(g, "")
        S.known.pop(g, None)
        if kind in ("instance", "box", "cloud"):
            LINK.send("DELETE", f"/scene/entity/{g}", tag="delete")
            S.server_inst.discard(g)
            S.server_box.discard(g)
            S.server_cloud.discard(g)
        elif kind:
            needs_reload = True  # lights and reload roles go away with a reload

    if needs_reload and scene.loco.asset_auto_live_reload:
        S.reload_at = now + RELOAD_DELAY
    if S.reload_at and now >= S.reload_at and not S.reload_busy:
        S.reload_at = 0.0
        _reload_now(scene)

    if scene.loco.live_pull_outgoing and now >= S.next_outgoing:
        S.next_outgoing = now + 0.1
        LINK.send("GET", "/scene/outgoing", tag="outgoing", coalesce="outgoing", timeout=0.5)
    if scene.loco.live_sync_camera:
        _push_viewport_camera()

    S.tick_ms = (time.perf_counter() - t_start) * 1000.0
    if S.lat_ms:
        avg = sum(S.lat_ms) / len(S.lat_ms)
        scene.loco.live_status = f"Live: {avg:.0f} ms to the game (last {S.lat_ms[-1]:.0f}), tick {S.tick_ms:.1f} ms"
    else:
        scene.loco.live_status = "Live"


def _reload_now(scene):
    from . import exporter

    try:
        exporter.export_scene(scene, str(_export_dir(scene)))
    except Exception as exc:
        problem(f"export for the game reload failed: {exc}")
        return
    S.reload_busy = True
    LINK.send("POST", "/scene/reload?keepPlayer=1", {}, tag="reload", timeout=20.0)


def _push_viewport_camera():
    screen = bpy.context.screen
    if screen is None:
        return
    for area in screen.areas:
        if area.type != "VIEW_3D":
            continue
        rv3d = area.spaces.active.region_3d
        if rv3d is None:
            continue
        inv = rv3d.view_matrix.inverted()
        eye_g = pos_to_game(inv.translation)
        fwd_g = pos_to_game((inv.to_3x3() @ Vector((0.0, 0.0, -1.0))).normalized())
        yaw = math.atan2(fwd_g[0], fwd_g[2])
        pitch = math.asin(max(-0.99, min(0.99, fwd_g[1])))
        sig = (*_r(eye_g, 3), round(yaw, 4), round(pitch, 4))
        if sig != S.last_cam:
            S.last_cam = sig
            LINK.send("POST", "/camera", {"pos": eye_g, "yaw": yaw, "pitch": pitch}, tag="camera", coalesce="camera", timeout=0.5)
        return


# ---------------------------------------------------------------- Blender hooks

@guarded
def _live_timer():
    scene = bpy.context.scene
    if scene is None or not scene.loco.live_enabled:
        S.timer = False
        return None
    if not S.suppress:
        tick(scene)
    return TICK


def on_depsgraph_update(scene, depsgraph):
    if S.suppress or not getattr(scene, "loco", None) or not scene.loco.live_enabled:
        return
    for upd in depsgraph.updates:
        idb = upd.id
        if isinstance(idb, bpy.types.Object):
            S.dirty.add(idb.name)
            if upd.is_updated_geometry and idb.type == "MESH":
                S.geom_dirty.add(idb.name)
        elif isinstance(idb, bpy.types.Light):
            for o in scene.objects:
                if o.type == "LIGHT" and o.data == idb:
                    S.dirty.add(o.name)
        elif isinstance(idb, bpy.types.Scene):
            pass


@bpy.app.handlers.persistent
def _on_undo(*_args):
    S.full_scan = True


@bpy.app.handlers.persistent
def _on_load(*_args):
    stop_live_edit(None)
    S.reset()


@bpy.app.handlers.persistent
def _on_load_post(*_args):
    """A file saved with live sync on picks it up again (it connects when the game answers)."""
    scene = bpy.context.scene
    if scene is not None and getattr(scene, "loco", None) is not None and scene.loco.live_enabled and not bpy.app.background:
        start_live_edit(scene)


def start_live_edit(scene) -> bool:
    """Starts syncing; returns at once. The network thread connects (and reconnects) by itself."""
    S.reset()
    scene.loco.live_enabled = True
    scene.loco.live_status = "Connecting..."
    LINK.start(scene.loco.live_host, scene.loco.live_port, watch=True)
    if not S.timer:
        S.timer = True
        bpy.app.timers.register(_live_timer, first_interval=TICK)
    return True


def stop_live_edit(scene):
    LINK.stop()
    if scene is not None:
        scene.loco.live_enabled = False
        scene.loco.live_status = "Disconnected"


def test_connection(scene) -> tuple:
    LINK.host, LINK.port = scene.loco.live_host, int(scene.loco.live_port)
    try:
        _, res = LINK.request_now("GET", "/health", timeout=0.6)
        scene.loco.live_status = f"Game answers ({res.get('level', 'ok')})"
        return True, res
    except Exception as exc:
        scene.loco.live_status = f"Offline: {exc}"
        return False, None


def trigger_reload(scene, keep_player: bool = True):
    """Asks the game to reload the exported map now (the caller exported it)."""
    if not LINK.online:
        return {}
    S.reload_busy = True
    LINK.send("POST", "/scene/reload?keepPlayer=1" if keep_player else "/scene/reload", {}, tag="reload", timeout=20.0)
    return {}


def bring_game_view_back(scene, context) -> str:
    """Game camera to the viewport, player position to the 3D cursor."""
    _, st = LINK.request_now("GET", "/game/state", timeout=1.0)
    p = pos_to_blender(st.get("player", [0, 0, 0]))
    scene.cursor.location = p
    cam = pos_to_blender(st.get("cameraPos", [0, 0, 0]))
    yaw = float(st.get("yaw", 0.0))
    pitch = float(st.get("pitch", 0.0))
    fwd_g = [math.sin(yaw) * math.cos(pitch), math.sin(pitch), math.cos(yaw) * math.cos(pitch)]
    fwd_b = Vector(pos_to_blender(fwd_g))
    for area in (context.screen.areas if context.screen else []):
        if area.type == "VIEW_3D":
            rv3d = area.spaces.active.region_3d
            rot = fwd_b.to_track_quat("-Z", "Z")
            rv3d.view_rotation = rot
            rv3d.view_location = cam + fwd_b * rv3d.view_distance
            break
    return f"player at {p.x:.1f} {p.y:.1f} {p.z:.1f}"


def stats() -> dict:
    lat = sorted(S.lat_ms)
    return {
        "online": LINK.online, "batches": S.batches, "tick_ms": S.tick_ms,
        "lat_avg_ms": sum(lat) / len(lat) if lat else 0.0,
        "lat_max_ms": lat[-1] if lat else 0.0, "lat_count": len(lat),
    }


def register():
    if on_depsgraph_update not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(on_depsgraph_update)
    for h in (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        if _on_undo not in h:
            h.append(_on_undo)
    if _on_load not in bpy.app.handlers.load_pre:
        bpy.app.handlers.load_pre.append(_on_load)
    if _on_load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_post)


def unregister():
    LINK.stop()
    if on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(on_depsgraph_update)
    for h in (bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
        if _on_undo in h:
            h.remove(_on_undo)
    if _on_load in bpy.app.handlers.load_pre:
        bpy.app.handlers.load_pre.remove(_on_load)
    if _on_load_post in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load_post)
    if bpy.app.timers.is_registered(_live_timer):
        bpy.app.timers.unregister(_live_timer)
    S.timer = False
