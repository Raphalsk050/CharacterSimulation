"""Debug drawing in the 3D view: what the game will collide with, its volumes, lights, spawns, and
the navmesh and cover points the game builds for the police (pulled from the running game).

Lines are rebuilt only when the scene changed (depsgraph), not every frame.
"""

import math

import bpy
from mathutils import Vector

try:
    import gpu
    from gpu_extras.batch import batch_for_shader
except Exception:  # background mode has no GPU module
    gpu = None

from .coords import pos_to_blender

COLORS = {
    "collision": (1.0, 0.55, 0.1, 0.9),
    "zone": (0.95, 0.85, 0.2, 0.7),
    "room": (0.3, 0.85, 0.95, 0.8),
    "water": (0.2, 0.5, 1.0, 0.9),
    "cloud": (0.9, 0.9, 0.95, 0.5),
    "occluder": (0.7, 0.3, 0.9, 0.8),
    "light": (1.0, 0.95, 0.6, 0.6),
    "spawn": (0.2, 1.0, 0.4, 1.0),
    "nav": (0.25, 0.8, 0.35, 0.55),
    "cover": (1.0, 0.25, 0.2, 1.0),
}

_handle = None
_dirty = True
_batches = []  # (batch, color)
NAV = {"cells": [], "cover": [], "cell": 0.5}  # game-space data from GET /debug/nav


def mark_dirty(*_args):
    global _dirty
    _dirty = True


def _box_edges(obj):
    mw = obj.matrix_world
    c = [mw @ Vector(p) for p in obj.bound_box]
    idx = (0, 1, 1, 2, 2, 3, 3, 0, 4, 5, 5, 6, 6, 7, 7, 4, 0, 4, 1, 5, 2, 6, 3, 7)
    return [c[i] for i in idx]


def _circle(center, r, axis="Z", n=32):
    pts = []
    for i in range(n):
        a0 = 2 * math.pi * i / n
        a1 = 2 * math.pi * (i + 1) / n
        for a in (a0, a1):
            if axis == "Z":
                pts.append(center + Vector((math.cos(a) * r, math.sin(a) * r, 0.0)))
            elif axis == "X":
                pts.append(center + Vector((0.0, math.cos(a) * r, math.sin(a) * r)))
            else:
                pts.append(center + Vector((math.cos(a) * r, 0.0, math.sin(a) * r)))
    return pts


def build_lines(scene) -> dict:
    """Returns {kind: [points...]} (pairs of points = segments) for the layers switched on."""
    sp = scene.loco
    out = {k: [] for k in COLORS}
    for obj in scene.objects:
        if not obj.visible_get():
            continue
        role = obj.loco.role
        if sp.show_collision and obj.type == "MESH" and obj.loco.collide and role in ("BOX", "INSTANCE") and obj.loco.lod_level == "HD":
            if role == "BOX" or obj.loco.collider in ("BOX", "AUTO", "MESH", "COMPOUND"):
                out["collision"] += _box_edges(obj)
        if sp.show_volumes:
            key = {"ZONE": "zone", "ROOM": "room", "WATER": "water", "CLOUD": "cloud", "OCCLUDER": "occluder"}.get(role)
            if key and obj.type == "MESH":
                out[key] += _box_edges(obj)
        if sp.show_lights and obj.type == "LIGHT" and obj.data.type in ("POINT", "SPOT"):
            c = obj.matrix_world.translation
            r = float(obj.loco.light_range)
            out["light"] += _circle(c, r, "Z") + _circle(c, r, "X") + _circle(c, r, "Y")
            if obj.data.type == "SPOT":
                d = (obj.matrix_world.to_quaternion() @ Vector((0.0, 0.0, -1.0))).normalized()
                half = float(obj.data.spot_size) * 0.5
                side = d.orthogonal().normalized()
                up = d.cross(side).normalized()
                for k in range(8):
                    a = 2 * math.pi * k / 8
                    w = (side * math.cos(a) + up * math.sin(a)) * math.tan(half)
                    out["light"] += [c, c + (d + w).normalized() * r]
        if sp.show_spawns and role in ("PLAYER_SPAWN", "NPC_SPAWN", "CAR_SPAWN", "MARKER"):
            p = obj.matrix_world.translation
            fwd = (obj.matrix_world.to_quaternion() @ Vector((0.0, -1.0, 0.0)))
            fwd.z = 0.0
            if fwd.length > 1e-4:
                fwd.normalize()
                tip = p + fwd * 1.2 + Vector((0, 0, 0.05))
                base = p + Vector((0, 0, 0.05))
                left = fwd.cross(Vector((0, 0, 1))) * 0.25
                out["spawn"] += [base, tip, tip, tip - fwd * 0.35 + left, tip, tip - fwd * 0.35 - left]
    if sp.show_nav and NAV["cells"]:
        h = NAV["cell"] * 0.5
        for x, y, z in NAV["cells"]:
            c = pos_to_blender([x, y + 0.03, z])
            out["nav"] += [c + Vector((-h, 0, 0)), c + Vector((h, 0, 0)), c + Vector((0, -h, 0)), c + Vector((0, h, 0))]
        for cp in NAV["cover"]:
            p = pos_to_blender(cp["pos"])
            w = pos_to_blender(cp["wall"])
            top = p + Vector((0, 0, float(cp.get("height", 1.0))))
            out["cover"] += [p, top, top, top + Vector(w) * 0.5]
    return out


def _rebuild(scene):
    global _batches, _dirty
    _dirty = False
    _batches = []
    if gpu is None:
        return
    shader = gpu.shader.from_builtin("POLYLINE_UNIFORM_COLOR")
    for kind, pts in build_lines(scene).items():
        if pts:
            _batches.append((batch_for_shader(shader, "LINES", {"pos": [tuple(p) for p in pts]}), COLORS[kind], shader))


def _draw():
    scene = bpy.context.scene
    if scene is None or not getattr(scene, "loco", None) or not scene.loco.show_overlay_any():
        return
    if _dirty:
        _rebuild(scene)
    if not _batches:
        return
    region = bpy.context.region
    gpu.state.blend_set("ALPHA")
    gpu.state.depth_test_set("LESS_EQUAL")
    for batch, color, shader in _batches:
        shader.uniform_float("viewportSize", (region.width, region.height))
        shader.uniform_float("lineWidth", 1.5)
        shader.uniform_float("color", color)
        batch.draw(shader)
    gpu.state.depth_test_set("NONE")
    gpu.state.blend_set("NONE")


def register():
    global _handle
    if gpu is not None and _handle is None and not bpy.app.background:
        _handle = bpy.types.SpaceView3D.draw_handler_add(_draw, (), "WINDOW", "POST_VIEW")
    if mark_dirty not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(mark_dirty)


def unregister():
    global _handle
    if _handle is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_handle, "WINDOW")
        _handle = None
    if mark_dirty in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(mark_dirty)
