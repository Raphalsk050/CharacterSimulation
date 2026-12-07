"""Click to place the selected asset on whatever surface is under the mouse; drag to paint many.

In the viewport: LMB places (on the surface under the mouse, snapped to the grid when a grid step is
set, turned at random when asked, tilted to the surface when asked). Holding LMB and dragging
paints: one copy every `spacing` metres, `count` copies scattered within `radius`. Esc or RMB ends.
All copies of a model share its mesh, so painting thousands of plants stays light.
"""

import math
import random

import bpy
from bpy_extras import view3d_utils
from mathutils import Matrix, Quaternion, Vector

from . import assets_browser
from .util import problem, safe_execute


def surface_hit(context, region, rv3d, coord, ignore=()):
    origin = view3d_utils.region_2d_to_origin_3d(region, rv3d, coord)
    direction = view3d_utils.region_2d_to_vector_3d(region, rv3d, coord)
    depsgraph = context.evaluated_depsgraph_get()
    for _ in range(8):
        hit, loc, normal, _i, obj, _m = context.scene.ray_cast(depsgraph, origin, direction)
        if not hit:
            break
        if obj is None or obj.name not in ignore:
            return loc, normal
        origin = loc + direction * 1e-3
    # Nothing under the mouse: the ground plane z = cursor height.
    z0 = context.scene.cursor.location.z
    if abs(direction.z) > 1e-6:
        t = (z0 - origin.z) / direction.z
        if t > 0:
            return origin + direction * t, Vector((0.0, 0.0, 1.0))
    return None, None


def place_at(context, item, loc, normal, rng=None):
    """Places one copy of the asset at loc (bottom on the surface) and returns the object."""
    sp = context.scene.loco
    rng = rng or random
    loc = Vector(loc)
    if sp.place_grid > 0.0:
        g = sp.place_grid
        loc.x = round(loc.x / g) * g
        loc.y = round(loc.y / g) * g
    cursor = context.scene.cursor
    saved = cursor.location.copy()
    cursor.location = loc
    try:
        obj = assets_browser.place_asset(context, item)
    finally:
        cursor.location = saved
    if obj is None:
        return None
    rot = Quaternion()
    if sp.place_align_normal and normal is not None and Vector(normal).length > 0.5:
        rot = Vector((0.0, 0.0, 1.0)).rotation_difference(Vector(normal).normalized())
    if sp.place_random_yaw:
        rot = rot @ Quaternion((0.0, 0.0, 1.0), rng.uniform(0.0, 2.0 * math.pi))
    if sp.place_random_scale > 0.0:
        s = 1.0 + rng.uniform(-sp.place_random_scale, sp.place_random_scale)
        obj.scale = obj.scale * s
    if rot != Quaternion():
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = rot @ obj.rotation_quaternion
    return obj


def paint_at(context, item, center, normal, rng=None, ray=None):
    """Scatters `paint_count` copies within `paint_radius` of center; ray(x, y) gives (loc, normal)."""
    sp = context.scene.loco
    rng = rng or random
    made = []
    for _ in range(max(1, sp.paint_count)):
        a = rng.uniform(0.0, 2.0 * math.pi)
        r = sp.paint_radius * math.sqrt(rng.uniform(0.0, 1.0))
        p = Vector((center.x + math.cos(a) * r, center.y + math.sin(a) * r, center.z))
        n = normal
        if ray is not None:
            hit = ray(p)
            if hit[0] is None:
                continue
            p, n = hit
        o = place_at(context, item, p, n, rng)
        if o is not None:
            made.append(o)
    return made


class LOCO_OT_place_mode(bpy.types.Operator):
    bl_idname = "loco.place_mode"
    bl_label = "Place / Paint in Viewport"
    bl_description = "LMB places the selected asset on the surface under the mouse; drag to paint; Esc or RMB ends"
    bl_options = {"REGISTER", "UNDO"}

    def invoke(self, context, event):
        scene = context.scene
        if context.area is None or context.area.type != "VIEW_3D":
            self.report({"WARNING"}, "Start it from the 3D view (LocoLab panel button or shortcut)")
            return {"CANCELLED"}
        if not (0 <= scene.loco.asset_index < len(scene.loco_assets)):
            self.report({"WARNING"}, "Pick an asset in the Asset Browser first")
            return {"CANCELLED"}
        self.item_index = scene.loco.asset_index
        self.painting = False
        self.last = None
        self.placed = 0
        context.window.cursor_modal_set("CROSSHAIR")
        context.area.header_text_set(self._help(context))
        context.window_manager.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def _help(self, context):
        it = context.scene.loco_assets[self.item_index]
        return f"Placing {it.label}: LMB place, drag paint ({context.scene.loco.paint_spacing:.1f} m), Esc/RMB done"

    def _hit(self, context, event):
        return surface_hit(context, context.region, context.region_data, (event.mouse_region_x, event.mouse_region_y))

    @safe_execute
    def modal(self, context, event):
        item = context.scene.loco_assets[self.item_index]
        if event.type in {"ESC", "RIGHTMOUSE"} and event.value == "PRESS":
            return self._end(context)
        if event.type in {"MIDDLEMOUSE", "WHEELUPMOUSE", "WHEELDOWNMOUSE"} or (event.type == "LEFTMOUSE" and event.alt):
            return {"PASS_THROUGH"}
        if event.type == "LEFTMOUSE" and event.value == "PRESS":
            loc, n = self._hit(context, event)
            if loc is not None:
                place_at(context, item, loc, n)
                self.placed += 1
                self.last = loc
                self.painting = True
            return {"RUNNING_MODAL"}
        if event.type == "LEFTMOUSE" and event.value == "RELEASE":
            self.painting = False
            return {"RUNNING_MODAL"}
        if event.type == "MOUSEMOVE" and self.painting:
            loc, n = self._hit(context, event)
            if loc is not None and (self.last is None or (loc - self.last).length >= context.scene.loco.paint_spacing):
                region, rv3d = context.region, context.region_data

                def ray(p):
                    c = view3d_utils.location_3d_to_region_2d(region, rv3d, p)
                    return surface_hit(context, region, rv3d, c) if c is not None else (p, n)

                made = paint_at(context, item, loc, n, ray=ray)
                self.placed += len(made)
                self.last = loc
            return {"RUNNING_MODAL"}
        return {"PASS_THROUGH"}

    def _end(self, context):
        context.window.cursor_modal_restore()
        context.area.header_text_set(None)
        self.report({"INFO"}, f"Placed {self.placed}")
        return {"FINISHED"}


class LOCO_OT_drop_to_ground(bpy.types.Operator):
    bl_idname = "loco.drop_to_ground"
    bl_label = "Drop to Ground"
    bl_description = "Move each selected object straight down until its bottom rests on what is below"
    bl_options = {"REGISTER", "UNDO"}

    @safe_execute
    def execute(self, context):
        n = drop_to_ground(context, context.selected_objects)
        self.report({"INFO"}, f"Dropped {n} of {len(context.selected_objects)}")
        return {"FINISHED"}


def drop_to_ground(context, objects) -> int:
    depsgraph = context.evaluated_depsgraph_get()
    moved = 0
    names = {o.name for o in objects}
    for o in objects:
        corners = [o.matrix_world @ Vector(c) for c in o.bound_box]
        bottom = min(c.z for c in corners)
        cx = sum(c.x for c in corners) / 8.0
        cy = sum(c.y for c in corners) / 8.0
        origin = Vector((cx, cy, bottom - 1e-3))
        hit_z = None
        start = origin
        for _ in range(8):
            hit, loc, _n, _i, obj, _m = context.scene.ray_cast(depsgraph, start, Vector((0.0, 0.0, -1.0)))
            if not hit:
                break
            if obj is not None and obj.name in names:
                start = loc - Vector((0, 0, 1e-3))
                continue
            hit_z = loc.z
            break
        if hit_z is None:
            continue
        o.location.z += hit_z - bottom
        moved += 1
    return moved


class LOCO_OT_randomize(bpy.types.Operator):
    bl_idname = "loco.randomize"
    bl_label = "Random Turn / Size"
    bl_description = "Turn each selected object a random amount about Z and vary its size by the Random Size share"
    bl_options = {"REGISTER", "UNDO"}

    seed: bpy.props.IntProperty(default=0)

    @safe_execute
    def execute(self, context):
        rng = random.Random(self.seed or None)
        sp = context.scene.loco
        for o in context.selected_objects:
            o.rotation_mode = "XYZ"
            o.rotation_euler.z = rng.uniform(0.0, 2.0 * math.pi)
            if sp.place_random_scale > 0:
                o.scale = o.scale * (1.0 + rng.uniform(-sp.place_random_scale, sp.place_random_scale))
        return {"FINISHED"}


CLASSES = (LOCO_OT_place_mode, LOCO_OT_drop_to_ground, LOCO_OT_randomize)


def register():
    for c in CLASSES:
        bpy.utils.register_class(c)


def unregister():
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)
