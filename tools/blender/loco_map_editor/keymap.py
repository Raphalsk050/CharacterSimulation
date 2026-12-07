"""Unity shortcuts in Blender's 3D view, as an add-on keymap that can be turned off.

  Q hand (LMB drag pans)   W move   E rotate   R scale   T rect (scale cage)
  F frame selection        Ctrl+D duplicate in place     Delete delete (no question)
  Ctrl+Shift+F align selection with the view             V (hold) snap to vertices
  Ctrl (while moving) snap to the grid                   Alt+LMB orbit
  RMB + WASD/QE fly (Shift faster, wheel changes speed; a click without moving opens the menu)
  F2 rename (Blender's own)                              Ctrl+P play/stop   Ctrl+Shift+P pause

Keys Blender uses for something else are taken only while the Unity keys are on (LocoLab panel >
Shortcuts, or the add-on's preferences). Turning them off gives every key back to Blender.
"""

import math
import time

import bpy
from mathutils import Matrix, Quaternion, Vector

from .util import safe_execute

_items = []  # (keymap, item) pairs this module added
_snap_saved = None
_enabled = True


def _prefs():
    try:
        return bpy.context.preferences.addons[__package__].preferences
    except Exception:
        return None


def unity_keys_enabled() -> bool:
    p = _prefs()
    return bool(p.unity_keys) if p is not None else _enabled


# ---------------------------------------------------------------- tools and operators

class LOCO_TL_hand(bpy.types.WorkSpaceTool):
    bl_space_type = "VIEW_3D"
    bl_context_mode = "OBJECT"
    bl_idname = "loco.hand_tool"
    bl_label = "Hand"
    bl_description = "Drag with the left mouse button to pan the view (Unity's Q)"
    bl_icon = "ops.view3d.move"
    bl_widget = None
    bl_keymap = (
        ("view3d.move", {"type": "LEFTMOUSE", "value": "PRESS"}, None),
        ("view3d.rotate", {"type": "LEFTMOUSE", "value": "PRESS", "alt": True}, None),
        ("view3d.zoom", {"type": "LEFTMOUSE", "value": "PRESS", "ctrl": True}, None),
    )


class LOCO_OT_duplicate_in_place(bpy.types.Operator):
    bl_idname = "loco.duplicate_in_place"
    bl_label = "Duplicate (in place)"
    bl_description = "Duplicate the selection where it is, the copies selected (Unity's Ctrl+D)"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and bool(context.selected_objects)

    @safe_execute
    def execute(self, context):
        bpy.ops.object.duplicate(linked=False)
        # Copies carry the original's GUID; give them their own now (live sync would do it too).
        from .props import new_guid

        for o in context.selected_objects:
            if hasattr(o, "loco"):
                o.loco.guid = new_guid()
        return {"FINISHED"}


class LOCO_OT_delete_now(bpy.types.Operator):
    bl_idname = "loco.delete_now"
    bl_label = "Delete"
    bl_description = "Delete the selection without asking (Unity's Delete)"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        return context.mode == "OBJECT" and bool(context.selected_objects)

    @safe_execute
    def execute(self, context):
        bpy.ops.object.delete(use_global=False, confirm=False)
        return {"FINISHED"}


def _view_rv3d(context):
    rv3d = getattr(context, "region_data", None)
    if rv3d is not None:
        return rv3d
    for area in (context.screen.areas if context.screen else []):
        if area.type == "VIEW_3D":
            return area.spaces.active.region_3d
    return None


class LOCO_OT_align_with_view(bpy.types.Operator):
    bl_idname = "loco.align_with_view"
    bl_label = "Align with View"
    bl_description = "Put the selection where the viewport camera is, looking the same way (Unity's Ctrl+Shift+F)"
    bl_options = {"REGISTER", "UNDO"}

    @safe_execute
    def execute(self, context):
        rv3d = _view_rv3d(context)
        if rv3d is None:
            self.report({"WARNING"}, "No 3D view")
            return {"CANCELLED"}
        align_objects_to_view(context.selected_objects, rv3d.view_matrix.inverted())
        return {"FINISHED"}


def align_objects_to_view(objects, view_to_world: Matrix):
    eye = view_to_world.translation
    rot = view_to_world.to_quaternion()
    for o in objects:
        sc = o.matrix_world.to_scale()
        o.matrix_world = Matrix.LocRotScale(eye, rot, sc)


class LOCO_OT_snap_hold(bpy.types.Operator):
    bl_idname = "loco.snap_hold"
    bl_label = "Vertex Snap (hold)"
    bl_description = "While V is held, moving snaps to vertices (Unity's V)"

    enable: bpy.props.BoolProperty(default=True)

    def execute(self, context):
        set_vertex_snap(context.scene.tool_settings, self.enable)
        return {"FINISHED"}


def set_vertex_snap(ts, on: bool):
    global _snap_saved
    if on:
        if _snap_saved is None:
            _snap_saved = (ts.use_snap, set(ts.snap_elements), ts.snap_target)
        ts.use_snap = True
        ts.snap_elements = {"VERTEX"}
        ts.snap_target = "CLOSEST"
    elif _snap_saved is not None:
        ts.use_snap, elems, ts.snap_target = _snap_saved
        ts.snap_elements = elems
        _snap_saved = None


def grid_snap_defaults(scene):
    """Ctrl while moving snaps: to grid steps, on the absolute grid (Unity's Ctrl-drag)."""
    ts = scene.tool_settings
    if not ts.use_snap:
        ts.snap_elements = {"INCREMENT"}
        try:
            ts.use_snap_grid_absolute = True
        except Exception:
            pass


class LOCO_OT_fly(bpy.types.Operator):
    bl_idname = "loco.fly"
    bl_label = "Fly (RMB + WASD)"
    bl_description = "Hold the right mouse button: mouse looks, WASD moves, Q/E down/up, Shift faster (Unity's flythrough)"

    _timer = None

    def invoke(self, context, event):
        if context.area is None or context.area.type != "VIEW_3D":
            return {"PASS_THROUGH"}
        self.rv3d = context.region_data
        if self.rv3d.view_perspective == "CAMERA":
            return {"PASS_THROUGH"}
        if not self.rv3d.is_perspective:
            self.rv3d.view_perspective = "PERSP"
        self.start = (event.mouse_x, event.mouse_y)
        self.last = self.start
        self.moved = False
        self.keys = set()
        self.speed = context.scene.loco.fly_speed
        self.t = time.perf_counter()
        self._timer = context.window_manager.event_timer_add(1.0 / 90.0, window=context.window)
        context.window_manager.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def _eye(self):
        rv = self.rv3d
        return rv.view_location + rv.view_rotation @ Vector((0.0, 0.0, rv.view_distance))

    def _set_eye(self, eye, rot):
        rv = self.rv3d
        rv.view_rotation = rot
        rv.view_location = eye - rot @ Vector((0.0, 0.0, rv.view_distance))

    def modal(self, context, event):
        if event.type == "MOUSEMOVE":
            dx = event.mouse_x - self.last[0]
            dy = event.mouse_y - self.last[1]
            self.last = (event.mouse_x, event.mouse_y)
            if abs(event.mouse_x - self.start[0]) + abs(event.mouse_y - self.start[1]) > 3:
                self.moved = True
            if self.moved:
                eye = self._eye()
                rot = self.rv3d.view_rotation
                yaw = Quaternion((0.0, 0.0, 1.0), -dx * 0.004)
                right = rot @ Vector((1.0, 0.0, 0.0))
                pitch = Quaternion(right, dy * 0.004)
                new = (yaw @ pitch @ rot).normalized()
                # do not roll over the top
                if (new @ Vector((0.0, 1.0, 0.0))).z > 0.02:
                    self._set_eye(eye, new)
                else:
                    self._set_eye(eye, (yaw @ rot).normalized())
            return {"RUNNING_MODAL"}
        if event.type in {"W", "A", "S", "D", "Q", "E"}:
            if event.value == "PRESS":
                self.keys.add(event.type)
                self.moved = True
            elif event.value == "RELEASE":
                self.keys.discard(event.type)
            return {"RUNNING_MODAL"}
        if event.type in {"WHEELUPMOUSE", "WHEELDOWNMOUSE"}:
            self.speed *= 1.25 if event.type == "WHEELUPMOUSE" else 0.8
            self.speed = max(0.5, min(400.0, self.speed))
            context.scene.loco.fly_speed = self.speed
            return {"RUNNING_MODAL"}
        if event.type == "TIMER":
            now = time.perf_counter()
            dt = min(0.1, now - self.t)
            self.t = now
            if self.keys:
                rot = self.rv3d.view_rotation
                d = Vector((0.0, 0.0, 0.0))
                if "W" in self.keys:
                    d += rot @ Vector((0.0, 0.0, -1.0))
                if "S" in self.keys:
                    d -= rot @ Vector((0.0, 0.0, -1.0))
                if "D" in self.keys:
                    d += rot @ Vector((1.0, 0.0, 0.0))
                if "A" in self.keys:
                    d -= rot @ Vector((1.0, 0.0, 0.0))
                if "E" in self.keys:
                    d += Vector((0.0, 0.0, 1.0))
                if "Q" in self.keys:
                    d -= Vector((0.0, 0.0, 1.0))
                if d.length > 0:
                    v = self.speed * (3.0 if event.shift else 1.0)
                    self._set_eye(self._eye() + d.normalized() * v * dt, rot)
            return {"RUNNING_MODAL"}
        if event.type == "RIGHTMOUSE" and event.value == "RELEASE" or event.type == "ESC":
            self._finish(context)
            if not self.moved and event.type == "RIGHTMOUSE":
                bpy.ops.wm.call_menu(name="VIEW3D_MT_object_context_menu")
            return {"FINISHED"}
        return {"RUNNING_MODAL"}

    def _finish(self, context):
        if self._timer is not None:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None


class LOCO_OT_toggle_unity_keys(bpy.types.Operator):
    bl_idname = "loco.toggle_unity_keys"
    bl_label = "Unity Shortcuts On/Off"
    bl_description = "Turn the Unity shortcuts on or off (off gives every key back to Blender)"

    def execute(self, context):
        global _enabled
        p = _prefs()
        if p is not None:
            p.unity_keys = not p.unity_keys  # its update callback re-registers the keymap
        else:
            _enabled = not _enabled
            apply_keymap()
        self.report({"INFO"}, f"Unity shortcuts {'on' if unity_keys_enabled() else 'off'}")
        return {"FINISHED"}


# ---------------------------------------------------------------- keymap

# (keymap name, space, operator, key, value, modifiers, properties)
BINDINGS = [
    ("Object Mode", "EMPTY", "wm.tool_set_by_id", "Q", "PRESS", {}, {"name": "loco.hand_tool"}),
    ("Object Mode", "EMPTY", "wm.tool_set_by_id", "W", "PRESS", {}, {"name": "builtin.move"}),
    ("Object Mode", "EMPTY", "wm.tool_set_by_id", "E", "PRESS", {}, {"name": "builtin.rotate"}),
    ("Object Mode", "EMPTY", "wm.tool_set_by_id", "R", "PRESS", {}, {"name": "builtin.scale"}),
    ("Object Mode", "EMPTY", "wm.tool_set_by_id", "T", "PRESS", {}, {"name": "builtin.scale_cage"}),
    ("Object Mode", "EMPTY", "wm.tool_set_by_id", "P", "PRESS", {}, {"name": "loco.place_tool"}),
    ("3D View", "VIEW_3D", "view3d.view_selected", "F", "PRESS", {}, {}),
    ("Object Mode", "EMPTY", "loco.duplicate_in_place", "D", "PRESS", {"ctrl": True}, {}),
    ("Object Mode", "EMPTY", "loco.delete_now", "DEL", "PRESS", {}, {}),
    ("Object Mode", "EMPTY", "loco.align_with_view", "F", "PRESS", {"ctrl": True, "shift": True}, {}),
    ("Object Mode", "EMPTY", "loco.snap_hold", "V", "PRESS", {}, {"enable": True}),
    ("Object Mode", "EMPTY", "loco.snap_hold", "V", "RELEASE", {}, {"enable": False}),
    ("3D View", "VIEW_3D", "view3d.rotate", "LEFTMOUSE", "PRESS", {"alt": True}, {}),
    ("3D View", "VIEW_3D", "loco.fly", "RIGHTMOUSE", "PRESS", {}, {}),
    ("Object Mode", "EMPTY", "loco.launch_game", "P", "PRESS", {"ctrl": True}, {}),
    ("Object Mode", "EMPTY", "loco.pause_game", "P", "PRESS", {"ctrl": True, "shift": True}, {}),
]


def _unregister_keymap():
    for km, kmi in _items:
        try:
            km.keymap_items.remove(kmi)
        except Exception:
            pass
    _items.clear()


def apply_keymap():
    """(Re)builds the add-on keymap from the on/off setting."""
    _unregister_keymap()
    kc = bpy.context.window_manager.keyconfigs.addon if bpy.context.window_manager else None
    if kc is None or not unity_keys_enabled():
        return 0
    for km_name, space, op, key, value, mods, props in BINDINGS:
        km = kc.keymaps.get(km_name) or kc.keymaps.new(name=km_name, space_type=space)
        kmi = km.keymap_items.new(op, key, value, **mods)
        for k, v in props.items():
            setattr(kmi.properties, k, v)
        _items.append((km, kmi))
    return len(_items)


def keymap_items():
    return [(km.name, kmi.idname, kmi.type, kmi.value, kmi.ctrl, kmi.shift, kmi.alt) for km, kmi in _items]


def _on_pref_change(self, context):
    apply_keymap()


class LocoAddonPreferences(bpy.types.AddonPreferences):
    bl_idname = __package__

    unity_keys: bpy.props.BoolProperty(
        name="Unity Shortcuts",
        description="Q/W/E/R/T tools, F frame, Ctrl+D, Delete, V vertex snap, Alt+LMB orbit, RMB+WASD fly, Ctrl+P play",
        default=True,
        update=_on_pref_change,
    )
    auto_layout: bpy.props.BoolProperty(
        name="Open Maps in the LocoLab Layout",
        description="Switch to the LocoLab workspace when a map is opened or imported",
        default=True,
    )
    hide_blender_panels: bpy.props.BoolProperty(
        name="Inspector Shows Game Panels Only",
        description="In the LocoLab workspace, hide Blender's own object and scene panels in the Properties editor",
        default=True,
    )

    def draw(self, context):
        self.layout.prop(self, "unity_keys")
        self.layout.prop(self, "auto_layout")
        self.layout.prop(self, "hide_blender_panels")
        col = self.layout.column(align=True)
        for line in __doc__.strip().splitlines()[2:9]:
            col.label(text=line.strip())


CLASSES = (
    LOCO_OT_duplicate_in_place,
    LOCO_OT_delete_now,
    LOCO_OT_align_with_view,
    LOCO_OT_snap_hold,
    LOCO_OT_fly,
    LOCO_OT_toggle_unity_keys,
    LocoAddonPreferences,
)


def register():
    for cls in CLASSES:
        bpy.utils.register_class(cls)
    try:
        bpy.utils.register_tool(LOCO_TL_hand, separator=True)
    except Exception:
        pass  # no tool system (background mode)
    apply_keymap()


def unregister():
    _unregister_keymap()
    try:
        bpy.utils.unregister_tool(LOCO_TL_hand)
    except Exception:
        pass
    for cls in reversed(CLASSES):
        try:
            bpy.utils.unregister_class(cls)
        except Exception:
            pass
