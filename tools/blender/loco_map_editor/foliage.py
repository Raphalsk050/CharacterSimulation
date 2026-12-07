"""Vegetation painted on a terrain: trees, shrubs, rocks, ferns, grass, by the thousand.

A FOLIAGE object is a mesh of points only, one a copy. Its attributes say which of the object's
kinds a copy is (`kind`), its turn about the up axis (`yaw`, radians, the game's yaw), its size
(`scale`) and the model's variant (`variant`). Its kinds (obj.loco.foliage_kinds): a nature model
(assets/nature.json model.*), how many to a square metre, the sizes to pick from, and whether it is
ground cover (grass, moss: drawn by the ten thousand, thinned with distance, no shadow) or a plant.
Blender shows the real models on the points (geometry nodes, modifier "LocoFoliage").

Foliage Paint (toolbar): over a terrain, fills the brush with copies of the kind picked in the
Inspector up to its density, never two closer than the density allows; Shift takes them away. A
stroke is one undo step; Esc puts it back. The terrain's foliage object is made on its first kind.

scene.json "foliage": its kinds and a points file of 7 float32 a copy: x, y, z (the game's axes),
yaw, scale, kind, variant.
"""

import math
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

from . import terrain
from .props import ensure_guid
from .util import problem, safe_execute

ROLE = "FOLIAGE"
POINTS_SUFFIX = ".f32"
FIELDS = 7
MAX_KINDS = 32
ATTRS = (("kind", "INT"), ("yaw", "FLOAT"), ("scale", "FLOAT"), ("variant", "INT"))

_models = {"roles": None}


def model_sets() -> dict:
    """{role: glTF file} of nature.json's model.* roles, in the file's order."""
    if _models["roles"] is None:
        import json

        from .assets_browser import find_project_root

        roles = {}
        try:
            nat = find_project_root(getattr(bpy.context, "scene", None)) / "assets" / "nature.json"
            d = json.loads(nat.read_text(encoding="utf-8"))
            root = Path(d.get("root", ""))
            roles = {k: root / v for k, v in d.get("roles", {}).items() if k.startswith("model.")}
        except Exception as exc:
            problem(f"nature.json: {exc}")
        _models["roles"] = roles
    return _models["roles"]


def is_foliage(obj) -> bool:
    return obj is not None and obj.type == "MESH" and obj.loco.role == ROLE


# ----------------------------------------------------------------------------------------------
# The points
# ----------------------------------------------------------------------------------------------

class Points:
    """A foliage object's copies as arrays: xyz (n x 3, Blender world), kind, yaw, scale, variant."""

    def __init__(self, xyz=None, kind=None, yaw=None, scale=None, variant=None):
        self.xyz = np.zeros((0, 3), np.float32) if xyz is None else np.asarray(xyz, np.float32).reshape(-1, 3)
        n = len(self.xyz)
        self.kind = np.zeros(n, np.int32) if kind is None else np.asarray(kind, np.int32)
        self.yaw = np.zeros(n, np.float32) if yaw is None else np.asarray(yaw, np.float32)
        self.scale = np.ones(n, np.float32) if scale is None else np.asarray(scale, np.float32)
        self.variant = np.zeros(n, np.int32) if variant is None else np.asarray(variant, np.int32)

    def __len__(self):
        return len(self.xyz)

    def copy(self):
        return Points(self.xyz.copy(), self.kind.copy(), self.yaw.copy(), self.scale.copy(), self.variant.copy())

    def keep(self, mask):
        return Points(self.xyz[mask], self.kind[mask], self.yaw[mask], self.scale[mask], self.variant[mask])

    def add(self, other):
        return Points(np.concatenate([self.xyz, other.xyz]), np.concatenate([self.kind, other.kind]),
                      np.concatenate([self.yaw, other.yaw]), np.concatenate([self.scale, other.scale]),
                      np.concatenate([self.variant, other.variant]))


def read_points(obj) -> Points:
    me = obj.data
    n = len(me.vertices)
    co = np.empty(n * 3, np.float32)
    me.vertices.foreach_get("co", co)
    xyz = (np.asarray(obj.matrix_world, np.float32)[:3, :3] @ co.reshape(-1, 3).T).T + np.asarray(obj.matrix_world.translation, np.float32)
    out = {}
    for name, kind in ATTRS:
        a = me.attributes.get(name)
        v = np.zeros(n, np.int32 if kind == "INT" else np.float32)
        if a is not None and len(a.data) == n:
            a.data.foreach_get("value", v)
        elif name == "scale":
            v[:] = 1.0
        out[name] = v
    return Points(xyz, out["kind"], out["yaw"], out["scale"], out["variant"])


def write_points(obj, p: Points):
    """Puts the copies in the mesh (the object kept where it is made: at the origin, unturned)."""
    me = obj.data
    me.clear_geometry()
    me.vertices.add(len(p))
    inv = np.linalg.inv(np.asarray(obj.matrix_world, np.float64))
    local = (inv[:3, :3] @ p.xyz.T.astype(np.float64)).T + inv[:3, 3]
    me.vertices.foreach_set("co", local.astype(np.float32).ravel())
    for name, kind in ATTRS:
        a = me.attributes.get(name) or me.attributes.new(name, kind, "POINT")
        a.data.foreach_set("value", getattr(p, name))
    me.update()
    terrain._bump(me)


def make_foliage(context, ground):
    """A terrain's foliage object (no copies yet), beside it in its collection."""
    me = bpy.data.meshes.new(f"{ground.name}_Foliage")
    obj = bpy.data.objects.new(f"{ground.name}_Foliage", me)
    coll = ground.users_collection[0] if ground.users_collection else context.scene.collection
    coll.objects.link(obj)
    obj.loco.role = ROLE
    obj.loco.collider = "NONE"
    obj.loco.foliage_ground = ensure_guid(ground)
    write_points(obj, Points())
    return obj


def foliage_of(ground, create_in=None):
    """The foliage object painted on this terrain (made, in `create_in` context, when there is none).
    Without `create_in` it writes nothing (panels call it while drawing)."""
    guid = ensure_guid(ground) if create_in is not None else ground.loco.guid
    if not guid:
        return None
    for o in bpy.data.objects:
        if is_foliage(o) and o.loco.foliage_ground == guid:
            return o
    return make_foliage(create_in, ground) if create_in is not None else None


# ----------------------------------------------------------------------------------------------
# A dab
# ----------------------------------------------------------------------------------------------

def fill(p: Points, ground, h, center, radius, kind_index, kind, strength, rng) -> Points:
    """Copies of one kind added inside the circle (Blender x, y) towards its density: never two of
    that kind closer than the density allows, each on the ground, turned and sized at random."""
    area = math.pi * radius * radius
    want = kind.density * area
    gap = 0.75 / math.sqrt(kind.density)  # (a square grid at that density has them 1 / sqrt apart)
    d = np.hypot(p.xyz[:, 0] - center[0], p.xyz[:, 1] - center[1])
    near = (p.kind == kind_index) & (d < radius + gap)
    have = int(np.count_nonzero(near & (d < radius)))
    add = int(math.ceil(max(0.0, want - have) * min(1.0, max(strength, 0.0))))
    if add <= 0:
        return Points()
    others = p.xyz[near, :2]
    cols, rows, sp = terrain.grid_of(ground)
    org = ground.matrix_world.translation
    x0, x1, y0, y1 = org.x, org.x + (cols - 1) * sp, org.y - (rows - 1) * sp, org.y
    taken = []
    tries = rng.random((add * 6, 2))
    r = radius * np.sqrt(tries[:, 0])
    a = 2.0 * math.pi * tries[:, 1]
    cand = np.stack([center[0] + r * np.cos(a), center[1] + r * np.sin(a)], axis=1)
    inside = (cand[:, 0] >= x0) & (cand[:, 0] <= x1) & (cand[:, 1] >= y0) & (cand[:, 1] <= y1)
    for q in cand[inside]:
        if len(taken) >= add:
            break
        if len(others) and np.min(np.hypot(others[:, 0] - q[0], others[:, 1] - q[1])) < gap:
            continue
        if taken and np.min(np.hypot(np.array(taken)[:, 0] - q[0], np.array(taken)[:, 1] - q[1])) < gap:
            continue
        taken.append(q)
    if not taken:
        return Points()
    t = np.array(taken, np.float32)
    z = np.array([terrain.height_at(ground, h, (float(x), float(y))) for x, y in t], np.float32)
    n = len(t)
    lo_s, hi_s = sorted((kind.scale_min, kind.scale_max))
    return Points(np.column_stack([t, z]), np.full(n, kind_index, np.int32), rng.uniform(-math.pi, math.pi, n).astype(np.float32),
                  rng.uniform(lo_s, hi_s, n).astype(np.float32), rng.integers(0, max(1, kind.variants), n).astype(np.int32))


def thin(p: Points, center, radius, kind_index, strength, rng) -> Points:
    """Takes away copies of that kind inside the circle: `strength` of them (at least one)."""
    inside = (p.kind == kind_index) & (np.hypot(p.xyz[:, 0] - center[0], p.xyz[:, 1] - center[1]) < radius)
    idx = np.nonzero(inside)[0]
    if len(idx) == 0:
        return p
    n = max(1, int(round(len(idx) * min(1.0, max(strength, 0.0)))))
    gone = np.zeros(len(p), bool)
    gone[rng.choice(idx, size=min(n, len(idx)), replace=False)] = True
    return p.keep(~gone)


# ----------------------------------------------------------------------------------------------
# What Blender shows: the real models on the points
# ----------------------------------------------------------------------------------------------

STAND_IN = "LocoFoliage_Stand_in"


def _stand_in():
    """A small cone: what shows a kind whose model cannot be read (or a file saved light)."""
    me = bpy.data.meshes.get(STAND_IN)
    if me is None:
        import bmesh

        me = bpy.data.meshes.new(STAND_IN)
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, segments=6, radius1=0.4, radius2=0.0, depth=1.0,
                              matrix=Matrix.Translation((0.0, 0.0, 0.5)))
        bm.to_mesh(me)
        bm.free()
    return me


def _proxy_mesh(role):
    from . import real_models

    path = model_sets().get(role)
    me = real_models.load_nature_mesh(path, role) if path is not None else None
    return me if me is not None else _stand_in()


def _proxies(obj):
    coll = bpy.data.collections.get(f"LocoFoliage_{obj.name}")
    return list(coll.objects) if coll is not None else []


def save_light():
    """Every foliage model shown as the stand-in, so the real ones (tens of MB) are not saved in
    the file; restore_models() brings them back when it opens."""
    for o in bpy.data.objects:
        if is_foliage(o):
            for p in _proxies(o):
                p.data = _stand_in()


def restore_models():
    """The real models back on foliage saved light (run when a file opens)."""
    for o in list(bpy.data.objects):
        if is_foliage(o) and any(p.data is not None and p.data.name == STAND_IN for p in _proxies(o)):
            try:
                refresh_preview(o)
            except Exception as exc:
                problem(f"Foliage {o.name}: models not shown: {exc}")


def _build_group(name):
    """Points to instances: the model picked by `kind`, turned by `yaw` about z, sized by `scale`."""
    ng = bpy.data.node_groups.new(name, "GeometryNodeTree")
    ng.interface.new_socket("Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    ng.interface.new_socket("Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")
    n = ng.nodes
    gi, go = n.new("NodeGroupInput"), n.new("NodeGroupOutput")
    ci = n.new("GeometryNodeCollectionInfo")
    ci.name = "Models"
    ci.inputs["Separate Children"].default_value = True
    ci.inputs["Reset Children"].default_value = True
    inst = n.new("GeometryNodeInstanceOnPoints")
    inst.inputs["Pick Instance"].default_value = True
    named = {}
    for attr, kind in (("kind", "INT"), ("yaw", "FLOAT"), ("scale", "FLOAT")):
        a = n.new("GeometryNodeInputNamedAttribute")
        a.data_type = kind
        a.inputs["Name"].default_value = attr
        named[attr] = a
    rot = n.new("ShaderNodeCombineXYZ")
    L = ng.links
    L.new(gi.outputs["Geometry"], inst.inputs["Points"])
    L.new(ci.outputs["Instances"], inst.inputs["Instance"])
    L.new(named["kind"].outputs["Attribute"], inst.inputs["Instance Index"])
    L.new(named["yaw"].outputs["Attribute"], rot.inputs["Z"])
    L.new(rot.outputs["Vector"], inst.inputs["Rotation"])
    L.new(named["scale"].outputs["Attribute"], inst.inputs["Scale"])
    L.new(inst.outputs["Instances"], go.inputs["Geometry"])
    return ng


def refresh_preview(obj):
    """The modifier that draws a model on every point, one model a kind, in kind order."""
    lp = obj.loco
    cname = f"LocoFoliage_{obj.name}"
    coll = bpy.data.collections.get(cname) or bpy.data.collections.new(cname)
    for o in list(coll.objects):
        coll.objects.unlink(o)
        if o.users == 0:
            bpy.data.objects.remove(o)
    for k, kind in enumerate(lp.foliage_kinds):
        # (Named in kind order: Collection Info lists its children by name.)
        o = bpy.data.objects.new(f"{cname}_{k:02d}", _proxy_mesh(kind.role))
        coll.objects.link(o)
    # A node group of its own, its Collection Info pointed at the object's models (a modifier's
    # collection input cannot be set from Python in every Blender this runs in).
    mod = obj.modifiers.get("LocoFoliage") or obj.modifiers.new("LocoFoliage", "NODES")
    ng = mod.node_group
    if ng is None or ng.nodes.get("Models") is None:
        ng = _build_group(f"LocoFoliage_{obj.name}")
        mod.node_group = ng
    ng.nodes["Models"].inputs["Collection"].default_value = coll
    obj.data.update()
    return mod


# ----------------------------------------------------------------------------------------------
# Kinds: add, change, remove
# ----------------------------------------------------------------------------------------------

def _model_items(self, context):
    items = [(r, r[len("model."):].replace("_", " ").replace(".", ": ").title(), str(p)) for r, p in model_sets().items()]
    _model_items.keep = items
    return items or [("model.ground.grass_tuft", "Ground: Grass Tuft", "")]


def _ground_of(context):
    obj = context.object
    if terrain.is_terrain(obj):
        return obj
    if is_foliage(obj):
        for o in bpy.data.objects:
            if terrain.is_terrain(o) and o.loco.guid == obj.loco.foliage_ground:
                return o
    return None


def _foliage_ctx(context):
    obj = context.object
    if is_foliage(obj):
        return obj
    g = _ground_of(context)
    return foliage_of(g) if g is not None else None


class LOCO_OT_foliage_kind_add(bpy.types.Operator):
    """Adds a kind of plant to paint on this terrain (its foliage object is made on the first)"""

    bl_idname = "loco.foliage_kind_add"
    bl_label = "Add Plant Kind"
    bl_options = {"REGISTER", "UNDO"}
    bl_property = "role"

    role: bpy.props.EnumProperty(name="Model", items=_model_items)

    @classmethod
    def poll(cls, context):
        f = _foliage_ctx(context)
        return _ground_of(context) is not None and (f is None or len(f.loco.foliage_kinds) < MAX_KINDS)

    def invoke(self, context, event):
        context.window_manager.invoke_search_popup(self)
        return {"RUNNING_MODAL"}

    @safe_execute
    def execute(self, context):
        f = foliage_of(_ground_of(context), create_in=context)
        k = f.loco.foliage_kinds.add()
        k.role = self.role
        # Grass and moss are ground cover; trees, shrubs, rocks and wood are plants.
        small = self.role.startswith("model.ground.")
        k.cover = self.role in ("model.ground.grass_tuft", "model.ground.grass_short", "model.ground.moss")
        k.density = 6.0 if k.cover else (0.5 if small else 0.02 if self.role.startswith("model.tree.") else 0.08)
        f.loco.foliage_kind_index = len(f.loco.foliage_kinds) - 1
        refresh_preview(f)
        return {"FINISHED"}


class LOCO_OT_foliage_kind_remove(bpy.types.Operator):
    """Takes the picked kind out, and every copy of it"""

    bl_idname = "loco.foliage_kind_remove"
    bl_label = "Remove Plant Kind"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        f = _foliage_ctx(context)
        return f is not None and 0 <= f.loco.foliage_kind_index < len(f.loco.foliage_kinds)

    @safe_execute
    def execute(self, context):
        f = _foliage_ctx(context)
        k = f.loco.foliage_kind_index
        p = read_points(f)
        p = p.keep(p.kind != k)
        p.kind[p.kind > k] -= 1
        write_points(f, p)
        f.loco.foliage_kinds.remove(k)
        f.loco.foliage_kind_index = max(0, min(k, len(f.loco.foliage_kinds) - 1))
        refresh_preview(f)
        return {"FINISHED"}


class LOCO_UL_foliage_kinds(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        row = layout.row(align=True)
        row.label(text=item.role[len("model."):], icon="OUTLINER_OB_POINTCLOUD" if item.cover else "OUTLINER_OB_CURVES")
        row.prop(item, "density", text="", emboss=False)


def draw_kinds(layout, obj):
    """The Inspector's Vegetation box, on the terrain or on its foliage object."""
    f = obj if is_foliage(obj) else foliage_of(obj)
    box = layout.box()
    if f is None:
        box.label(text="Vegetation: none yet, painted with Foliage Paint")
        box.operator("loco.foliage_kind_add", text="Add Plant Kind", icon="ADD")
        return
    p_count = len(f.data.vertices)
    box.label(text=f"Vegetation: {p_count} copies, {len(f.loco.foliage_kinds)} kinds")
    row = box.row()
    row.template_list("LOCO_UL_foliage_kinds", "", f.loco, "foliage_kinds", f.loco, "foliage_kind_index", rows=3)
    col = row.column(align=True)
    col.operator("loco.foliage_kind_add", text="", icon="ADD")
    col.operator("loco.foliage_kind_remove", text="", icon="REMOVE")
    if 0 <= f.loco.foliage_kind_index < len(f.loco.foliage_kinds):
        k = f.loco.foliage_kinds[f.loco.foliage_kind_index]
        box.label(text=k.role)
        r = box.row(align=True)
        r.prop(k, "density")
        r.prop(k, "cover", toggle=True)
        r = box.row(align=True)
        r.prop(k, "scale_min")
        r.prop(k, "scale_max")
        box.prop(k, "variants")


# ----------------------------------------------------------------------------------------------
# The brush
# ----------------------------------------------------------------------------------------------

class LOCO_OT_foliage_stroke(bpy.types.Operator):
    """One stroke of the foliage brush: fills the circle with the picked kind as the mouse goes"""

    bl_idname = "loco.foliage_stroke"
    bl_label = "Paint Foliage"
    bl_options = {"REGISTER", "UNDO"}

    invert: bpy.props.BoolProperty(default=False, options={"SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        return context.area is not None and context.area.type == "VIEW_3D" and context.mode == "OBJECT"

    @safe_execute
    def invoke(self, context, event):
        coord = (event.mouse_region_x, event.mouse_region_y)
        ground, loc = terrain.terrain_hit(context, context.region, context.region_data, coord)
        if ground is None:
            self.report({"WARNING"}, "No terrain under the mouse")
            return {"CANCELLED"}
        f = foliage_of(ground)
        if f is None or not 0 <= f.loco.foliage_kind_index < len(f.loco.foliage_kinds):
            self.report({"WARNING"}, f"{ground.name}: no plant kind to paint (Inspector > Vegetation: +)")
            return {"CANCELLED"}
        self.ground_name, self.f_name = ground.name, f.name
        self.h = terrain.heights(ground)
        self.p = read_points(f)
        self.start = self.p.copy()
        self.rng = np.random.default_rng(int(time.perf_counter() * 1e6) & 0xFFFFFFFF)
        self.last = loc.copy()
        self.clock = time.perf_counter()
        self._dab(context, loc, 1.0 / 30.0)
        self.timer = context.window_manager.event_timer_add(1.0 / 30.0, window=context.window)
        context.window_manager.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def _dab(self, context, loc, dt):
        sp = context.scene.loco
        f, ground = bpy.data.objects.get(self.f_name), bpy.data.objects.get(self.ground_name)
        k = f.loco.foliage_kind_index
        # Strength 1: the circle full (or empty) in about a tenth of a second.
        s = min(1.0, sp.terrain_strength * dt * 20.0)
        if self.invert:
            q = thin(self.p, (loc.x, loc.y), sp.terrain_radius, k, s, self.rng)
            if len(q) != len(self.p):
                self.p = q
                write_points(f, self.p)
        else:
            new = fill(self.p, ground, self.h, (loc.x, loc.y), sp.terrain_radius, k, f.loco.foliage_kinds[k], s, self.rng)
            if len(new):
                self.p = self.p.add(new)
                write_points(f, self.p)

    def _finish(self, context):
        context.window_manager.event_timer_remove(self.timer)

    @safe_execute
    def modal(self, context, event):
        f, ground = bpy.data.objects.get(self.f_name), bpy.data.objects.get(self.ground_name)
        if f is None or ground is None:
            self._finish(context)
            return {"CANCELLED"}
        if event.type == "ESC":
            write_points(f, self.start)
            self._finish(context)
            return {"CANCELLED"}
        if event.type in {"LEFTMOUSE", "RIGHTMOUSE"} and event.value == "RELEASE":
            self._finish(context)
            return {"FINISHED"}
        if event.type == "MOUSEMOVE":
            coord = (event.mouse_region_x, event.mouse_region_y)
            _, loc = terrain.terrain_hit(context, context.region, context.region_data, coord, only=ground)
            terrain._hover.update(area=context.area.as_pointer(), coord=coord, obj=ground.name, loc=loc)
            if loc is not None:
                way = loc - self.last
                step = max(0.5 * context.scene.loco.terrain_radius, 1e-3)
                n = min(int(way.length / step), 100)
                for i in range(1, n + 1):
                    self._dab(context, self.last + way * (i / n), 1.0 / 30.0)
                if n:
                    self.last = loc
            context.area.tag_redraw()
        elif event.type == "TIMER":
            now = time.perf_counter()
            dt, self.clock = min(now - self.clock, 0.1), now
            self._dab(context, self.last, dt)
            context.area.tag_redraw()
        return {"RUNNING_MODAL"}


class LOCO_TL_terrain_foliage(bpy.types.WorkSpaceTool):
    bl_space_type = "VIEW_3D"
    bl_context_mode = "OBJECT"
    bl_idname = "loco.terrain_foliage"
    bl_label = "Foliage Paint"
    bl_description = "Paint the picked plant kind on a terrain (Inspector > Vegetation); Shift takes it away. [ ] brush size"
    bl_icon = "brush.particle.add"
    bl_widget = None
    bl_keymap = (
        ("loco.foliage_stroke", {"type": "LEFTMOUSE", "value": "PRESS"}, None),
        ("loco.foliage_stroke", {"type": "LEFTMOUSE", "value": "PRESS", "shift": True}, {"properties": [("invert", True)]}),
        ("loco.terrain_hover", {"type": "MOUSEMOVE", "value": "ANY"}, None),
        ("loco.terrain_radius", {"type": "LEFT_BRACKET", "value": "PRESS"}, {"properties": [("factor", 0.8)]}),
        ("loco.terrain_radius", {"type": "RIGHT_BRACKET", "value": "PRESS"}, {"properties": [("factor", 1.25)]}),
        ("view3d.rotate", {"type": "LEFTMOUSE", "value": "PRESS", "alt": True}, None),
    )

    @staticmethod
    def draw_settings(context, layout, tool):
        sp = context.scene.loco
        f = _foliage_ctx(context)
        if f is not None and 0 <= f.loco.foliage_kind_index < len(f.loco.foliage_kinds):
            k = f.loco.foliage_kinds[f.loco.foliage_kind_index]
            layout.label(text=k.role[len("model."):])
            layout.prop(k, "density", text="Per m²")
        else:
            layout.label(text="Pick a terrain and a plant kind (Inspector)")
        layout.prop(sp, "terrain_radius", text="Radius")
        layout.prop(sp, "terrain_strength", text="Strength")


CLASSES = (LOCO_OT_foliage_kind_add, LOCO_OT_foliage_kind_remove, LOCO_UL_foliage_kinds, LOCO_OT_foliage_stroke)


def register():
    for c in CLASSES:
        bpy.utils.register_class(c)
    try:
        bpy.utils.register_tool(LOCO_TL_terrain_foliage, after={"loco.terrain_paint"})
    except Exception:
        pass  # no tool system (background mode)


def unregister():
    try:
        bpy.utils.unregister_tool(LOCO_TL_terrain_foliage)
    except Exception:
        pass
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)


# ----------------------------------------------------------------------------------------------
# scene.json
# ----------------------------------------------------------------------------------------------

def export_foliage(obj, out_dir: Path, guid: str, warnings: list):
    """The scene.json entry for a foliage object, its points written beside it; None when empty."""
    kinds = list(obj.loco.foliage_kinds)
    p = read_points(obj)
    if not kinds or not len(p):
        return None
    bad = (p.kind < 0) | (p.kind >= len(kinds))
    if bad.any():
        warnings.append(f"Foliage {obj.name}: {int(bad.sum())} copies of no kind left out")
        p = p.keep(~bad)
    rows = np.column_stack([p.xyz[:, 0], p.xyz[:, 2], -p.xyz[:, 1], p.yaw, p.scale, p.kind.astype(np.float32), p.variant.astype(np.float32)])
    rel = f"foliage/{guid}{POINTS_SUFFIX}"
    path = out_dir / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    rows.astype("<f4").tofile(str(path))
    return {
        "guid": guid,
        "name": obj.name,
        "ground": obj.loco.foliage_ground,
        "kinds": [{"role": k.role, "cover": bool(k.cover), "density": round(float(k.density), 4), "sizes": [round(float(k.scale_min), 4), round(float(k.scale_max), 4)],
                   "variants": int(k.variants)} for k in kinds],
        "points": rel,
        "count": int(len(p)),
    }


def import_foliage(context, entry: dict, base_dir: Path, collection):
    """A foliage object from its scene.json entry, or None (with a problem noted) when its file is wrong."""
    path = base_dir / entry.get("points", "")
    whole = path.is_file() and path.stat().st_size % (FIELDS * 4) == 0  # (numpy would drop a cut copy's last bytes unsaid)
    raw = np.fromfile(str(path), dtype="<f4") if whole else None
    if raw is None:
        problem(f"Foliage {entry.get('name', '?')}: {path} missing or not {FIELDS} numbers a copy")
        return None
    rows = raw.reshape(-1, FIELDS)
    me = bpy.data.meshes.new(entry.get("name", "Foliage"))
    obj = bpy.data.objects.new(entry.get("name", "Foliage"), me)
    collection.objects.link(obj)
    obj.loco.role = ROLE
    obj.loco.collider = "NONE"
    obj.loco.foliage_ground = entry.get("ground", "")
    if entry.get("guid"):
        obj.loco.guid = entry["guid"]
    for kd in entry.get("kinds", [])[:MAX_KINDS]:
        k = obj.loco.foliage_kinds.add()
        k.role, k.cover = str(kd.get("role", "")), bool(kd.get("cover", False))
        k.density = float(kd.get("density", 1.0))
        sizes = kd.get("sizes", [1.0, 1.0])
        k.scale_min, k.scale_max = float(sizes[0]), float(sizes[-1])
        k.variants = int(kd.get("variants", 1))
    p = Points(np.column_stack([rows[:, 0], -rows[:, 2], rows[:, 1]]), rows[:, 5].astype(np.int32), rows[:, 3], rows[:, 4], rows[:, 6].astype(np.int32))
    write_points(obj, p)
    refresh_preview(obj)
    return obj
