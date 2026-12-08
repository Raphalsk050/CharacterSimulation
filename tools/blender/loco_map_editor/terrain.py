"""Landscape: ground made from a height map, shaped in Blender with brushes (the game's LevelHeightfield).

A terrain is a grid mesh with role TERRAIN: `columns` x `rows` vertices `spacing` m apart. Vertex
r * columns + c sits at (c * spacing, -r * spacing, height) in the object's space, so the object's
origin is the grid's first corner. Only heights change, so the grid stays a height map. The object
may be moved, not turned or scaled.

In the game (y up, z = -Blender y) the corner is (x, -y) of the origin and rows run along +z:
scene.json "terrain" names the heights file, raw little-endian float32, columns x rows, x fastest.

Its materials: up to 8 layers (nature ground sets, assets/nature.json ground.*), the first under
all. How much of each lies at a vertex is in the mesh's colour attributes loco_w0 (layers 0..3) and
loco_w1 (4..7), summing to 1; scene.json "weights" names them as 8 bytes a vertex summing to 255.
The game lays the layers by those weights (world/TerrainPaint); Blender previews them mixed.

Tools (toolbar): Terrain Sculpt raises (Shift: lowers), smooths, flattens to the height where the
stroke began, or roughens with noise. Terrain Paint lays the layer picked in the Inspector (Shift:
takes it off, giving the ground back to the others). The brush's radius, strength and falloff are
in the tool's header; [ and ] make it smaller and bigger. A stroke is one undo step; Esc puts it back.
"""

import math
import time
from pathlib import Path

import bpy
import gpu
import numpy as np
from bpy_extras import view3d_utils
from gpu_extras.batch import batch_for_shader
from mathutils import Vector

from . import brush_tips, ground_look
from .util import problem, safe_execute

ROLE = "TERRAIN"
HEIGHTS_SUFFIX = ".r32"
WEIGHTS_SUFFIX = ".w8"
LAYERS = 8
W_ATTRS = ("loco_w0", "loco_w1")
MAX_SIDE = 4097  # vertices along a side (a 2 km terrain at 0.5 m)


# ----------------------------------------------------------------------------------------------
# The grid
# ----------------------------------------------------------------------------------------------

def is_terrain(obj) -> bool:
    return obj is not None and obj.type == "MESH" and obj.loco.role == ROLE


def grid_of(obj):
    """(columns, rows, spacing) if the mesh is still the grid it was made as, else None."""
    lp = obj.loco
    cols, rows, sp = int(lp.terrain_columns), int(lp.terrain_rows), float(lp.terrain_spacing)
    if cols < 2 or rows < 2 or sp <= 0.0 or len(obj.data.vertices) != cols * rows:
        return None
    return cols, rows, sp


def heights(obj) -> np.ndarray:
    """Heights (rows x columns, m, the object's own z)."""
    cols, rows, _ = grid_of(obj)
    co = np.empty(cols * rows * 3, dtype=np.float32)
    obj.data.vertices.foreach_get("co", co)
    return co[2::3].reshape(rows, cols).copy()


def set_heights(obj, h: np.ndarray):
    cols, rows, sp = grid_of(obj)
    me = obj.data
    co = np.empty(cols * rows * 3, dtype=np.float32)
    me.vertices.foreach_get("co", co)
    co[2::3] = np.asarray(h, dtype=np.float32).ravel()
    me.vertices.foreach_set("co", co)
    me.update()
    _bump(me)


def _bump(me):
    me["loco_rev"] = int(me.get("loco_rev", 0)) + 1  # (live sync sees the change by this)


# ----------------------------------------------------------------------------------------------
# Materials: the layers and how much of each at each vertex
# ----------------------------------------------------------------------------------------------

_ground = {"roles": None, "root": None}


def ground_sets() -> dict:
    """{role: texture folder} of nature.json's ground.* roles, in the file's order."""
    if _ground["roles"] is None:
        import json

        from .assets_browser import find_project_root

        roles = {}
        try:
            nat = find_project_root(getattr(bpy.context, "scene", None)) / "assets" / "nature.json"
            d = json.loads(nat.read_text(encoding="utf-8"))
            root = Path(d.get("root", ""))
            for k, v in d.get("roles", {}).items():
                if k.startswith("ground."):
                    roles[k] = root / v
        except Exception as exc:
            problem(f"nature.json: {exc}")
        _ground["roles"] = roles
    return _ground["roles"]


def ground_colour_map(role: str):
    """The colour picture of a ground set, or None (the set not downloaded)."""
    return ground_look.maps_of(ground_sets().get(role)).get("colour")


def has_weights(obj) -> bool:
    return all(a in obj.data.attributes for a in W_ATTRS)


def ensure_weights(obj):
    """The weight attributes, all on the first layer where they were not there."""
    me = obj.data
    for i, name in enumerate(W_ATTRS):
        if name not in me.attributes:
            a = me.attributes.new(name, "FLOAT_COLOR", "POINT")
            v = np.zeros(len(me.vertices) * 4, dtype=np.float32)
            if i == 0:
                v[0::4] = 1.0
            a.data.foreach_set("color", v)


def weights(obj) -> np.ndarray:
    """rows x columns x 8, each vertex's summing to 1 (all on layer 0 where none were painted)."""
    cols, rows, _ = grid_of(obj)
    me = obj.data
    out = np.zeros((rows * cols, LAYERS), dtype=np.float32)
    if not has_weights(obj):
        out[:, 0] = 1.0
        return out.reshape(rows, cols, LAYERS)
    for i, name in enumerate(W_ATTRS):
        a = me.attributes[name]
        v = np.empty(len(me.vertices) * 4, dtype=np.float32)
        a.data.foreach_get("color", v)
        out[:, i * 4:i * 4 + 4] = v.reshape(-1, 4)
    return out.reshape(rows, cols, LAYERS)


def set_weights(obj, w: np.ndarray):
    ensure_weights(obj)
    me = obj.data
    flat = np.asarray(w, dtype=np.float32).reshape(-1, LAYERS)
    for i, name in enumerate(W_ATTRS):
        me.attributes[name].data.foreach_set("color", np.ascontiguousarray(flat[:, i * 4:i * 4 + 4]).ravel())
    me.update()
    _bump(me)


def paint_weights(w: np.ndarray, spacing: float, center_rc, radius: float, layer: int, amount: float,
                  hard: float = 0.0, erase: bool = False, tip_mask=None):
    """One dab of layer `layer` on weights w (rows x columns x 8) in place, `amount` of the way at
    the middle (0..1). erase: takes that much of it off instead, given to the others as they lie
    (to the first layer where there are none). tip_mask(rows, columns): the brush tip there, 0..1.
    Returns the window changed, or None."""
    rows, cols, _ = w.shape
    rr = radius / spacing
    r0, r1 = max(0, int(math.floor(center_rc[0] - rr))), min(rows, int(math.ceil(center_rc[0] + rr)) + 1)
    c0, c1 = max(0, int(math.floor(center_rc[1] - rr))), min(cols, int(math.ceil(center_rc[1] + rr)) + 1)
    if r0 >= r1 or c0 >= c1 or radius <= 0.0 or not 0 <= layer < LAYERS:
        return None
    gr, gc = np.meshgrid(np.arange(r0, r1, dtype=np.float32), np.arange(c0, c1, dtype=np.float32), indexing="ij")
    shape = falloff(np.sqrt((gr - center_rc[0]) ** 2 + (gc - center_rc[1]) ** 2) / max(rr, 1e-6), hard)
    if tip_mask is not None:
        shape = shape * np.clip(tip_mask(gr, gc), 0.0, 1.0)
    win = w[r0:r1, c0:c1]
    if not erase and tip_mask is not None:
        # With a tip the layer goes up to the tip's level there, never past it (as a brush's
        # opacity): held, a soft clump stays soft and a patch keeps its edge.
        cur = win[..., layer]
        a = np.clip((shape - cur) * amount / np.maximum(1.0 - cur, 1e-6), 0.0, 1.0)
        win *= (1.0 - a)[..., None]
        win[..., layer] += a
        return r0, r1, c0, c1
    a = np.clip(shape * amount, 0.0, 1.0)
    if not erase:
        win *= (1.0 - a)[..., None]
        win[..., layer] += a
    else:
        take = win[..., layer] * a
        rest = win.sum(axis=-1) - win[..., layer]
        win[..., layer] -= take
        share = np.where(rest[..., None] > 1e-6, win / np.maximum(rest, 1e-6)[..., None], 0.0)
        share[..., layer] = 0.0
        nobody = rest <= 1e-6
        if layer != 0:
            share[..., 0] = np.where(nobody, 1.0, share[..., 0])
        else:
            win[..., 0] += np.where(nobody, take, 0.0)  # (the first layer alone: nothing to give it to)
            take = np.where(nobody, 0.0, take)
        win += share * take[..., None]
    return r0, r1, c0, c1


def remove_layer(obj, k: int):
    """Takes layer k out: its ground goes to the first layer (the second becomes the first if it was)."""
    lp = obj.loco
    if not 0 <= k < len(lp.terrain_layers):
        return
    if grid_of(obj) is not None and has_weights(obj):
        w = weights(obj)
        gone = w[..., k].copy()
        w = np.concatenate([np.delete(w, k, axis=-1), np.zeros(w.shape[:2] + (1,), dtype=np.float32)], axis=-1)
        w[..., 0] += gone
        set_weights(obj, w)
    lp.terrain_layers.remove(k)
    lp.terrain_layer_index = max(0, min(lp.terrain_layer_index, len(lp.terrain_layers) - 1))


def refresh_preview(obj):
    """Its material in Blender, worked out as the game draws the terrain (ground_look): each
    layer's pictures, laid over those under it by the painted weights and coming up through them
    by their relief."""
    name = f"LocoTerrain_{obj.name}"
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    layers = [(l.role, l.tile) for l in list(obj.loco.terrain_layers)[:LAYERS]]
    ground_look.build(mat, layers, ground_sets(), W_ATTRS)
    me = obj.data
    if not me.materials:
        me.materials.append(mat)
    else:
        me.materials[0] = mat
    return mat


def refresh_outdated() -> int:
    """Builds again the material of every terrain whose material an older add-on built (a file
    saved before the look changed); returns how many."""
    n = 0
    for obj in bpy.data.objects:
        if not is_terrain(obj) or not obj.loco.terrain_layers:
            continue
        mat = obj.data.materials[0] if obj.data.materials else None
        if mat is None or mat.get("loco_look") != ground_look.LOOK:
            refresh_preview(obj)
            n += 1
    return n


def _grid_mesh(name, cols, rows, sp, h=None):
    me = bpy.data.meshes.new(name)
    n = cols * rows
    xs = np.tile(np.arange(cols, dtype=np.float32) * sp, rows)
    ys = -np.repeat(np.arange(rows, dtype=np.float32) * sp, cols)
    zs = np.zeros(n, dtype=np.float32) if h is None else np.asarray(h, dtype=np.float32).ravel()
    co = np.empty(n * 3, dtype=np.float32)
    co[0::3], co[1::3], co[2::3] = xs, ys, zs
    me.vertices.add(n)
    me.vertices.foreach_set("co", co)
    # One quad per square, wound to face up (+z): a (r, c), b (r, c+1), d (r+1, c+1), e (r+1, c).
    r, c = np.meshgrid(np.arange(rows - 1), np.arange(cols - 1), indexing="ij")
    a = (r * cols + c).ravel()
    quads = np.stack([a, a + cols, a + cols + 1, a + 1], axis=1).astype(np.int32)
    q = len(quads)
    me.loops.add(q * 4)
    me.loops.foreach_set("vertex_index", quads.ravel())
    me.polygons.add(q)
    me.polygons.foreach_set("loop_start", np.arange(0, q * 4, 4, dtype=np.int32))
    me.update(calc_edges=True)
    me.validate(verbose=False)
    me.shade_smooth()
    return me


def make_terrain(context, size=(64.0, 64.0), spacing=0.5, at=None, name="Terrain", h=None, link=True):
    """A flat terrain `size` m (x, y) with a vertex every `spacing` m; its first corner at `at`
    (default: centred on the 3D cursor). `h` (rows x columns) gives its heights instead."""
    spacing = max(0.05, float(spacing))
    if h is not None:
        rows, cols = np.asarray(h).shape
    else:
        cols = int(round(size[0] / spacing)) + 1
        rows = int(round(size[1] / spacing)) + 1
    cols, rows = max(2, min(cols, MAX_SIDE)), max(2, min(rows, MAX_SIDE))
    me = _grid_mesh(name, cols, rows, spacing, h)
    obj = bpy.data.objects.new(name, me)
    if at is None:
        cur = context.scene.cursor.location
        at = Vector((cur.x - 0.5 * (cols - 1) * spacing, cur.y + 0.5 * (rows - 1) * spacing, cur.z))
    obj.location = at
    # (Its matrix now, not at the next redraw: to_grid and height_at read it, from scripts too.)
    obj.matrix_world.translation = at
    if link:
        (context.collection or context.scene.collection).objects.link(obj)
    lp = obj.loco
    lp.role = ROLE
    lp.terrain_columns, lp.terrain_rows, lp.terrain_spacing = cols, rows, spacing
    lp.collider = "NONE"  # (it collides as a height field, not as a mesh)
    return obj


def check(obj) -> list:
    """What would stop it being exported as a height map."""
    out = []
    if grid_of(obj) is None:
        out.append("its mesh is not the grid it was made as (vertices added or removed)")
    if obj.rotation_mode == "QUATERNION":
        turned = obj.rotation_quaternion.angle > 1e-4
    else:
        turned = any(abs(a) > 1e-4 for a in obj.rotation_euler)
    if turned:
        out.append("it is turned (a height map only moves): clear its rotation")
    if any(abs(s - 1.0) > 1e-4 for s in obj.scale):
        out.append("it is scaled: apply the scale, or remake it at that size")
    if obj.parent is not None:
        out.append("it has a parent: unparent it (keep transform)")
    return out


# ----------------------------------------------------------------------------------------------
# Brushes (numpy, on the window of the grid the brush covers)
# ----------------------------------------------------------------------------------------------

_pictures = {}


def brush_picture(path):
    """A brush picture as rows x columns of 0..1 (top row first; grey times alpha), or None."""
    path = Path(path)
    if not path.is_file():
        return None
    key = (str(path), path.stat().st_mtime)
    if key not in _pictures:
        img = bpy.data.images.load(str(path), check_existing=False)
        try:
            img.colorspace_settings.name = "Non-Color"
            w, h = img.size
            px = np.empty(w * h * 4, dtype=np.float32)
            img.pixels.foreach_get(px)
        finally:
            bpy.data.images.remove(img)
        px = px.reshape(h, w, 4)[::-1]
        _pictures.clear()
        _pictures[key] = (px[..., :3].mean(-1) * px[..., 3]).astype(np.float32)
    return _pictures[key]


def make_tip(scene, seed=None):
    """The tip the scene's brush settings ask for. Patterns anchored to the ground (cloud,
    patches, streaks) take the settings' Pattern number, so the brush's outline shows them where
    the stroke lays them."""
    sp = scene.loco
    picture = None
    if sp.terrain_tip == "IMAGE" and sp.terrain_tip_image not in ("", "NONE"):
        from . import assets_browser

        root = assets_browser.find_project_root(scene)
        picture = brush_picture(Path(root) / "assets" / "brushes" / f"{sp.terrain_tip_image}.png") if root else None
    return brush_tips.Tip(sp.terrain_tip, sp.terrain_tip_size, sp.terrain_tip_jitter, sp.terrain_tip_density,
                          seed=sp.terrain_tip_seed if seed is None else seed, picture=picture)


def tip_mask_at(tip, obj, loc, radius):
    """The next dab's tip, as a function of the grid's (rows, columns), or None for a round one."""
    if tip is None or tip.kind == "ROUND":
        return None
    tip.dab(radius)
    org = obj.matrix_world.translation
    sp = grid_of(obj)[2]
    return lambda gr, gc: tip.mask(org.x + gc * sp, org.y - gr * sp, loc.x, loc.y, radius)


def falloff(t: np.ndarray, hard: float) -> np.ndarray:
    """1 at the middle to 0 at the edge; `hard` 0 a smooth dome, 1 flat to the edge."""
    t = np.clip(t, 0.0, 1.0)
    soft = (1.0 - t * t) ** 2
    inner = np.clip((1.0 - t) / max(1e-3, 1.0 - hard), 0.0, 1.0) if hard < 1.0 else (t < 1.0).astype(np.float32)
    return np.where(t >= 1.0, 0.0, soft * (1.0 - hard) + inner * hard).astype(np.float32)


def _box_blur(a: np.ndarray, k: int = 1) -> np.ndarray:
    p = np.pad(a, k, mode="edge")
    out = np.zeros_like(a)
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            out += p[k + dy:k + dy + a.shape[0], k + dx:k + dx + a.shape[1]]
    return out / float((2 * k + 1) ** 2)


def _noise(xs: np.ndarray, ys: np.ndarray, scale: float) -> np.ndarray:
    """Smooth value noise in -1..1 from world position (the same place gives the same bump)."""
    def hash2(ix, iy):
        v = np.sin(ix * 127.1 + iy * 311.7) * 43758.5453
        return v - np.floor(v)

    x, y = xs / scale, ys / scale
    ix, iy = np.floor(x), np.floor(y)
    fx, fy = x - ix, y - iy
    ux, uy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
    a, b = hash2(ix, iy), hash2(ix + 1, iy)
    c, d = hash2(ix, iy + 1), hash2(ix + 1, iy + 1)
    return (a + (b - a) * ux + (c - a) * uy + (a - b - c + d) * ux * uy) * 2.0 - 1.0


def apply_brush(h: np.ndarray, spacing: float, center_rc, radius: float, mode: str, amount: float,
                hard: float = 0.0, target: float = 0.0, origin=(0.0, 0.0), tip_mask=None):
    """One dab on heights h (rows x columns) in place. center_rc: (row, column), may be fractional;
    radius m; amount: m for RAISE (negative lowers), 0..1 of the way for SMOOTH / FLATTEN, m of
    bump for NOISE. Returns the (r0, r1, c0, c1) window it changed, or None."""
    rows, cols = h.shape
    rr = radius / spacing
    r0, r1 = max(0, int(math.floor(center_rc[0] - rr))), min(rows, int(math.ceil(center_rc[0] + rr)) + 1)
    c0, c1 = max(0, int(math.floor(center_rc[1] - rr))), min(cols, int(math.ceil(center_rc[1] + rr)) + 1)
    if r0 >= r1 or c0 >= c1 or radius <= 0.0:
        return None
    gr, gc = np.meshgrid(np.arange(r0, r1, dtype=np.float32), np.arange(c0, c1, dtype=np.float32), indexing="ij")
    t = np.sqrt((gr - center_rc[0]) ** 2 + (gc - center_rc[1]) ** 2) / max(rr, 1e-6)
    w = falloff(t, hard)
    if tip_mask is not None:
        w = w * tip_mask(gr, gc)
    win = h[r0:r1, c0:c1]
    if mode == "RAISE":
        win += w * amount
    elif mode == "SMOOTH":
        # (Blurred with a ring of the grid round the window, so its edge does not pull inwards.)
        k = 1 if rr < 6 else 2
        q0, q1, p0, p1 = max(0, r0 - k), min(rows, r1 + k), max(0, c0 - k), min(cols, c1 + k)
        blurred = _box_blur(h[q0:q1, p0:p1], k)[r0 - q0:r0 - q0 + (r1 - r0), c0 - p0:c0 - p0 + (c1 - c0)]
        win += np.clip(w * amount, 0.0, 1.0) * (blurred - win)
    elif mode == "FLATTEN":
        win += np.clip(w * amount, 0.0, 1.0) * (target - win)
    elif mode == "NOISE":
        xs = origin[0] + gc * spacing
        ys = origin[1] - gr * spacing
        win += w * amount * _noise(xs, ys, max(spacing * 4.0, radius * 0.35))
    return r0, r1, c0, c1


def to_grid(obj, world: Vector):
    """(row, column) of a world point over the terrain, fractional."""
    _, _, sp = grid_of(obj)
    local = world - obj.matrix_world.translation
    return -local.y / sp, local.x / sp


def height_at(obj, h: np.ndarray, world_xy) -> float:
    """World z of the ground under a world (x, y), bilinear."""
    cols, rows, sp = grid_of(obj)
    local = Vector((world_xy[0], world_xy[1], 0.0)) - obj.matrix_world.translation
    r, c = np.clip(-local.y / sp, 0, rows - 1), np.clip(local.x / sp, 0, cols - 1)
    r0, c0 = min(int(r), rows - 2), min(int(c), cols - 2)
    fr, fc = r - r0, c - c0
    z = (h[r0, c0] * (1 - fr) * (1 - fc) + h[r0, c0 + 1] * (1 - fr) * fc + h[r0 + 1, c0] * fr * (1 - fc) + h[r0 + 1, c0 + 1] * fr * fc)
    return float(z) + obj.matrix_world.translation.z


# ----------------------------------------------------------------------------------------------
# Under the mouse
# ----------------------------------------------------------------------------------------------

def terrain_hit(context, region, rv3d, coord, only=None):
    """(terrain object, world point) under the mouse, or (None, None)."""
    origin = view3d_utils.region_2d_to_origin_3d(region, rv3d, coord)
    direction = view3d_utils.region_2d_to_vector_3d(region, rv3d, coord)
    depsgraph = context.evaluated_depsgraph_get()
    for _ in range(16):
        hit, loc, _n, _i, obj, _m = context.scene.ray_cast(depsgraph, origin, direction)
        if not hit:
            break
        if is_terrain(obj) and (only is None or obj == only) and grid_of(obj) is not None:
            return obj, loc
        origin = loc + direction * 1e-3
    return None, None


_hover = {"area": None, "coord": None, "obj": None, "loc": None}


def _active_tool_id(context):
    try:
        t = context.workspace.tools.from_space_view3d_mode(context.mode, create=False)
        return t.idname if t else ""
    except Exception:
        return ""


class LOCO_OT_terrain_hover(bpy.types.Operator):
    """Keeps the brush circle under the mouse (passes the move on)."""

    bl_idname = "loco.terrain_hover"
    bl_label = "Terrain Brush Hover"
    bl_options = {"INTERNAL"}

    def invoke(self, context, event):
        if context.area and context.area.type == "VIEW_3D":
            coord = (event.mouse_region_x, event.mouse_region_y)
            obj, loc = terrain_hit(context, context.region, context.region_data, coord)
            _hover.update(area=context.area.as_pointer(), coord=coord, obj=obj.name if obj else None, loc=loc)
            context.area.tag_redraw()
        return {"PASS_THROUGH"}


class LOCO_OT_terrain_radius(bpy.types.Operator):
    """Makes the terrain brush smaller or bigger ([ and ])."""

    bl_idname = "loco.terrain_radius"
    bl_label = "Terrain Brush Size"
    bl_options = {"INTERNAL"}

    factor: bpy.props.FloatProperty(default=1.25)

    def execute(self, context):
        sp = context.scene.loco
        sp.terrain_radius = min(500.0, max(0.25, sp.terrain_radius * self.factor))
        if context.area:
            context.area.tag_redraw()
        return {"FINISHED"}


class LOCO_OT_terrain_stroke(bpy.types.Operator):
    """One stroke of the terrain brush: holds while pressed, follows the mouse."""

    bl_idname = "loco.terrain_stroke"
    bl_label = "Terrain Stroke"
    bl_description = "Shape or paint the terrain under the mouse (Shift: the other way)"
    bl_options = {"REGISTER", "UNDO"}

    invert: bpy.props.BoolProperty(default=False, options={"SKIP_SAVE"})
    paint: bpy.props.BoolProperty(name="Paint", description="Lay the picked layer instead of shaping", default=False, options={"SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        return context.area is not None and context.area.type == "VIEW_3D" and context.mode == "OBJECT"

    @safe_execute
    def invoke(self, context, event):
        coord = (event.mouse_region_x, event.mouse_region_y)
        obj, loc = terrain_hit(context, context.region, context.region_data, coord)
        if obj is None:
            self.report({"WARNING"}, "No terrain under the mouse (Add > LocoLab > Terrain)")
            return {"CANCELLED"}
        problems = check(obj)
        if problems:
            self.report({"WARNING"}, f"{obj.name}: {problems[0]}")
            return {"CANCELLED"}
        lp = obj.loco
        if self.paint and not 0 <= lp.terrain_layer_index < len(lp.terrain_layers):
            self.report({"WARNING"}, f"{obj.name}: no layer to paint (Inspector > Terrain > Layers: +)")
            return {"CANCELLED"}
        self.obj_name = obj.name
        self.h = heights(obj)
        self.w = weights(obj) if self.paint else None
        self.start = (self.w if self.paint else self.h).copy()
        self.last = loc.copy()
        self.coord = coord
        self.target = float(height_at(obj, self.h, loc) - obj.matrix_world.translation.z)
        self.tip = make_tip(context.scene)
        self.clock = time.perf_counter()
        self.dirty = False
        self._dab(context, obj, loc, 1.0 / 30.0)
        self._write(obj)
        self.timer = context.window_manager.event_timer_add(1.0 / 30.0, window=context.window)
        context.window_manager.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def _amount(self, context, dt):
        sp = context.scene.loco
        mode = sp.terrain_mode
        sign = -1.0 if self.invert else 1.0
        if mode == "RAISE":
            return sign * sp.terrain_strength * dt * 4.0  # strength 1: 4 m a second at the middle
        if mode == "NOISE":
            return sign * sp.terrain_strength * dt * 2.0
        return min(1.0, sp.terrain_strength * dt * 8.0)  # SMOOTH / FLATTEN: of the way, per second

    def _dab(self, context, obj, loc, dt):
        sp = context.scene.loco
        rc = to_grid(obj, loc)
        mask = tip_mask_at(self.tip, obj, loc, sp.terrain_radius)
        if self.paint:
            # Strength 1: all the way in a quarter of a second at the middle.
            changed = paint_weights(self.w, grid_of(obj)[2], rc, sp.terrain_radius, obj.loco.terrain_layer_index,
                                    min(1.0, sp.terrain_strength * dt * 4.0), sp.terrain_hardness, erase=self.invert, tip_mask=mask)
        else:
            org = obj.matrix_world.translation
            changed = apply_brush(self.h, grid_of(obj)[2], rc, sp.terrain_radius, sp.terrain_mode, self._amount(context, dt),
                                  sp.terrain_hardness, self.target, (org.x, org.y), tip_mask=mask)
        if changed is not None:
            self.dirty = True

    def _write(self, obj):
        if self.dirty:
            if self.paint:
                set_weights(obj, self.w)
            else:
                set_heights(obj, self.h)
            self.dirty = False

    def _finish(self, context):
        context.window_manager.event_timer_remove(self.timer)

    @safe_execute
    def modal(self, context, event):
        obj = bpy.data.objects.get(self.obj_name)
        if obj is None:
            self._finish(context)
            return {"CANCELLED"}
        if event.type == "ESC":
            if self.paint:
                set_weights(obj, self.start)
            else:
                set_heights(obj, self.start)
            self._finish(context)
            return {"CANCELLED"}
        if event.type in {"LEFTMOUSE", "RIGHTMOUSE"} and event.value == "RELEASE":
            self._write(obj)
            self._finish(context)
            return {"FINISHED"}
        if event.type == "MOUSEMOVE":
            self.coord = (event.mouse_region_x, event.mouse_region_y)
            _, loc = terrain_hit(context, context.region, context.region_data, self.coord, only=obj)
            _hover.update(area=context.area.as_pointer(), coord=self.coord, obj=obj.name, loc=loc)
            if loc is not None:
                # Dabs every quarter radius along the way the mouse went.
                way = loc - self.last
                if way.length > 1e-3:
                    self.tip.direction = math.atan2(way.y, way.x)
                step = max(0.25 * context.scene.loco.terrain_radius, 1e-3)
                n = min(int(way.length / step), 200)
                for i in range(1, n + 1):
                    self._dab(context, obj, self.last + way * (i / n), 1.0 / 60.0)
                if n:
                    self.last = loc
                self._write(obj)
            context.area.tag_redraw()
        elif event.type == "TIMER":
            # Held still, it keeps working (raising, smoothing) as long as the button is down.
            now = time.perf_counter()
            dt, self.clock = min(now - self.clock, 0.1), now
            self._dab(context, obj, self.last, dt)
            self._write(obj)
            context.area.tag_redraw()
        return {"RUNNING_MODAL"}


def _ground_items(self, context):
    items = [(r, r[len("ground."):].replace("_", " ").title(), str(p)) for r, p in ground_sets().items()]
    _ground_items.keep = items  # (Blender reads the strings later: they must stay alive)
    return items or [("ground.leafy_grass", "Leafy Grass", "")]


def _terrain(context):
    obj = context.object
    return obj if is_terrain(obj) else None


class LOCO_OT_terrain_layer_add(bpy.types.Operator):
    """Adds a material to the terrain (at most 8), over the ones it has; the first one added lies under all"""

    bl_idname = "loco.terrain_layer_add"
    bl_label = "Add Terrain Layer"
    bl_options = {"REGISTER", "UNDO"}
    bl_property = "role"

    role: bpy.props.EnumProperty(name="Ground Set", items=_ground_items)
    tile: bpy.props.FloatProperty(name="Repeat Every (m)", default=4.0, min=0.1, max=100.0)

    @classmethod
    def poll(cls, context):
        t = _terrain(context)
        return t is not None and len(t.loco.terrain_layers) < LAYERS

    def invoke(self, context, event):
        context.window_manager.invoke_search_popup(self)
        return {"RUNNING_MODAL"}

    @safe_execute
    def execute(self, context):
        obj = _terrain(context)
        lp = obj.loco
        layer = lp.terrain_layers.add()
        layer.role, layer.tile = self.role, self.tile
        lp.terrain_layer_index = len(lp.terrain_layers) - 1
        if grid_of(obj) is not None:
            ensure_weights(obj)
            _bump(obj.data)
        refresh_preview(obj)
        return {"FINISHED"}


class LOCO_OT_terrain_layer_set(bpy.types.Operator):
    """Changes the ground set of the picked layer (where it lies stays)"""

    bl_idname = "loco.terrain_layer_set"
    bl_label = "Change Ground Set"
    bl_options = {"REGISTER", "UNDO"}
    bl_property = "role"

    role: bpy.props.EnumProperty(name="Ground Set", items=_ground_items)

    @classmethod
    def poll(cls, context):
        t = _terrain(context)
        return t is not None and 0 <= t.loco.terrain_layer_index < len(t.loco.terrain_layers)

    def invoke(self, context, event):
        context.window_manager.invoke_search_popup(self)
        return {"RUNNING_MODAL"}

    @safe_execute
    def execute(self, context):
        obj = _terrain(context)
        obj.loco.terrain_layers[obj.loco.terrain_layer_index].role = self.role
        refresh_preview(obj)
        return {"FINISHED"}


class LOCO_OT_terrain_layer_remove(bpy.types.Operator):
    """Takes the picked layer out: the ground it covered goes to the first layer"""

    bl_idname = "loco.terrain_layer_remove"
    bl_label = "Remove Terrain Layer"
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        t = _terrain(context)
        return t is not None and 0 <= t.loco.terrain_layer_index < len(t.loco.terrain_layers)

    @safe_execute
    def execute(self, context):
        obj = _terrain(context)
        remove_layer(obj, obj.loco.terrain_layer_index)
        refresh_preview(obj)
        return {"FINISHED"}


class LOCO_UL_terrain_layers(bpy.types.UIList):
    def draw_item(self, context, layout, data, item, icon, active_data, active_propname, index):
        row = layout.row(align=True)
        name = item.role[len("ground."):] if item.role.startswith("ground.") else item.role
        row.label(text=f"{index}  {name.replace('_', ' ')}" + ("  (under all)" if index == 0 else ""),
                  icon="CHECKMARK" if ground_colour_map(item.role) else "ERROR")
        row.prop(item, "tile", text="", emboss=False)


def draw_layers(layout, obj):
    """The Inspector's Layers box for a terrain."""
    lp = obj.loco
    box = layout.box()
    box.label(text=f"Layers ({len(lp.terrain_layers)} of {LAYERS}), painted with Terrain Paint")
    row = box.row()
    row.template_list("LOCO_UL_terrain_layers", "", lp, "terrain_layers", lp, "terrain_layer_index", rows=3)
    col = row.column(align=True)
    col.operator("loco.terrain_layer_add", text="", icon="ADD")
    col.operator("loco.terrain_layer_remove", text="", icon="REMOVE")
    if 0 <= lp.terrain_layer_index < len(lp.terrain_layers):
        layer = lp.terrain_layers[lp.terrain_layer_index]
        r = box.row(align=True)
        r.operator("loco.terrain_layer_set", text=layer.role, icon="TEXTURE")
        r.prop(layer, "tile")
        if ground_colour_map(layer.role) is None:
            box.label(text=f"{layer.role}: textures not found (drawn grey in the game)", icon="ERROR")


class LOCO_OT_terrain_add(bpy.types.Operator):
    """A flat terrain centred on the 3D cursor, to shape with the Terrain tools."""

    bl_idname = "loco.terrain_add"
    bl_label = "Add Terrain"
    bl_options = {"REGISTER", "UNDO"}

    size_x: bpy.props.FloatProperty(name="Width (m)", default=64.0, min=1.0, max=2048.0)
    size_y: bpy.props.FloatProperty(name="Depth (m)", default=64.0, min=1.0, max=2048.0)
    spacing: bpy.props.FloatProperty(name="Vertex every (m)", default=0.5, min=0.1, max=16.0)

    @safe_execute
    def execute(self, context):
        cols = int(round(self.size_x / self.spacing)) + 1
        rows = int(round(self.size_y / self.spacing)) + 1
        if cols > MAX_SIDE or rows > MAX_SIDE:
            self.report({"WARNING"}, f"At most {MAX_SIDE} vertices a side: {cols} x {rows}. Use a larger spacing")
            return {"CANCELLED"}
        obj = make_terrain(context, (self.size_x, self.size_y), self.spacing)
        for o in context.selected_objects:
            o.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
        self.report({"INFO"}, f"Terrain {cols} x {rows} vertices")
        return {"FINISHED"}


# ----------------------------------------------------------------------------------------------
# The brush circle
# ----------------------------------------------------------------------------------------------

_draw_handle = None


def _draw_brush():
    context = bpy.context
    if context.area is None or context.area.as_pointer() != _hover.get("area"):
        return
    if not _active_tool_id(context).startswith("loco.terrain"):
        return
    obj = bpy.data.objects.get(_hover.get("obj") or "")
    loc = _hover.get("loc")
    if obj is None or loc is None or grid_of(obj) is None:
        return
    sp = context.scene.loco
    r = sp.terrain_radius
    h = heights(obj) if len(obj.data.vertices) <= 300_000 else None
    pts = []
    for i in range(65):
        a = 2.0 * math.pi * i / 64
        x, y = loc.x + r * math.cos(a), loc.y + r * math.sin(a)
        z = height_at(obj, h, (x, y)) if h is not None else loc.z
        pts.append((x, y, z + 0.05))
    shader = gpu.shader.from_builtin("UNIFORM_COLOR")
    gpu.state.line_width_set(2.0)
    gpu.state.depth_test_set("NONE")
    batch = batch_for_shader(shader, "LINE_STRIP", {"pos": pts})
    shader.uniform_float("color", (1.0, 1.0, 1.0, 0.9) if sp.terrain_mode != "RAISE" else (1.0, 0.85, 0.3, 0.9))
    batch.draw(shader)
    inner = [(loc.x + r * (1 - sp.terrain_hardness * 0.999) * math.cos(2 * math.pi * i / 32),
              loc.y + r * (1 - sp.terrain_hardness * 0.999) * math.sin(2 * math.pi * i / 32), loc.z + 0.05) for i in range(33)]
    if sp.terrain_hardness > 0.02:
        b2 = batch_for_shader(shader, "LINE_STRIP", {"pos": inner})
        shader.uniform_float("color", (1.0, 1.0, 1.0, 0.4))
        b2.draw(shader)
    dots = _tip_points(obj, loc, sp, h)
    if dots:
        gpu.state.point_size_set(3.0)
        b3 = batch_for_shader(shader, "POINTS", {"pos": dots})
        shader.uniform_float("color", (1.0, 1.0, 1.0, 0.55))
        b3.draw(shader)
        gpu.state.point_size_set(1.0)
    gpu.state.line_width_set(1.0)


def draw_tip_settings(layout, sp):
    layout.prop(sp, "terrain_tip", text="Tip")
    tip = sp.terrain_tip
    if tip == "ROUND":
        return
    if tip == "IMAGE":
        layout.prop(sp, "terrain_tip_group", text="Folder")
        layout.template_icon_view(sp, "terrain_tip_image", show_labels=True, scale=5.0, scale_popup=4.0)
        layout.prop(sp, "terrain_tip_image", text="")
    else:
        layout.prop(sp, "terrain_tip_size", text="Pattern (m)")
        layout.prop(sp, "terrain_tip_density", text="Cover")
    layout.prop(sp, "terrain_tip_jitter", text="Jitter")
    if tip in ("CLOUD", "PATCHES", "STREAKS"):
        layout.prop(sp, "terrain_tip_seed", text="Pattern")


def _tip_points(obj, loc, sp, h):
    """Where the tip lays at least half, on the grid round the mouse (at most ~1600 points): drawn
    over the terrain so the pattern is seen before painting."""
    tip = make_tip(bpy.context.scene)
    if tip.kind == "ROUND":
        return []
    cols, rows, spacing = grid_of(obj)
    r = sp.terrain_radius
    step = max(spacing, 2.0 * r / 40.0)
    xs = np.arange(-r, r + 1e-6, step, dtype=np.float32)
    gx, gy = np.meshgrid(xs + loc.x, xs + loc.y)
    t = np.sqrt((gx - loc.x) ** 2 + (gy - loc.y) ** 2) / max(r, 1e-6)
    tip.dab(r)
    keep = falloff(t, sp.terrain_hardness) * tip.mask(gx, gy, loc.x, loc.y, r) >= 0.5
    pts = []
    for x, y in zip(gx[keep], gy[keep]):
        z = height_at(obj, h, (float(x), float(y))) if h is not None else loc.z
        pts.append((float(x), float(y), z + 0.06))
    return pts


class LOCO_TL_terrain_paint(bpy.types.WorkSpaceTool):
    bl_space_type = "VIEW_3D"
    bl_context_mode = "OBJECT"
    bl_idname = "loco.terrain_paint"
    bl_label = "Terrain Paint"
    bl_description = "Paint the terrain's picked layer (Inspector > Layers); Shift takes it off. [ ] brush size"
    bl_icon = "brush.paint_vertex.replace"
    bl_widget = None
    bl_keymap = (
        ("loco.terrain_stroke", {"type": "LEFTMOUSE", "value": "PRESS"}, {"properties": [("paint", True)]}),
        ("loco.terrain_stroke", {"type": "LEFTMOUSE", "value": "PRESS", "shift": True}, {"properties": [("paint", True), ("invert", True)]}),
        ("loco.terrain_hover", {"type": "MOUSEMOVE", "value": "ANY"}, None),
        ("loco.terrain_radius", {"type": "LEFT_BRACKET", "value": "PRESS"}, {"properties": [("factor", 0.8)]}),
        ("loco.terrain_radius", {"type": "RIGHT_BRACKET", "value": "PRESS"}, {"properties": [("factor", 1.25)]}),
        ("view3d.rotate", {"type": "LEFTMOUSE", "value": "PRESS", "alt": True}, None),
    )

    @staticmethod
    def draw_settings(context, layout, tool):
        sp = context.scene.loco
        obj = context.object
        if is_terrain(obj) and 0 <= obj.loco.terrain_layer_index < len(obj.loco.terrain_layers):
            layout.label(text=f"Layer {obj.loco.terrain_layer_index}: {obj.loco.terrain_layers[obj.loco.terrain_layer_index].role}")
        else:
            layout.label(text="Pick a terrain and a layer (Inspector)")
        layout.prop(sp, "terrain_radius", text="Radius")
        layout.prop(sp, "terrain_strength", text="Strength")
        layout.prop(sp, "terrain_hardness", text="Hardness")
        draw_tip_settings(layout, sp)


class LOCO_TL_terrain_sculpt(bpy.types.WorkSpaceTool):
    bl_space_type = "VIEW_3D"
    bl_context_mode = "OBJECT"
    bl_idname = "loco.terrain_sculpt"
    bl_label = "Terrain Sculpt"
    bl_description = "Shape the terrain: raise (Shift lowers), smooth, flatten, noise. [ ] brush size"
    bl_icon = "ops.sculpt.border_mask"
    bl_widget = None
    bl_keymap = (
        ("loco.terrain_stroke", {"type": "LEFTMOUSE", "value": "PRESS"}, None),
        ("loco.terrain_stroke", {"type": "LEFTMOUSE", "value": "PRESS", "shift": True}, {"properties": [("invert", True)]}),
        ("loco.terrain_hover", {"type": "MOUSEMOVE", "value": "ANY"}, None),
        ("loco.terrain_radius", {"type": "LEFT_BRACKET", "value": "PRESS"}, {"properties": [("factor", 0.8)]}),
        ("loco.terrain_radius", {"type": "RIGHT_BRACKET", "value": "PRESS"}, {"properties": [("factor", 1.25)]}),
        ("view3d.rotate", {"type": "LEFTMOUSE", "value": "PRESS", "alt": True}, None),
    )

    @staticmethod
    def draw_settings(context, layout, tool):
        sp = context.scene.loco
        layout.prop(sp, "terrain_mode", text="")
        layout.prop(sp, "terrain_radius", text="Radius")
        layout.prop(sp, "terrain_strength", text="Strength")
        layout.prop(sp, "terrain_hardness", text="Hardness")
        draw_tip_settings(layout, sp)


CLASSES = (LOCO_OT_terrain_hover, LOCO_OT_terrain_radius, LOCO_OT_terrain_stroke, LOCO_OT_terrain_add,
           LOCO_OT_terrain_layer_add, LOCO_OT_terrain_layer_set, LOCO_OT_terrain_layer_remove, LOCO_UL_terrain_layers)
TOOLS = (LOCO_TL_terrain_sculpt, LOCO_TL_terrain_paint)


def register():
    global _draw_handle
    for c in CLASSES:
        bpy.utils.register_class(c)
    for i, tool in enumerate(TOOLS):
        try:
            bpy.utils.register_tool(tool, separator=i == 0, after={TOOLS[i - 1].bl_idname} if i else None)
        except Exception:
            pass  # no tool system (background mode)
    if _draw_handle is None and not bpy.app.background:
        _draw_handle = bpy.types.SpaceView3D.draw_handler_add(_draw_brush, (), "WINDOW", "POST_VIEW")


def unregister():
    global _draw_handle
    if _draw_handle is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_draw_handle, "WINDOW")
        _draw_handle = None
    for tool in reversed(TOOLS):
        try:
            bpy.utils.unregister_tool(tool)
        except Exception:
            pass
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)


# ----------------------------------------------------------------------------------------------
# scene.json
# ----------------------------------------------------------------------------------------------

def export_terrain(obj, out_dir: Path, guid: str, warnings: list):
    """The scene.json entry for a terrain, its heights written beside it; None if it cannot be."""
    bad = check(obj)
    if bad:
        warnings.append(f"Terrain {obj.name} not exported: {'; '.join(bad)}")
        problem(f"Terrain {obj.name}: {bad[0]}")
        return None
    cols, rows, sp = grid_of(obj)
    org = obj.matrix_world.translation
    h = heights(obj) + np.float32(org.z)
    if not np.all(np.isfinite(h)):
        warnings.append(f"Terrain {obj.name}: heights not finite, set to 0 there")
        h = np.where(np.isfinite(h), h, 0.0).astype(np.float32)
    rel = f"terrain/{guid}{HEIGHTS_SUFFIX}"
    path = out_dir / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    h.astype("<f4").tofile(str(path))
    entry = {
        "guid": guid,
        "name": obj.name,
        "corner": [float(org.x), float(-org.y)],
        "columns": cols,
        "rows": rows,
        "spacing": sp,
        "heights": rel,
        "range": [float(h.min()), float(h.max())],
    }
    layers = list(obj.loco.terrain_layers)[:LAYERS]
    if layers:
        entry["layers"] = [{"role": l.role, "tile": round(float(l.tile), 4)} for l in layers]
        if has_weights(obj):
            wrel = f"terrain/{guid}{WEIGHTS_SUFFIX}"
            weight_bytes(weights(obj), len(layers)).tofile(str(out_dir / wrel))
            entry["weights"] = wrel
    return entry


def weight_bytes(w: np.ndarray, used: int = LAYERS) -> np.ndarray:
    """Weights (rows x columns x 8) as bytes summing to 255 a vertex (the largest remainders rounded
    up); weight on layers past `used` goes to the first."""
    w = np.asarray(w, dtype=np.float64).reshape(-1, LAYERS).copy()
    w = np.where(np.isfinite(w), np.clip(w, 0.0, None), 0.0)
    if used < LAYERS:
        w[:, 0] += w[:, used:].sum(axis=1)
        w[:, used:] = 0.0
    s = w.sum(axis=1)
    empty = s <= 1e-9
    w[empty, 0] = 1.0
    s[empty] = 1.0
    x = w / s[:, None] * 255.0
    base = np.floor(x)
    left = (255 - base.sum(axis=1)).astype(np.int64)
    rank = np.argsort(np.argsort(-(x - base), axis=1, kind="stable"), axis=1, kind="stable")
    base += rank < left[:, None]
    return base.astype(np.uint8)


def import_terrain(context, entry: dict, base_dir: Path, collection):
    """A terrain from its scene.json entry, or None (with a problem noted) if its file is missing or wrong."""
    cols, rows, sp = int(entry.get("columns", 0)), int(entry.get("rows", 0)), float(entry.get("spacing", 0.0))
    path = base_dir / entry.get("heights", "")
    if cols < 2 or rows < 2 or sp <= 0.0 or not path.is_file():
        problem(f"Terrain {entry.get('name', '?')}: missing or wrong ({path})")
        return None
    data = np.fromfile(str(path), dtype="<f4")
    if data.size != cols * rows:
        problem(f"Terrain {entry.get('name', '?')}: {data.size} heights for {cols} x {rows}")
        return None
    corner = entry.get("corner", [0.0, 0.0])
    h = data.reshape(rows, cols)
    obj = make_terrain(context, spacing=sp, at=Vector((float(corner[0]), -float(corner[1]), 0.0)), name=entry.get("name", "Terrain"), h=h, link=False)
    collection.objects.link(obj)
    if entry.get("guid"):
        obj.loco.guid = entry["guid"]
    for l in entry.get("layers", [])[:LAYERS]:
        layer = obj.loco.terrain_layers.add()
        layer.role, layer.tile = str(l.get("role", "ground.leafy_grass")), float(l.get("tile", 4.0))
    wrel = entry.get("weights", "")
    if wrel:
        wpath = base_dir / wrel
        raw = np.fromfile(str(wpath), dtype=np.uint8) if wpath.is_file() else np.zeros(0, dtype=np.uint8)
        if raw.size == cols * rows * LAYERS:
            set_weights(obj, raw.reshape(rows, cols, LAYERS).astype(np.float32) / 255.0)
        else:
            problem(f"Terrain {entry.get('name', '?')}: weights {wpath} missing or not {cols * rows * LAYERS} bytes: all on the first layer")
    if obj.loco.terrain_layers:
        ensure_weights(obj)
        refresh_preview(obj)
    return obj
