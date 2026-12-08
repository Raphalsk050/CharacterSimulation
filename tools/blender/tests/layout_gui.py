"""Checks the LocoLab workspace in a real Blender window: the layout, the Inspector, the Place /
Paint tool and a drop from the Project area. Needs a window, so not -b; blender-checks.ps1 -Only
layout opens it on monitor 2, minimised. Args: -- <work dir>. Prints "## LAYOUT OK" or FAILED.
"""

import faulthandler
import math
import os
import sys
import traceback
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools" / "blender"))
import loco_map_editor  # noqa: E402

WORK = Path(sys.argv[sys.argv.index("--") + 1])
WORK.mkdir(parents=True, exist_ok=True)
faulthandler.dump_traceback_later(int(os.environ.get("LOCO_TEST_LIMIT", "240")), exit=True)
FAILS = []


def check(name, ok, detail=""):
    print(f"## {'  ok' if ok else 'FAIL'} {name} {detail}", flush=True)
    if not ok:
        FAILS.append(name)


def finish():
    print(f"## LAYOUT {'FAILED ' + str(len(FAILS)) if FAILS else 'OK'}", flush=True)
    sys.stdout.flush()
    os._exit(1 if FAILS else 0)


def win():
    return bpy.context.window_manager.windows[0]


def area(kind, ui_type=None):
    return next((a for a in win().screen.areas if a.type == kind and (ui_type is None or a.ui_type == ui_type)), None)


def region(a):
    return next(r for r in a.regions if r.type == "WINDOW")


def steps():
    from loco_map_editor import asset_library, editor_layout, place_tool

    w = win()
    # ---- importing a map opens the LocoLab workspace
    with bpy.context.temp_override(window=w, screen=w.screen):
        r = bpy.ops.loco.import_scene(filepath=str(ROOT / "assets/maps/blender_demo/scene.json"), clear_scene=True)
    check("import operator finished", r == {"FINISHED"}, str(r))
    yield
    yield
    check("import switches to the LocoLab workspace", w.workspace.name == editor_layout.WS_NAME, w.workspace.name)
    kinds = sorted(a.type for a in w.screen.areas)
    check("five editors: Hierarchy, Scene, Inspector, Project, Console",
          kinds == sorted(["OUTLINER", "VIEW_3D", "PROPERTIES", "FILE_BROWSER", "INFO"]), str(kinds))
    proj = area("FILE_BROWSER", "ASSETS")
    lib = getattr(proj.spaces.active.params, "asset_library_reference", "") if proj and proj.spaces.active.params else ""
    check("Project shows the LocoLab Assets library", lib == asset_library.LIB_NAME, str(lib))
    view = area("VIEW_3D")
    check("Scene has no sidebar, has the toolbar", view is not None and not view.spaces.active.show_region_ui and view.spaces.active.show_region_toolbar)
    outl = area("OUTLINER")
    check("Hierarchy on the left, Inspector on the right", outl is not None and outl.x < view.x and area("PROPERTIES").x > view.x)
    check("Project and Console below the Scene", proj is not None and proj.y < view.y and area("INFO").y < view.y)

    # ---- Inspector: game panels only, here and nowhere else
    sc = bpy.context.scene
    car = next(o for o in sc.objects if o.loco.role == "CAR_SPAWN")
    for o in sc.objects:
        o.select_set(False)
    car.select_set(True)
    bpy.context.view_layer.objects.active = car
    yield  # the Object tab exists once the Properties editor has redrawn with an active object
    props = area("PROPERTIES")
    props.spaces.active.context = "OBJECT"
    yield
    with bpy.context.temp_override(window=w, area=props, region=region(props)):
        hidden = not bpy.types.OBJECT_PT_transform.poll(bpy.context)
        child_hidden = not bpy.types.OBJECT_PT_delta_transform.poll(bpy.context) if "poll" in bpy.types.OBJECT_PT_delta_transform.__dict__ else True
        game = bpy.types.LOCO_PT_insp_entity.poll(bpy.context) and bpy.types.LOCO_PT_insp_role.poll(bpy.context)
    check("Inspector hides Blender's Transform panel in LocoLab", hidden)
    check("Inspector shows the game panels for the car", game)
    layout_ws = bpy.data.workspaces.get("Layout")
    if layout_ws is not None:
        w.workspace = layout_ws
        yield
        yield
        p2 = area("PROPERTIES")
        with bpy.context.temp_override(window=w, area=p2, region=region(p2)):
            shown = bpy.types.OBJECT_PT_transform.poll(bpy.context) if "poll" in bpy.types.OBJECT_PT_transform.__dict__ else True
        check("Blender's Transform panel still there in Layout", shown)
        w.workspace = bpy.data.workspaces[editor_layout.WS_NAME]
        yield
        yield

    # ---- Place / Paint tool (P)
    view = area("VIEW_3D")
    with bpy.context.temp_override(window=w, area=view, region=region(view)):
        bpy.ops.wm.tool_set_by_id(name="loco.place_tool")
        tool = bpy.context.workspace.tools.from_space_view3d_mode("OBJECT", create=False)
        label = place_tool.picked_label(bpy.context)
        aid = asset_library.picked_asset_id(bpy.context)
    check("Place / Paint tool can be made active", tool is not None and tool.idname == "loco.place_tool", tool.idname if tool else "none")
    check("tool header reads the Project area without errors", aid is None or isinstance(aid, str), f"label '{label}'")
    yield
    yield from mouse_strokes(w, view)
    yield from terrain_strokes(w, view)
    sc = bpy.context.scene  # (undone: the scene is another object now)
    with bpy.context.temp_override(window=w, area=view, region=region(view)):
        bpy.ops.wm.tool_set_by_id(name="builtin.select_box")

    # ---- dropping an asset from the Project area
    item = next(it for it in sc.loco_assets if it.category == "PROPS")
    blend = asset_library.library_dir() / asset_library.LIB_FILE
    with bpy.context.temp_override(window=w, area=view, region=region(view)):
        bpy.ops.wm.append(directory=str(blend) + "/Object/", filename=item.label, autoselect=True)
    appended = [o for o in sc.objects if o.get("loco_asset_id") == item.asset_id and o.type == "EMPTY"]
    check("drop arrives as the library empty", len(appended) == 1, item.label)
    yield
    yield
    yield
    still = [o for o in sc.objects if o.get("loco_asset_id") == item.asset_id and o.type == "EMPTY"]
    real = bpy.context.view_layer.objects.active
    check("drop becomes the real asset without a click", not still and real is not None and real.type != "EMPTY", real.name if real else "none")
    check("dropped asset has its game role", real is not None and real.loco.role == "PROP_SPAWN", real.loco.role if real else "")
    yield from real_drop(w, sc, item)

    # ---- picture for the docs
    shot = WORK / "locolab_layout.png"
    with bpy.context.temp_override(window=w, screen=w.screen):
        bpy.ops.screen.screenshot(filepath=str(shot))
    check("screenshot written", shot.is_file(), str(shot))

    # ---- the template is rebuilt from Blender's own Layout the same way
    w.workspace = bpy.data.workspaces["Layout"]
    yield
    yield
    out = WORK / "layout_rebuilt.blend"
    yield from editor_layout.layout_template_steps(bpy.context, w, out=out)
    yield
    kinds = sorted(a.type for a in w.screen.areas)
    check("template rebuilt with the same five editors", kinds == sorted(["OUTLINER", "VIEW_3D", "PROPERTIES", "FILE_BROWSER", "INFO"]) and out.is_file(), str(kinds))
    W = w.width
    outl = area("OUTLINER")
    check("Hierarchy about a sixth of the width", outl is not None and 0.12 < outl.width / W < 0.22, f"{outl.width / W:.2f}" if outl else "")


def real_drop(w, sc, item):
    """A thumbnail dragged from the Project area into the viewport with the mouse: the asset lands
    where the mouse lets go. (2026-12-07: it showed the right place while dragging and landed at the
    origin: the drop's matrix_world is not worked out yet when the empty is turned into the asset.)"""
    from bpy_extras import view3d_utils

    assets, view = area("FILE_BROWSER", "ASSETS"), area("VIEW_3D")
    params = assets.spaces.active.params
    params.filter_search = item.label.split(" ")[0]
    for _ in range(25):  # (the library's list is read in the background)
        yield
    ar, vr = region(assets), region(view)
    tx, ty = vr.x + vr.width // 2 + 120, vr.y + vr.height // 2 - 60
    rv3d = view.spaces.active.region_3d
    o = view3d_utils.region_2d_to_origin_3d(vr, rv3d, (tx - vr.x, ty - vr.y))
    d = view3d_utils.region_2d_to_vector_3d(vr, rv3d, (tx - vr.x, ty - vr.y))
    hit, under, *_ = sc.ray_cast(bpy.context.evaluated_depsgraph_get(), o, d)
    before = {ob.name for ob in sc.objects}
    new = []
    for fx, fy in ((70, 80), (60, 60), (90, 100)):  # (the first thumbnail, at the area's top left)
        sx, sy = ar.x + fx, ar.y + ar.height - fy
        line = [(int(sx + (tx - sx) * k / 14), int(sy + (ty - sy) * k / 14)) for k in range(15)]
        yield from drag(w, line, settle=6)
        new = [ob for ob in sc.objects if ob.name not in before]
        if new:
            break
    params.filter_search = ""
    real = [ob for ob in new if ob.type != "EMPTY"]
    check("a thumbnail dragged into the view drops one asset", len(real) == 1 and len(new) == 1, str([ob.name for ob in new]))
    gap = (real[0].matrix_world.translation.xy - under.xy).length if real and hit else 99.0
    check("... where the mouse let go, not at the origin", gap < 0.3, f"{gap:.2f} m off; mouse over {tuple(round(v, 2) for v in under)}")


def drag(w, pts, settle=1, shift=False, end="RELEASE"):
    """Presses LMB at pts[0] (with Shift if asked), moves through the rest and lets go at the last,
    one event a tick. end="ESC" presses Esc there instead of letting go."""
    x, y = pts[0]
    w.event_simulate(type="MOUSEMOVE", value="NOTHING", x=x, y=y)
    yield
    w.event_simulate(type="LEFTMOUSE", value="PRESS", x=x, y=y, shift=shift)
    yield
    for x, y in pts[1:]:
        w.event_simulate(type="MOUSEMOVE", value="NOTHING", x=x, y=y)
        yield
    if end == "ESC":
        w.event_simulate(type="ESC", value="PRESS", x=x, y=y)
        yield
        w.event_simulate(type="ESC", value="RELEASE", x=x, y=y)
        yield
    w.event_simulate(type="LEFTMOUSE", value="RELEASE", x=x, y=y)
    for _ in range(settle):
        yield


def key(w, kind, x, y, **mods):
    w.event_simulate(type=kind, value="PRESS", x=x, y=y, **mods)
    yield
    w.event_simulate(type=kind, value="RELEASE", x=x, y=y, **mods)
    yield


def top_view(view, at, distance):
    """The viewport looking straight down at `at` (orthographic), `distance` across."""
    r3d = view.spaces.active.region_3d
    r3d.view_perspective = "ORTHO"
    r3d.view_rotation = (1.0, 0.0, 0.0, 0.0)
    r3d.view_location = at
    r3d.view_distance = distance


def mouse_strokes(w, view):
    """The Place / Paint tool driven as a hand drives it: Blender's own events (--enable-event-simulate),
    press, drag, let go, through the tool's keymap; then an undo, and a press with nothing picked."""
    from bpy_extras import view3d_utils

    if not bpy.app.use_event_simulate:
        check("event simulation on (blender-checks.ps1 starts Blender with --enable-event-simulate)", False)
        return
    sc = bpy.context.scene
    idx = next(i for i, it in enumerate(sc.loco_assets) if it.category == "PROPS")
    sp = sc.loco
    sp.asset_index = idx
    sp.place_grid, sp.place_random_yaw, sp.place_random_scale, sp.place_align_normal = 0.0, False, 0.0, False
    sp.paint_spacing, sp.paint_count, sp.paint_radius = 2.0, 1, 0.0
    # Far from the map: nothing under the mouse but the ground plane (the cursor's height).
    top_view(view, (600.0, 600.0, 0.0), 60.0)
    with bpy.context.temp_override(window=w, area=view, region=region(view)):
        bpy.ops.wm.tool_set_by_id(name="loco.place_tool")
    yield
    yield
    rg = region(view)
    r3d = view.spaces.active.region_3d
    y = rg.y + rg.height // 2
    pts = [(rg.x + rg.width // 4 + (rg.width // 2) * k // 24, y) for k in range(25)]
    a = view3d_utils.region_2d_to_location_3d(rg, r3d, (pts[0][0] - rg.x, y - rg.y), Vector((0, 0, 0)))
    b = view3d_utils.region_2d_to_location_3d(rg, r3d, (pts[-1][0] - rg.x, y - rg.y), Vector((0, 0, 0)))
    length = (b - a).length
    # (The map came in by script, with no undo step of its own; from the menu it has one.)
    with bpy.context.temp_override(window=w, area=view, region=rg):
        bpy.ops.ed.undo_push(message="Before the stroke")
    yield
    before = {o.name for o in sc.objects}
    yield from drag(w, pts, settle=2)
    made = [o for o in sc.objects if o.name not in before]
    want = length / sp.paint_spacing + 1.0
    print(f"## mouse stroke: {length:.1f} m dragged, {len(made)} placed (about {want:.0f} wanted)", flush=True)
    check("a drag with the mouse paints copies along it", abs(len(made) - want) <= 1.5, f"{len(made)} for {length:.1f} m")
    xs = sorted(o.location.x for o in made)
    gaps = [q - p for p, q in zip(xs, xs[1:])]
    check("... one every spacing (2 m), however quick the drag", bool(gaps) and min(gaps) >= sp.paint_spacing - 0.05 and max(gaps) <= sp.paint_spacing + 0.05,
          f"{min(gaps):.2f}..{max(gaps):.2f} m" if gaps else "")
    low = [min((o.matrix_world @ Vector(c)).z for c in o.bound_box) for o in made]
    check("... on the line the mouse went along, standing on the ground",
          all(abs(o.location.y - a.y) < 0.2 for o in made) and all(abs(z) < 0.05 for z in low),
          f"y {max(abs(o.location.y - a.y) for o in made):.2f}, bottom {min(low):.2f}..{max(low):.2f}" if made else "")
    check("... the first where it was pressed", bool(made) and abs(xs[0] - a.x) < 0.2, f"{xs[0]:.2f} vs {a.x:.2f}" if made else "")
    # One stroke is one undo step.
    w.event_simulate(type="Z", value="PRESS", ctrl=True, x=pts[-1][0], y=y)
    yield
    w.event_simulate(type="Z", value="RELEASE", ctrl=True, x=pts[-1][0], y=y)
    yield
    yield
    sc = bpy.context.scene
    left = [o for o in sc.objects if o.name not in before]
    check("Ctrl+Z takes the whole stroke back", not left, f"{len(left)} left: {[o.name for o in left][:5]}")
    check("... and nothing before it", len(sc.objects) == len(before), f"{len(sc.objects)} objects, {len(before)} before")
    # Nothing picked: a press places nothing (and says so).
    sc.loco.asset_index = len(sc.loco_assets) + 5
    before = {o.name for o in sc.objects}
    yield from drag(w, pts[:3], settle=2)
    stray = [o for o in sc.objects if o.name not in before]
    check("with nothing picked a press places nothing", not stray, f"{len(stray)} placed")
    with bpy.context.temp_override(window=w, area=view, region=region(view)):
        bpy.ops.wm.tool_set_by_id(name="builtin.select_box")
    yield


def far_rows_of(a, cy):
    """The rows of a grid more than 3.5 m (7 rows) from row cy."""
    import numpy as np

    return np.concatenate([a[:max(0, cy - 7)], a[cy + 8:]])


def terrain_strokes(w, view):
    """The Terrain Sculpt tool driven with the mouse: a raise along a line, Shift lowers, [ ] size,
    Esc puts a stroke back, Ctrl+Z takes one back, a press off the terrain does nothing."""
    import numpy as np
    from bpy_extras import view3d_utils

    from loco_map_editor import terrain

    if not bpy.app.use_event_simulate:
        return
    sc = bpy.context.scene
    sc.cursor.location = (900.0, 900.0, 0.0)
    rg = region(view)
    with bpy.context.temp_override(window=w, area=view, region=rg):
        bpy.ops.loco.terrain_add(size_x=40.0, size_y=40.0, spacing=0.5)
    t = bpy.context.view_layer.objects.active
    name = t.name
    sp = sc.loco
    sp.terrain_mode, sp.terrain_radius, sp.terrain_strength, sp.terrain_hardness = "RAISE", 3.0, 0.5, 0.0
    top_view(view, (900.0, 900.0, 0.0), 60.0)
    with bpy.context.temp_override(window=w, area=view, region=rg):
        bpy.ops.wm.tool_set_by_id(name="loco.terrain_sculpt")
        tool = bpy.context.workspace.tools.from_space_view3d_mode("OBJECT", create=False)
        bpy.ops.ed.undo_push(message="Terrain added")
    check("Terrain Sculpt tool can be made active", tool is not None and tool.idname == "loco.terrain_sculpt", tool.idname if tool else "none")
    yield
    yield
    r3d = view.spaces.active.region_3d

    def px(wx, wy):
        p = view3d_utils.location_3d_to_region_2d(rg, r3d, Vector((wx, wy, 0.0)))
        return int(rg.x + p.x), int(rg.y + p.y)

    def obj():
        return bpy.data.objects.get(name)

    # A raise along y = 900 from x 888 to 912.
    line = [px(888.0 + k, 900.0) for k in range(25)]
    yield from key(w, "RIGHT_BRACKET", *line[0])
    r_big = sp.terrain_radius
    yield from key(w, "LEFT_BRACKET", *line[0])
    check("] makes the brush bigger, [ smaller", abs(r_big - 3.75) < 1e-4 and abs(sp.terrain_radius - 3.0) < 1e-4, f"{r_big:.2f}, {sp.terrain_radius:.2f}")
    w.event_simulate(type="MOUSEMOVE", value="NOTHING", x=line[0][0], y=line[0][1])
    yield
    check("the brush circle follows the mouse over the terrain", terrain._hover.get("obj") == name and terrain._hover.get("loc") is not None)
    yield from drag(w, line, settle=2)
    h = terrain.heights(obj())
    # Rows run along -y: row of y = 900 is (corner y - 900) / 0.5; columns from x.
    cy = int(round((obj().location.y - 900.0) / 0.5))
    c0, c1 = int(round((888.0 - obj().location.x) / 0.5)), int(round((912.0 - obj().location.x) / 0.5))
    under = h[cy, c0:c1 + 1]
    far_rows = far_rows_of(h, cy)
    print(f"## terrain stroke: under the line {float(under.min()):.3f}..{float(under.max()):.3f} m", flush=True)
    check("a drag raises the ground all along the line", float(under.min()) > 0.03, f"{float(under.min()):.3f}..{float(under.max()):.3f} m")
    check("... nothing more than the radius away from it", float(np.abs(far_rows).max()) == 0.0 and float(np.abs(h[:, :c0 - 7]).max()) == 0.0
          and float(np.abs(h[:, c1 + 8:]).max()) == 0.0, f"{float(np.abs(far_rows).max()):.4f}")
    raised = h.copy()

    # Shift lowers.
    yield from drag(w, line[8:17], settle=2, shift=True)
    h2 = terrain.heights(obj())
    check("Shift + drag lowers it", float(h2[cy, c0 + 20]) < float(raised[cy, c0 + 20]) - 0.03, f"{float(raised[cy, c0 + 20]):.3f} to {float(h2[cy, c0 + 20]):.3f}")
    lowered = h2.copy()

    # Esc in the middle of a stroke puts it back.
    yield from drag(w, line[:10], settle=2, end="ESC")
    check("Esc during a stroke puts the ground back", np.array_equal(terrain.heights(obj()), lowered))

    # A press off the terrain changes nothing.
    off = [px(960.0, 960.0), px(961.0, 960.0)]
    yield from drag(w, off, settle=2)
    check("a press off the terrain changes nothing", np.array_equal(terrain.heights(obj()), lowered))

    # Ctrl+Z: the last stroke (the lowering) goes, the raise stays.
    yield from key(w, "Z", *line[-1], ctrl=True)
    yield
    h3 = terrain.heights(obj()) if obj() is not None else None
    check("Ctrl+Z takes the last stroke back, the one before stays", h3 is not None and float(np.abs(h3 - raised).max()) < 1e-5,
          f"{float(np.abs(h3 - raised).max()):.5f}" if h3 is not None else "terrain gone")
    yield from key(w, "Z", *line[-1], ctrl=True)
    yield
    h4 = terrain.heights(obj()) if obj() is not None else None
    check("... and again: flat as it was added", h4 is not None and float(np.abs(h4).max()) == 0.0)

    # ---- Terrain Paint: rock along the same line over grass
    t = obj()
    for o in bpy.context.scene.objects:
        o.select_set(False)
    t.select_set(True)
    bpy.context.view_layer.objects.active = t
    with bpy.context.temp_override(window=w, area=view, region=rg):
        bpy.ops.loco.terrain_layer_add("EXEC_DEFAULT", role="ground.leafy_grass", tile=3.0)
        bpy.ops.loco.terrain_layer_add("EXEC_DEFAULT", role="ground.rock", tile=6.0)
        bpy.ops.wm.tool_set_by_id(name="loco.terrain_paint")
        tool = bpy.context.workspace.tools.from_space_view3d_mode("OBJECT", create=False)
        bpy.ops.ed.undo_push(message="Layers added")
    check("Terrain Paint tool can be made active, layer 1 (rock) picked", tool is not None and tool.idname == "loco.terrain_paint"
          and obj().loco.terrain_layer_index == 1, tool.idname if tool else "none")
    yield
    yield from drag(w, line, settle=2)
    wt = terrain.weights(obj())
    along = wt[cy, c0:c1 + 1, 1]
    print(f"## terrain paint: rock along the line {float(along.min()):.2f}..{float(along.max()):.2f}", flush=True)
    check("a drag paints rock all along the line", float(along.min()) > 0.3, f"{float(along.min()):.2f}..{float(along.max()):.2f}")
    check("... grass everywhere further than the radius", float(np.abs(far_rows_of(wt[..., 1], cy)).max()) == 0.0)
    check("... weights still summing to 1", float(np.abs(wt.sum(-1) - 1.0).max()) < 1e-4)
    painted = wt.copy()
    yield from drag(w, line[8:17], settle=2, shift=True)
    wt2 = terrain.weights(obj())
    check("Shift + drag takes rock off, grass back", float(wt2[cy, c0 + 20, 1]) < float(painted[cy, c0 + 20, 1]) - 0.1,
          f"{float(painted[cy, c0 + 20, 1]):.2f} to {float(wt2[cy, c0 + 20, 1]):.2f}")
    yield from drag(w, line[:10], settle=2, end="ESC")
    check("Esc during a paint stroke puts it back", float(np.abs(terrain.weights(obj()) - wt2).max()) == 0.0)
    obj().loco.terrain_layer_index = 7
    yield from drag(w, line[:5], settle=2)
    check("no layer picked (index past the list): a press paints nothing", float(np.abs(terrain.weights(obj()) - wt2).max()) == 0.0)
    obj().loco.terrain_layer_index = 1
    yield from key(w, "Z", *line[-1], ctrl=True)
    yield
    check("Ctrl+Z takes the last paint stroke back", obj() is not None and float(np.abs(terrain.weights(obj()) - painted).max()) < 1e-5)
    yield from foliage_strokes(w, view, name, line, px)
    with bpy.context.temp_override(window=w, area=view, region=region(view)):
        bpy.ops.wm.tool_set_by_id(name="builtin.select_box")
    yield


def foliage_strokes(w, view, name, line, px):
    """Foliage Paint with the mouse on the same terrain: nothing without a kind, a drag fills the
    brush's path with ferns, Shift thins them, Esc puts a stroke back, Ctrl+Z takes one back."""
    import numpy as np

    from loco_map_editor import foliage, terrain

    rg = region(view)

    def ground():
        return bpy.data.objects.get(name)

    def copies():
        f = foliage.foliage_of(ground())
        return foliage.read_points(f) if f is not None else foliage.Points()

    t = ground()
    for o in bpy.context.scene.objects:
        o.select_set(False)
    t.select_set(True)
    bpy.context.view_layer.objects.active = t
    with bpy.context.temp_override(window=w, area=view, region=rg):
        bpy.ops.wm.tool_set_by_id(name="loco.terrain_foliage")
        tool = bpy.context.workspace.tools.from_space_view3d_mode("OBJECT", create=False)
    check("Foliage Paint tool can be made active", tool is not None and tool.idname == "loco.terrain_foliage", tool.idname if tool else "none")
    yield
    yield from drag(w, line[:5], settle=2)
    check("no plant kind yet: a press paints nothing, makes no foliage object", foliage.foliage_of(ground()) is None)
    with bpy.context.temp_override(window=w, area=view, region=rg):
        bpy.ops.loco.foliage_kind_add("EXEC_DEFAULT", role="model.ground.fern")
        bpy.ops.ed.undo_push(message="Plant kind added")
    f = foliage.foliage_of(ground())
    kind = f.loco.foliage_kinds[0] if f is not None and len(f.loco.foliage_kinds) else None
    check("a kind added from the Inspector's +: fern, 0.5 a m², picked", kind is not None and kind.role == "model.ground.fern"
          and abs(kind.density - 0.5) < 1e-6 and f.loco.foliage_kind_index == 0)
    yield
    yield from drag(w, line, settle=2)
    p = copies()
    h = terrain.heights(ground())
    want = 0.5 * (24.0 * 6.0 + math.pi * 9.0)  # (a little more is right: each dab fills its circle, part of it the last one's)
    print(f"## foliage stroke: {len(p)} ferns along the line ({want:.0f} at the density)", flush=True)
    check("a drag fills the brush's path with ferns, about the density's count", 0.6 * want <= len(p) <= want * 1.15, f"{len(p)} for {want:.0f}")
    inside = len(p) and float(np.abs(p.xyz[:, 1] - 900.0).max()) <= 3.0 and float(p.xyz[:, 0].min()) >= 885.0 - 1e-3 and float(p.xyz[:, 0].max()) <= 915.0 + 1e-3
    check("... all within the radius of where the mouse went", bool(inside), f"y {float(np.abs(p.xyz[:, 1] - 900.0).max()):.2f}" if len(p) else "")
    zs = np.array([terrain.height_at(ground(), h, (float(x), float(y))) for x, y, _ in p.xyz]) if len(p) else np.zeros(0)
    check("... each standing on the ground", len(p) > 0 and float(np.abs(p.xyz[:, 2] - zs).max()) < 1e-3)
    stroked = p.copy()
    mid = lambda q: int(np.count_nonzero(np.abs(q.xyz[:, 0] - 900.0) < 3.0))  # noqa: E731
    yield from drag(w, line[10:15], settle=2, shift=True)
    thinned = copies()
    far = lambda q: int(np.count_nonzero(np.abs(q.xyz[:, 0] - 900.0) > 5.01))  # noqa: E731  (the dabs went 898..902, radius 3)
    check("Shift + drag takes ferns away there, none elsewhere", mid(thinned) < mid(stroked) and far(thinned) == far(stroked),
          f"{mid(stroked)} to {mid(thinned)} in the middle")
    yield from drag(w, line[:10], settle=2, end="ESC")
    back = copies()
    check("Esc during a foliage stroke puts it back", len(back) == len(thinned) and float(np.abs(back.xyz - thinned.xyz).max()) < 1e-5)
    off = [px(960.0, 960.0), px(961.0, 960.0)]
    yield from drag(w, off, settle=2)
    check("a press off the terrain paints nothing", len(copies()) == len(thinned))
    yield from key(w, "Z", *line[-1], ctrl=True)
    yield
    check("Ctrl+Z takes the last foliage stroke back", ground() is not None and len(copies()) == len(stroked), f"{len(copies())} vs {len(stroked)}")
    yield from key(w, "Z", *line[-1], ctrl=True)
    yield
    check("... and again: none, the kind still there", ground() is not None and len(copies()) == 0
          and foliage.foliage_of(ground()) is not None and len(foliage.foliage_of(ground()).loco.foliage_kinds) == 1)


_gen = None


def tick():
    global _gen
    try:
        if _gen is None:
            loco_map_editor.register()
            _gen = steps()
        next(_gen)
        return 0.3
    except StopIteration:
        finish()
    except Exception:
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        check("no exception", False)
        finish()
    return None


bpy.app.timers.register(tick, first_interval=1.5)
