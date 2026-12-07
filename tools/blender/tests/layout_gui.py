"""Checks the LocoLab workspace in a real Blender window: the layout, the Inspector, the Place /
Paint tool and a drop from the Project area. Needs a window, so not -b; blender-checks.ps1 -Only
layout opens it on monitor 2, minimised. Args: -- <work dir>. Prints "## LAYOUT OK" or FAILED.
"""

import faulthandler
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


def drag(w, pts, settle=1):
    """Presses LMB at pts[0], moves through the rest and lets go at the last, one event a tick."""
    x, y = pts[0]
    w.event_simulate(type="MOUSEMOVE", value="NOTHING", x=x, y=y)
    yield
    w.event_simulate(type="LEFTMOUSE", value="PRESS", x=x, y=y)
    yield
    for x, y in pts[1:]:
        w.event_simulate(type="MOUSEMOVE", value="NOTHING", x=x, y=y)
        yield
    w.event_simulate(type="LEFTMOUSE", value="RELEASE", x=x, y=y)
    for _ in range(settle):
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
