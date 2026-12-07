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
