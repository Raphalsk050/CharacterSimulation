"""Asset thumbnails rendered by Blender: each catalog entry is placed the way a drop places it
(assets_browser.place_asset), alone in the scene, framed, and rendered with Eevee at 256 px on a
transparent background.

Rendering every entry takes a while, so it runs in a second Blender in the background
(start_background). The quick numpy thumbnails (thumbs.py) stand in until a rendered one is
written; poll() then loads the new ones and writes the asset library again.
"""

import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

from . import assets_browser, thumbs

SIZE = 256
# Entries that are a mesh when placed. Lights, zones, rooms, portals, markers and clouds are
# wireframes or empties: they keep their drawn icon.
KINDS = ("wmesh", "weapon", "prop", "vehicle", "nature", "npc", "primitive", "fbx")
# The side each kind is seen from: (degrees round from the front, degrees above).
VIEW = {"weapon": (70.0, 12.0), "vehicle": (40.0, 18.0), "npc": (25.0, 10.0), "nature": (30.0, 12.0)}
VIEW_DEFAULT = (35.0, 22.0)
FOV = math.radians(30.0)
FILL = 0.86  # share of the frame the asset spans

_job = {"proc": None, "log": None, "started": 0.0, "done": None}


def wanted(root: Path, item, out_dir: Path = None) -> bool:
    """True when this entry should be rendered: a mesh kind whose PNG is missing, drawn (not
    rendered: under SIZE wide) or older than its source file."""
    if item.kind not in KINDS:
        return False
    png = _out_path(root, item, out_dir)
    src = Path(item.path) if item.path else None
    newer = lambda f: bool(src and src.is_file() and src.stat().st_mtime > f.stat().st_mtime)
    if not png.is_file() or thumbs.png_width(png) < SIZE:
        # (One that failed is tried again only when its file changes: not at every start.)
        failed = png.with_suffix(".failed")
        return not failed.is_file() or newer(failed)
    return newer(png)


def _out_path(root: Path, item, out_dir: Path = None) -> Path:
    p = thumbs.thumb_path_for(root, item.asset_id)
    return Path(out_dir) / p.name if out_dir else p


# ---------------------------------------------------------------- inside the rendering Blender

def _engine(scene):
    for name in ("BLENDER_EEVEE", "BLENDER_EEVEE_NEXT", "BLENDER_WORKBENCH"):
        try:
            scene.render.engine = name
            return name
        except TypeError:
            continue
    return scene.render.engine


def setup_stage(scene):
    """Camera, a key and a fill light, soft grey sky light, transparent film (scene: empty)."""
    engine = _engine(scene)
    r = scene.render
    r.resolution_x = r.resolution_y = SIZE
    r.resolution_percentage = 100
    r.film_transparent = True
    r.image_settings.file_format = "PNG"
    r.image_settings.color_mode = "RGBA"
    r.image_settings.color_depth = "8"
    try:
        scene.view_settings.view_transform = "Standard"
        scene.view_settings.look = "None"
    except TypeError:
        pass
    if engine.startswith("BLENDER_EEVEE"):
        ee = scene.eevee
        for attr, val in (("taa_render_samples", 24), ("use_shadows", True), ("use_gtao", True)):
            if hasattr(ee, attr):
                setattr(ee, attr, val)
    else:
        sh = scene.display.shading
        sh.light = "STUDIO"
        sh.color_type = "TEXTURE"
        sh.show_cavity = True
        scene.display.render_aa = "16"
    world = bpy.data.worlds.new("LocoThumbWorld")
    scene.world = world
    world.use_nodes = True
    bg = next((n for n in world.node_tree.nodes if n.type == "BACKGROUND"), None)
    if bg is not None:
        bg.inputs["Color"].default_value = (0.55, 0.57, 0.60, 1.0)
        bg.inputs["Strength"].default_value = 0.9
    cam = bpy.data.objects.new("LocoThumbCam", bpy.data.cameras.new("LocoThumbCam"))
    cam.data.angle = FOV
    scene.collection.objects.link(cam)
    scene.camera = cam
    lights = []
    for name, energy, rot in (("LocoThumbKey", 3.2, (50.0, 0.0, 35.0)), ("LocoThumbFill", 1.0, (65.0, 0.0, -140.0))):
        ld = bpy.data.lights.new(name, type="SUN")
        ld.energy = energy
        ld.angle = math.radians(8.0)
        lo = bpy.data.objects.new(name, ld)
        lo.rotation_euler = tuple(math.radians(a) for a in rot)
        scene.collection.objects.link(lo)
        lights.append(lo)
    return cam, lights


def _points(objs, depsgraph):
    """World positions of the vertices the render shows (at most ~200k of them, evenly picked)."""
    out = []
    for o in objs:
        if o.type not in ("MESH", "CURVE", "SURFACE", "META", "FONT") or o.hide_render:
            continue
        ev = o.evaluated_get(depsgraph)
        try:
            me = ev.to_mesh()
        except RuntimeError:
            continue
        try:
            n = len(me.vertices)
            if n == 0:
                continue
            co = np.empty(n * 3, dtype=np.float32)
            me.vertices.foreach_get("co", co)
            co = co.reshape(n, 3)[:: max(1, n // 200000)]
            m = np.array(o.matrix_world, dtype=np.float32)
            out.append(co @ m[:3, :3].T + m[:3, 3])
        finally:
            ev.to_mesh_clear()
    return np.concatenate(out) if out else np.zeros((0, 3), dtype=np.float32)


def frame(cam, pts, yaw_deg, pitch_deg):
    """Puts the camera so every point is in view and the asset spans FILL of the frame."""
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    back = np.array([math.sin(yaw) * math.cos(pitch), -math.cos(yaw) * math.cos(pitch), math.sin(pitch)])
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    center = 0.5 * (lo + hi)
    t = math.tan(0.5 * FOV) * FILL
    for _ in range(3):  # (perspective: the middle of the picture moves as the camera does)
        d = pts - center
        x, y, z = d @ right, d @ up, d @ back
        dist = max(float(np.max(z + np.maximum(np.abs(x), np.abs(y)) / t)), 0.05)
        depth = np.maximum(dist - z, 1e-4)
        sx, sy = x / depth, y / depth
        center = center + right * (0.5 * (sx.min() + sx.max())) * dist + up * (0.5 * (sy.min() + sy.max())) * dist
    d = pts - center
    x, y, z = d @ right, d @ up, d @ back
    dist = max(float(np.max(z + np.maximum(np.abs(x), np.abs(y)) / t)), 0.05)
    depth = np.maximum(dist - z, 1e-4)
    dist *= float(max(np.abs(x / depth).max(), np.abs(y / depth).max())) / t  # (fill it exactly)
    cam.location = Vector(center + back * dist)
    cam.rotation_euler = Vector(-back).to_track_quat("-Z", "Y").to_euler()
    cam.data.clip_start = max(dist * 0.01, 0.001)
    cam.data.clip_end = dist * 4.0 + float(np.linalg.norm(hi - lo))


# What place_asset and the stage make; removed after each entry (objects first, then what they
# used). Only what was not there before goes: the open file's own data is never touched.
_DATA = ("objects", "collections", "meshes", "curves", "armatures", "actions", "materials", "node_groups",
         "textures", "images", "lights", "cameras", "worlds")


def _ids():
    return {name: {d.session_uid for d in getattr(bpy.data, name)} for name in _DATA}


def _remove_new(since, keep=frozenset()):
    for name in _DATA:
        coll = getattr(bpy.data, name)
        for d in [d for d in coll if d.session_uid not in since[name] and d.session_uid not in keep]:
            try:
                coll.remove(d)
            except Exception:
                pass


def render_items(root: Path, items, out_dir: Path = None, force: bool = False, log=print) -> dict:
    """Renders each entry to its PNG, in a scene of its own (removed after; the open scene is not
    touched). Returns counts: rendered, skipped (nothing to see), failed."""
    since = _ids()
    stage = bpy.data.scenes.new("LocoThumbs")
    done = {"rendered": 0, "skipped": 0, "failed": 0, "seconds": 0.0}
    t0 = time.perf_counter()
    try:
        with bpy.context.temp_override(scene=stage, view_layer=stage.view_layers[0], collection=stage.collection):
            _render_on(stage, root, items, out_dir, force, log, done)
    finally:
        bpy.data.scenes.remove(stage)
        _remove_new(since)
    done["seconds"] = round(time.perf_counter() - t0, 1)
    return done


def _render_on(stage, root, items, out_dir, force, log, done):
    context = bpy.context
    cam, lights = setup_stage(stage)
    keep = set().union(*_ids().values())  # (the stage: camera, lights, world)
    stage.cursor.location = (0.0, 0.0, 0.0)
    if hasattr(stage, "loco"):
        stage.loco.asset_snap_floor = False
    for it in items:
        if not force and not wanted(root, it, out_dir):
            continue
        out = _out_path(root, it, out_dir)
        before = _ids()
        try:
            obj = assets_browser.place_asset(context, it)
            context.view_layer.update()
            made = [o for o in bpy.data.objects if o.session_uid not in before["objects"]]
            pts = _points(made, context.evaluated_depsgraph_get())
            if obj is None or len(pts) == 0:
                done["skipped"] += 1
                log(f"## thumbs: {it.asset_id}: nothing to render, drawn icon kept")
            else:
                yaw, pitch = VIEW.get(it.kind, VIEW_DEFAULT)
                frame(cam, pts, yaw, pitch)
                out.parent.mkdir(parents=True, exist_ok=True)
                stage.render.filepath = str(out)
                bpy.ops.render.render(write_still=True)
                done["rendered"] += 1
                out.with_suffix(".failed").unlink(missing_ok=True)
                log(f"## thumbs: {it.asset_id} rendered ({len(made)} objects)")
        except Exception as exc:  # one broken asset must not stop the rest
            done["failed"] += 1
            try:
                out.parent.mkdir(parents=True, exist_ok=True)
                out.with_suffix(".failed").write_text(str(exc), encoding="utf-8")
            except OSError:
                pass
            log(f"## thumbs: {it.asset_id} failed: {exc}")
        finally:
            _remove_new(before, keep)


def main(argv):
    """Entry of the rendering Blender: <root> [--force] [--ids a,b,c] [--out dir]."""
    root = Path(argv[0])
    force = "--force" in argv
    ids = argv[argv.index("--ids") + 1].split(",") if "--ids" in argv else None
    out_dir = Path(argv[argv.index("--out") + 1]) if "--out" in argv else None
    scene = bpy.context.scene
    scene.loco.project_root = str(root)
    assets_browser.scan_project_assets(scene, build_thumbs=False)
    items = [it for it in scene.loco_assets if it.kind in KINDS and (ids is None or it.asset_id in ids)]
    res = render_items(root, items, out_dir=out_dir, force=force)
    print(f"## thumbs: done {res}", flush=True)


# ---------------------------------------------------------------- from the editor

def running() -> bool:
    p = _job["proc"]
    return p is not None and p.poll() is None


def start_background(root: Path, ids=None, force: bool = False) -> bool:
    """Starts the rendering Blender unless one is running or nothing needs rendering."""
    if running():
        return False
    scene = bpy.context.scene
    if ids is None and not force and not any(wanted(root, it) for it in scene.loco_assets):
        return False
    pkg_parent = str(Path(__file__).resolve().parent.parent)
    expr = (f"import sys; sys.path.insert(0, {pkg_parent!r}); import loco_map_editor as m; m.register(); "
            f"from loco_map_editor import thumb_render as t; t.main(sys.argv[sys.argv.index('--') + 1:])")
    args = [bpy.app.binary_path, "-b", "--factory-startup", "--python-expr", expr, "--", str(root)]
    if force:
        args.append("--force")
    if ids:
        args += ["--ids", ",".join(ids)]
    log_dir().mkdir(parents=True, exist_ok=True)
    log = open(log_dir() / "thumb_render.log", "w", encoding="utf-8")
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0) | getattr(subprocess, "BELOW_NORMAL_PRIORITY_CLASS", 0)
    _job.update(proc=subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, creationflags=flags if sys.platform == "win32" else 0),
                log=log, started=time.time(), done=None)
    if not bpy.app.background and not bpy.app.timers.is_registered(poll):
        bpy.app.timers.register(poll, first_interval=2.0)
    return True


def poll():
    """Timer: when the rendering Blender is done, show its thumbnails. Returns the next interval."""
    p = _job["proc"]
    if p is None:
        return None
    if p.poll() is None:
        return 2.0
    try:
        _job["log"].close()
    except Exception:
        pass
    _job["proc"], _job["done"] = None, p.returncode
    # (Nothing new drawn: the library left as it is, not rebuilt under the user's mouse.)
    if rendered_last() != 0:
        refresh_previews()
    return None


def rendered_last():
    """How many the last rendering Blender drew (its log's last line), or None when unknown."""
    try:
        lines = (log_dir() / "thumb_render.log").read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return None
    for line in reversed(lines):
        if line.startswith("## thumbs: done"):
            m = re.search(r"'rendered': (\d+)", line)
            return int(m.group(1)) if m else None
    return None


def log_dir() -> Path:
    return Path(os.environ.get("LOCALAPPDATA") or Path.home()) / "loco_map_editor"


def refresh_previews():
    """Loads the new PNGs: the sidebar grid's icons and the Project area's library previews."""
    from . import asset_library

    thumbs.clear_preview_cache()
    scene = bpy.context.scene
    if scene is None:
        return
    try:
        asset_library.build_library(scene)
    except Exception as exc:
        print(f"## thumbs: library not written again: {exc}")
        return
    wm = bpy.context.window_manager
    for win in (wm.windows if wm else ()):
        for area in win.screen.areas:
            if area.type == "FILE_BROWSER" and area.ui_type == "ASSETS":
                try:
                    with bpy.context.temp_override(window=win, area=area):
                        bpy.ops.asset.library_refresh()
                except Exception:
                    pass
                area.tag_redraw()
            elif area.type == "VIEW_3D":
                area.tag_redraw()
