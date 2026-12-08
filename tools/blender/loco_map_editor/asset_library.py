"""The game's assets as a Blender asset library ("LocoLab Assets"), for the Project area.

Each catalog entry (assets_browser.scan_project_assets) becomes a small empty marked as an asset,
with the entry's thumbnail as its preview and its catalog (Props, Weapons, Nature/Trees...). The
library is a .blend plus blender_assets.cats.txt under %LOCALAPPDATA%\\loco_map_editor; it is
written again only when the catalog or a thumbnail changed.

Dropping an entry into the viewport appends that empty where the mouse points; on_depsgraph
turns it into the real thing (assets_browser.place_asset at that spot) and removes the empty.
"""

import hashlib
import json
import os
import re
import uuid
from pathlib import Path

import bpy

from . import assets_browser, thumbs
from .util import guarded, problem

LIB_NAME = "LocoLab Assets"
LIB_FILE = "loco_assets.blend"
_NS = uuid.UUID("6f1c2b9e-5b1e-4f7a-9a51-1c0de0a55e75")
LIB_VERSION = 2  # bump when what build_library writes changes
_ID_RE = re.compile(r"\(id ([^()]+)\)\s*$")

CATEGORY_PATH = {
    "PROPS": "Props",
    "WEAPONS": "Weapons",
    "VEHICLES": "Vehicles",
    "NATURE": "Nature",
    "ARCH": "Architecture",
    "NPCS": "NPCs",
    "LIGHTING": "Lights & VFX",
    "GAMEPLAY": "MILO & Gameplay",
    "PRIMITIVES": "Primitives",
    "FBX": "Source FBX",
}
NATURE_SUB = (("model.tree.", "Trees"), ("model.small_tree.", "Trees"), ("model.shrub.", "Shrubs"), ("model.rock.", "Rocks"), ("model.ground.", "Ground"))


def library_dir() -> Path:
    base = os.environ.get("LOCALAPPDATA") or str(Path.home())
    return Path(base) / "loco_map_editor" / "asset_library"


def catalog_path(item) -> str:
    top = CATEGORY_PATH.get(item.category, "Other")
    if item.category == "NATURE":
        for prefix, sub in NATURE_SUB:
            if item.asset_id.startswith(prefix) or prefix in item.asset_id:
                return f"{top}/{sub}"
    if item.category == "FBX":
        group = ""
        try:
            group = json.loads(item.meta).get("group", "") if item.meta.startswith("{") else ""
        except Exception:
            group = ""
        if group:
            return f"{top}/{group}"
    return top


def catalog_uuid(path: str) -> str:
    return str(uuid.uuid5(_NS, path))


def _signature(root: Path, items) -> str:
    h = hashlib.sha1(f"v{LIB_VERSION}".encode())
    for it in items:
        h.update(f"{it.asset_id}|{it.label}|{it.category}|{it.kind}".encode())
        p = thumbs.thumb_path_for(root, it.asset_id)
        if p.is_file():
            h.update(str(int(p.stat().st_mtime)).encode())
    return h.hexdigest()


def describe(item) -> str:
    """Asset description: what it is, its file, and its catalog id last (read back by asset_id_of)."""
    what = f"{item.kind}: {Path(item.path).name}" if item.path else item.kind
    return f"{what} (id {item.asset_id})"


def asset_id_of(description: str):
    m = _ID_RE.search(description or "")
    return m.group(1) if m else None


def _write_catalogs(out_dir: Path, paths):
    lines = ["# LocoLab asset catalogs (written by the map editor add-on)", "VERSION 1", ""]
    seen = set()
    for p in sorted(paths):
        parts = p.split("/")
        for i in range(1, len(parts) + 1):
            sub = "/".join(parts[:i])
            if sub in seen:
                continue
            seen.add(sub)
            lines.append(f"{catalog_uuid(sub)}:{sub}:{sub.replace('/', '-')}")
    (out_dir / "blender_assets.cats.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_library(scene, out_dir: Path = None, force: bool = False) -> dict:
    """Writes the library from the scene's asset catalog (scanned when empty). Returns counts."""
    out_dir = Path(out_dir) if out_dir else library_dir()
    out_dir.mkdir(parents=True, exist_ok=True)
    root = assets_browser.find_project_root(scene)
    if len(scene.loco_assets) == 0:
        assets_browser.scan_project_assets(scene, build_thumbs=True)
    items = list(scene.loco_assets)
    sig = _signature(root, items)
    stamp = out_dir / "signature.txt"
    blend = out_dir / LIB_FILE
    if not force and blend.is_file() and stamp.is_file() and stamp.read_text().strip() == sig:
        return {"assets": len(items), "written": False, "file": str(blend)}

    made = []
    paths = set()
    with_preview = 0
    try:
        for it in items:
            o = bpy.data.objects.new(it.label, None)
            o.empty_display_type = "CUBE"
            o.empty_display_size = 0.25
            o["loco_asset_id"] = it.asset_id
            o.asset_mark()
            cp = catalog_path(it)
            paths.add(cp)
            o.asset_data.catalog_id = catalog_uuid(cp)
            o.asset_data.description = describe(it)
            for tag in {it.category.lower(), it.kind}:
                if tag:
                    o.asset_data.tags.new(tag, skip_if_exists=True)
            png = thumbs.thumb_path_for(root, it.asset_id)
            if png.is_file():
                with bpy.context.temp_override(id=o):
                    bpy.ops.ed.lib_id_load_custom_preview(filepath=str(png))
                with_preview += 1
            made.append(o)
        bpy.data.libraries.write(str(blend), set(made), fake_user=True, compress=True)
    finally:
        for o in made:
            bpy.data.objects.remove(o)
    _write_catalogs(out_dir, paths)
    stamp.write_text(sig)
    return {"assets": len(made), "with_preview": with_preview, "catalogs": len(paths), "written": True, "file": str(blend)}


def register_library(out_dir: Path = None):
    """Adds (or points) the "LocoLab Assets" library in Blender's preferences at out_dir."""
    out_dir = str(Path(out_dir) if out_dir else library_dir())
    libs = bpy.context.preferences.filepaths.asset_libraries
    lib = libs.get(LIB_NAME)
    if lib is None:
        lib = libs.new(name=LIB_NAME, directory=out_dir)
    elif Path(lib.path) != Path(out_dir):
        lib.path = out_dir
    try:
        lib.import_method = "APPEND_REUSE"
    except Exception:
        pass
    return lib


# ---------------------------------------------------------------- the asset picked in the Project area

def _asset_areas(screen):
    return [a for a in (screen.areas if screen else ()) if a.type == "FILE_BROWSER" and a.ui_type == "ASSETS"]


def picked_asset_id(context):
    """Catalog id of the asset active in a Project (Asset Browser) area of this screen, or None."""
    for area in _asset_areas(getattr(context, "screen", None)):
        region = next((r for r in area.regions if r.type == "WINDOW"), None)
        try:
            with context.temp_override(area=area, region=region):
                asset = getattr(bpy.context, "asset", None)
                if asset is not None:
                    aid = asset_id_of(asset.metadata.description) if asset.metadata else None
                    if aid:
                        return aid
        except Exception:
            pass
    return None


def picked_item(context):
    """The catalog entry to place: the Project area's active asset, else the sidebar grid's pick."""
    scene = context.scene
    aid = picked_asset_id(context)
    if aid:
        for i, it in enumerate(scene.loco_assets):
            if it.asset_id == aid:
                scene.loco.asset_index = i
                return it
        if len(scene.loco_assets) == 0:
            assets_browser.scan_project_assets(scene, build_thumbs=False)
            for i, it in enumerate(scene.loco_assets):
                if it.asset_id == aid:
                    scene.loco.asset_index = i
                    return it
    if 0 <= scene.loco.asset_index < len(scene.loco_assets):
        return scene.loco_assets[scene.loco.asset_index]
    return None


# ---------------------------------------------------------------- drop into the viewport

_pending = []  # names of dropped empties waiting to become real objects


@bpy.app.handlers.persistent
def on_depsgraph(scene, _depsgraph):
    """An asset dropped from the Project area arrives as an empty with loco_asset_id.

    Objects are not removed from inside a depsgraph handler: the names go to a queue and a timer
    (convert_pending) makes them real right after the drop finishes.
    """
    fresh = [o.name for o in scene.objects
             if o.type == "EMPTY" and "loco_asset_id" in o and not o.get("loco_converted") and o.name not in _pending]
    if not fresh:
        return
    _pending.extend(fresh)
    if not bpy.app.timers.is_registered(convert_pending):
        bpy.app.timers.register(convert_pending, first_interval=0.0)


def convert_pending():
    """Turns the queued dropped empties into the assets they stand for. Returns None (timer)."""
    wm = bpy.context.window_manager
    win = wm.windows[0] if wm and wm.windows else None
    if win is not None and bpy.context.window is None:
        with bpy.context.temp_override(window=win, screen=win.screen):
            return _convert_pending()
    return _convert_pending()


def _convert_pending():
    names, _pending[:] = list(_pending), []
    context = bpy.context
    scene = context.scene
    if scene is None:
        return None
    by_id = {it.asset_id: it for it in scene.loco_assets}
    if not by_id:
        assets_browser.scan_project_assets(scene, build_thumbs=False)
        by_id = {it.asset_id: it for it in scene.loco_assets}
    made = 0
    for name in names:
        empty = bpy.data.objects.get(name)
        if empty is None or "loco_asset_id" not in empty or empty.get("loco_converted"):
            continue
        if convert_dropped(context, scene, empty, by_id) is not None:
            made += 1
    if made and not bpy.app.background:
        try:
            bpy.ops.ed.undo_push(message="Place asset")
        except Exception:
            pass
    return None


@guarded
def convert_dropped(context, scene, empty, by_id):
    aid = empty["loco_asset_id"]
    item = by_id.get(aid)
    # Where the drop put it: its own transform. (matrix_world is not worked out again until the
    # depsgraph next runs: read right after the drop it is still the library's, at the origin.)
    mw = empty.matrix_basis.copy()
    if empty.parent is not None:
        mw = empty.parent.matrix_world @ empty.matrix_parent_inverse @ mw
    if item is None:
        problem(f"dropped asset '{aid}' is not in the catalog (rescan the assets)")
        empty["loco_converted"] = True
        return None
    cursor = scene.cursor
    saved = cursor.location.copy()
    cursor.location = mw.translation
    try:
        obj = assets_browser.place_asset(context, item)
    finally:
        cursor.location = saved
    if obj is not None:
        obj.rotation_mode = "XYZ"
        obj.rotation_euler.z = mw.to_euler().z
        for c in empty.users_collection:
            if obj.name not in c.objects:
                c.objects.link(obj)
                for other in list(obj.users_collection):
                    if other != c:
                        other.objects.unlink(obj)
                break
        for o in context.view_layer.objects:
            if o.select_get():
                o.select_set(False)
        obj.select_set(True)
        context.view_layer.objects.active = obj
    bpy.data.objects.remove(empty)
    return obj


def register():
    if on_depsgraph not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(on_depsgraph)


def unregister():
    if on_depsgraph in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(on_depsgraph)
