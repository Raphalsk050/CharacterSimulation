"""LocoLab Map Editor for Blender: build maps for loco_lab, play them, edit them live."""

bl_info = {
    "name": "LocoLab Map Editor",
    "author": "LocoLab",
    "version": (2, 1, 0),
    "blender": (4, 0, 0),
    "location": "LocoLab workspace; LocoLab menu in the top bar",
    "description": "Map editor for loco_lab: real game assets, live sync with the running game, Unity shortcuts, play from Blender",
    "category": "Import-Export",
}

import bpy

from . import asset_library, assets_browser, editor_layout, foliage, inspector, keymap, live_edit, overlay, place_tool, props, terrain, thumb_render, thumbs, tools_panel, ui
from .util import guarded

# ui first (operators the keymap points at), keymap last.
MODULES = (props, ui, place_tool, terrain, foliage, tools_panel, inspector, asset_library, live_edit, overlay, keymap, editor_layout)


@guarded
def _auto_populate_catalog():
    scene = getattr(bpy.context, "scene", None)
    if scene is not None and hasattr(scene, "loco_assets") and len(scene.loco_assets) == 0:
        assets_browser.scan_project_assets(scene, build_thumbs=True, force_thumbs=False)
    if scene is not None and hasattr(scene, "loco_assets") and not bpy.app.background:
        # (Blender renders the thumbnails still drawn or stale, in a second Blender)
        thumb_render.start_background(assets_browser.find_project_root(scene))
    if scene is not None and hasattr(scene, "loco") and keymap.unity_keys_enabled():
        keymap.grid_snap_defaults(scene)
    return None


def _restore_foliage():
    foliage.restore_models()
    return None


def _refresh_terrains():
    terrain.refresh_outdated()
    return None


@bpy.app.handlers.persistent
def _on_load_post(_dummy):
    bpy.app.timers.register(_auto_populate_catalog, first_interval=0.25)
    bpy.app.timers.register(_restore_foliage, first_interval=0.5)
    bpy.app.timers.register(_refresh_terrains, first_interval=0.4)


def register():
    for m in MODULES:
        m.register()
    if _on_load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_post)
    if not bpy.app.background:
        bpy.app.timers.register(_auto_populate_catalog, first_interval=0.5)
        bpy.app.timers.register(_refresh_terrains, first_interval=0.6)


def unregister():
    if _on_load_post in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load_post)
    try:
        thumbs.unregister()
    except Exception:
        pass
    for m in reversed(MODULES):
        try:
            m.unregister()
        except Exception as exc:
            print(f"## loco_map_editor: unregister {m.__name__}: {exc}")
