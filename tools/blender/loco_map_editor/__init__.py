"""LocoLab Map Editor (Asset Browser + REX + MapLiveEdit) add-on for Blender 5.x."""

bl_info = {
    "name": "LocoLab Map Editor (REX + MapLiveEdit)",
    "author": "LocoLab",
    "version": (1, 1, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar > LocoLab",
    "description": "Unreal-style Asset Browser with 3D thumbnails, LOD chains, MILO interiors, XRefs, and live-edit sync to loco_lab",
    "category": "Import-Export",
}

import bpy

from . import assets_browser, live_edit, props, thumbs, ui


def _auto_populate_catalog():
    scene = getattr(bpy.context, "scene", None)
    if scene is not None and hasattr(scene, "loco_assets") and len(scene.loco_assets) == 0:
        try:
            assets_browser.scan_project_assets(scene, build_thumbs=True, force_thumbs=False)
        except Exception:
            pass
    return None


@bpy.app.handlers.persistent
def _on_load_post(_dummy):
    bpy.app.timers.register(_auto_populate_catalog, first_interval=0.25)


def register():
    props.register()
    live_edit.register()
    ui.register()
    if _on_load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_post)
    bpy.app.timers.register(_auto_populate_catalog, first_interval=0.5)


def unregister():
    if _on_load_post in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_on_load_post)
    thumbs.unregister()
    ui.unregister()
    live_edit.unregister()
    props.unregister()
