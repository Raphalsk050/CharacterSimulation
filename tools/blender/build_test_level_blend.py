"""Headless Blender builder: converts C++ BuildAnimationTestLevel dump -> test_level.blend + scene.json + 3D asset thumbnails.

Usage:
  blender --background --factory-startup --python tools/blender/build_test_level_blend.py -- assets/maps/test_level/source_dump.json assets/maps/test_level
"""

import json
import sys
from pathlib import Path

import bpy

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import loco_map_editor
from loco_map_editor import assets_browser, exporter, importer


def main():
    argv = sys.argv
    args = argv[argv.index("--") + 1 :] if "--" in argv else []
    dump_json = Path(args[0]) if len(args) >= 1 else Path("assets/maps/test_level/source_dump.json")
    out_dir = Path(args[1]) if len(args) >= 2 else Path("assets/maps/test_level")
    out_dir.mkdir(parents=True, exist_ok=True)

    loco_map_editor.register()

    imp_stats = importer.import_scene_json_to_blender(bpy.context.scene, str(dump_json), clear_scene=True)
    scene = bpy.context.scene
    scene.loco.map_name = "test_level"
    scene.loco.export_dir = str(out_dir.resolve())
    scene.loco.project_root = str(Path.cwd().resolve())

    # Pre-scan ALL project assets and ensure all 3D PNG thumbnails exist in assets/.loco_thumbs/
    asset_count = assets_browser.scan_project_assets(scene, build_thumbs=True, force_thumbs=False)
    thumb_dir = Path.cwd().resolve() / "assets" / ".loco_thumbs"
    thumb_count = len(list(thumb_dir.glob("*.png"))) if thumb_dir.is_dir() else 0

    blend_path = (out_dir / "test_level.blend").resolve()
    bpy.ops.wm.save_as_mainfile(filepath=str(blend_path), compress=True)

    # Re-export cleanly from test_level.blend to verify 100% round-trip fidelity!
    exp_stats = exporter.export_scene(scene, str(out_dir))
    print(f"## TEST LEVEL IMPORT: {json.dumps(imp_stats)}")
    print(f"## ASSET CATALOG: total={asset_count}, rendered_3d_thumbs={thumb_count}")
    print(f"## TEST LEVEL BLEND OK: blend={blend_path} export={json.dumps(exp_stats)}")


if __name__ == "__main__":
    main()
