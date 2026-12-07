"""Headless CLI runner for the LocoLab Blender REX map exporter.

Usage:
    blender -b map.blend --python tools/blender/export_scene_cli.py -- <out_dir>
"""

import json
import sys
from pathlib import Path

import bpy

TOOLS_BLENDER = Path(__file__).resolve().parent
if str(TOOLS_BLENDER) not in sys.path:
    sys.path.insert(0, str(TOOLS_BLENDER))

import loco_map_editor
from loco_map_editor import exporter


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    if not args:
        print("## usage: blender -b map.blend --python tools/blender/export_scene_cli.py -- <out_dir>", flush=True)
        sys.exit(2)

    if not hasattr(bpy.types.Scene, "loco"):
        loco_map_editor.register()

    out_dir = args[0]
    res = exporter.export_scene(bpy.context.scene, out_dir)
    print(f"## REX EXPORT OK: {json.dumps(res)}", flush=True)


if __name__ == "__main__":
    main()
