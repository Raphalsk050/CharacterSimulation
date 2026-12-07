"""Headless round-trip check of the map editor add-on.

For every scene.json given: import into Blender, export, save the .blend, open it again, export
again, and compare (source vs first export, first vs second export). Also checks that the add-on
registers, unregisters and reloads without errors.

Usage:
  blender -b --factory-startup --python-exit-code 3 --python tools/blender/tests/roundtrip.py -- <out_dir> <scene.json> [...]
Prints "## ROUNDTRIP <name>: ..." per file and "## ROUNDTRIP FAILED n" / "## ROUNDTRIP OK" at the end.
"""

import shutil
import sys
import time
import traceback
from pathlib import Path

import bpy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

import loco_map_editor  # noqa: E402
import scene_diff  # noqa: E402


def check_reload():
    """register -> unregister -> reload -> register must not raise."""
    loco_map_editor.register()
    loco_map_editor.unregister()
    from loco_map_editor import util

    util.reload_addon_modules()
    import loco_map_editor as again

    again.register()
    return again


def main():
    args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    out_root = Path(args[0]).resolve()
    files = [Path(a).resolve() for a in args[1:]]
    failed = 0
    try:
        mod = check_reload()
        print("## ROUNDTRIP reload: ok", flush=True)
    except Exception:
        traceback.print_exc()
        print("## ROUNDTRIP reload: FAILED", flush=True)
        sys.exit(3)

    from loco_map_editor import exporter, importer, util

    for src in files:
        name = src.parent.name if src.name == "scene.json" else src.stem
        work = out_root / name
        if work.exists():
            shutil.rmtree(work)
        (work / "a").mkdir(parents=True)
        (work / "b").mkdir(parents=True)
        try:
            util.clear_problems()
            t0 = time.time()
            stats = importer.import_scene_json_to_blender(bpy.context.scene, str(src), clear_scene=True)
            t1 = time.time()
            res_a = exporter.export_scene(bpy.context.scene, str(work / "a"))
            t2 = time.time()
            blend = work / f"{name}.blend"
            bpy.ops.wm.save_as_mainfile(filepath=str(blend))
            bpy.ops.wm.open_mainfile(filepath=str(blend))
            if not hasattr(bpy.types.Scene, "loco"):
                mod.register()
            t3 = time.time()
            res_b = exporter.export_scene(bpy.context.scene, str(work / "b"))
            t4 = time.time()
            d1 = scene_diff.compare_files(str(src), res_a["scene_file"])
            d2 = scene_diff.compare_files(res_a["scene_file"], res_b["scene_file"])
            problems = util.problem_lines()
            print(
                f"## ROUNDTRIP {name}: objects={len(bpy.context.scene.objects)} import={t1 - t0:.2f}s "
                f"export={t2 - t1:.2f}s reexport={t4 - t3:.2f}s diff_src_vs_export={len(d1)} "
                f"diff_export_vs_reopened={len(d2)} problems={len(problems)}",
                flush=True,
            )
            for ln in d1[:25]:
                print(f"##   src/export {ln}", flush=True)
            for ln in d2[:25]:
                print(f"##   export/reopen {ln}", flush=True)
            for ln in problems[:10]:
                print(f"##   problem: {ln}", flush=True)
            if d1 or d2:
                failed += 1
        except Exception:
            traceback.print_exc()
            print(f"## ROUNDTRIP {name}: EXCEPTION", flush=True)
            failed += 1

    print(f"## ROUNDTRIP {'FAILED ' + str(failed) if failed else 'OK'}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
