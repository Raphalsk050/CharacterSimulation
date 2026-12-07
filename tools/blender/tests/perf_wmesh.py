"""Times .wmesh export and import on the heaviest real models (cars, character), headless.

Usage: blender -b --factory-startup --python tools/blender/tests/perf_wmesh.py -- <work_dir>
Prints "## perf <what>: <seconds> s (<triangles> tris)" and checks that export -> import keeps the
triangle count and the bounds (a mismatch prints FAIL and exits 1).
"""

import sys
import time
from pathlib import Path

import bpy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import loco_map_editor  # noqa: E402


def main():
    work = Path(sys.argv[sys.argv.index("--") + 1]).resolve()
    work.mkdir(parents=True, exist_ok=True)
    loco_map_editor.register()
    from loco_map_editor import assets_browser, real_models, wmesh

    root = assets_browser.find_project_root(bpy.context.scene)
    fails = 0
    t0 = time.perf_counter()
    me, _ = real_models.load_car_mesh(root, "suv_large")
    t_load = time.perf_counter() - t0
    if me is None:
        print("## perf: no car mesh (assets/vehicles missing); nothing measured")
        return
    print(f"## perf load car.bin suv_large: {t_load:.3f} s ({len(me.polygons)} tris)", flush=True)
    obj = bpy.data.objects.new("PerfCar", me)
    bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.update()
    out = work / "meshes" / "perf_car_hd.wmesh"
    t0 = time.perf_counter()
    lo, hi, tris = wmesh.export_object_wmesh(obj, out, export_textures=False)
    t_exp = time.perf_counter() - t0
    print(f"## perf export wmesh: {t_exp:.3f} s ({tris} tris)", flush=True)
    t0 = time.perf_counter()
    back = wmesh.import_wmesh_object(out, name="PerfBack")
    t_imp = time.perf_counter() - t0
    n_back = len(back.data.polygons)
    print(f"## perf import wmesh: {t_imp:.3f} s ({n_back} tris)", flush=True)
    if n_back != tris:
        print(f"## FAIL import kept {n_back} of {tris} triangles", flush=True)
        fails += 1
    bpy.context.view_layer.update()
    lo2, hi2, tris2 = wmesh.export_object_wmesh(back, work / "meshes" / "perf_back_hd.wmesh", export_textures=False)
    if tris2 != tris or max(abs(a - b) for a, b in zip(lo + hi, lo2 + hi2)) > 1e-4:
        print(f"## FAIL re-export differs: {tris2} tris, bounds {lo2} {hi2} vs {lo} {hi}", flush=True)
        fails += 1
    t0 = time.perf_counter()
    sig = wmesh.mesh_signature(me)
    print(f"## perf mesh signature: {time.perf_counter() - t0:.3f} s", flush=True)
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
