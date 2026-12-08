"""The terrain's look in Blender against the game's, on the terrain demo: where each painted layer
shows, drawn by the game (LOCO_GROUND_DEBUG=2+k) and by the add-on's material (ground_look, show=k),
from the same camera; and that neither repeats its pictures (hex tiling): seen from above on a flat
ground of one layer, how alike the ground is to itself a tile away. Run by
scripts/blender-checks.ps1 -Only look.

    blender -b --factory-startup --python ground_look_game.py -- <loco_lab.exe> <run dir> <work dir>
"""

import json
import math
import os
import shutil
import subprocess
import sys
import traceback
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))

import loco_map_editor  # noqa: E402

FAILS = []
# Game cameras (eye, target): from above over all four painted layers, and along the slope.
VIEWS = {"above": (3, 22, 8, 3, 0, -5), "slope": (5, 4.5, 7, -1, 0.3, -1)}
W, H = 800, 450


def check(name, ok, detail=""):
    print(f"## {'  ok' if ok else 'FAIL'} {name} {detail}", flush=True)
    if not ok:
        FAILS.append(name)


def read_png(path: Path) -> np.ndarray:
    """H x W x 4, rows from the bottom (as Blender keeps pictures), brought to W x H."""
    img = bpy.data.images.load(str(path), check_existing=False)
    w, h = img.size
    px = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(px)
    bpy.data.images.remove(img)
    px = px.reshape(h, w, 4)
    rows = (np.arange(H) * h // H).clip(0, h - 1)
    cols = (np.arange(W) * w // W).clip(0, w - 1)
    return px[rows][:, cols]


def map_copy(work: Path) -> Path:
    """The demo map without its foliage (it hides the ground) and its .blend."""
    dst = work / "map"
    if dst.exists():
        shutil.rmtree(dst)
    src = ROOT / "assets" / "maps" / "terrain_demo"
    shutil.copytree(src, dst, ignore=shutil.ignore_patterns("*.blend", "*.blend1", "exported_map"))
    scene = json.loads((dst / "scene.json").read_text(encoding="utf-8"))
    scene["foliage"], scene["plants"] = [], []
    (dst / "scene.json").write_text(json.dumps(scene, indent=1), encoding="utf-8")
    return dst / "scene.json"


def flat_copy(work: Path, role: str) -> Path:
    """The demo map made flat, all of one layer (3 m tiles): what repeats shows on it alone."""
    dst = work / f"flat_{role.split('.')[-1]}"
    if dst.exists():
        shutil.rmtree(dst)
    src = map_copy(work).parent
    shutil.copytree(src, dst)
    scene = json.loads((dst / "scene.json").read_text(encoding="utf-8"))
    t = scene["terrain"][0]
    n = t["columns"] * t["rows"]
    np.zeros(n, dtype=np.float32).tofile(dst / t["heights"])
    w = np.zeros((n, 8), dtype=np.uint8)
    w[:, 0] = 255
    w.tofile(dst / t["weights"])
    t["range"], t["layers"] = [0.0, 0.0], [{"role": role, "tile": 3.0}]
    scene["instances"], scene["boxes"] = [], []
    (dst / "scene.json").write_text(json.dumps(scene, indent=1), encoding="utf-8")
    return dst / "scene.json"


def repeat_peak(px: np.ndarray, height: float, tile: float = 3.0) -> float:
    """How alike the ground is to itself one or two tiles away along the tiles' axes and
    diagonals (normalised autocorrelation of its brightness, less a blur half a tile wide):
    0.2 and more for a picture tiled plainly, about 0 for one that does not repeat."""
    lum = px[..., :3].mean(-1)
    h, w = lum.shape
    side = min(h, w) - 10
    c = lum[(h - side) // 2:(h + side) // 2, (w - side) // 2:(w + side) // 2]
    ppm = h / (2.0 * height * math.tan(math.radians(25.0)))
    k = max(int(ppm * tile * 0.5), 2)
    pad = np.pad(c, k, mode="reflect").cumsum(0).cumsum(1)
    pad = np.pad(pad, ((1, 0), (1, 0)))
    n = 2 * k + 1
    blur = (pad[n:, n:] - pad[:-n, n:] - pad[n:, :-n] + pad[:-n, :-n])[:side, :side] / (n * n)
    x = c - blur
    x -= x.mean()
    f = np.fft.fft2(x, s=(2 * side, 2 * side))
    acf = np.fft.ifft2(f * np.conj(f)).real
    acf /= max(acf[0, 0], 1e-9)
    p = ppm * tile
    best = -1.0
    for i, j in ((1, 0), (0, 1), (1, 1), (1, -1), (2, 0), (0, 2)):
        for ox in range(-2, 3):
            for oy in range(-2, 3):
                best = max(best, float(acf[int(round(j * p)) + oy, int(round(i * p)) + ox]))
    return best


def game_mask(exe: str, run: str, scene: Path, look, k: int, out: Path):
    """The game's picture: where layer k shows (k >= 1), or the ground as drawn (k = -1)."""
    out.mkdir(parents=True, exist_ok=True)
    for f in out.glob("*.png"):
        f.unlink()
    env = os.environ.copy()
    for key in ("LOCO_LEVEL", "LOCO_DEMO", "LOCO_RECORD", "LOCO_AUDIO", "LOCO_CAPTURE_EVERY"):
        env.pop(key, None)
    env.update(LOCO_SCENE=str(scene), LOCO_CAMERA="look:" + ",".join(str(v) for v in look), LOCO_COVER="0", LOCO_UI="0",
               LOCO_HUD="0", LOCO_GROUND_DEBUG=str(k + 2) if k >= 0 else "0", LOCO_CAPTURE=str(out) + os.sep, LOCO_CAPTURE_TIMES="5",
               LOCO_CAPTURE_SCALE="1", LOCO_QUIT_AT="6")
    subprocess.run([exe], cwd=run, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=180)
    shot = out / "shot_00.png"
    return read_png(shot) if shot.is_file() else None


def stage(look):
    """Camera (the game's: 50 degrees high), a sun, the sky left out (transparent)."""
    sc = bpy.context.scene
    to_b = lambda x, y, z: Vector((x, -z, y))  # game (x, y, z) is Blender (x, -z, y)
    eye, tgt = to_b(*look[:3]), to_b(*look[3:])
    cam = sc.camera
    if cam is None:
        cam = bpy.data.objects.new("look_cam", bpy.data.cameras.new("look_cam"))
        sc.collection.objects.link(cam)
        sc.camera = cam
        sun = bpy.data.objects.new("look_sun", bpy.data.lights.new("look_sun", "SUN"))
        sun.data.energy = 4.0
        sun.rotation_euler = (0.6, 0.2, 0.4)
        sc.collection.objects.link(sun)
    cam.data.sensor_fit = "VERTICAL"
    cam.data.angle = 0.872665  # 50 degrees
    cam.data.clip_end = 500.0
    cam.location = eye
    cam.rotation_euler = (tgt - eye).to_track_quat("-Z", "Y").to_euler()
    sc.render.engine = "BLENDER_EEVEE_NEXT" if "BLENDER_EEVEE_NEXT" in {e.identifier for e in bpy.types.RenderSettings.bl_rna.properties["engine"].enum_items} else "BLENDER_EEVEE"
    sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = W, H, 100
    sc.render.film_transparent = True
    sc.render.image_settings.file_format = "PNG"
    sc.render.image_settings.color_mode = "RGBA"
    sc.view_settings.view_transform = "Standard"


def blender_mask(terrain_obj, k: int, look, out: Path):
    from loco_map_editor import ground_look, terrain

    mat = terrain.refresh_preview(terrain_obj)
    if k >= 0:
        ground_look.build(mat, [(l.role, l.tile) for l in terrain_obj.loco.terrain_layers], terrain.ground_sets(), terrain.W_ATTRS, show=k)
    stage(look)
    bpy.context.scene.render.filepath = str(out)
    bpy.ops.render.render(write_still=True)
    return read_png(out)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    if len(argv) < 3:
        check("arguments: <loco_lab.exe> <run dir> <work dir>", False)
        sys.exit(1)
    exe, run, work = argv[0], argv[1], Path(argv[2])
    work.mkdir(parents=True, exist_ok=True)
    if not Path(exe).is_file():
        check("the game to draw the ground with", False, exe)
        sys.exit(1)
    loco_map_editor.register()
    from loco_map_editor import importer, terrain

    scene_path = map_copy(work)
    sc = bpy.context.scene
    importer.import_scene_json_to_blender(sc, str(scene_path), clear_scene=True)
    t = next((o for o in sc.objects if terrain.is_terrain(o)), None)
    layers = len(t.loco.terrain_layers) if t else 0
    check("the terrain demo read, with its painted layers", t is not None and layers >= 2, f"{layers} layers")
    if t is None:
        sys.exit(1)
    for o in sc.objects:
        if o is not t:
            o.hide_render = True
    seen = 0.0
    for view, look in VIEWS.items():
        for k in range(1, layers):
            a = game_mask(exe, run, scene_path, look, k, work / f"game_{view}_{k}")
            if a is None:
                check(f"{view}, layer {k}: the game drew it", False)
                continue
            b = blender_mask(t, k, look, work / f"blender_{view}_{k}.png")
            ground = b[..., 3] > 0.5
            ma = (a[..., :3].mean(-1) > 0.6) & ground
            mb = (b[..., :3].mean(-1) > 0.6) & ground
            cover = float(ma[ground].mean()) if ground.any() else 0.0
            seen = max(seen, cover)
            union = int((ma | mb).sum())
            iou = float((ma & mb).sum()) / union if union else 1.0
            agree = float((ma == mb)[ground].mean()) if ground.any() else 0.0
            detail = f"game {cover * 100:.2f}% of the ground, Blender {float(mb[ground].mean()) * 100:.2f}%, IoU {iou:.3f}, pixels alike {agree * 100:.2f}%"
            # (A layer a few pixels wide in view: its pixels, not its overlap, are what can be judged.
            # A grainy one, as fallen leaves, has most of its pixels on an edge: 0.93.)
            ok = agree >= 0.995 and (iou >= 0.93 if cover >= 0.005 else True)
            check(f"{view}, layer {k} ({t.loco.terrain_layers[k].role}): where it shows, as in the game", ok, detail)
    check("... the views see the painted layers (not all ground of the first)", seen >= 0.05, f"largest {seen * 100:.1f}%")
    # Repeats: flat ground of one layer, from 40 m straight above (the tiles 3 m: 0.2 and more
    # when tiled plainly, as before hex tiling).
    above = (0.0, 40.0, 0.0, 0.0, 0.0, 0.01)
    for role in ("ground.leafy_grass", "ground.mossy_rock"):
        flat = flat_copy(work, role)
        importer.import_scene_json_to_blender(sc, str(flat), clear_scene=True)
        ft = next((o for o in sc.objects if terrain.is_terrain(o)), None)
        for o in sc.objects:
            if o is not ft:
                o.hide_render = True
        g = game_mask(exe, run, flat, above, -1, work / f"game_flat_{role}")
        b = blender_mask(ft, -1, above, work / f"blender_flat_{role}.png") if ft else None
        if g is None or b is None:
            check(f"{role}: flat ground drawn by both", False)
            continue
        pg, pb = repeat_peak(g, 40.0), repeat_peak(b, 40.0)
        check(f"{role}: the game's ground does not repeat a tile away", pg < 0.05, f"alike {pg:.3f} (plain tiling 0.2 and more)")
        check(f"{role}: nor does Blender's", pb < 0.05, f"alike {pb:.3f}")
    print(f"## LOOK {'FAILED ' + str(len(FAILS)) if FAILS else 'OK'}", flush=True)
    sys.exit(1 if FAILS else 0)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception:
        traceback.print_exc()
        print("## LOOK FAILED (exception)", flush=True)
        sys.exit(1)
