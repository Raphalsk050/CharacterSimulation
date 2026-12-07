"""Make ground kits from the user's texture pack: one folder per material, maps named as the game
finds them (world/Nature.h: *_diff_*, *_disp_*, *_nor_gl_*, *_arm_*), checked and set right.

Usage: python -I scripts/ground_kits.py [pack folder] [nature root] [project folder]
       (defaults: assets/source/texturas_png, nature.json's root, this project)

The pack (assets/source/texturas_png, textures_metadata.json) has, per material, an albedo, a
height, a normal and sometimes a specular map. A kit is made from every square material with all
three, in the ground folders (terreno/*, asfalto, calcada, pocas). For each:

- normal: which way its green points is measured against the height's slopes (a normal made from
  the height leans the way the ground falls); DirectX ones (green down) are flipped to GL. If even
  the red disagrees, the height is a depth (white low) and is turned over.
- ARM: no such map in the pack, so it is made: R the hollows' shade from the height, G roughness
  (the kind's own: wet mud and puddles shine, sand and dirt do not; the specular map, where there
  is one, makes its bright parts smoother), B metal 0.
- a map blown up from a smaller picture by repeating pixels (many heights are, 8 x: stairs in the
  relief and in the layer edges it draws) is taken back to its size and enlarged smoothly.
- a material whose edges do not meet is made to tile (tile_both_ways); one with a straight line
  right across inside (two pictures side by side) is kept but never chosen.
- measured and kept in the manifest: the step at the wrap and the biggest one inside against the
  picture's own big steps (1 or under: no seam), how blotchy it is far off (the spread of its
  colour over eighths of it: big blotches show a repeat even hex tiled).

Kits land in <nature root>/textures/kits/<kind>/<material>/ with kits/manifest.json. The best
of each kind (tiles, least blotchy, larger) becomes nature.json role ground.kit.<kind>.
"""

import json
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image

PROJECT = Path(sys.argv[3]) if len(sys.argv) > 3 else Path(__file__).resolve().parents[1]
PACK = Path(sys.argv[1]) if len(sys.argv) > 1 else PROJECT / "assets" / "source" / "texturas_png"
NATURE_JSON = PROJECT / "assets" / "nature.json"

# Folders of the pack that hold ground, and each material kind (its id without the number): the
# kit's kind name, its roughness, and what it is.
FOLDERS = ("terreno/", "asfalto_e_estradas/asfalto", "asfalto_e_estradas/calcada_e_pavimento", "agua/pocas")
KINDS = {
    "terrain_grass": ("grass", 0.88),
    "terrain_forest_floor": ("forest_floor", 0.86),
    "terrain_moss": ("moss", 0.80),
    "terrain_mud": ("mud", 0.50),
    "terrain_dirt": ("dirt", 0.90),
    "terrain_dirt_road": ("dirt_road", 0.90),
    "terrain_ground": ("soil_mixed", 0.88),
    "terrain_sand": ("sand", 0.92),
    "terrain_desert_sand": ("desert_sand", 0.93),
    "terrain_beach_sand": ("beach_sand", 0.85),
    "terrain_gravel": ("gravel", 0.82),
    "terrain_rubble": ("rubble", 0.84),
    "terrain_snow": ("snow", 0.62),
    "terrain_rock": ("rock", 0.80),
    "terrain_cliff_rock": ("cliff_rock", 0.82),
    "terrain_river_rock": ("river_rock", 0.65),
    "terrain_boulder": ("boulder", 0.80),
    "asphalt_road": ("asphalt_road", 0.86),
    "sidewalk_pavement": ("sidewalk", 0.84),
    "water_puddle": ("puddle", 0.15),
}
MAX_SIZE = 1024  # the game makes every ground map 1024 at most


def kind_of(material: str):
    return KINDS.get(material.rsplit("_", 1)[0])


def load(path: Path, mode: str, size: int) -> np.ndarray:
    """0..1 floats; 16-bit greys kept fine."""
    im = Image.open(path)
    if mode == "L" and im.mode in ("I;16", "I;16B", "I"):
        a = np.asarray(im).astype(np.float32) / 65535.0
    else:
        a = np.asarray(im.convert(mode)).astype(np.float32) / 255.0
    if a.shape[0] != size:
        a = np.asarray(Image.fromarray(a.astype(np.float32)).resize((size, size), Image.Resampling.BOX)) if a.ndim == 2 else \
            np.stack([np.asarray(Image.fromarray(np.ascontiguousarray(a[..., c], dtype=np.float32)).resize((size, size), Image.Resampling.BOX)) for c in range(a.shape[2])], -1)
    return a


def blur(a: np.ndarray, r: int) -> np.ndarray:
    """Box blur, wrapping round (the maps tile)."""
    out = a.copy()
    for axis in (0, 1):
        c = np.cumsum(np.concatenate([out.take(range(-r - 1, 0), axis=axis), out, out.take(range(0, r), axis=axis)], axis=axis), axis=axis)
        n = out.shape[axis]
        out = (c.take(range(2 * r + 1, 2 * r + 1 + n), axis=axis) - c.take(range(0, n), axis=axis)) / (2 * r + 1)
    return out


def corr(a: np.ndarray, b: np.ndarray) -> float:
    a, b = a - a.mean(), b - b.mean()
    d = float(np.sqrt((a * a).sum() * (b * b).sum()))
    return float((a * b).sum() / d) if d > 0 else 0.0


def steps(x: np.ndarray, axis: int) -> np.ndarray:
    """How much each row (axis 0) or column (axis 1) differs from the next, on average along it;
    the last one is the wrap, from the far edge back to the first."""
    return np.abs(np.roll(x, -1, axis=axis) - x).mean(axis=1 - axis)


def block_size(x: np.ndarray) -> int:
    """A picture blown up from a smaller one by repeating its pixels: how many times (1: not)."""
    for p in (16, 8, 4, 2):
        if x.shape[0] % p:
            continue
        ok = True
        for axis in (0, 1):
            st = steps(x, axis)[:-1]
            at = st[p - 1::p]
            others = np.delete(st, np.arange(p - 1, st.size, p))
            ok = ok and at.mean() > 4.0 * max(others.mean(), 1e-7)
        if ok:
            return p
    return 1


def unblock(x: np.ndarray) -> np.ndarray:
    """Back to the small picture it was blown up from, then up again smoothly (no stairs)."""
    p = block_size(x if x.ndim == 2 else x.mean(-1))
    if p == 1:
        return x
    n = x.shape[0]
    chans = [x] if x.ndim == 2 else [x[..., c] for c in range(x.shape[2])]
    out = []
    for c in chans:
        small = c.reshape(n // p, p, n // p, p).mean(axis=(1, 3)).astype(np.float32)
        out.append(np.asarray(Image.fromarray(small).resize((n, n), Image.Resampling.BICUBIC)))
    return out[0] if x.ndim == 2 else np.stack(out, -1)


def seam(x: np.ndarray) -> float:
    """The step from the far edge back to the first (rows and columns, the worse) against the
    picture's own big steps (the 90th of a hundred): 1 or under, it tiles; more, a seam shows."""
    worst = 0.0
    for axis in (0, 1):
        st = steps(x, axis)
        worst = max(worst, float(st[-1] / max(np.percentile(st[:-1], 90), 1e-7)))
    return worst


def inner_seam(x: np.ndarray) -> float:
    """A straight line right across the picture (two pictures put side by side): the biggest
    step between rows or columns inside it against the 90th of a hundred."""
    worst = 0.0
    for axis in (0, 1):
        st = steps(x, axis)[:-1]
        worst = max(worst, float(st.max() / max(np.percentile(st, 90), 1e-7)))
    return worst


def blotch(lum: np.ndarray) -> float:
    """How much the colour of each eighth differs from the others (0 even)."""
    n = lum.shape[0] // 8
    cells = lum[: n * 8, : n * 8].reshape(8, n, 8, n).mean(axis=(1, 3))
    return float(cells.std() / max(lum.mean(), 1e-6))


def tile_both_ways(maps, cut_at):
    """Make pictures that do not tile, tile: across, each is faded into a copy of itself moved so
    that its edges meet where the picture is smoothest (cut_at, between 0.3 and 0.7 of the way;
    the copy's own seam then falls in the middle part, where the original is kept), near its left
    and right edges; then the same up and down. The fade keeps the contrast (each mix divided by
    the length of its weights), so the faded bands are not flatter than the rest. Every map of a
    kit gets the same fade, so they still match."""
    n = maps[0].shape[0]
    d = np.minimum(np.arange(n), n - 1 - np.arange(n)) / float(n)  # 0 at an edge, 0.5 in the middle
    t = np.clip((d - 0.05) / 0.20, 0.0, 1.0)
    w_orig = t * t * (3.0 - 2.0 * t)  # the original from a quarter in, the moved copy at the edges
    w_move = 1.0 - w_orig
    norm = np.sqrt(w_orig ** 2 + w_move ** 2)
    out = []
    for m in maps:
        for axis in (1, 0):
            shape = [1, 1, 1]
            shape[axis] = n
            wo, wm, nn = (v.reshape(shape) for v in (w_orig, w_move, norm))
            mean = m.mean(axis=(0, 1), keepdims=True)
            moved = np.roll(m, n - cut_at[axis], axis=axis)  # its first row/column: the cut's
            m = mean + (wo * (m - mean) + wm * (moved - mean)) / nn
        out.append(m.astype(np.float32))
    return out


def cut_place(x: np.ndarray, axis: int) -> int:
    """Where between 0.3 and 0.7 of the way the picture changes least from one row (column) to the
    next: there the moved copy's edges meet."""
    st = steps(x, axis)[:-1]
    n = x.shape[axis]
    lo, hi = int(0.3 * n), int(0.7 * n)
    return lo + int(np.argmin(st[lo - 1:hi - 1])) + 0  # cut between rows c-1 and c


def make(job):
    material, kind, rough, files, out = job
    a = Image.open(files["albedo"])
    size = min(a.size[0], MAX_SIZE)
    blocks = {}
    maps = {}
    for role, mode in (("albedo", "RGB"), ("height", "L"), ("normal", "RGB"), ("specular", "L")):
        if role in files:
            x = load(files[role], mode, size)
            blocks[role] = block_size(x if x.ndim == 2 else x.mean(-1))
            maps[role] = unblock(x)
    albedo, height, normal = maps["albedo"], maps["height"], maps["normal"] * 2.0 - 1.0
    normal /= np.maximum(np.linalg.norm(normal, axis=-1, keepdims=True), 1e-6)
    # The height's slopes, softened as a normal map's are, against the normal's red and green.
    hs = blur(height, 1)
    gx = (np.roll(hs, -1, 1) - np.roll(hs, 1, 1)) * 0.5   # rising to the right
    gy = (np.roll(hs, 1, 0) - np.roll(hs, -1, 0)) * 0.5   # rising upwards (row 0 is the top)
    cr, cg = corr(normal[..., 0], -gx), corr(normal[..., 1], -gy)
    turned = cr < 0.0
    if turned:  # a depth: white is low
        height, cr, cg = 1.0 - height, -cr, -cg
    flip = cg < 0.0
    if flip:  # DirectX: green down
        normal[..., 1] *= -1.0
        cg = -cg
    spec = maps.get("specular")
    lum = albedo @ np.array([0.2126, 0.7152, 0.0722], np.float32)
    seam_was = max(seam(lum), seam(height))
    inner = max(inner_seam(lum), inner_seam(height))
    if seam_was > 1.5:
        guide = lum / max(float(lum.std()), 1e-6) + height / max(float(height.std()), 1e-6)
        cut = (cut_place(guide, 0), cut_place(guide, 1))
        maps = [albedo, height[..., None], normal] + ([spec[..., None]] if spec is not None else [])
        maps = tile_both_ways(maps, cut)
        albedo, height, normal = maps[0], maps[1][..., 0], maps[2]
        normal /= np.maximum(np.linalg.norm(normal, axis=-1, keepdims=True), 1e-6)
        if spec is not None:
            spec = maps[3][..., 0]
        lum = albedo @ np.array([0.2126, 0.7152, 0.0722], np.float32)
    # ARM. R: the hollows' shade (lower than the ground round them).
    span = max(float(height.max() - height.min()), 1e-3)
    hollow = np.clip((blur(height, max(2, size // 64)) - height) / span, 0.0, None)
    ao = np.clip(1.0 - 2.5 * hollow, 0.5, 1.0)
    # G: the kind's roughness; a specular map's bright parts smoother, a little drier on bumps.
    g = np.full_like(height, rough)
    if spec is not None:
        g -= 0.35 * (spec - float(spec.mean())) / max(float(spec.std()) * 3.0, 1e-3)
    g += 0.06 * (height - float(height.mean())) / span
    arm = np.stack([ao, np.clip(g, 0.04, 1.0), np.zeros_like(ao)], -1)
    tag = "1k" if size >= 1024 else str(size)
    out.mkdir(parents=True, exist_ok=True)

    def save(arr, name, mode):
        if mode == "L16":
            Image.fromarray((np.clip(arr, 0, 1) * 65535 + 0.5).astype(np.uint16)).save(out / name)
        else:
            Image.fromarray((np.clip(arr, 0, 1) * 255 + 0.5).astype(np.uint8)).save(out / name)

    save(albedo, f"{material}_diff_{tag}.png", "RGB")
    save(height, f"{material}_disp_{tag}.png", "L16")
    save(normal * 0.5 + 0.5, f"{material}_nor_gl_{tag}.png", "RGB")
    save(arm, f"{material}_arm_{tag}.png", "RGB")
    return {
        "material": material, "kind": kind, "size": size, "folder": str(out),
        "source": {k: str(v.relative_to(PACK)).replace("\\", "/") for k, v in files.items()},
        "normal_was": "directx" if flip else "gl", "height_turned_over": turned,
        "normal_agrees": round(min(cr, cg), 3),
        "blown_up": {k: v for k, v in blocks.items() if v > 1}, "inner_seam": round(inner, 2),
        "tiles_as_given": round(seam_was, 2), "made_to_tile": seam_was > 1.5,
        "tiles": round(max(seam(lum), seam(height)), 2), "blotch": round(blotch(lum), 3),
    }


def main():
    meta = json.loads((PACK / "textures_metadata.json").read_text(encoding="utf-8"))
    nature = json.loads(NATURE_JSON.read_text(encoding="utf-8"))
    root = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(nature["root"])
    kits = root / "textures" / "kits"
    sets = defaultdict(dict)
    for e in meta["textures"]:
        sub = f"{e['Category']}/{e['SubFolder']}"
        if any(sub.startswith(f) for f in FOLDERS):
            sets[e["MaterialId"]][e["MapRole"]] = e
    jobs, left = [], defaultdict(list)
    for material, maps in sorted(sets.items()):
        k = kind_of(material)
        if k is None:
            left["no kind"].append(material)
            continue
        if not {"albedo", "height", "normal"} <= set(maps):
            left["no " + "/".join(sorted({"albedo", "height", "normal"} - set(maps)))].append(material)
            continue
        if maps["albedo"]["Width"] != maps["albedo"]["Height"]:
            left["not square"].append(material)
            continue
        files = {r: PACK / m["RelativePath"] for r, m in maps.items() if r in ("albedo", "height", "normal", "specular")}
        jobs.append((material, k[0], k[1], files, kits / k[0] / material))
    print(f"## ground kits: {len(jobs)} to make; left out: " + ", ".join(f"{len(v)} {k}" for k, v in left.items()), flush=True)
    with ProcessPoolExecutor(max_workers=6) as pool:
        made = list(pool.map(make, jobs, chunksize=4))
    # The best of each kind: tiles (edges under 1.5 x the inner steps), normal and height agree,
    # least blotchy, one that tiled as given before one made to, the larger picture.
    best = {}
    for m in made:
        ok = m["tiles"] < 1.5 and m["inner_seam"] < 3.0 and m["normal_agrees"] > 0.15
        score = m["blotch"] + (0.03 if m["made_to_tile"] else 0.0) - (0.02 if m["size"] >= 1024 else 0.0) + (10.0 if not ok else 0.0)
        m["usable"] = ok
        if m["kind"] not in best or score < best[m["kind"]][0]:
            best[m["kind"]] = (score, m)
    for kind, (_, m) in best.items():
        m["chosen"] = True
    manifest = {
        "about": "Ground kits made by scripts/ground_kits.py from the user's texture pack (assets/source/texturas_png). "
                 "tiles: opposite edges against inner neighbours (1 tiles); blotch: spread of the colour over eighths; "
                 "normal_agrees: the normal against the height's slopes (after setting it right).",
        "left_out": {k: v for k, v in left.items()},
        "kits": sorted(made, key=lambda m: (m["kind"], m["material"])),
    }
    kits.mkdir(parents=True, exist_ok=True)
    (kits / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    roles = {k: v for k, v in nature["roles"].items() if not k.startswith("ground.kit.")}
    order = [v[0] for v in KINDS.values()]
    for kind in sorted(best, key=order.index):
        m = best[kind][1]
        roles[f"ground.kit.{kind}"] = f"textures/kits/{kind}/{m['material']}"
    nature["roles"] = roles
    NATURE_JSON.write_text(json.dumps(nature, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    for kind in sorted(best, key=order.index):
        m = best[kind][1]
        n = sum(1 for x in made if x["kind"] == kind)
        u = sum(1 for x in made if x["kind"] == kind and x["usable"])
        g = sum(1 for x in made if x["kind"] == kind and not x["made_to_tile"])
        print(f"## {kind:13s} {n:3d} kits ({g:3d} tiled as given), {u:3d} usable -> {m['material']:28s} tiles {m['tiles_as_given']:.2f}->{m['tiles']:.2f} blotch {m['blotch']:.3f} "
              f"normal {m['normal_was']}{' height turned over' if m['height_turned_over'] else ''} agrees {m['normal_agrees']:.2f}", flush=True)
    flips = sum(1 for m in made if m["normal_was"] == "directx")
    turned = sum(1 for m in made if m["height_turned_over"])
    blown = sum(1 for m in made if m["blown_up"])
    lined = sum(1 for m in made if m["inner_seam"] >= 3.0)
    print(f"## ground kits: {blown} had a map blown up from a smaller one (smoothed), {lined} have a line across inside (not chosen)")
    tiled = sum(1 for m in made if m["made_to_tile"])
    worst = max(m["tiles"] for m in made)
    print(f"## ground kits: {len(made)} made in {kits}; {flips} normals were DirectX (flipped), {turned} heights were depths (turned over), "
          f"{tiled} made to tile (worst edge now {worst:.2f})")


if __name__ == "__main__":
    main()
