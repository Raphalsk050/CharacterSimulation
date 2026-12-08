"""Brush tips for the terrain tools: what a dab lays inside its circle, besides the circle's falloff.

A terrain's weights and heights are one value every grid spacing (0.5 m), so a tip's pattern is
laid at that grid: what is finer than that the game's blend draws by each layer's own relief.

- ROUND     the circle alone (as before)
- CLOUD     soft clumps with a ragged edge (grass, moss, dust); anchored to the ground, so dabs of
            one stroke build the same clumps up instead of averaging them out
- PATCHES   separate blotches with sharp edges (mud, puddles, moss on rock); anchored as CLOUD
- SPATTER   drops of different sizes scattered in the circle, new ones each dab (leaves, gravel)
- STREAKS   long marks along the stroke (tyre tracks, run-off, scree)
- GRAIN     a fine broken dusting, new each dab: it fills in as the brush is held (sand, ash)
- IMAGE     a greyscale picture from assets/brushes (white lays, black does not), turned by jitter

numpy only (no bpy), so the patterns can be checked headless; a picture comes in as an array
(terrain.brush_picture reads it).
"""

import math
from pathlib import Path

import numpy as np

TIPS = (
    ("ROUND", "Round", "The circle alone: full in the middle, fading to its edge"),
    ("CLOUD", "Cloud", "Soft clumps with a ragged edge: grass, moss, dust. The same clumps build up along a stroke"),
    ("PATCHES", "Patches", "Separate blotches with sharp edges: mud, puddles, moss on rock"),
    ("SPATTER", "Spatter", "Drops of different sizes scattered in the circle, new ones each dab: leaves, gravel"),
    ("STREAKS", "Streaks", "Long marks along the stroke: tyre tracks, run-off, scree"),
    ("GRAIN", "Grain", "A fine broken dusting that fills in as the brush is held: sand blown over, ash"),
    ("IMAGE", "Picture", "A greyscale picture from assets/brushes: white lays, black does not"),
)
KINDS = tuple(t[0] for t in TIPS)


def _hash(ix, iy, seed: int):
    """0..1 from integer cells (the engine's hash arithmetic)."""
    h = (ix.astype(np.int64) & 0xFFFFFFFF) * 374761393 + (iy.astype(np.int64) & 0xFFFFFFFF) * 668265263 + (seed * 2246822519)
    h &= 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    return ((h ^ (h >> 16)) & 0xFFFF).astype(np.float32) / 65535.0


def value_noise(x, y, seed: int):
    ix, iy = np.floor(x), np.floor(y)
    fx, fy = x - ix, y - iy
    ux, uy = fx * fx * (3.0 - 2.0 * fx), fy * fy * (3.0 - 2.0 * fy)
    ix, iy = ix.astype(np.int64), iy.astype(np.int64)
    a, b = _hash(ix, iy, seed), _hash(ix + 1, iy, seed)
    c, d = _hash(ix, iy + 1, seed), _hash(ix + 1, iy + 1, seed)
    return (a + (b - a) * ux + (c - a) * uy + (a - b - c + d) * ux * uy).astype(np.float32)


def fbm(x, y, seed: int, octaves: int = 4):
    """0..1, features about one unit across."""
    s, a, w = np.zeros_like(x, dtype=np.float32), 0.5, 0.0
    for o in range(octaves):
        f = 2.0 ** o
        s += a * value_noise(x * f + 0.37 * o, y * f + 0.61 * o, seed + 7 * o)
        w += a
        a *= 0.5
    return s / w


def _smooth(e0, e1, x):
    t = np.clip((x - e0) / max(e1 - e0, 1e-6), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _stretch(n):
    """fbm bunches round 0.5: spread it to about 0..1 (so the thresholds below mean coverage)."""
    return np.clip((n - 0.5) * 2.6 + 0.5, 0.0, 1.0)


def brush_pictures(root, group=None) -> list:
    """(name, path) of the PNG pictures in <project>/assets/brushes and its folders, the name being
    the path under it without ".png" ("grunge/brush007"). `group` keeps one folder ("" the loose ones)."""
    folder = Path(root) / "assets" / "brushes" if root else None
    if folder is None or not folder.is_dir():
        return []
    out = []
    for f in sorted(folder.rglob("*.png")):
        name = f.relative_to(folder).with_suffix("").as_posix()
        if group is None or brush_group(name) == group:
            out.append((name, f))
    return out


def brush_group(name: str) -> str:
    """The folder a picture's name sits in ("" for a loose one)."""
    return name.rsplit("/", 1)[0] if "/" in name else ""


def brush_groups(root) -> list:
    """The folders under assets/brushes holding pictures, loose ones first as ""."""
    return sorted({brush_group(n) for n, _ in brush_pictures(root)})


class Tip:
    """One stroke's tip. `dab()` before each dab draws that dab's random turn, size and drops;
    `mask(wx, wy, cx, cy, radius)` is then 0..1 at world points (m), to multiply the falloff by."""

    def __init__(self, kind="ROUND", size=1.5, jitter=0.5, density=0.5, seed=1, picture=None):
        self.kind = kind if kind in KINDS else "ROUND"
        self.size = max(float(size), 0.25)
        self.jitter = float(np.clip(jitter, 0.0, 1.0))
        self.density = float(np.clip(density, 0.0, 1.0))
        self.seed = int(seed) & 0x7FFFFFFF
        self.picture = picture
        self.rng = np.random.default_rng(self.seed)
        self.direction = 0.0  # radians, the stroke's way (STREAKS)
        self.angle, self.scale, self.drops = 0.0, 1.0, None

    def dab(self, radius: float):
        j = self.jitter
        self.angle = float(self.rng.uniform(-math.pi, math.pi)) * j
        self.scale = 1.0 + float(self.rng.uniform(-0.35, 0.35)) * j
        self.drops = None
        if self.kind == "SPATTER":
            # As many drops as cover about `density` of the circle where they fall at random (the
            # share a drop covers: 1 - exp(-n a / A)), each 0.3..1 x size across.
            r = max(radius, 1e-3)
            mean_r2 = (0.5 * self.size) ** 2 * (1.0 - 0.3 ** 3) / (3.0 * 0.7)
            n = int(np.clip(-math.log(1.0 - min(self.density, 0.95)) * r * r / mean_r2, 1, 600))
            d = r * np.sqrt(self.rng.random(n))
            a = self.rng.uniform(0.0, 2.0 * math.pi, n)
            rad = 0.5 * self.size * self.rng.uniform(0.3, 1.0, n) * (1.0 + (self.rng.random(n) - 0.5) * j)
            self.drops = (d * np.cos(a), d * np.sin(a), np.maximum(rad, 0.2))

    def mask(self, wx, wy, cx, cy, radius):
        k = self.kind
        if k == "ROUND":
            return np.ones_like(wx, dtype=np.float32)
        s = self.size * self.scale
        if k in ("CLOUD", "PATCHES"):
            # Anchored to the ground (a stroke's dabs build the same clumps up), turned per stroke.
            ca, sa = math.cos(self.seed * 0.618), math.sin(self.seed * 0.618)
            u, v = (ca * wx - sa * wy) / self.size, (sa * wx + ca * wy) / self.size
            n = _stretch(fbm(u, v, self.seed % 9973))
            cover = 1.0 - self.density
            if k == "CLOUD":
                return _smooth(cover - 0.35, cover + 0.35, n)
            return _smooth(cover - 0.04, cover + 0.04, n)
        if k == "STREAKS":
            a = self.direction + 0.25 * self.angle
            ca, sa = math.cos(a), math.sin(a)
            along, across = ca * wx + sa * wy, -sa * wx + ca * wy
            n = _stretch(fbm(along / (s * 5.0), across / (s * 0.6), self.seed % 9973, octaves=3))
            cover = 1.0 - self.density
            return _smooth(cover - 0.08, cover + 0.08, n)
        if k == "GRAIN":
            # New each dab: held, it fills in.
            g = self.rng.random(np.shape(wx)).astype(np.float32)
            return (g < self.density * 0.9 + 0.05).astype(np.float32) * self.rng.uniform(0.6, 1.0, np.shape(wx)).astype(np.float32)
        dx, dy = wx - cx, wy - cy
        if k == "SPATTER":
            if self.drops is None:
                self.dab(radius)
            px, py, pr = self.drops
            out = np.zeros_like(wx, dtype=np.float32)
            for x0, y0, r0 in zip(px, py, pr):
                d = np.sqrt((dx - x0) ** 2 + (dy - y0) ** 2) / r0
                out = np.maximum(out, np.clip((1.1 - d) / 0.25, 0.0, 1.0))
            return out
        if k == "IMAGE":
            pic = self.picture
            if pic is None or pic.size == 0:
                return np.ones_like(wx, dtype=np.float32)
            ca, sa = math.cos(-self.angle), math.sin(-self.angle)
            r = max(radius * self.scale, 1e-3)
            u = (ca * dx - sa * dy) / r * 0.5 + 0.5
            v = 0.5 - (sa * dx + ca * dy) / r * 0.5  # (the picture's top row away from the viewer: +y)
            h, w = pic.shape
            fx, fy = u * (w - 1), v * (h - 1)
            inside = (u >= 0.0) & (u <= 1.0) & (v >= 0.0) & (v <= 1.0)
            x0 = np.clip(np.floor(fx).astype(np.int64), 0, w - 1)
            y0 = np.clip(np.floor(fy).astype(np.int64), 0, h - 1)
            x1, y1 = np.minimum(x0 + 1, w - 1), np.minimum(y0 + 1, h - 1)
            tx, ty = np.clip(fx - x0, 0.0, 1.0), np.clip(fy - y0, 0.0, 1.0)
            top = pic[y0, x0] * (1 - tx) + pic[y0, x1] * tx
            bot = pic[y1, x0] * (1 - tx) + pic[y1, x1] * tx
            return np.where(inside, top * (1 - ty) + bot * ty, 0.0).astype(np.float32)
        return np.ones_like(wx, dtype=np.float32)
