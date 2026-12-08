"""Turn the downloaded brush packs into the pictures the Blender terrain tools read.

Usage: python -I scripts/brushes.py [packs folder] [project folder]
       (defaults: C:/dev/_assets/brushes and this project)

Each picture lands in assets/brushes/<group>/ as a square greyscale PNG, white where the brush
lays (git-ignored: other people's files). Groups and their packs, as downloaded 2026-12-07:

- pinceladas  "~100 grunge brushstrokes and splatters set", Dino0040, CC0
              https://opengameart.org/content/100-grunge-brushstrokes-and-splatters-set
              grunge_brushes.zip -> grunge_dino0040/x/grunge_brushes/increased_opacity
              (white with alpha: the alpha is the mask; padded to a square, at most 512 px)
- manchas     "Abstract Noise Pack", Screaming Brain Studios, CC0
              https://opengameart.org/content/abstract-noise-pack
              sbs_-_abstract_noise_pack_-_512x512.zip -> noise_screaming_brain/x/512x512 (grey)
- relevos     "Terrain-Stamps", Roland09, MIT (LICENSE.md copied beside them)
              https://github.com/Roland09/Terrain-Stamps  Assets/Terrain Stamps/*.png
              -> terrain_stamps_roland09 (16-bit heightmaps 2048 px, kept 16-bit at 1024 px)
"""

import re
import shutil
import sys
from pathlib import Path

import numpy as np
from PIL import Image

PACKS = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("C:/dev/_assets/brushes")
PROJECT = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).resolve().parents[1]
OUT = PROJECT / "assets" / "brushes"


def square(a: np.ndarray) -> np.ndarray:
    """Pad with black to a square, the picture in the middle (the tip maps the picture's square
    onto the brush's circle, so a long one would be squashed)."""
    h, w = a.shape
    n = max(h, w)
    out = np.zeros((n, n), dtype=a.dtype)
    out[(n - h) // 2:(n - h) // 2 + h, (n - w) // 2:(n - w) // 2 + w] = a
    return out


def resized(a: np.ndarray, size: int) -> np.ndarray:
    """0..1 floats to size x size (area average when shrinking)."""
    if a.shape[0] == size:
        return a
    return np.asarray(Image.fromarray(a.astype(np.float32)).resize((size, size), Image.Resampling.BOX if a.shape[0] > size else Image.Resampling.BICUBIC))


def save8(a: np.ndarray, path: Path):
    Image.fromarray((np.clip(a, 0.0, 1.0) * 255.0 + 0.5).astype(np.uint8)).save(path, optimize=True)


def save16(a: np.ndarray, path: Path):
    Image.fromarray((np.clip(a, 0.0, 1.0) * 65535.0 + 0.5).astype(np.uint16)).save(path)


def strokes(src: Path, dst: Path) -> int:
    n = 0
    for f in sorted(src.glob("brush*.png")):
        im = Image.open(f).convert("RGBA")
        a = np.asarray(im).astype(np.float32) / 255.0
        mask = square(a[..., 3] * a[..., :3].mean(-1))
        save8(resized(mask, min(512, mask.shape[0])), dst / f"{f.stem}.png")
        n += 1
    return n


def noise(src: Path, dst: Path) -> int:
    n = 0
    for f in sorted(src.glob("Abstract_Noise_*.png")):
        a = np.asarray(Image.open(f).convert("L")).astype(np.float32) / 255.0
        num = re.search(r"_(\d+)-", f.name)
        save8(square(a), dst / f"mancha_{num.group(1) if num else f.stem}.png")
        n += 1
    return n


def stamps(src: Path, dst: Path) -> int:
    n = 0
    for f in sorted(src.glob("Stamp *.png")):
        a = np.asarray(Image.open(f)).astype(np.float32)
        a = square(a / max(float(a.max()), 1.0))
        name = re.sub(r"[^a-z0-9]+", "_", f.stem.lower()).strip("_")
        save16(resized(a, min(1024, a.shape[0])), dst / f"{name}.png")
        n += 1
    lic = src / "LICENSE.md"
    if lic.is_file():
        shutil.copyfile(lic, dst / "LICENSE.md")
    return n


def main():
    jobs = (
        ("pinceladas", PACKS / "grunge_dino0040" / "x" / "grunge_brushes" / "increased_opacity", strokes),
        ("manchas", PACKS / "noise_screaming_brain" / "x" / "512x512", noise),
        ("relevos", PACKS / "terrain_stamps_roland09", stamps),
    )
    for group, src, make in jobs:
        if not src.is_dir():
            print(f"## brushes: {group}: {src} not found, skipped")
            continue
        dst = OUT / group
        dst.mkdir(parents=True, exist_ok=True)
        print(f"## brushes: {group}: {make(src, dst)} pictures")


if __name__ == "__main__":
    main()
