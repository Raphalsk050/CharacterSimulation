"""Weapon gallery helpers: framing numbers for each capture, and one contact sheet per model.

    python scripts/weapon_sheet.py <capture dir> [background dir]

With the same gallery captured with LOCO_GALLERY_EMPTY=1 as the background, it prints for every
floating view how much of the picture the weapon covers and its box (pixels that differ from the
background), so the framing can be checked without looking at the images. The sheets put side,
three-quarters and held next to each other, as a compressed JPEG in <capture dir>/sheets.
"""
import sys
from pathlib import Path

import numpy as np
from PIL import Image


def coverage(img, background):
    a = np.asarray(img.convert("RGB"), dtype=np.float32)
    b = np.asarray(background.convert("RGB"), dtype=np.float32)
    far = np.abs(a - b).sum(axis=2) > 45.0
    if not far.any():
        return 0.0, None
    ys, xs = np.nonzero(far)
    h, w = far.shape
    box = (xs.min() / w, ys.min() / h, xs.max() / w, ys.max() / h)
    return far.mean(), box


def main():
    src = Path(sys.argv[1])
    bg = Path(sys.argv[2]) if len(sys.argv) > 2 else None
    out = src / "sheets"
    out.mkdir(parents=True, exist_ok=True)
    groups = {}
    for p in sorted(src.glob("*.png")):
        stem = p.stem
        key, view = stem.rsplit("_", 1)
        groups.setdefault(key, {})[view] = p
    for key, views in groups.items():
        tiles = []
        for view in ("side", "front34", "held"):
            if view not in views:
                continue
            img = Image.open(views[view]).convert("RGB")
            if view != "held" and bg and (bg / views[view].name).exists():
                frac, box = coverage(img, Image.open(bg / views[view].name))
                if box:
                    print(f"{key:20s} {view:8s} covers {frac*100:5.1f}%  box x {box[0]:.2f}-{box[2]:.2f} y {box[1]:.2f}-{box[3]:.2f}")
                else:
                    print(f"{key:20s} {view:8s} EMPTY")
            w = 900
            tiles.append(img.resize((w, int(img.height * w / img.width)), Image.LANCZOS))
        if not tiles:
            continue
        sheet = Image.new("RGB", (sum(t.width for t in tiles) + 8 * (len(tiles) - 1), max(t.height for t in tiles)), (20, 20, 22))
        x = 0
        for t in tiles:
            sheet.paste(t, (x, 0))
            x += t.width + 8
        sheet.save(out / f"{key}.jpg", quality=88)
    print(f"sheets -> {out}")


if __name__ == "__main__":
    main()
