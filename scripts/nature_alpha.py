"""Writes the cut-out mask (*_alpha_*.jpg) of a colour map whose blades lie on black.

grass_bermuda_01's colour map is 93% black round its blades and has no mask of its own: drawn far
off, the smaller mip levels mix the black into the blades and they come out black. With a mask
beside it, NatureRender loads it as a cut-out (se::Texture::CreateCutout), which spreads the blades'
colour into what is cut away.

    python -I scripts/nature_alpha.py C:/dev/_assets/nature/models/ground_cover/grass_bermuda_01/textures/grass_bermuda_01_diff_1k.jpg
"""
import sys

import numpy as np
from PIL import Image

THRESHOLD = 15  # 0..255: brighter than this in any channel is blade (the black round them is under 8)

for path in sys.argv[1:]:
    if "_diff_" not in path:
        sys.exit(f"{path}: not a colour map (*_diff_*)")
    colour = np.asarray(Image.open(path).convert("RGB"))
    mask = (colour.max(axis=2) > THRESHOLD).astype(np.uint8) * 255
    out = path[::-1].replace("_diff_"[::-1], "_alpha_"[::-1], 1)[::-1]
    Image.fromarray(mask, "L").save(out, quality=95)
    print(f"{out}: {mask.mean() / 255:.3f} of it kept")
