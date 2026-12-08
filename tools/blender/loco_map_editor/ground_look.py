"""A terrain's material in Blender, worked out as the game draws it (the engine's layered.glsl and
LayeredMaterial.cpp, the terrain's settings in the game's GroundLayers.cpp MakeTerrainGround):

- each layer's pictures (colour, relief, normal, ARM) hex tiled: round each vertex of a triangle
  grid a hexagon showing them turned and moved at random, the three round a point mixed by how near
  each is (w^7) and how high its relief is (no tile repeats, no line between hexagons);
- its relief stretched over its own 1st to 99th hundredth;
- how much of a layer is over those under it from the painted weights (the game's TerrainAlphas),
  sharpened (none under a quarter, whole over three quarters) and its edge wandering by noise;
- where it is partly there, its relief decides which parts come first (the tops of its bumps), over
  `BLEND_DEPTH` of the relief: the crisp edges of the game, not a smear of two pictures;
- the colours mixed as stored (sRGB) and only then made linear, then tinted by slow noise.

The noise is the engine's own picture of it (NoisePicture, made here by the same arithmetic and
kept as a file) and the hexagons' random the engine's hash in a 64 x 64 table: both read at the
same places, so edges and hexagons fall where the game's do.
"""

import math
import os
import tempfile
from pathlib import Path

import bpy
import numpy as np

BLEND_DEPTH = 0.2  # LayeredMaterialDesc::blendDepth for terrains
PAINT_SOFT = 0.5   # MaterialLayerDesc paintSoft / paintLevel / noise of painted layers
PAINT_LEVEL = 0.5
EDGE_NOISE = 0.1
NOISE_SCALE = 0.08  # MaterialLayerDesc::noiseScale (default)
HEX = math.sqrt(3.0)  # layered.glsl kLyHex: vertices a tile (hexagons about 1.15 tiles across)
HEX_CELLS = 64        # its random repeats every 64 vertices
MISSING = 128.0 / 255.0             # a picture not there: grey, relief half way (LayeredMaterial.cpp)
NO_ARM = (1.0, 230.0 / 255.0, 0.0, 1.0)

LOOK = 3  # bumped when the material's build changes: terrains with an older one are built again on load
NOISE_SIZE = 1024   # the noise picture is made at the textures' size (LayeredMaterialDesc::size)
NOISE_CELLS = 32    # kNoiseCells: it repeats every 32 cells of its slowest noise

_ranges = {}


def _hash(x, y, seed: int):
    """LayeredMaterial.cpp Hash, on arrays (uint32 arithmetic wraps as in C)."""
    h = x.astype(np.uint32) * np.uint32(374761393) + y.astype(np.uint32) * np.uint32(668265263) + np.uint32((seed * 2246822519) & 0xFFFFFFFF)
    h = (h ^ (h >> np.uint32(13))) * np.uint32(1274126177)
    return ((h ^ (h >> np.uint32(16))) & np.uint32(0xFFFF)).astype(np.float32) / np.float32(65535.0)


def _value_noise(u, v, period: int, seed: int):
    """LayeredMaterial.cpp ValueNoise: at (u, v) cells, repeating every `period` cells."""
    i, j = np.floor(u), np.floor(v)
    fu, fv = (u - i).astype(np.float32), (v - j).astype(np.float32)
    su, sv = fu * fu * (np.float32(3.0) - np.float32(2.0) * fu), fv * fv * (np.float32(3.0) - np.float32(2.0) * fv)
    i, j = i.astype(np.int64), j.astype(np.int64)

    def at(a, b):
        return _hash(np.mod(a, period), np.mod(b, period), seed)

    x0 = at(i, j) + (at(i + 1, j) - at(i, j)) * su
    x1 = at(i, j + 1) + (at(i + 1, j + 1) - at(i, j + 1)) * su
    return x0 + (x1 - x0) * sv


def noise_picture(size: int = NOISE_SIZE) -> np.ndarray:
    """LayeredMaterial.cpp NoisePicture: size x size x 4 bytes, row 0 first (at v = 0). R, G, B
    three sums of three octaves of value noise, A one octave."""
    x = (np.arange(size, dtype=np.float32) + np.float32(0.5)) / np.float32(size) * np.float32(NOISE_CELLS)
    u, v = np.meshgrid(x, x)
    out = np.empty((size, size, 4), dtype=np.uint8)
    for c in range(3):
        s, a, w = np.zeros_like(u), np.float32(0.5), np.float32(0.0)
        for o in range(3):
            f = 1 << o
            s = s + a * _value_noise(u * f + np.float32(0.37 * o), v * f + np.float32(0.61 * o), NOISE_CELLS * f, 11 * c + o)
            w, a = w + a, a * np.float32(0.5)
        out[..., c] = np.clip(s / w * np.float32(255.0) + np.float32(0.5), 0.0, 255.0).astype(np.uint8)
    out[..., 3] = np.clip(_value_noise(u, v, NOISE_CELLS, 97) * np.float32(255.0) + np.float32(0.5), 0.0, 255.0).astype(np.uint8)
    return out


def hex_table() -> np.ndarray:
    """layered.glsl lyHash8 for every vertex of a 64 x 64 period: R the turn, G and B the move
    (seeds 0, 1, 2), row y the vertex's y."""
    y, x = np.mgrid[0:HEX_CELLS, 0:HEX_CELLS]
    out = np.full((HEX_CELLS, HEX_CELLS, 4), 255, dtype=np.uint8)
    for seed in range(3):
        h = x.astype(np.uint32) * np.uint32(374761393) + y.astype(np.uint32) * np.uint32(668265263) + np.uint32((seed * 2246822519) & 0xFFFFFFFF)
        h = (h ^ (h >> np.uint32(13))) * np.uint32(1274126177)
        out[..., seed] = ((h ^ (h >> np.uint32(16))) & np.uint32(255)).astype(np.uint8)
    return out


def _kept_dir() -> Path:
    return Path(os.environ.get("LOCALAPPDATA") or tempfile.gettempdir()) / "loco_map_editor"


def noise_file() -> Path:
    return _kept_dir() / f"ground_noise_{NOISE_SIZE}.png"


def hex_file() -> Path:
    return _kept_dir() / f"hex_cells_{HEX_CELLS}.png"


def _kept_image(path: Path, make):
    """A picture made once and kept as a file (one only in memory is lost when the .blend is
    saved and opened again), as an image read as stored."""
    if not path.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        px = make()
        h, w = px.shape[:2]
        tmp = bpy.data.images.new("loco_kept_tmp", w, h, alpha=True, float_buffer=False)
        tmp.colorspace_settings.name = "Non-Color"
        tmp.pixels.foreach_set((px.astype(np.float32) / 255.0).ravel())
        part = path.with_suffix(".part.png")
        tmp.filepath_raw = str(part)
        tmp.file_format = "PNG"
        tmp.save()
        bpy.data.images.remove(tmp)
        os.replace(part, path)
    return raw_image(path)


def noise_image():
    """The engine's noise picture as an image."""
    return _kept_image(noise_file(), noise_picture)


def hex_table_image():
    """The hexagons' random as an image (read with Closest, at a vertex's middle)."""
    return _kept_image(hex_file(), hex_table)


def maps_of(folder: Path) -> dict:
    """The set's pictures as the game picks them (world/Nature.cpp Textures)."""
    out = {}
    if folder is None or not folder.is_dir():
        return out
    for f in sorted(folder.iterdir()):
        n = f.name.lower()
        if f.suffix.lower() not in (".jpg", ".jpeg", ".png"):
            continue
        if "_diff_" in n or "_color" in n:
            out["colour"] = f
        elif "_disp_" in n or "_displacement" in n:
            out["height"] = f
        elif "_nor_gl" in n or "_normalgl" in n:
            out["normal"] = f
        elif "_arm_" in n:
            out["arm"] = f
    return out


def raw_image(path: Path):
    """The picture as stored (no colour transform): its own datablock, so a material elsewhere
    showing the same file in sRGB is not changed."""
    name = f"loco_raw_{path.name}"
    img = bpy.data.images.get(name)
    if img is None or Path(bpy.path.abspath(img.filepath)) != path:
        img = bpy.data.images.load(str(path), check_existing=False)
        img.name = name
    img.colorspace_settings.name = "Non-Color"
    img.alpha_mode = "CHANNEL_PACKED"
    return img


def relief_range(img) -> tuple:
    """(lo, hi) of 0..1 the relief is stretched over: the engine's Stretch, on 8-bit values."""
    key = img.name
    if key in _ranges:
        return _ranges[key]
    if "loco_relief" in img:
        _ranges[key] = tuple(img["loco_relief"])
        return _ranges[key]
    px = np.empty(len(img.pixels), dtype=np.float32)
    img.pixels.foreach_get(px)
    v = np.clip(np.rint(px[0::img.channels] * 255.0), 0, 255).astype(np.int64)
    count = np.bincount(v, minlength=256)
    total = len(v)
    acc = np.cumsum(count)
    below = np.nonzero(acc <= total // 100)[0]
    lo = int(below[-1]) if len(below) else 0
    under = np.nonzero(acc < total - total // 100)[0]
    hi = int(under[-1]) + 1 if len(under) else 255
    hi = max(hi, lo + 1)
    _ranges[key] = (lo / 255.0, hi / 255.0)
    img["loco_relief"] = _ranges[key]
    return _ranges[key]


class _Graph:
    """Small helpers for building a node tree by sockets."""

    def __init__(self, nt):
        self.nt = nt
        self.col = 0

    def node(self, kind, x=0, y=0, **props):
        n = self.nt.nodes.new(kind)
        n.location = (x, y)
        for k, v in props.items():
            setattr(n, k, v)
        return n

    def put(self, sock, v):
        if isinstance(v, bpy.types.NodeSocket):
            self.nt.links.new(v, sock)
        else:
            sock.default_value = v

    def math(self, op, a, b=0.0, clamp=False):
        n = self.node("ShaderNodeMath", operation=op, use_clamp=clamp)
        self.put(n.inputs[0], a)
        self.put(n.inputs[1], b)
        return n.outputs[0]

    def vmath(self, op, a, b=None, scale=None):
        n = self.node("ShaderNodeVectorMath", operation=op)
        self.put(n.inputs[0], a)
        if b is not None:
            self.put(n.inputs[1], b)
        if scale is not None:
            self.put(n.inputs["Scale"], scale)
        return n.outputs["Vector"] if op not in ("LENGTH", "DOT_PRODUCT") else n.outputs["Value"]

    def smooth(self, e0, e1, x):
        """smoothstep(e0, e1, x)."""
        n = self.node("ShaderNodeMapRange", data_type="FLOAT", interpolation_type="SMOOTHSTEP")
        self.put(n.inputs["Value"], x)
        self.put(n.inputs["From Min"], e0)
        self.put(n.inputs["From Max"], e1)
        n.inputs["To Min"].default_value = 0.0
        n.inputs["To Max"].default_value = 1.0
        return n.outputs["Result"]

    def stretch(self, x, lo, hi):
        n = self.node("ShaderNodeMapRange", data_type="FLOAT", interpolation_type="LINEAR", clamp=True)
        self.put(n.inputs["Value"], x)
        n.inputs["From Min"].default_value = lo
        n.inputs["From Max"].default_value = hi
        return n.outputs["Result"]

    def mix(self, kind, a, b, f):
        """mix(a, b, f) for kind FLOAT, VECTOR or RGBA."""
        n = self.node("ShaderNodeMix", data_type=kind, clamp_factor=True)
        if kind == "VECTOR":
            n.factor_mode = "UNIFORM"
        ins = [s for s in n.inputs if s.enabled]
        self.put(ins[0], f)
        self.put(ins[1], a)
        self.put(ins[2], b)
        return next(s for s in n.outputs if s.enabled)

    def tex(self, img, uv):
        n = self.node("ShaderNodeTexImage", image=img, interpolation="Linear", extension="REPEAT")
        self.put(n.inputs["Vector"], uv)
        return n.outputs["Color"]

    def noise(self, at):
        """layered.glsl lyNoise(q) at `at` (xy, in cells): the engine's noise picture read at
        q / 32. Returns its one octave (A) and its three sums (RGB)."""
        q = self.vmath("SCALE", at, scale=1.0 / NOISE_CELLS)
        n = self.node("ShaderNodeTexImage", image=noise_image(), interpolation="Linear", extension="REPEAT")
        self.put(n.inputs["Vector"], q)
        return n.outputs["Alpha"], n.outputs["Color"]

    def vec(self, x, y):
        n = self.node("ShaderNodeCombineXYZ")
        self.put(n.inputs["X"], x)
        self.put(n.inputs["Y"], y)
        return n.outputs["Vector"]

    def channel(self, colour, i):
        n = self.node("ShaderNodeSeparateColor")
        self.put(n.inputs["Color"], colour)
        return n.outputs[i]


def _hex(g, k, uv):
    """layered.glsl lyFetch's hexagons at uv (in tiles) for layer k: for each of the three round
    the point, (where to read, how far it is turned, how near it is ^ 7)."""
    sep = g.node("ShaderNodeSeparateXYZ")
    g.put(sep.inputs[0], uv)
    sx, sy = g.math("MULTIPLY", sep.outputs["X"], HEX), g.math("MULTIPLY", sep.outputs["Y"], HEX)
    kx, ky = g.math("SUBTRACT", sx, g.math("MULTIPLY", sy, 0.57735027)), g.math("MULTIPLY", sy, 1.15470054)
    bx, by = g.math("FLOOR", kx), g.math("FLOOR", ky)
    fx, fy = g.math("SUBTRACT", kx, bx), g.math("SUBTRACT", ky, by)
    z = g.math("SUBTRACT", g.math("SUBTRACT", 1.0, fx), fy)
    s = g.math("LESS_THAN", z, 0.0)
    s2 = g.math("SUBTRACT", g.math("MULTIPLY", s, 2.0), 1.0)
    t = g.math("SUBTRACT", 1.0, s)
    near = (g.math("MULTIPLY", g.math("MULTIPLY", z, -1.0), s2), g.math("SUBTRACT", s, g.math("MULTIPLY", fy, s2)),
            g.math("SUBTRACT", s, g.math("MULTIPLY", fx, s2)))
    verts = ((g.math("ADD", bx, s), g.math("ADD", by, s)), (g.math("ADD", bx, s), g.math("ADD", by, t)),
             (g.math("ADD", bx, t), g.math("ADD", by, s)))
    table = hex_table_image()
    out = []
    for (vx, vy), w in zip(verts, near):
        cell = g.vec(g.math("MULTIPLY", g.math("ADD", vx, 17 * k + 0.5), 1.0 / HEX_CELLS),
                     g.math("MULTIPLY", g.math("ADD", vy, 31 * k + 0.5), 1.0 / HEX_CELLS))
        r = g.node("ShaderNodeTexImage", image=table, interpolation="Closest", extension="REPEAT")
        g.put(r.inputs["Vector"], cell)
        rnd = r.outputs["Color"]
        angle = g.math("MULTIPLY", g.channel(rnd, 0), 2.0 * math.pi)
        cen = g.vec(g.math("DIVIDE", g.math("ADD", vx, g.math("MULTIPLY", vy, 0.5)), HEX), g.math("DIVIDE", g.math("MULTIPLY", vy, 0.8660254), HEX))
        rot = g.node("ShaderNodeVectorRotate", rotation_type="Z_AXIS")
        g.put(rot.inputs["Vector"], uv)
        g.put(rot.inputs["Center"], cen)
        g.put(rot.inputs["Angle"], angle)
        at = g.vmath("ADD", rot.outputs["Vector"], g.vec(g.channel(rnd, 1), g.channel(rnd, 2)))
        out.append((at, angle, g.math("POWER", g.math("MAXIMUM", w, 0.0), 7.0)))
    return out


def _read(g, k, maps, tile, ground_xy, normal_geo):
    """Layer k at this point: colour (stored values), relief 0..1, world normal, ARM."""
    s = 1.0 / max(tile, 0.1)
    uv = g.vmath("MULTIPLY", ground_xy, (s, s, 0.0))
    grey = (MISSING, MISSING, MISSING)
    hexes = _hex(g, k, uv)
    cols, rels = [], []
    hi_img = raw_image(maps["height"]) if "height" in maps else None
    lo, hi = relief_range(hi_img) if hi_img is not None else (0.0, 1.0)
    for at, _, _ in hexes:
        cols.append(g.tex(raw_image(maps["colour"]), at) if "colour" in maps else grey)
        rels.append(g.stretch(g.channel(g.tex(hi_img, at), 0), lo, hi) if hi_img is not None else MISSING)
    # How near (w^7) times how high (0.4 + 0.6 relief), the three brought to a sum of 1.
    ws = [g.math("MULTIPLY", n7, g.math("ADD", 0.4, g.math("MULTIPLY", r, 0.6))) for (_, _, n7), r in zip(hexes, rels)]
    total = g.math("MAXIMUM", g.math("ADD", g.math("ADD", ws[0], ws[1]), ws[2]), 1e-6)
    ws = [g.math("DIVIDE", w, total) for w in ws]

    def blend_vec(parts):
        acc = None
        for p, w in zip(parts, ws):
            term = g.vmath("SCALE", p, scale=w)
            acc = term if acc is None else g.vmath("ADD", acc, term)
        return acc

    colour = blend_vec(cols)
    relief = g.math("ADD", g.math("ADD", g.math("MULTIPLY", rels[0], ws[0]), g.math("MULTIPLY", rels[1], ws[1])), g.math("MULTIPLY", rels[2], ws[2]))
    # The layer's colour wandering by 8 % over some 20 m, each layer its own way.
    at = g.vmath("ADD", g.vmath("MULTIPLY", ground_xy, (0.05, 0.05, 0.0)), (k * 3.1, k * 3.1, 0.0))
    _, macro = g.noise(at)
    colour = g.vmath("SCALE", colour, scale=g.math("ADD", 0.92, g.math("MULTIPLY", g.channel(macro, 2), 0.16)))
    # Its normal map (OpenGL), each read's slopes turned back, laid on the ground: u along x, v
    # along the game's z (Blender -y).
    if "normal" in maps:
        img = raw_image(maps["normal"])
        tns = []
        for at_i, angle, _ in hexes:
            raw = g.vmath("SUBTRACT", g.vmath("SCALE", g.tex(img, at_i), scale=2.0), (1.0, 1.0, 1.0))
            back = g.node("ShaderNodeVectorRotate", rotation_type="Z_AXIS")
            g.put(back.inputs["Vector"], raw)
            g.put(back.inputs["Angle"], g.math("MULTIPLY", angle, -1.0))
            tns.append(back.outputs["Vector"])
        tn = g.vmath("NORMALIZE", blend_vec(tns))
        sep = g.node("ShaderNodeSeparateXYZ")
        g.put(sep.inputs[0], tn)
        flat = g.vec(sep.outputs["X"], g.math("MULTIPLY", sep.outputs["Y"], -1.0))
        normal = g.vmath("NORMALIZE", g.vmath("ADD", flat, g.vmath("SCALE", normal_geo, scale=sep.outputs["Z"])))
    else:
        normal = normal_geo
    if "arm" in maps:
        img = raw_image(maps["arm"])
        arm = blend_vec([g.tex(img, at_i) for at_i, _, _ in hexes])
    else:
        arm = NO_ARM
    return colour, relief, normal, arm


def build(mat, layers, sets, w_attrs, show=None):
    """Fills `mat` with the terrain's layers. layers: [(role, tile)]; sets: {role: folder};
    w_attrs: the two colour attributes holding the weights (layers 0..3, 4..7). show = k: white
    where layer k shows, black elsewhere (the game's LOCO_GROUND_DEBUG=2+k)."""
    mat.use_nodes = True
    mat["loco_look"] = LOOK
    nt = mat.node_tree
    nt.nodes.clear()
    g = _Graph(nt)
    out = g.node("ShaderNodeOutputMaterial", 1600, 0)
    bsdf = g.node("ShaderNodeBsdfPrincipled", 1350, 0)
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
    geo = g.node("ShaderNodeNewGeometry", -1600, 0)
    # The game's ground plane: x, and z = -Blender y (world, so the tiles sit where the game's do).
    sep = g.node("ShaderNodeSeparateXYZ", -1400, 0)
    nt.links.new(geo.outputs["Position"], sep.inputs[0])
    ground = g.node("ShaderNodeCombineXYZ", -1200, 0)
    nt.links.new(sep.outputs["X"], ground.inputs["X"])
    g.put(ground.inputs["Y"], g.math("MULTIPLY", sep.outputs["Y"], -1.0))
    ground_xy = ground.outputs["Vector"]
    normal_geo = geo.outputs["Normal"]
    if not layers:
        bsdf.inputs["Base Color"].default_value = (0.3, 0.35, 0.2, 1.0)
        return mat
    # The weights, and each layer's share over those under it (TerrainAlphas).
    w = []
    for name in w_attrs:
        attr = g.node("ShaderNodeAttribute", attribute_type="GEOMETRY", attribute_name=name)
        rgb = g.node("ShaderNodeSeparateColor")
        nt.links.new(attr.outputs["Color"], rgb.inputs["Color"])
        w += [rgb.outputs[0], rgb.outputs[1], rgb.outputs[2], attr.outputs["Alpha"]]
    under = w[0]
    col, nrm, arm = (MISSING, MISSING, MISSING, 1.0), normal_geo, NO_ARM
    d = BLEND_DEPTH
    for k, (role, tile) in enumerate(layers[:8]):
        colour, relief, normal, arm_k = _read(g, k, maps_of(sets.get(role)), tile, ground_xy, normal_geo)
        if k == 0:
            col, nrm, arm = colour, normal, arm_k
            shows = 1.0 if show == 0 else 0.0
            continue
        under = g.math("ADD", under, w[k])
        alpha = g.math("DIVIDE", w[k], g.math("MAXIMUM", under, 1e-6))
        # Sharpened by the paint's edge, wandering by noise (reach 3 x noise of the edge's width).
        at = g.vmath("ADD", g.vmath("MULTIPLY", ground_xy, (NOISE_SCALE, NOISE_SCALE, 0.0)), (k * 13.7, k * 13.7, 0.0))
        _, three = g.noise(at)
        wander = g.math("MULTIPLY", g.math("SUBTRACT", g.math("MULTIPLY", g.channel(three, k % 3), 2.0), 1.0), 3.0 * EDGE_NOISE)
        edge = g.math("ADD", g.math("DIVIDE", g.math("SUBTRACT", alpha, PAINT_LEVEL), PAINT_SOFT), wander)
        share = g.smooth(-0.5, 0.5, edge)
        # Where partly there, the tops of its relief first.
        t = g.math("ADD", -d, g.math("MULTIPLY", 1.0 + 2.0 * d, g.math("SUBTRACT", 1.0, share)))
        c = g.smooth(g.math("SUBTRACT", t, d), g.math("ADD", t, d), relief)
        col = g.mix("RGBA", col, colour, c)
        nrm = g.vmath("NORMALIZE", g.mix("VECTOR", nrm, normal, c))
        arm = g.mix("RGBA", arm, arm_k, c)
        if show is not None:
            shows = c if k == show else (g.math("MULTIPLY", shows, g.math("SUBTRACT", 1.0, c)) if isinstance(shows, bpy.types.NodeSocket) or shows else 0.0)
    # Stored colours made linear, then a colour wandering over tens of metres.
    gamma = g.node("ShaderNodeGamma", 1000, 200)
    g.put(gamma.inputs["Color"], col)
    gamma.inputs["Gamma"].default_value = 2.2
    at = g.vmath("ADD", g.vmath("MULTIPLY", ground_xy, (0.021, 0.021, 0.0)), (3.7, 3.7, 0.0))
    _, slow = g.noise(at)
    tint = g.math("ADD", 0.86, g.math("MULTIPLY", g.channel(slow, 0), 0.28))
    g.put(bsdf.inputs["Base Color"], g.vmath("SCALE", gamma.outputs["Color"], scale=tint))
    g.put(bsdf.inputs["Roughness"], g.math("MAXIMUM", g.channel(arm, 1), 0.04))
    g.put(bsdf.inputs["Normal"], nrm)
    if show is not None:
        g.put(bsdf.inputs["Base Color"], g.mix("RGBA", (0.0, 0.0, 0.0, 1.0), (1.0, 1.0, 1.0, 1.0), shows))
        bsdf.inputs["Roughness"].default_value = 0.9
        for l in list(bsdf.inputs["Roughness"].links):
            nt.links.remove(l)
    return mat
