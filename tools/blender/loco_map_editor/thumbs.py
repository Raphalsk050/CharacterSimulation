"""Fast 3D studio thumbnail generator and bpy.utils.previews cache for the LocoLab Asset Browser.

Renders crisp 128x128 shaded 3D miniatures in pure NumPy + stdlib PNG (zero external deps,
zero Blender scene mutation) for:
- Binary .wmesh v2 files (weapons, duffel bag, architecture & furniture)
- Vehicle car.bin + car.json models (all 9 real 3D car meshes)
- Nature .gltf + .bin models (trees, shrubs, rocks, deadwood)
- Procedural 3D icons for physics props, NPCs, lights, VFX, MILO helpers & primitives
"""

import json
import math
import os
import struct
import zlib
from pathlib import Path

import bpy
import bpy.utils.previews
import numpy as np

THUMB_SIZE = 128
_preview_collections = {}
_icon_cache = {}  # (asset_id, mtime_or_tag) -> icon_id


def _ensure_pcoll():
    pcoll = _preview_collections.get("assets")
    if pcoll is None:
        pcoll = bpy.utils.previews.new()
        _preview_collections["assets"] = pcoll
    return pcoll


def clear_preview_cache():
    global _icon_cache
    for pcoll in _preview_collections.values():
        try:
            bpy.utils.previews.remove(pcoll)
        except Exception:
            pass
    _preview_collections.clear()
    _icon_cache.clear()


def _write_png_rgba(path: Path, rgba_u8: np.ndarray):
    """Writes an (H, W, 4) uint8 array to a PNG file using stdlib zlib + struct."""
    h, w, _ = rgba_u8.shape
    path.parent.mkdir(parents=True, exist_ok=True)
    # Prefix each scanline with filter byte 0 (None)
    raw = np.concatenate([np.zeros((h, 1), dtype=np.uint8), rgba_u8.reshape(h, w * 4)], axis=1).tobytes()
    compressed = zlib.compress(raw, level=6)

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", compressed) + chunk(b"IEND", b"")
    path.write_bytes(png)


def _make_background(size: int, accent=(0.24, 0.30, 0.40)) -> np.ndarray:
    """Dark Unreal-style slate studio gradient with subtle radial vignette."""
    y = np.linspace(0.0, 1.0, size, dtype=np.float32)[:, None]
    x = np.linspace(-1.0, 1.0, size, dtype=np.float32)[None, :]
    r2 = x * x + (y * 2.0 - 1.15) ** 2
    vig = np.clip(1.0 - 0.38 * r2, 0.55, 1.0)
    top = np.array([0.13 + 0.08 * accent[0], 0.15 + 0.08 * accent[1], 0.19 + 0.08 * accent[2]], dtype=np.float32)
    bot = np.array([0.07, 0.08, 0.10], dtype=np.float32)
    img = (top * (1.0 - y[..., None]) + bot * y[..., None]) * vig[..., None]
    # Subtle studio floor disc
    disc = np.exp(-((x / 0.58) ** 2 + ((y - 0.78) / 0.13) ** 2))
    img = img * (1.0 - 0.35 * disc[..., None])
    return img


def _render_triangles_to_png(
    verts: np.ndarray,
    tris: np.ndarray,
    tri_colors: np.ndarray,
    out_path: Path,
    yaw_deg: float = 35.0,
    pitch_deg: float = 22.0,
    accent=(0.28, 0.42, 0.65),
    size: int = THUMB_SIZE,
):
    """Renders shaded 3D triangles (LocoLab Y-up) with 2x SSAA into a crisp 128x128 studio PNG."""
    ss = size * 2
    img = _make_background(ss, accent=accent)

    if verts is None or len(verts) == 0 or tris is None or len(tris) == 0:
        img_ds = img.reshape(size, 2, size, 2, 3).mean(axis=(1, 3))
        rgba = np.ones((size, size, 4), dtype=np.uint8) * 255
        rgba[..., :3] = np.clip(img_ds * 255.0, 0, 255).astype(np.uint8)
        _write_png_rgba(out_path, rgba)
        return

    verts = np.asarray(verts, dtype=np.float32)
    tris = np.asarray(tris, dtype=np.int32)
    tri_colors = np.asarray(tri_colors, dtype=np.float32)

    valid = (tris[:, 0] < len(verts)) & (tris[:, 1] < len(verts)) & (tris[:, 2] < len(verts))
    tris = tris[valid]
    tri_colors = tri_colors[valid]
    if len(tris) == 0:
        img_ds = img.reshape(size, 2, size, 2, 3).mean(axis=(1, 3))
        rgba = np.ones((size, size, 4), dtype=np.uint8) * 255
        rgba[..., :3] = np.clip(img_ds * 255.0, 0, 255).astype(np.uint8)
        _write_png_rgba(out_path, rgba)
        return

    # Only thin ultra-huge meshes (>140k tris like 500k-tri trees) while keeping cars 100% solid
    max_tris = 140000
    if len(tris) > max_tris:
        step = max(1, len(tris) // max_tris)
        tris = tris[::step]
        tri_colors = tri_colors[::step]

    v0 = verts[tris[:, 0]]
    v1 = verts[tris[:, 1]]
    v2 = verts[tris[:, 2]]
    e1 = v1 - v0
    e2 = v2 - v0
    cross = np.cross(e1, e2)
    areas = 0.5 * np.linalg.norm(cross, axis=1)
    good = areas > 1e-10
    if not np.any(good):
        img_ds = img.reshape(size, 2, size, 2, 3).mean(axis=(1, 3))
        rgba = np.ones((size, size, 4), dtype=np.uint8) * 255
        rgba[..., :3] = np.clip(img_ds * 255.0, 0, 255).astype(np.uint8)
        _write_png_rgba(out_path, rgba)
        return

    v0, v1, v2 = v0[good], v1[good], v2[good]
    cross = cross[good]
    areas = areas[good]
    tri_colors = tri_colors[good]
    normals = cross / (2.0 * areas[:, None])

    # Center and normalize into [-1, 1] cube
    all_v = np.concatenate([v0, v1, v2], axis=0)
    lo = all_v.min(axis=0)
    hi = all_v.max(axis=0)
    center = 0.5 * (lo + hi)
    span = float(np.linalg.norm(hi - lo))
    scale = 1.65 / max(span, 1e-4)

    v0 = (v0 - center) * scale
    v1 = (v1 - center) * scale
    v2 = (v2 - center) * scale

    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    cam_dir = np.array([sy * cp, sp, cy * cp], dtype=np.float32)
    right = np.array([cy, 0.0, -sy], dtype=np.float32)
    up = np.cross(cam_dir, right)
    up /= max(float(np.linalg.norm(up)), 1e-6)

    key_dir = np.array([0.45, 0.78, 0.43], dtype=np.float32)
    key_dir /= np.linalg.norm(key_dir)
    fill_dir = np.array([-0.65, 0.35, -0.45], dtype=np.float32)
    fill_dir /= np.linalg.norm(fill_dir)

    ndotv = np.einsum("ij,j->i", normals, cam_dir)
    n_face = np.where(ndotv[:, None] >= 0.0, normals, -normals)

    ndotl = np.clip(np.einsum("ij,j->i", n_face, key_dir), 0.0, 1.0)
    ndotf = np.clip(np.einsum("ij,j->i", n_face, fill_dir), 0.0, 1.0)
    hemi = 0.5 + 0.5 * n_face[:, 1]
    rim = np.power(np.clip(1.0 - np.abs(ndotv), 0.0, 1.0), 2.5)

    lit = (
        tri_colors * (0.22 + 0.75 * ndotl[:, None] + 0.22 * ndotf[:, None] + 0.14 * hemi[:, None])
        + np.array([0.15, 0.19, 0.25], dtype=np.float32) * rim[:, None]
    )
    lit = np.clip(lit, 0.0, 1.0)

    # Area-proportional dense surface sampling at 2x SSAA -> watertight, zero speckles
    total_area = float(areas.sum())
    target_samples = 130000
    counts = np.maximum(1, np.rint((areas / max(total_area, 1e-8)) * target_samples).astype(np.int32))
    counts = np.minimum(counts, 4000)
    tri_ids = np.repeat(np.arange(len(v0), dtype=np.int32), counts)

    n_pts = len(tri_ids)
    idx = np.arange(n_pts, dtype=np.float32)
    u = np.mod(idx * 0.61803398875 + 0.13, 1.0)
    v = np.mod(idx * 0.32471795724 + 0.37, 1.0)
    su = np.sqrt(u)
    b0 = 1.0 - su
    b1 = su * (1.0 - v)
    b2 = su * v

    pts = b0[:, None] * v0[tri_ids] + b1[:, None] * v1[tri_ids] + b2[:, None] * v2[tri_ids]
    cols = lit[tri_ids]

    px_cam = np.einsum("ij,j->i", pts, right)
    py_cam = np.einsum("ij,j->i", pts, up)
    pz_cam = np.einsum("ij,j->i", pts, cam_dir)

    cam_dist = 3.2
    denom = np.maximum(cam_dist - pz_cam, 0.4)
    fov_scale = 2.05 / denom
    sx = px_cam * fov_scale
    sy_p = py_cam * fov_scale

    max_ext = max(float(np.max(np.abs(sx))), float(np.max(np.abs(sy_p))), 0.25)
    fit = (0.41 * ss) / max_ext
    ix = np.rint(sx * fit + 0.5 * ss).astype(np.int32)
    iy = np.rint(-sy_p * fit + 0.51 * ss).astype(np.int32)

    # Exact depth-sorted painter's pass at 256x256 with tight 2x2 subpixel fill (no hood bleed)
    order = np.argsort(pz_cam)
    ix = ix[order]
    iy = iy[order]
    cols = cols[order]

    for dx, dy in ((0, 0), (1, 0), (0, 1)):
        qx = ix + dx
        qy = iy + dy
        m = (qx >= 1) & (qx < ss - 1) & (qy >= 1) & (qy < ss - 1)
        img[qy[m], qx[m]] = cols[m]

    # 2x2 SSAA downsample -> 128x128 + Linear -> sRGB gamma
    img_ds = img.reshape(size, 2, size, 2, 3).mean(axis=(1, 3))
    srgb = np.power(np.clip(img_ds, 0.0, 1.0), 1.0 / 2.2)
    rgba = np.ones((size, size, 4), dtype=np.uint8) * 255
    rgba[..., :3] = np.clip(srgb * 255.0 + 0.5, 0, 255).astype(np.uint8)
    _write_png_rgba(out_path, rgba)


# ------------------------------------------------------------------
# Geometry loaders for thumbnails (.wmesh, car.bin, .gltf, procedural)
# ------------------------------------------------------------------

def _load_wmesh_tris(wmesh_path: Path):
    raw = wmesh_path.read_bytes()
    if len(raw) < 16 or raw[:4] != b"WMSH":
        return None, None, None
    version, _, chunk_count = struct.unpack_from("<III", raw, 4)
    if version != 2:
        return None, None, None

    meta_path = wmesh_path.with_suffix(".json")
    mats = []
    if meta_path.is_file():
        try:
            mats = json.loads(meta_path.read_text(encoding="utf-8")).get("materials", [])
        except Exception:
            mats = []

    all_v = []
    all_t = []
    all_c = []
    vbase = 0
    off = 16
    for _ in range(chunk_count):
        if off + 12 > len(raw):
            break
        _, mat_idx, _, nv, ni = struct.unpack_from("<BBHII", raw, off)
        off += 12
        vbytes = nv * 8 * 4
        ibytes = ni * 4
        if off + vbytes + ibytes > len(raw):
            break
        vf = np.frombuffer(raw, dtype=np.float32, count=nv * 8, offset=off).reshape(nv, 8)
        off += vbytes
        idx = np.frombuffer(raw, dtype=np.uint32, count=ni, offset=off).reshape(-1, 3).astype(np.int32)
        off += ibytes
        if len(idx) == 0:
            continue
        col = [0.68, 0.70, 0.74]
        if mat_idx < len(mats):
            mc = mats[mat_idx].get("color", col)
            if len(mc) >= 3:
                col = [float(mc[0]), float(mc[1]), float(mc[2])]
            # Textured weapon/bag bakes store white multiplier [1,1,1] + dark albedo PNG; shade as gunmetal
            if mats[mat_idx].get("albedo") and col[0] > 0.95 and col[1] > 0.95 and col[2] > 0.95:
                is_bag = "duffel" in wmesh_path.stem.lower()
                col = [0.16, 0.18, 0.17] if is_bag else [0.22, 0.24, 0.28]
        all_v.append(vf[:, :3])
        all_t.append(idx + vbase)
        all_c.append(np.tile(np.array(col, dtype=np.float32), (len(idx), 1)))
        vbase += nv

    if not all_v:
        return None, None, None
    return np.concatenate(all_v, axis=0), np.concatenate(all_t, axis=0), np.concatenate(all_c, axis=0)


def _load_car_bin_tris(car_dir: Path, paint_rgb=(0.76, 0.16, 0.16)):
    cjson = car_dir / "car.json"
    cbin = car_dir / "car.bin"
    if not cjson.is_file() or not cbin.is_file():
        return None, None, None
    data = json.loads(cjson.read_text(encoding="utf-8"))
    raw = cbin.read_bytes()
    mats = data.get("materials", [])

    all_v = []
    all_t = []
    all_c = []
    vbase = 0
    off = 0
    for part in data.get("parts", []):
        pkind = part.get("kind", "body")
        offset_xyz = np.array(part.get("pivot", [0.0, 0.0, 0.0]), dtype=np.float32) if pkind in ("wheel", "steering") else None
        for mesh in part.get("meshes", []):
            nv = int(mesh.get("vertices", 0))
            ni = int(mesh.get("indices", 0))
            mi = int(mesh.get("material", 0))
            vbytes = nv * 8 * 4
            ibytes = ni * 4
            if off + vbytes + ibytes > len(raw):
                break
            vf = np.frombuffer(raw, dtype=np.float32, count=nv * 8, offset=off).reshape(nv, 8)
            off += vbytes
            idx = np.frombuffer(raw, dtype=np.uint32, count=ni, offset=off).reshape(-1, 3).astype(np.int32)
            off += ibytes
            if len(idx) == 0:
                continue
            col = [0.55, 0.56, 0.58]
            if pkind == "wheel":
                col = [0.12, 0.12, 0.14]
            elif mi < len(mats):
                m = mats[mi]
                if m.get("paint"):
                    col = list(paint_rgb)
                elif m.get("glass"):
                    col = [0.12, 0.20, 0.28]
                else:
                    mc = m.get("color", col)
                    col = [float(mc[0]), float(mc[1]), float(mc[2])]
            pos_v = vf[:, :3] + offset_xyz if offset_xyz is not None else vf[:, :3]
            all_v.append(pos_v)
            all_t.append(idx + vbase)
            all_c.append(np.tile(np.array(col, dtype=np.float32), (len(idx), 1)))
            vbase += nv

    if not all_v:
        return None, None, None
    return np.concatenate(all_v, axis=0), np.concatenate(all_t, axis=0), np.concatenate(all_c, axis=0)


def _load_gltf_tris(gltf_path: Path, default_color=(0.24, 0.48, 0.22)):
    """Fast pure-NumPy glTF 2.0 triangle reader for nature thumbnails (no Blender scene import)."""
    if not gltf_path.is_file():
        return None, None, None
    doc = json.loads(gltf_path.read_text(encoding="utf-8"))
    buffers = []
    for buf in doc.get("buffers", []):
        uri = buf.get("uri", "")
        if not uri or uri.startswith("data:"):
            return None, None, None
        bp = gltf_path.parent / uri
        if not bp.is_file():
            return None, None, None
        buffers.append(bp.read_bytes())

    accessors = doc.get("accessors", [])
    views = doc.get("bufferViews", [])
    mats = doc.get("materials", [])

    comp_dtype = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
    type_cnt = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}

    def read_acc(ai: int):
        acc = accessors[ai]
        bv = views[acc["bufferView"]]
        buf = buffers[bv["buffer"]]
        dt = comp_dtype[acc["componentType"]]
        nc = type_cnt[acc["type"]]
        cnt = acc["count"]
        off = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        stride = bv.get("byteStride", 0)
        item_sz = np.dtype(dt).itemsize * nc
        if stride and stride != item_sz:
            out = np.empty((cnt, nc), dtype=dt)
            for i in range(cnt):
                out[i] = np.frombuffer(buf, dtype=dt, count=nc, offset=off + i * stride)
            return out
        arr = np.frombuffer(buf, dtype=dt, count=cnt * nc, offset=off)
        return arr.reshape(cnt, nc) if nc > 1 else arr

    all_v = []
    all_t = []
    all_c = []
    vbase = 0
    for mesh in doc.get("meshes", []):
        for prim in mesh.get("primitives", []):
            attrs = prim.get("attributes", {})
            if "POSITION" not in attrs:
                continue
            pos = read_acc(attrs["POSITION"]).astype(np.float32)
            if "indices" in prim:
                idx = read_acc(prim["indices"]).astype(np.int32).reshape(-1, 3)
            else:
                n = (len(pos) // 3) * 3
                idx = np.arange(n, dtype=np.int32).reshape(-1, 3)
            if len(idx) == 0:
                continue
            col = list(default_color)
            mi = prim.get("material")
            if mi is not None and mi < len(mats):
                mname = mats[mi].get("name", "").lower()
                pbr = mats[mi].get("pbrMetallicRoughness", {})
                bcf = pbr.get("baseColorFactor")
                if bcf and len(bcf) >= 3 and (bcf[0] < 0.98 or bcf[1] < 0.98 or bcf[2] < 0.98):
                    col = [float(bcf[0]), float(bcf[1]), float(bcf[2])]
                elif any(k in mname for k in ("bark", "trunk", "wood", "branch", "root", "stump")):
                    col = [0.36, 0.25, 0.16]
                elif any(k in mname for k in ("leaf", "leaves", "foliage", "frond", "fern", "grass", "moss", "shrub")):
                    col = [0.22, 0.46, 0.18]
                elif any(k in mname for k in ("rock", "stone", "boulder")):
                    col = [0.46, 0.45, 0.43]
            all_v.append(pos)
            all_t.append(idx + vbase)
            all_c.append(np.tile(np.array(col, dtype=np.float32), (len(idx), 1)))
            vbase += len(pos)

    if not all_v:
        return None, None, None
    return np.concatenate(all_v, axis=0), np.concatenate(all_t, axis=0), np.concatenate(all_c, axis=0)


# ------------------------------------------------------------------
# Procedural mini-meshes (boxes, cylinders, spheres, NPCs, MILO, etc.)
# ------------------------------------------------------------------

def _box_mesh(cx, cy, cz, hx, hy, hz, color):
    v = np.array([
        [cx - hx, cy - hy, cz - hz], [cx + hx, cy - hy, cz - hz],
        [cx + hx, cy + hy, cz - hz], [cx - hx, cy + hy, cz - hz],
        [cx - hx, cy - hy, cz + hz], [cx + hx, cy - hy, cz + hz],
        [cx + hx, cy + hy, cz + hz], [cx - hx, cy + hy, cz + hz],
    ], dtype=np.float32)
    t = np.array([
        [0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4], [2, 3, 7], [2, 7, 6],
        [1, 2, 6], [1, 6, 5], [0, 4, 7], [0, 7, 3],
    ], dtype=np.int32)
    c = np.tile(np.array(color, dtype=np.float32), (len(t), 1))
    return v, t, c


def _cyl_mesh(cx, cy, cz, r, hh, color, segs=18):
    ang = np.linspace(0.0, 2.0 * math.pi, segs, endpoint=False)
    xs = cx + r * np.cos(ang)
    zs = cz + r * np.sin(ang)
    verts = [[cx, cy - hh, cz], [cx, cy + hh, cz]]
    for i in range(segs):
        verts.append([xs[i], cy - hh, zs[i]])
        verts.append([xs[i], cy + hh, zs[i]])
    tris = []
    for i in range(segs):
        j = (i + 1) % segs
        b0, t0 = 2 + 2 * i, 3 + 2 * i
        b1, t1 = 2 + 2 * j, 3 + 2 * j
        tris.append([0, b1, b0])
        tris.append([1, t0, t1])
        tris.append([b0, b1, t1])
        tris.append([b0, t1, t0])
    t = np.array(tris, dtype=np.int32)
    c = np.tile(np.array(color, dtype=np.float32), (len(t), 1))
    return np.array(verts, dtype=np.float32), t, c


def _sphere_mesh(cx, cy, cz, r, color, rings=10, segs=16):
    verts = []
    for ri in range(rings + 1):
        phi = math.pi * ri / rings
        y = cy + r * math.cos(phi)
        rr = r * math.sin(phi)
        for si in range(segs):
            th = 2.0 * math.pi * si / segs
            verts.append([cx + rr * math.cos(th), y, cz + rr * math.sin(th)])
    tris = []
    for ri in range(rings):
        for si in range(segs):
            sn = (si + 1) % segs
            a = ri * segs + si
            b = ri * segs + sn
            c_i = (ri + 1) * segs + si
            d = (ri + 1) * segs + sn
            tris.append([a, c_i, b])
            tris.append([b, c_i, d])
    t = np.array(tris, dtype=np.int32)
    c = np.tile(np.array(color, dtype=np.float32), (len(t), 1))
    return np.array(verts, dtype=np.float32), t, c


def _merge_parts(parts):
    vs, ts, cs = [], [], []
    base = 0
    for v, t, c in parts:
        vs.append(v)
        ts.append(t + base)
        cs.append(c)
        base += len(v)
    return np.concatenate(vs, axis=0), np.concatenate(ts, axis=0), np.concatenate(cs, axis=0)


def _procedural_icon_tris(kind: str, asset_id: str, meta_dict: dict):
    """Generates clean 3D meshes for procedural props, NPCs, lights, gameplay & primitives."""
    if kind == "prop":
        col = meta_dict.get("color", [0.65, 0.50, 0.30])
        shape = meta_dict.get("shape", "box")
        if shape == "sphere":
            return _sphere_mesh(0, 0, 0, meta_dict.get("radius", 0.12), col)
        if shape == "cylinder":
            r = meta_dict.get("radius", 0.1)
            hh = meta_dict.get("half_h", 0.2)
            parts = [_cyl_mesh(0, 0, 0, r, hh, col)]
            if asset_id == "barrel":
                parts.append(_cyl_mesh(0, hh * 0.55, 0, r * 1.04, 0.03, [0.85, 0.85, 0.85]))
                parts.append(_cyl_mesh(0, -hh * 0.55, 0, r * 1.04, 0.03, [0.85, 0.85, 0.85]))
            elif asset_id == "bottle":
                parts.append(_cyl_mesh(0, hh + 0.04, 0, r * 0.45, 0.05, col))
            return _merge_parts(parts)
        h = meta_dict.get("half", [0.2, 0.2, 0.2])
        if asset_id == "cone":
            return _merge_parts([
                _box_mesh(0, -0.22, 0, 0.18, 0.03, 0.18, [0.18, 0.18, 0.20]),
                _cyl_mesh(0, 0.0, 0, 0.12, 0.22, [0.95, 0.38, 0.05]),
                _cyl_mesh(0, 0.05, 0, 0.125, 0.05, [0.95, 0.95, 0.95]),
            ])
        return _box_mesh(0, 0, 0, h[0], h[1], h[2], col)

    if kind == "npc":
        tint = meta_dict.get("tint", [0.55, 0.62, 0.72])
        skin = [0.82, 0.68, 0.56]
        parts = [
            _sphere_mesh(0, 1.62, 0, 0.13, skin),
            _box_mesh(0, 1.15, 0, 0.20, 0.28, 0.12, tint),
            _box_mesh(-0.10, 0.45, 0, 0.08, 0.42, 0.09, [0.22, 0.24, 0.28]),
            _box_mesh(0.10, 0.45, 0, 0.08, 0.42, 0.09, [0.22, 0.24, 0.28]),
            _box_mesh(-0.27, 1.10, 0, 0.06, 0.28, 0.07, tint),
            _box_mesh(0.27, 1.10, 0, 0.06, 0.28, 0.07, tint),
        ]
        if meta_dict.get("weapon", "none") != "none":
            parts.append(_box_mesh(0.28, 1.05, 0.22, 0.03, 0.05, 0.20, [0.15, 0.15, 0.17]))
        return _merge_parts(parts)

    if kind == "light":
        if "cloud" in asset_id:
            return _merge_parts([
                _sphere_mesh(-0.35, 0.0, 0.0, 0.40, [0.90, 0.92, 0.96]),
                _sphere_mesh(0.15, 0.12, 0.05, 0.48, [0.94, 0.96, 1.0]),
                _sphere_mesh(0.55, -0.05, -0.05, 0.34, [0.86, 0.89, 0.94]),
            ])
        if "water" in asset_id:
            return _box_mesh(0, 0, 0, 1.0, 0.25, 1.0, [0.12, 0.52, 0.62])
        if "spot" in asset_id:
            return _merge_parts([
                _cyl_mesh(0, 0.45, 0, 0.22, 0.22, [0.25, 0.27, 0.30]),
                _cyl_mesh(0, -0.05, 0, 0.48, 0.35, [1.0, 0.92, 0.55]),
            ])
        return _merge_parts([
            _sphere_mesh(0, 0.2, 0, 0.32, [1.0, 0.90, 0.50]),
            _cyl_mesh(0, -0.22, 0, 0.15, 0.14, [0.35, 0.37, 0.40]),
        ])

    if kind == "gameplay":
        if asset_id == "milo_room":
            c = [0.28, 0.80, 0.62]
            return _merge_parts([
                _box_mesh(0, -0.45, 0, 0.8, 0.06, 0.8, c),
                _box_mesh(-0.76, 0.0, 0, 0.06, 0.45, 0.8, [0.35, 0.72, 0.58]),
                _box_mesh(0.0, 0.0, -0.76, 0.8, 0.45, 0.06, [0.35, 0.72, 0.58]),
            ])
        if asset_id == "milo_portal":
            return _merge_parts([
                _box_mesh(-0.55, 0, 0, 0.07, 0.85, 0.08, [0.95, 0.68, 0.16]),
                _box_mesh(0.55, 0, 0, 0.07, 0.85, 0.08, [0.95, 0.68, 0.16]),
                _box_mesh(0, 0.82, 0, 0.62, 0.07, 0.08, [0.95, 0.68, 0.16]),
                _box_mesh(0, 0, 0, 0.48, 0.75, 0.02, [0.25, 0.78, 0.98]),
            ])
        if "panel" in asset_id:
            col = [0.45, 0.82, 0.95] if "glass" in asset_id else [0.62, 0.42, 0.24]
            return _box_mesh(0, 0, 0, 0.8, 0.55, 0.04, col)
        if asset_id == "teleport_pad":
            return _merge_parts([
                _cyl_mesh(0, 0, 0, 0.65, 0.08, [0.22, 0.78, 1.0]),
                _cyl_mesh(0, 0.10, 0, 0.42, 0.04, [0.85, 0.96, 1.0]),
            ])
        if asset_id == "occluder":
            return _box_mesh(0, 0, 0, 0.9, 0.7, 0.18, [0.65, 0.22, 0.58])
        if asset_id == "player_spawn":
            return _merge_parts([
                _cyl_mesh(0, 0, 0, 0.55, 0.06, [0.20, 0.88, 0.42]),
                _sphere_mesh(0, 0.75, 0, 0.22, [0.88, 0.92, 0.95]),
            ])
        return _merge_parts([
            _cyl_mesh(0, 0, 0, 0.12, 0.55, [0.95, 0.78, 0.18]),
            _sphere_mesh(0, 0.62, 0, 0.22, [0.95, 0.42, 0.14]),
        ])

    if kind == "primitive":
        if asset_id == "prim_ramp":
            v = np.array([
                [-0.8, 0.0, -1.0], [0.8, 0.0, -1.0], [0.8, 0.0, 1.0], [-0.8, 0.0, 1.0],
                [-0.8, 0.75, 1.0], [0.8, 0.75, 1.0],
            ], dtype=np.float32)
            t = np.array([
                [0, 1, 5], [0, 5, 4], [1, 2, 5], [0, 4, 3], [3, 4, 5], [3, 5, 2],
            ], dtype=np.int32)
            c = np.tile(np.array([0.62, 0.64, 0.68], dtype=np.float32), (len(t), 1))
            return v, t, c
        if asset_id == "prim_stairs":
            parts = []
            for s in range(6):
                h = (s + 1) * 0.16
                parts.append(_box_mesh(0, h * 0.5, -0.75 + s * 0.30, 0.75, h * 0.5, 0.15, [0.62, 0.62, 0.60]))
            return _merge_parts(parts)
        if asset_id == "prim_cylinder":
            return _cyl_mesh(0, 0, 0, 0.55, 0.75, [0.58, 0.62, 0.68])
        if asset_id == "prim_sphere":
            return _sphere_mesh(0, 0, 0, 0.65, [0.58, 0.66, 0.78])
        if asset_id == "prim_floor":
            return _box_mesh(0, 0, 0, 1.0, 0.08, 1.0, [0.42, 0.44, 0.48])
        if asset_id == "prim_cover":
            return _box_mesh(0, 0, 0, 0.9, 0.45, 0.16, [0.86, 0.54, 0.18])
        return _box_mesh(0, 0, 0, 0.85, 0.60, 0.20, [0.56, 0.58, 0.60])

    if kind == "nature":
        if "rock" in asset_id:
            return _merge_parts([
                _sphere_mesh(0.0, 0.0, 0.0, 0.65, [0.46, 0.45, 0.43], rings=6, segs=8),
                _sphere_mesh(0.35, -0.15, 0.25, 0.38, [0.38, 0.44, 0.34], rings=5, segs=7),
            ])
        if "wood" in asset_id:
            return _cyl_mesh(0.0, 0.0, 0.0, 0.24, 0.85, [0.38, 0.25, 0.15])
        return _merge_parts([
            _cyl_mesh(0.0, -0.35, 0.0, 0.14, 0.55, [0.36, 0.24, 0.15]),
            _sphere_mesh(0.0, 0.42, 0.0, 0.62, [0.22, 0.50, 0.18]),
            _sphere_mesh(0.32, 0.20, 0.22, 0.42, [0.18, 0.44, 0.15]),
        ])

    # Default FBX cube badge
    return _merge_parts([
        _box_mesh(0, 0, 0, 0.62, 0.62, 0.62, [0.35, 0.56, 0.86]),
        _box_mesh(0, 0.68, 0, 0.40, 0.08, 0.40, [0.85, 0.72, 0.28]),
    ])


def thumb_path_for(project_root: Path, asset_id: str) -> Path:
    safe = "".join(c if (c.isalnum() or c in "_-") else "_" for c in asset_id)
    return project_root / "assets" / ".loco_thumbs" / f"{safe}.png"


def generate_thumbnail(project_root: Path, item, force: bool = False) -> Path:
    """Generates (if missing or stale) a 128x128 3D PNG thumbnail for an Asset Browser item."""
    out = thumb_path_for(project_root, item.asset_id)
    src_path = Path(item.path) if item.path else None

    if out.is_file() and not force:
        if not src_path or not src_path.is_file() or out.stat().st_mtime >= src_path.stat().st_mtime:
            return out

    meta_dict = {}
    if item.meta and item.meta.startswith("{"):
        try:
            meta_dict = json.loads(item.meta)
        except Exception:
            meta_dict = {}

    kind = item.kind
    v = t = c = None
    yaw, pitch = 35.0, 22.0
    accent = (0.28, 0.44, 0.68)

    try:
        if kind in ("wmesh", "weapon") or (kind == "prop" and src_path and src_path.suffix == ".wmesh" and src_path.is_file()):
            v, t, c = _load_wmesh_tris(src_path)
            if kind == "weapon":
                yaw, pitch = 68.0, 14.0
                accent = (0.72, 0.42, 0.18)
            else:
                yaw, pitch = 38.0, 24.0
                accent = (0.30, 0.58, 0.62)
        elif kind == "vehicle" and src_path and src_path.is_dir():
            paint_map = {
                "sedan": (0.18, 0.36, 0.68),
                "sports": (0.82, 0.14, 0.14),
                "coupe": (0.86, 0.56, 0.12),
                "hatchback": (0.18, 0.62, 0.38),
                "pickup": (0.62, 0.24, 0.14),
                "pickup_large": (0.25, 0.30, 0.38),
                "suv": (0.22, 0.42, 0.48),
                "suv_large": (0.18, 0.19, 0.22),
                "truck": (0.78, 0.78, 0.80),
            }
            v, t, c = _load_car_bin_tris(src_path, paint_rgb=paint_map.get(item.asset_id, (0.72, 0.18, 0.18)))
            yaw, pitch = 42.0, 18.0
            accent = (0.74, 0.24, 0.24)
        elif kind == "nature" and src_path and src_path.is_file():
            default_col = (0.24, 0.48, 0.20)
            if "rock" in item.asset_id:
                default_col = (0.48, 0.46, 0.44)
            elif "wood" in item.asset_id:
                default_col = (0.38, 0.26, 0.16)
            v, t, c = _load_gltf_tris(src_path, default_color=default_col)
            yaw, pitch = 32.0, 16.0
            accent = (0.22, 0.62, 0.30)
        else:
            v, t, c = _procedural_icon_tris(kind, item.asset_id, meta_dict)
            if kind == "npc":
                yaw, pitch = 22.0, 12.0
                accent = (0.58, 0.34, 0.72)
            elif kind == "light":
                accent = (0.82, 0.70, 0.22)
            elif kind == "gameplay":
                accent = (0.22, 0.72, 0.56)
    except Exception:
        v, t, c = _procedural_icon_tris(kind, item.asset_id, meta_dict)

    if v is None:
        v, t, c = _procedural_icon_tris(kind, item.asset_id, meta_dict)

    _render_triangles_to_png(v, t, c, out, yaw_deg=yaw, pitch_deg=pitch, accent=accent)
    return out


def render_fbx_thumbnail(project_root: Path, item) -> Path:
    """Imports an FBX into a temporary scene, renders its 3D thumbnail, and cleans up."""
    out = thumb_path_for(project_root, item.asset_id)
    src = Path(item.path)
    if not src.is_file():
        return out
    before = set(bpy.data.objects.keys())
    before_meshes = set(bpy.data.meshes.keys())
    try:
        bpy.ops.import_scene.fbx(filepath=str(src))
        added = [bpy.data.objects[n] for n in bpy.data.objects.keys() if n not in before]
        all_v, all_t, all_c = [], [], []
        base = 0
        for obj in added:
            if obj.type != "MESH" or not obj.data:
                continue
            me = obj.data
            me.calc_loop_triangles()
            if not me.loop_triangles:
                continue
            mw = obj.matrix_world
            verts = np.array([[p.x, p.z, -p.y] for p in (mw @ vert.co for vert in me.vertices)], dtype=np.float32)
            tris = np.array([[lt.vertices[0], lt.vertices[1], lt.vertices[2]] for lt in me.loop_triangles], dtype=np.int32)
            col = [0.64, 0.68, 0.76]
            if me.materials and me.materials[0]:
                dc = me.materials[0].diffuse_color
                col = [float(dc[0]), float(dc[1]), float(dc[2])]
            all_v.append(verts)
            all_t.append(tris + base)
            all_c.append(np.tile(np.array(col, dtype=np.float32), (len(tris), 1)))
            base += len(verts)
        if all_v:
            _render_triangles_to_png(
                np.concatenate(all_v, axis=0),
                np.concatenate(all_t, axis=0),
                np.concatenate(all_c, axis=0),
                out,
                yaw_deg=38.0,
                pitch_deg=20.0,
                accent=(0.32, 0.54, 0.84),
            )
    finally:
        for n in list(bpy.data.objects.keys()):
            if n not in before:
                bpy.data.objects.remove(bpy.data.objects[n], do_unlink=True)
        for n in list(bpy.data.meshes.keys()):
            if n not in before_meshes:
                bpy.data.meshes.remove(bpy.data.meshes[n], do_unlink=True)
    # Invalidate cached preview so UI picks up new PNG immediately
    _icon_cache.pop(item.asset_id, None)
    pcoll = _ensure_pcoll()
    if item.asset_id in pcoll:
        del pcoll[item.asset_id]
    return out


def get_asset_icon_id(project_root: Path, item) -> int:
    """Returns a Blender preview icon_id for the asset (loading cached PNG if present; 0 if missing)."""
    key = item.asset_id
    if key in _icon_cache:
        return _icon_cache[key]
    p = thumb_path_for(project_root, key)
    if not p.is_file():
        return 0
    pcoll = _ensure_pcoll()
    if key in pcoll:
        icon_id = pcoll[key].icon_id
    else:
        try:
            prev = pcoll.load(key, str(p), "IMAGE")
            icon_id = prev.icon_id
        except Exception:
            return 0
    _icon_cache[key] = icon_id
    return icon_id


def unregister():
    clear_preview_cache()
