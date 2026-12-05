"""Numbers on baked weapon meshes, so a bake can be judged without looking at it.

    python tools/blender/check_wmesh.py <file.wmesh or dir> [...]

Per (piece, material): triangles, bounds (cm), triangles thinner than 1e-10 m^2, triangles whose
corner normals point away from their face (shading that looks inside out), and normals that are
not unit length. The material is the index into the materials of the <id>.json beside the file.
"""
import struct
import sys
from pathlib import Path

PIECES = ["Body", "Slide", "Charger", "Magazine", "Trigger"]


def read(path):
    data = Path(path).read_bytes()
    if data[:4] != b"WMSH":
        raise ValueError(f"{path}: not a weapon mesh")
    version, recipe_hash, count = struct.unpack_from("<III", data, 4)
    if version != 2:
        raise ValueError(f"{path}: version {version}, not 2")
    at = 16
    chunks = []
    for _ in range(count):
        piece, mat, _, nv, ni = struct.unpack_from("<BBHII", data, at)
        at += 12
        verts = struct.unpack_from(f"<{nv * 8}f", data, at)
        at += nv * 32
        index = struct.unpack_from(f"<{ni}I", data, at)
        at += ni * 4
        chunks.append((piece, mat, [verts[i * 8 : i * 8 + 6] for i in range(nv)], index))
    return version, recipe_hash, chunks


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def check(path):
    version, recipe_hash, chunks = read(path)
    print(f"{Path(path).name}: version {version}, recipe {recipe_hash:08x}, {len(chunks)} chunks")
    total = 0
    for piece, mat, verts, index in chunks:
        lo = [min(v[k] for v in verts) * 100 for k in range(3)]
        hi = [max(v[k] for v in verts) * 100 for k in range(3)]
        thin = flipped = badn = 0
        for v in verts:
            if abs(dot(v[3:], v[3:]) - 1.0) > 0.01:
                badn += 1
        for t in range(0, len(index), 3):
            a, b, c = verts[index[t]], verts[index[t + 1]], verts[index[t + 2]]
            n = cross(sub(b[:3], a[:3]), sub(c[:3], a[:3]))
            if dot(n, n) < 1e-20:
                thin += 1
                continue
            avg = (a[3] + b[3] + c[3], a[4] + b[4] + c[4], a[5] + b[5] + c[5])
            if dot(n, avg) < 0.0:
                flipped += 1
        tris = len(index) // 3
        total += tris
        print(
            f"  {PIECES[piece]:9s} material {mat:2d} {tris:6d} tris  x {lo[0]:6.2f}..{hi[0]:6.2f}  y {lo[1]:6.2f}..{hi[1]:6.2f}  z {lo[2]:6.2f}..{hi[2]:6.2f} cm"
            f"  thin {thin}  flipped {flipped}  bad normals {badn}"
        )
    print(f"  total {total} triangles")


def main():
    for arg in sys.argv[1:]:
        p = Path(arg)
        for f in sorted(p.glob("*.wmesh")) if p.is_dir() else [p]:
            check(f)


if __name__ == "__main__":
    main()
