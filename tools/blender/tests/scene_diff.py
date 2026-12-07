"""Compares two scene.json files the way the game reads them (no Blender needed).

Usage: python scene_diff.py a.json b.json [--quiet]
Prints one line per difference and "## DIFF <n>" at the end; exit code 1 when they differ.

Order inside a list does not matter (Blender walks objects in its own order); records are matched
by their content. Floats compare to 1e-3, quaternions q and -q are the same rotation, yaw angles
wrap at 2 pi, and fields that only describe where the file came from ("source") are skipped.
"""

import json
import math
import sys

TOL = 1e-3
SKIP_KEYS = {"source", "formatVersion"}
# Fields that hold angles in radians (compared modulo 2 pi).
ANGLE_KEYS = {"yaw", "playerYaw"}
# Values the game uses when a field is absent (src/world/SceneFormat.cpp): written or not, same level.
GAME_DEFAULTS = {
    ("panels", "color"): [0.45, 0.32, 0.2],
    ("panels", "strength"): 0.0,
}


def _is_default(path, key, value):
    for (section, k), dv in GAME_DEFAULTS.items():
        if k == key and path.startswith("." + section) and not diff(value, _canon(dv), ""):
            return True
    return False


def _canon(v, key=""):
    if isinstance(v, bool) or v is None or isinstance(v, str):
        return v
    if isinstance(v, (int, float)):
        f = float(v)
        if key in ANGLE_KEYS:
            f = math.atan2(math.sin(f), math.cos(f))
            if abs(f + math.pi) < 1e-4:
                f = math.pi
        r = round(f, 4)
        return 0.0 if abs(r) < 1e-4 else r
    if isinstance(v, list):
        if key in ("rot",) and len(v) == 4 and all(isinstance(x, (int, float)) for x in v):
            q = [float(x) for x in v]
            # q and -q are the same rotation: keep the one whose first non-zero part is positive
            for x in (q[3], q[0], q[1], q[2]):
                if abs(x) > 1e-4:
                    if x < 0:
                        q = [-y for y in q]
                    break
            return [_canon(x) for x in q]
        if key in ("dir", "normal") and len(v) == 3 and all(isinstance(x, (int, float)) for x in v):
            n = math.sqrt(sum(float(x) * float(x) for x in v)) or 1.0
            return [_canon(float(x) / n) for x in v]  # a direction: only where it points matters
        return [_canon(x, key) for x in v]
    if isinstance(v, dict):
        return {k: _canon(x, k) for k, x in sorted(v.items()) if k not in SKIP_KEYS}
    return v


def _key(rec):
    if isinstance(rec, dict):
        rec = {k: v for k, v in rec.items() if k != "guid"}
    return json.dumps(rec, sort_keys=True)


def diff(a, b, path="", out=None):
    out = [] if out is None else out
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k in SKIP_KEYS:
                continue
            if k == "guid" and (k not in a or k not in b):
                continue  # the exporter names records the source left unnamed
            if (k not in a and b[k] in ([], {})) or (k not in b and a[k] in ([], {})):
                continue
            if (k not in a and _is_default(path, k, b[k])) or (k not in b and _is_default(path, k, a[k])):
                continue
            if k not in a:
                out.append(f"{path}.{k}: only in second ({_short(b[k])})")
            elif k not in b:
                out.append(f"{path}.{k}: only in first ({_short(a[k])})")
            else:
                diff(a[k], b[k], f"{path}.{k}", out)
        return out
    if isinstance(a, list) and isinstance(b, list) and (any(isinstance(x, dict) for x in a + b)):
        ka = {}
        for x in a:
            ka.setdefault(_key(x), []).append(x)
        kb = {}
        for x in b:
            kb.setdefault(_key(x), []).append(x)
        only_a = []
        only_b = []
        for k in set(ka) | set(kb):
            na, nb = len(ka.get(k, [])), len(kb.get(k, []))
            only_a += ka.get(k, [])[: max(0, na - nb)]
            only_b += kb.get(k, [])[: max(0, nb - na)]
        if len(a) != len(b):
            out.append(f"{path}: {len(a)} records vs {len(b)}")
        # Pair leftovers by guid/name when possible so the report says which field changed.
        def ident(x):
            return x.get("guid") or x.get("name") or x.get("id") or "" if isinstance(x, dict) else ""

        by_id_b = {ident(x): x for x in only_b if ident(x)}
        for x in only_a:
            y = by_id_b.pop(ident(x), None) if ident(x) else None
            if y is None:
                # Same record within the tolerance (rounding put it in another bucket)?
                for cand in only_b:
                    if not diff(x, cand, ""):
                        y = cand
                        break
                if y is not None:
                    only_b.remove(y)
                    by_id_b.pop(ident(y), None)
                    continue
            if y is not None:
                only_b.remove(y)
                diff(x, y, f"{path}[{ident(x)}]", out)
            else:
                out.append(f"{path}: only in first {_short(x)}")
        for y in only_b:
            out.append(f"{path}: only in second {_short(y)}")
        return out
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool) and not isinstance(b, bool):
        if abs(float(a) - float(b)) > 2e-3 * max(1.0, abs(float(a)) * 1e-3):
            out.append(f"{path}: {a} != {b}")
        return out
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        for i, (x, y) in enumerate(zip(a, b)):
            diff(x, y, f"{path}[{i}]", out)
        return out
    if a != b:
        out.append(f"{path}: {_short(a)} != {_short(b)}")
    return out


def _short(v, n=160):
    s = json.dumps(v)
    return s if len(s) <= n else s[: n - 3] + "..."


def compare_files(pa, pb):
    with open(pa, encoding="utf-8") as f:
        a = _canon(json.load(f))
    with open(pb, encoding="utf-8") as f:
        b = _canon(json.load(f))
    return diff(a, b, "")


def main():
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    quiet = "--quiet" in sys.argv
    lines = compare_files(args[0], args[1])
    if not quiet:
        for ln in lines[:200]:
            print("  " + ln)
    print(f"## DIFF {len(lines)}")
    sys.exit(1 if lines else 0)


if __name__ == "__main__":
    main()
