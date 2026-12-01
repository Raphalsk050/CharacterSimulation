"""What each part of the body does when it meets the ground, from bodylab traces.

    python scripts/impact.py <tag>            # the table, every case of the run
    python scripts/impact.py <tag> -case shot_pistol_head   # each landing of one case

For each part's first touch while the body is falling, down or dead: how fast it came down,
how fast it goes up again within a quarter of a second (a person's limb landing on a hard floor
comes back up at 10 to 30% of the speed it came down at; a head or a trunk at less), and how
much of its speed is left 0.05, 0.1 and 0.2 s later (a limb that lands does not stop in one tick:
it slides, rolls and settles over a few tenths of a second).
"""
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bodylab as bl

GROUPS = {"trunk": ["pel", "spine", "chest"], "head": ["head"], "arm": ["uaL", "uaR", "faL", "faR"], "hand": ["handL", "handR"],
          "leg": ["thL", "thR", "shinL", "shinR"]}


def landings(tr):
    md, t = tr.mode(), tr.t
    out = []
    for part, name in enumerate(bl.PART):
        if name.startswith("foot"):
            continue
        touch = tr.p(part, "touch")
        v = tr.p(part, "vx", 3)
        idx = [i for i in range(4, tr.n - 16) if touch[i] > 0 and touch[i - 1] == 0 and md[i] in (2, 3, 4, 5)]
        if not idx:
            continue
        i = idx[0]
        down = float(max(-v[i - 3:i + 1, 1].max(), -v[i - 3:i + 1, 1].min(), 0.0))
        down = float(max(0.0, (-v[i - 3:i + 1, 1]).max()))
        before = float(np.linalg.norm(v[i - 3:i + 1], axis=1).max())
        up = float(max(0.0, v[i + 1:i + 16, 1].max()))
        left = [float(np.linalg.norm(v[i + k]) / max(before, 1e-6)) for k in (3, 6, 12)]
        out.append((name, t[i], down, up, before, left))
    return out


def main():
    tag = sys.argv[1]
    only = sys.argv[sys.argv.index("-case") + 1] if "-case" in sys.argv else None
    root = os.path.join("C:/dev/_build/gta-loco/traces", tag)
    rows = {g: [] for g in GROUPS}
    for path in sorted(glob.glob(os.path.join(root, "*.trc"))):
        case = os.path.splitext(os.path.basename(path))[0]
        if only and case != only:
            continue
        tr = bl.Trace(path)
        for name, t, down, up, before, left in landings(tr):
            if only:
                print("%-6s t %5.2f  down %5.2f m/s  up again %5.2f  speed before %5.2f, left after 0.05/0.1/0.2 s: %3.0f%% %3.0f%% %3.0f%%" % (name, t, down, up, before, left[0] * 100, left[1] * 100, left[2] * 100))
            if down < 1.0:
                continue
            for g, names in GROUPS.items():
                if name in names:
                    rows[g].append((up / down, left[0], left[1], left[2], down))
    if only:
        return
    print("part    landings  came down   back up / down   speed left after 0.05 s   0.1 s   0.2 s   (medians; landings at 1 m/s or more)")
    for g, r in rows.items():
        if not r:
            continue
        a = np.array(r)
        print("%-6s %9d %9.2f %15.2f %24.0f%% %6.0f%% %6.0f%%" % (g, len(r), np.median(a[:, 4]), np.median(a[:, 0]), np.median(a[:, 1]) * 100, np.median(a[:, 2]) * 100, np.median(a[:, 3]) * 100))
        print("##IMPACT %s n=%d bounce=%.3f left005=%.3f left01=%.3f left02=%.3f" % (g, len(r), np.median(a[:, 0]), np.median(a[:, 1]), np.median(a[:, 2]), np.median(a[:, 3])))


if __name__ == "__main__":
    main()
