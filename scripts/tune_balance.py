"""Search for the active body's balance tuning (ActiveBodyTuning) that keeps it on its feet.

Every candidate tuning is run through a set of headless scenarios (`loco_tests body ...`, one
process each, in parallel): standing still, deliberate steps, and shoves of three strengths from
eight directions. Each scenario prints a closing `#B result` line; its cost is low when the body
kept its balance, came to rest, took few steps and stayed upright, and high when it fell (higher
the sooner). The search is CMA-ES (Hansen's covariance matrix adaptation), the method physically
based controllers are commonly tuned with (Coros et al. 2010 tuned theirs the same way), over the
parameters in PARAMS, each mapped from [0, 1] onto its range.

    python scripts/tune_balance.py                      # search, from the current defaults
    python scripts/tune_balance.py --eval               # cost of the current defaults only
    python scripts/tune_balance.py --eval --set comGain=1.1 --set stepTime=0.3
    python scripts/tune_balance.py --validate best.json # held-out scenarios (other angles and strengths)

Every scenario runs from both standing poses: the Epic set's square stance and the UAL set's
staggered one. The best tuning found is written to <out>/best.json and the search's mean to
<out>/mean.json, as tuning keys; copy the values into ActiveBody.h by hand (the search never edits
the source).
"""

import argparse
import concurrent.futures as cf
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

import numpy as np

BUILD = r"C:\dev\_build\gta-loco"
EXE = os.path.join(BUILD, "RelWithDebInfo", "loco_tests.exe")
RUN_DIR = os.path.join(BUILD, "run")

# name, current default, low, high, log scale
PARAMS = [
    ("stanceHz", 4.0659, 3.0, 12.0, True),
    ("swingHz", 14.1786, 5.0, 18.0, True),
    ("stanceDamping", 2.1401, 1.0, 10.0, False),
    ("doubleDamping", 0.3733, 0.3, 4.0, True),
    ("comVelSmoothing", 0.0338, 0.01, 0.12, True),
    ("comDamping", 0.0476, 0.0, 0.3, False),
    ("comGain", 0.7567, 0.3, 2.5, True),
    ("supportMargin", 0.0439, -0.02, 0.08, False),
    ("legReach", 0.969, 0.92, 0.995, False),
    ("hipsRise", 0.3348, 0.05, 0.5, True),
    ("hipsDrop", 0.3453, 0.2, 2.0, True),
    ("hipsShift", 0.5325, 0.2, 3.0, True),
    ("stepTime", 0.2293, 0.18, 0.40, False),
    ("stepLift", 0.018, 0.005, 0.10, False),
    ("stepOvershoot", 0.0178, 0.0, 0.20, False),
    ("stanceWidth", 0.0979, 0.02, 0.25, False),
    ("landReach", 0.1856, 0.03, 0.30, False),
    ("stepAlternate", 0.2779, 0.1, 0.8, False),
    ("settleSpeed", 0.4094, 0.1, 0.7, False),
    ("shiftTime", 0.5159, 0.2, 1.0, False),
    ("shiftDone", 0.0866, 0.02, 0.12, False),
    ("shiftRate", 6.1736, 2.0, 10.0, True),
    ("shiftAbort", 0.0758, 0.01, 0.20, False),
    ("holdGain", 0.8719, 0.2, 1.5, True),
    ("gravityCompRamp", 0.2385, 0.02, 0.3, True),
]


class Scenario:
    def __init__(self, name, args, time_s, expect=0, step_w=0.5, weight=1.0, env=None):
        self.name, self.args, self.time, self.expect, self.step_w, self.weight = name, args, time_s, expect, step_w, weight
        self.env = env or {}


ANIMSET = {"LOCO_ANIMSET": "animsets/epic.json"}
# The other set's standing pose is a staggered stance, feet 0.5 m apart (the Epic one is square): a
# tuning has to hold both, or it only fits the one it was searched on.
UAL = {"LOCO_ANIMSET": "animsets/ual.json"}


def training_set():
    s = one_set(ANIMSET)
    for sc in one_set(UAL):
        sc.name, sc.weight = "ual:" + sc.name, sc.weight * 0.7
        s.append(sc)
    return s


def one_set(env):
    s = [Scenario("stand", ["-push", "0", "-still"], 3.0, expect=0, step_w=1.0)]
    steps = [
        ("stepR0", ["1", "0", "0"]), ("stepL0", ["0", "0", "0"]),
        ("stepRf", ["1", "0", "0.25"]), ("stepLf", ["0", "0", "0.25"]),
        ("stepRs", ["1", "-0.15", "0"]), ("stepLs", ["0", "0.15", "0"]),
    ]
    for name, a in steps:
        s.append(Scenario(name, ["-push", "0", "-still", "-step"] + a + ["0.5"], 4.0, expect=1))
    s.append(Scenario("stepRL", ["-push", "0", "-still", "-step", "1", "0", "0.2", "0.5", "-step", "0", "0", "0.2", "1.5"], 4.0, expect=2))
    for sc in s:
        sc.env = dict(env)
    for imp, w in ((20, 1.0), (40, 1.0), (60, 0.5)):
        for deg in range(0, 360, 45):
            s.append(Scenario(f"push{imp}@{deg}", ["-push", str(imp), "-dir", str(deg)], 4.0, expect=0, step_w=0.25, weight=w, env=env))
    return s


def validation_set():
    """Held out: shoves between the trained directions and strengths, from both standing poses."""
    s = []
    for prefix, env in (("", ANIMSET), ("ual:", UAL)):
        for imp in (30, 50):
            for deg in range(0, 360, 45):
                d = deg + 22.5
                s.append(Scenario(f"{prefix}push{imp}@{d}", ["-push", str(imp), "-dir", f"{d}"], 4.0, expect=0, step_w=0.25, env=env))
    return s


EXE_IN_USE = [EXE]  # a search runs a copy, so the tests can be rebuilt meanwhile
RESULT = re.compile(r"#B result (\w+) lost (\S+) steps (\d+) settled (\S+) tilt (\S+) hips (\S+) moved (\S+)")


def run(sc, sets):
    args = [EXE_IN_USE[0], "body", "-time", str(sc.time), "-t", "recoverTime=99"] + sc.args
    for k, v in sets.items():
        args += ["-t", f"{k}={v:.6g}"]
    env = dict(os.environ)
    env.update(sc.env)
    try:
        out = subprocess.run(args, cwd=RUN_DIR, env=env, capture_output=True, text=True, timeout=120).stdout
    except subprocess.TimeoutExpired:
        return None
    m = RESULT.search(out)
    if not m:
        return None
    kept, lost, steps, settled, tilt, hips, moved = m.groups()
    return {"kept": kept == "kept", "lost": float(lost), "steps": int(steps), "settled": float(settled),
            "tilt": float(tilt), "hips": float(hips), "moved": float(moved)}


def cost_of(sc, r):
    if r is None:
        return 30.0
    if not r["kept"]:
        return 10.0 + 10.0 * (1.0 - r["lost"] / sc.time)
    c = sc.step_w * max(0, r["steps"] - sc.expect)
    c += 1.0 * r["settled"] / sc.time if r["settled"] >= 0 else 3.0
    c += 4.0 * max(0.0, 0.76 - r["hips"])  # hips sank (standing: 0.83 m)
    c += 0.02 * max(0.0, r["tilt"] - 6.0)
    return c


def to_value(u):
    vals = {}
    for (name, _, lo, hi, lg), x in zip(PARAMS, u):
        x = min(max(x, 0.0), 1.0)
        vals[name] = math.exp(math.log(lo) + x * (math.log(hi) - math.log(lo))) if lg else lo + x * (hi - lo)
    return vals


def to_unit(vals):
    u = []
    for name, d, lo, hi, lg in PARAMS:
        v = vals.get(name, d)
        u.append((math.log(v) - math.log(lo)) / (math.log(hi) - math.log(lo)) if lg else (v - lo) / (hi - lo))
    return np.array(u)


def evaluate_many(candidates, scenarios, pool):
    """candidates: list of dicts of tuning keys. Returns (costs, per-candidate detail)."""
    jobs = {}
    for ci, sets in enumerate(candidates):
        for si, sc in enumerate(scenarios):
            jobs[pool.submit(run, sc, sets)] = (ci, si)
    results = [[None] * len(scenarios) for _ in candidates]
    for f in cf.as_completed(jobs):
        ci, si = jobs[f]
        results[ci][si] = f.result()
    costs, details = [], []
    wsum = sum(sc.weight for sc in scenarios)
    for ci in range(len(candidates)):
        per = [cost_of(sc, r) for sc, r in zip(scenarios, results[ci])]
        costs.append(sum(sc.weight * c for sc, c in zip(scenarios, per)) / wsum)
        details.append(list(zip([sc.name for sc in scenarios], per, results[ci])))
    return costs, details


def summary(detail):
    kept = sum(1 for _, _, r in detail if r and r["kept"])
    worst = sorted(detail, key=lambda t: -t[1])[:6]
    return f"kept {kept}/{len(detail)} | worst: " + ", ".join(f"{n} {c:.1f}" for n, c, _ in worst)


def table(detail):
    for name, c, r in detail:
        if r is None:
            print(f"  {name:14s} cost {c:5.2f}  (no result)")
        else:
            print(f"  {name:14s} cost {c:5.2f}  {'kept' if r['kept'] else 'LOST'} lost {r['lost']:5.2f} steps {r['steps']} "
                  f"settled {r['settled']:5.2f} tilt {r['tilt']:4.1f} hips {r['hips']:.3f} moved {r['moved']:.2f}")


def cma_search(x0, scenarios, pool, out, generations, sigma, lam, seed):
    rng = np.random.default_rng(seed)
    n = len(x0)
    mu = lam // 2
    w = np.log(mu + 0.5) - np.log(np.arange(1, mu + 1))
    w /= w.sum()
    mueff = 1.0 / np.sum(w ** 2)
    cc = (4 + mueff / n) / (n + 4 + 2 * mueff / n)
    cs = (mueff + 2) / (n + mueff + 5)
    c1 = 2 / ((n + 1.3) ** 2 + mueff)
    cmu = min(1 - c1, 2 * (mueff - 2 + 1 / mueff) / ((n + 2) ** 2 + mueff))
    damps = 1 + 2 * max(0.0, math.sqrt((mueff - 1) / (n + 1)) - 1) + cs
    chin = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
    mean = x0.copy()
    pc, ps = np.zeros(n), np.zeros(n)
    B, D = np.eye(n), np.ones(n)
    C = np.eye(n)
    best = (math.inf, None, None)
    evals = 0
    log = open(os.path.join(out, "log.txt"), "a", encoding="utf-8")
    for g in range(generations):
        t0 = time.time()
        z = rng.standard_normal((lam, n))
        y = z @ (B * D).T
        x = mean + sigma * y
        # Out of [0, 1]: evaluated at the nearest edge, plus a penalty that grows with the distance
        # (keeps the mean inside without distorting the distribution).
        clipped = np.clip(x, 0.0, 1.0)
        costs, details = evaluate_many([to_value(c) for c in clipped], scenarios, pool)
        costs = np.array(costs) + 5.0 * np.sum((x - clipped) ** 2, axis=1)
        evals += lam
        order = np.argsort(costs)
        if costs[order[0]] < best[0]:
            best = (float(costs[order[0]]), clipped[order[0]].copy(), details[order[0]])
            with open(os.path.join(out, "best.json"), "w", encoding="utf-8") as f:
                json.dump({k: round(v, 4) for k, v in to_value(best[1]).items()}, f, indent=1)
        old = mean
        mean = w @ x[order[:mu]]
        # The best single sample may only have been lucky; the mean is what the search believes in.
        with open(os.path.join(out, "mean.json"), "w", encoding="utf-8") as f:
            json.dump({k: round(v, 4) for k, v in to_value(np.clip(mean, 0.0, 1.0)).items()}, f, indent=1)
        dm = (mean - old) / sigma
        invsqrt = B @ np.diag(1 / D) @ B.T
        ps = (1 - cs) * ps + math.sqrt(cs * (2 - cs) * mueff) * (invsqrt @ dm)
        hsig = np.linalg.norm(ps) / math.sqrt(1 - (1 - cs) ** (2 * evals / lam)) / chin < 1.4 + 2 / (n + 1)
        pc = (1 - cc) * pc + hsig * math.sqrt(cc * (2 - cc) * mueff) * dm
        art = (x[order[:mu]] - old) / sigma
        C = (1 - c1 - cmu) * C + c1 * (np.outer(pc, pc) + (1 - hsig) * cc * (2 - cc) * C) + cmu * (art.T * w) @ art
        sigma *= math.exp((cs / damps) * (np.linalg.norm(ps) / chin - 1))
        C = np.triu(C) + np.triu(C, 1).T
        D2, B = np.linalg.eigh(C)
        D = np.sqrt(np.maximum(D2, 1e-20))
        line = (f"gen {g:3d} | best {costs[order[0]]:.3f} median {np.median(costs):.3f} | overall {best[0]:.3f} | "
                f"sigma {sigma:.3f} | {time.time() - t0:.0f}s | {summary(details[order[0]])}")
        print(line, flush=True)
        log.write(line + "\n")
        log.flush()
    log.close()
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--eval", action="store_true", help="only the cost of the defaults (with --set / --load)")
    ap.add_argument("--validate", default="", help="json of tuning keys to run on the held-out scenarios")
    ap.add_argument("--load", default="", help="json of tuning keys to start from")
    ap.add_argument("--set", action="append", default=[], help="key=value on top of the defaults")
    ap.add_argument("--gens", type=int, default=40)
    ap.add_argument("--sigma", type=float, default=0.15)
    ap.add_argument("--lam", type=int, default=16)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 8) - 4))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default=os.path.join(BUILD, "tune"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    start = {name: d for name, d, *_ in PARAMS}
    if a.load:
        start.update(json.load(open(a.load, encoding="utf-8")))
    if a.validate:
        start.update(json.load(open(a.validate, encoding="utf-8")))
    for kv in a.set:
        k, v = kv.split("=")
        start[k] = float(v)
    with cf.ThreadPoolExecutor(max_workers=a.jobs) as pool:
        if a.eval or a.validate:
            scen = validation_set() if a.validate else training_set()
            costs, details = evaluate_many([start], scen, pool)
            table(details[0])
            print(f"cost {costs[0]:.3f} | {summary(details[0])}")
            return
        snap = os.path.join(a.out, "loco_tests_search.exe")
        shutil.copy2(EXE, snap)
        EXE_IN_USE[0] = snap
        scen = training_set()
        base, bd = evaluate_many([start], scen, pool)
        print(f"start cost {base[0]:.3f} | {summary(bd[0])}", flush=True)
        best = cma_search(to_unit(start), scen, pool, a.out, a.gens, a.sigma, a.lam, a.seed)
        print(f"best {best[0]:.3f}")
        table(best[2])
        print(json.dumps({k: round(v, 4) for k, v in to_value(best[1]).items()}, indent=1))


if __name__ == "__main__":
    sys.exit(main())
