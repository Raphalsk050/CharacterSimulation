#!/usr/bin/env python3
"""bodylab - reads the body traces (tests/BodyTrace.h) and says, in few characters, what the body did.

It replaces watching a video: every bone, muscle and controller value of a shove test is on disk,
and this tool answers questions about it in text that is cheap to read.

  run   [filter] [-j N] [-o dir] [-t k=v ...]   record the balance cases, N processes side by side, then scan
  scan  [dir] [filter]                           every case against the checks: counts, worst cases, one line per case
  see   <case> [-from a] [-to b] [-rows p,q]     one case: events, a score (one row per joint angle), findings
  moves <case> [-from a] [-to b] [-min x]        every sizeable movement, in the order it happened
  strip <case> [-from a] [-to b] [-n 8] [-view side|back|top]   stick figures over time
  q     <case> chan,chan [-from a] [-to b] [-every s]            numbers (part columns as handL:cy)
  cmp   <tagA> <tagB>                            check counts of two recordings side by side (run ... -vs tagA -brief does it at once)
  chans <case>                                   the channel names

Score rows: digits 0-9 are the value between the row's lo and hi (printed at the end); time runs
left to right, the event row above marks what happened when. Angles in degrees, lengths in metres.
Space: +x left, +y up, +z forward, as the character stood before the blow.
"""
import json
import os
import subprocess
import sys
import time

import numpy as np

BUILD = "C:/dev/_build/gta-loco"
EXE = BUILD + "/RelWithDebInfo/loco_tests.exe"
RUN_DIR = BUILD + "/run"
TRACES = BUILD + "/traces"

PEL, CHEST, HEAD, UAL, UAR, FAL, FAR, THL, THR, SHL, SHR, FTL, FTR, SPINE, HDL, HDR = range(16)
PART = ["pel", "chest", "head", "uaL", "uaR", "faL", "faR", "thL", "thR", "shinL", "shinR", "footL", "footR", "spine", "handL", "handR"]
JOINT = {CHEST: "chest", HEAD: "neck", UAL: "shL", UAR: "shR", FAL: "elL", FAR: "elR", THL: "hipL", THR: "hipR", SHL: "kneeL", SHR: "kneeR",
         FTL: "ankL", FTR: "ankR", SPINE: "waist", HDL: "wrL", HDR: "wrR"}
STATE = ["anim", "jump", "air", "land", "action", "phys", "getup", "dead", "car"]
MODE = ["off", "balance", "fall", "airborne", "ground", "limp"]
# Fastest a joint turns in a reaction that is not a throw or a kick, rad/s.
HUMAN_SPEED = {"waist": 4, "chest": 4, "neck": 7, "shL": 12, "shR": 12, "elL": 16, "elR": 16, "wrL": 25, "wrR": 25, "hipL": 9, "hipR": 9,
               "kneeL": 13, "kneeR": 13, "ankL": 12, "ankR": 12}
GROUPS = {"armL": [UAL, FAL, HDL], "armR": [UAR, FAR, HDR], "legL": [THL, SHL, FTL], "legR": [THR, SHR, FTR], "head": [HEAD], "trunk": [SPINE, CHEST]}


# ---- quaternions (w, x, y, z), arrays of shape (N, 4) ----------------------------------------
def qmul(a, b):
    aw, ax, ay, az = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    bw, bx, by, bz = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw], -1)


def qconj(q):
    return q * np.array([1.0, -1.0, -1.0, -1.0])


def qrot(q, v):
    v = np.broadcast_to(np.asarray(v, float), q.shape[:-1] + (3,))
    u = q[..., 1:]
    w = q[..., :1]
    t = 2.0 * np.cross(u, v)
    return v + w * t + np.cross(u, t)


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)


def deg(x):
    return np.degrees(x)


# ---- a trace -----------------------------------------------------------------------------------
class Trace:
    def __init__(self, path):
        with open(path, "rb") as f:
            self.head = json.loads(f.readline())
            self.d = np.frombuffer(f.read(), dtype="<f4").reshape(self.head["rows"], self.head["cols"]).astype(np.float64)
        h = self.head
        self.name = h["case"]
        self.gi = {n: i for i, n in enumerate(h["globals"])}
        self.pi = {n: i for i, n in enumerate(h["partCols"])}
        self.ng, self.npc = len(h["globals"]), len(h["partCols"])
        self.t = self.d[:, 0] - h["zero"]
        self.n = len(self.t)
        self.dt = 1.0 / h["hz"]
        self.dir = np.array(h["dir"], float)
        self.across = np.array([self.dir[2], 0.0, -self.dir[0]])  # to the left of the push
        self.mass = np.array([p["mass"] for p in h["parts"]])
        self.parent = [p["parent"] for p in h["parts"]]
        self._ch = None

    def g(self, name):
        return self.d[:, self.gi[name]]

    def p(self, part, col, n=1):
        i = self.ng + part * self.npc + self.pi[col]
        return self.d[:, i] if n == 1 else self.d[:, i:i + n]

    def i_at(self, t):
        return int(np.clip(np.searchsorted(self.t, t), 0, self.n - 1))

    # -- phases --
    def state(self):
        return self.g("state").astype(int)

    def mode(self):
        return self.g("mode").astype(int)

    def events(self):
        ev = [(0.0, "HIT")]
        st, md, t = self.state(), self.mode(), self.t
        for i in range(1, self.n):
            if st[i] != st[i - 1]:
                ev.append((t[i], STATE[st[i]] if st[i] < len(STATE) else "?"))
            if md[i] != md[i - 1] and md[i] != 0:
                ev.append((t[i], MODE[md[i]]))
        if "rise" in self.gi:
            r = self.g("rise")
            ev += [(t[i], "rise") for i in range(1, self.n) if r[i] > 0 and r[i - 1] == 0]
        steps, swing = self.g("steps"), self.g("swing").astype(int)
        pl = [self.g("plantL"), self.g("plantR")]
        open_side = -1
        for i in range(1, self.n):
            if steps[i] > steps[i - 1] and swing[i] >= 0:
                if open_side >= 0:
                    ev.append((t[i], "land" + "LR"[open_side]))
                open_side = swing[i]
                ev.append((t[i], "lift" + "LR"[open_side]))
            elif open_side >= 0 and (swing[i] != open_side) and md[i] == 1:
                ev.append((t[i], "land" + "LR"[open_side]))
                open_side = -1
            elif open_side >= 0 and md[i] != 1:
                open_side = -1
        seen = set()
        for i in range(1, self.n):
            if md[i] in (2, 3, 4, 5):
                for part in range(16):
                    if part not in (FTL, FTR) and part not in seen and self.p(part, "touch")[i] > 0:
                        seen.add(part)
                        if len(seen) <= 3:
                            ev.append((t[i], "touch:" + PART[part]))
        return sorted(ev, key=lambda e: e[0])

    # -- derived channels --
    def ch(self):
        if self._ch is not None:
            return self._ch
        c = {}
        t = self.t
        pos = [self.p(i, "bx", 3) for i in range(16)]
        q = [self.p(i, "qw", 4) for i in range(16)]
        # rotation of each bone from how it stood at the start (the character space is upright there)
        R = [qmul(q[i], qconj(q[i][0:1])) for i in range(16)]
        up, fwd, left = np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), np.array([1.0, 0, 0])

        def tilt(Rq, name, world=True):
            u, f = qrot(Rq, up), qrot(Rq, fwd)
            c[name + ".pitch"] = deg(np.arctan2(u[:, 2], u[:, 1]))  # + forward
            c[name + ".roll"] = deg(np.arctan2(u[:, 0], u[:, 1]))   # + to the left
            c[name + ".yaw"] = deg(np.unwrap(np.arctan2(f[:, 0], f[:, 2])))  # + turned left

        com = self.g("comx"), self.g("comy"), self.g("comz")
        comv = np.stack([self.g("cvx"), self.g("cvy"), self.g("cvz")], -1)
        cxyz = np.stack(com, -1)
        c["com.push"] = (cxyz - cxyz[0]) @ self.dir
        c["com.side"] = (cxyz - cxyz[0]) @ self.across
        c["com.h"] = cxyz[:, 1]
        c["com.spd"] = np.linalg.norm(comv, axis=1)
        c["cp.out"] = np.where(self.mode() == 1, np.clip(self.g("cpOut"), -0.3, 1.0), np.nan)
        c["pel.h"] = pos[PEL][:, 1]
        c["head.h"] = pos[HEAD][:, 1]
        tilt(R[PEL], "pel")
        tilt(R[CHEST], "chest")
        tilt(R[HEAD], "head")
        uc = qrot(R[CHEST], up)
        c["chest.lean"] = deg(np.arctan2(uc @ self.dir, uc[:, 1]))     # + with the push
        c["chest.leanx"] = deg(np.arctan2(uc @ self.across, uc[:, 1]))  # + to the left of the push
        rel = qmul(qconj(R[PEL]), R[CHEST])
        u, f = qrot(rel, up), qrot(rel, fwd)
        c["spine.flex"] = deg(np.arctan2(u[:, 2], u[:, 1]))
        c["spine.side"] = deg(np.arctan2(u[:, 0], u[:, 1]))
        c["spine.twist"] = deg(np.arctan2(f[:, 0], f[:, 2]))
        rel = qmul(qconj(R[CHEST]), R[HEAD])
        u, f = qrot(rel, up), qrot(rel, fwd)
        c["neck.flex"] = deg(np.arctan2(u[:, 2], u[:, 1]))
        c["neck.side"] = deg(np.arctan2(u[:, 0], u[:, 1]))
        c["neck.turn"] = deg(np.arctan2(f[:, 0], f[:, 2]))
        for s, sd, ua, fa, hd, th, sh, ft in (("L", 1.0, UAL, FAL, HDL, THL, SHL, FTL), ("R", -1.0, UAR, FAR, HDR, THR, SHR, FTR)):
            a = unit(pos[fa] - pos[ua])
            b = unit(pos[hd] - pos[fa])
            d = qrot(qconj(R[CHEST]), a)
            c["sh" + s + ".up"] = deg(np.arccos(np.clip(-d[:, 1], -1, 1)))  # 0 hanging, 90 level, 180 overhead
            c["sh" + s + ".fwd"] = deg(np.arcsin(np.clip(d[:, 2], -1, 1)))
            c["sh" + s + ".out"] = deg(np.arcsin(np.clip(sd * d[:, 0], -1, 1)))
            c["el" + s] = deg(np.arccos(np.clip(np.sum(a * b, 1), -1, 1)))
            hrel = qrot(qconj(R[CHEST]), pos[hd] - pos[CHEST])
            c["hand" + s + ".out"], c["hand" + s + ".up"], c["hand" + s + ".fwd"] = sd * hrel[:, 0], hrel[:, 1], hrel[:, 2]
            a = unit(pos[sh] - pos[th])
            b = unit(pos[ft] - pos[sh])
            d = qrot(qconj(R[PEL]), a)
            c["hip" + s + ".fwd"] = deg(np.arcsin(np.clip(d[:, 2], -1, 1)))
            c["hip" + s + ".out"] = deg(np.arcsin(np.clip(sd * d[:, 0], -1, 1)))
            c["knee" + s] = deg(np.arccos(np.clip(np.sum(a * b, 1), -1, 1)))
            uf = qrot(R[ft], up)
            c["foot" + s + ".tilt"] = deg(np.arccos(np.clip(uf[:, 1], -1, 1)))
            c["foot" + s + ".h"] = pos[ft][:, 1] - pos[ft][0, 1]
            c["foot" + s + ".push"] = (pos[ft] - pos[ft][0]) @ self.dir
            c["foot" + s + ".side"] = (pos[ft] - pos[ft][0]) @ self.across
        # muscles
        w = [self.p(i, "wx", 3) for i in range(16)]
        for i, name in JOINT.items():
            ja, jt = self.p(i, "jx", 3), self.p(i, "tx", 3)
            mx = self.p(i, "mx")
            on = mx > 0
            tq = np.linalg.norm(self.p(i, "ux", 3), axis=1)
            c[name + ".spd"] = np.linalg.norm(w[i] - w[self.parent[i]], axis=1)  # rad/s
            c[name + ".err"] = np.where(on, deg(np.linalg.norm(ja - jt, axis=1)), np.nan)
            c[name + ".tq"] = np.where(on, tq, np.nan)
            c[name + ".max"] = np.where(on, mx, np.nan)
            c[name + ".sat"] = np.where(on, tq / np.maximum(mx, 1e-6), np.nan)
            c[name + ".aim"] = np.where(on, deg(np.linalg.norm(np.gradient(jt, axis=0), axis=1)) / self.dt, 0.0)  # deg/s the aim moves
            c[name + ".lim"] = np.abs(self.p(i, "ls")) + np.abs(self.p(i, "lt"))
            c[name + ".over"] = deg(self.p(i, "ov"))
            c[name + ".hz"] = np.where(on, self.p(i, "hz"), np.nan)
        c["sup"] = self.g("supTp") + self.g("supTc")
        v = [self.p(i, "vx", 3) for i in range(16)]
        c["ke"] = sum(0.5 * self.mass[i] * np.sum(v[i] ** 2, 1) for i in range(16))
        c["react"] = self.g("react")
        c["tiltc"] = self.g("tilt")
        self._ch = c
        self._w, self._pos, self._R = w, pos, R
        return c


def runs(mask):
    """[(i0, i1)] of the stretches where mask is true (i1 exclusive)."""
    m = np.concatenate([[False], np.asarray(mask, bool), [False]])
    d = np.diff(m.astype(int))
    return list(zip(np.where(d == 1)[0], np.where(d == -1)[0]))


def smooth(y, k=3):
    return y if k <= 1 else np.convolve(np.pad(y, k // 2, mode="edge"), np.ones(k) / k, mode="valid")


def reversals(v, band):
    """How many times a signal goes from above +band to below -band or back."""
    s = np.where(v > band, 1, np.where(v < -band, -1, 0))
    s = s[s != 0]
    return int(np.sum(s[1:] != s[:-1])) if len(s) > 1 else 0


def zigzag(y, thr):
    segs, i0, direction, iext = [], 0, 0, 0
    for i in range(1, len(y)):
        if np.isnan(y[i]):
            continue
        if direction == 0:
            if abs(y[i] - y[i0]) >= thr:
                direction, iext = np.sign(y[i] - y[i0]), i
        elif (y[i] - y[iext]) * direction > 0:
            iext = i
        elif (y[iext] - y[i]) * direction >= thr:
            segs.append((i0, iext))
            i0, direction, iext = iext, -direction, i
    if direction != 0 and iext > i0:
        segs.append((i0, iext))
    out = []
    for a, b in segs:  # trim the flat lead-in and tail
        d = y[b] - y[a]
        k = a
        while k < b and abs(y[k + 1] - y[a]) < 0.08 * abs(d):
            k += 1
        e = b
        while e > k and abs(y[e - 1] - y[b]) < 0.04 * abs(d):
            e -= 1
        out.append((k, e))
    return out


# ---- checks: things a body does not do ----------------------------------------------------------
class Finding:
    def __init__(self, code, t0, t1, score, text):
        self.code, self.t0, self.t1, self.score, self.text = code, t0, t1, score, text


def check(tr):
    c = tr.ch()
    t, dt, n = tr.t, tr.dt, tr.n
    st, md = tr.state(), tr.mode()
    out = []
    add = lambda code, i0, i1, score, text: out.append(Finding(code, t[min(i0, n - 1)], t[min(i1, n - 1)], score, text))
    phys = st == 5
    after = t > 0.05
    w, pos = tr._w, tr._pos
    wrel = {i: w[i] - w[tr.parent[i]] for i in JOINT}

    # 1. lying on the ground and the limbs go on moving
    rise = tr.g("rise") > 0 if "rise" in tr.gi else np.zeros(n, bool)
    for i0, i1 in runs(rise):
        # getting ready to rise: deliberate, but it must not be a thrash
        pk = max((float(np.max(c[JOINT[p] + ".spd"][i0:i1])), JOINT[p]) for p in JOINT)
        if pk[0] > 9.0:
            add("rise_thrash", i0, i1, pk[0] / 9.0, f"taking the get-up pose, {pk[1]} turns at {pk[0]:.1f} rad/s ({(i1 - i0) * dt:.2f} s of it)")
    for i0, i1 in runs(((md == 4) | (md == 5)) & ~rise):
        a = i0 + int(0.6 / dt)  # the landing itself
        if i1 - a < int(0.4 / dt):
            continue
        body = float(np.nanmax(c["com.spd"][a:i1]))
        for gname, parts in GROUPS.items():
            travel = sum(float(np.sum(c[JOINT[p] + ".spd"][a:i1]) * dt) for p in parts)
            peak = max(float(np.max(c[JOINT[p] + ".spd"][a:i1])) for p in parts)
            aim = sum(float(np.nansum(c[JOINT[p] + ".aim"][a:i1]) * dt) for p in parts)
            tq = max(float(np.nanmean(c[JOINT[p] + ".tq"][a:i1])) if np.any(~np.isnan(c[JOINT[p] + ".tq"][a:i1])) else 0.0 for p in parts)
            rev = max(max(reversals(wrel[p][a:i1, k], 0.4) for k in range(3)) for p in parts)
            if deg(travel) > 60.0 or peak > 2.5:
                last = a
                for p in parts:
                    idx = np.where(c[JOINT[p] + ".spd"][a:i1] > 0.5)[0]
                    if len(idx):
                        last = max(last, a + int(idx[-1]))
                add("moves_on_ground", a, i1, deg(travel) / 60.0,
                    f"{gname} turns {deg(travel):.0f} deg in all while lying (peak {peak:.1f} rad/s, {rev} reversals, still moving at {t[last]:.2f}); "
                    f"its aim moved {aim:.0f} deg ({'the controller drives it' if aim > 0.5 * deg(travel) else 'not driven: it flops'}), "
                    f"muscle {tq:.0f} N m, whole body at most {body:.2f} m/s")

    # 2. a joint that shakes
    win = int(0.5 / dt)
    for i, name in JOINT.items():
        best = None
        for a in range(0, n - win, win // 2):
            if not phys[a] or not phys[a + win - 1] or t[a] < 0.1:
                continue
            seg = wrel[i][a:a + win]
            k = int(np.argmax(np.ptp(seg, axis=0)))
            r = reversals(seg[:, k], 0.8)
            if r >= 4:
                amp = float(np.max(np.abs(seg[:, k])))
                if best is None or r * amp > best[0]:
                    best = (r * amp, a, r, amp)
        if best:
            _, a, r, amp = best
            hz = r / 2.0 / 0.5
            add("shakes", a, a + win, r / 4.0, f"{name} reverses {r} times in 0.5 s (~{hz:.0f} Hz, up to {amp:.1f} rad/s, ~{deg(amp / (6.28 * hz)):.0f} deg) "
                                              f"in {MODE[md[a]]}, muscle {np.nanmean(c[name + '.tq'][a:a + win]):.0f} of {np.nanmean(c[name + '.max'][a:a + win]):.0f} N m")

    # 3. a part that changes its turning speed in one tick (a pop)
    hit_part = tr.head["part"]
    ev = tr.events()
    for i in range(16):
        dw = np.linalg.norm(np.diff(w[i], axis=0), axis=1)
        dw[: tr.i_at(0.08) + 1] = 0.0 if i == hit_part or True else dw[: tr.i_at(0.08) + 1]
        k = int(np.argmax(dw))
        if dw[k] > 10.0:
            near = min(ev, key=lambda e: abs(e[0] - t[k + 1]))
            what = f"at '{near[1]}'" if abs(near[0] - t[k + 1]) < 0.12 else f"in {MODE[md[k + 1]]}/{STATE[st[k + 1]]}"
            add("pop", k, k + 1, dw[k] / 10.0, f"{PART[i]} changes its turning speed by {dw[k]:.0f} rad/s in one tick, {what}")

    # 4. faster than a person moves that joint
    on_feet = (md == 1) & after
    for i, name in JOINT.items():
        v = np.where(on_feet, c[name + ".spd"], 0.0)
        v[: tr.i_at(0.12)] = 0.0
        k = int(np.argmax(v))
        if v[k] > HUMAN_SPEED[name]:
            add("too_fast", k, k, v[k] / HUMAN_SPEED[name], f"{name} at {v[k]:.1f} rad/s on its feet (a person: up to ~{HUMAN_SPEED[name]})")

    # 5. joints that do not move at all while the body is thrown about
    a, b = tr.i_at(0.0), tr.i_at(1.2)
    moved = float(np.nanmax(np.abs(c["com.push"][a:b]))) if b > a else 0.0
    if moved > 0.06 and np.all(md[a + 2:b] == 1):
        stiff = []
        for name, chans in (("neck", ["neck.flex", "neck.side", "neck.turn"]), ("spine", ["spine.flex", "spine.side", "spine.twist"]),
                            ("elbows", ["elL", "elR"]), ("knees", ["kneeL", "kneeR"]), ("shoulders", ["shL.up", "shR.up"])):
            rng = max(float(np.ptp(c[x][a:b])) for x in chans)
            if rng < 3.0:
                stiff.append(f"{name} {rng:.1f}")
        if stiff:
            add("rigid", a, b, len(stiff), f"the body moved {moved:.2f} m and these turned less than 3 deg in 1.2 s: {', '.join(stiff)}")

    # 6. the aim of an arm moves before a nerve could have carried the news
    for name in ("shL", "shR"):
        i = [k for k, v in JOINT.items() if v == name][0]
        jt = tr.p(i, "tx", 3)
        a = tr.i_at(0.0)
        b = tr.i_at(0.08)
        if b > a + 1 and np.all(tr.p(i, "mx")[a + 1:b + 1] > 0):
            turn = deg(float(np.linalg.norm(jt[b] - jt[a + 1])))
            if turn > 12.0 and tr.head["kind"] != 2:
                add("no_latency", a, b, turn / 12.0, f"{name} is aimed {turn:.0f} deg away within 0.08 s of the blow (a reaction starts after 0.08-0.15 s)")

    # 7. a muscle at its limit for long, or aimed where it cannot get
    for i, name in JOINT.items():
        for i0, i1 in runs(np.nan_to_num(c[name + ".sat"]) > 0.92):
            if (i1 - i0) * dt >= 0.3 and md[i0] in (1, 2):
                add("saturated", i0, i1, (i1 - i0) * dt / 0.3, f"{name} muscle at its full {np.nanmean(c[name + '.max'][i0:i1]):.0f} N m for {(i1 - i0) * dt:.2f} s in {MODE[md[i0]]} "
                                                               f"(aim {np.nanmean(c[name + '.err'][i0:i1]):.0f} deg away)")
        for i0, i1 in runs((np.nan_to_num(c[name + ".err"]) > 35.0) & (md == 1)):
            if (i1 - i0) * dt >= 0.35:
                add("aim_unreached", i0, i1, (i1 - i0) * dt / 0.35, f"{name} stays {np.nanmean(c[name + '.err'][i0:i1]):.0f} deg from its aim for {(i1 - i0) * dt:.2f} s on its feet "
                                                                    f"(muscle {np.nanmean(c[name + '.sat'][i0:i1]) * 100:.0f}% used)")

    # 8. a joint pressed against its anatomical stop
    for i, name in JOINT.items():
        for i0, i1 in runs((c[name + ".over"] > 6.0) & phys):
            if (i1 - i0) * dt >= 0.12:
                add("past_limit", i0, i1, float(np.max(c[name + ".over"][i0:i1])) / 6.0,
                    f"{name} {np.max(c[name + '.over'][i0:i1]):.0f} deg past its limit for {(i1 - i0) * dt:.2f} s in {MODE[md[i0]]}")
        for i0, i1 in runs((c[name + ".lim"] > 80.0) & (md == 1)):
            if (i1 - i0) * dt >= 0.25:
                add("on_the_stop", i0, i1, (i1 - i0) * dt / 0.25, f"{name} leans on its joint stop ({np.mean(c[name + '.lim'][i0:i1]):.0f} N m) for {(i1 - i0) * dt:.2f} s on its feet")

    # 9. sunk into the ground
    for i in range(16):
        sh = tr.head["parts"][i]
        r = sh["radius"] if sh["shape"] in (1, 2) else min(sh["half"])
        y = tr.p(i, "cy")
        k = int(np.argmin(y))
        if y[k] < r - 0.05:
            add("in_ground", k, k, (r - y[k]) / 0.05, f"{PART[i]} centre {y[k]:+.2f} m, its half thickness is {r:.2f}: {(r - y[k]) * 100:.0f} cm into the ground, in {MODE[md[k]]}")

    # 10. planted feet that slide or stand on an edge
    for s, ft in (("L", FTL), ("R", FTR)):
        planted = (tr.g("plant" + s) > 0) & (md == 1) & (tr.g("swing") != (0 if s == "L" else 1))
        v = np.linalg.norm(tr.p(ft, "vx", 3)[:, [0, 2]], axis=1)
        for i0, i1 in runs(planted & (v > 0.3)):
            dist = float(np.sum(v[i0:i1]) * dt)
            if dist > 0.06:
                add("foot_slides", i0, i1, dist / 0.06, f"foot {s} slides {dist:.2f} m while planted")
        for i0, i1 in runs(planted & (c["foot" + s + ".tilt"] > 18.0)):
            if (i1 - i0) * dt > 0.25:
                add("foot_on_edge", i0, i1, (i1 - i0) * dt / 0.25, f"foot {s} planted but tipped {np.max(c['foot' + s + '.tilt'][i0:i1]):.0f} deg for {(i1 - i0) * dt:.2f} s")

    # 10b. steps a leg cannot take: the swing foot faster or further than a person's
    sw = tr.g("swing").astype(int)
    for side, s, ft in ((0, "L", FTL), (1, "R", FTR)):
        v = np.linalg.norm(tr.p(ft, "vx", 3)[:, [0, 2]], axis=1)
        for i0, i1 in runs((sw == side) & (md == 1)):
            if i1 - i0 < 3:
                continue
            travel = float(np.linalg.norm(pos[ft][i1 - 1][[0, 2]] - pos[ft][i0][[0, 2]]))
            pk = float(np.max(v[i0:i1]))
            if pk > 6.0:
                add("swing_too_fast", i0, i1, pk / 6.0, f"foot {s} swings at up to {pk:.1f} m/s ({travel:.2f} m in {(i1 - i0) * dt:.2f} s); a recovery step peaks at 3-5 m/s")
            if travel > 1.05:
                add("step_too_long", i0, i1, travel / 1.05, f"foot {s} travels {travel:.2f} m in one step ({(i1 - i0) * dt:.2f} s); a lunge moves a foot ~1 m at most")

    # 11. out of balance and neither falling nor stepping: held by the outside torque
    hung = (md == 1) & (tr.g("swing") < 0) & (np.nan_to_num(c["cp.out"]) > 0.05)
    for i0, i1 in runs(hung):
        if (i1 - i0) * dt >= 0.4:
            add("hangs", i0, i1, (i1 - i0) * dt / 0.4, f"capture point {np.nanmean(c['cp.out'][i0:i1]):.2f} m outside the feet for {(i1 - i0) * dt:.2f} s with no step and no fall; "
                                                       f"outside torque {np.mean(c['sup'][i0:i1]):.0f} N m, trunk lean {np.mean(np.abs(c['chest.lean'][i0:i1])):.0f} deg")
    bal = md == 1
    if np.sum(bal) > 10:
        m, pk = float(np.mean(c["sup"][bal])), float(np.max(c["sup"][bal]))
        if pk > 60.0:
            add("outside_torque", int(np.argmax(np.where(bal, c["sup"], 0))), int(np.argmax(np.where(bal, c["sup"], 0))), pk / 60.0,
                f"a torque from outside the body: mean {m:.0f}, peak {pk:.0f} N m while balancing (a hip gives ~150 at most; nothing outside exists)")

    # 12. a movement at one constant speed (a rate limit showing)
    for name in ("chest.pitch", "chest.roll", "chest.yaw", "head.yaw", "head.pitch", "shL.up", "shR.up", "shL.fwd", "shR.fwd", "pel.h", "spine.twist"):
        y = smooth(c[name], 3)
        v = np.gradient(y) / dt
        scale = 0.25 if name == "pel.h" else 25.0
        k = int(0.25 / dt)
        best = None
        for a in range(tr.i_at(0.1), n - k):
            if not np.all(md[a:a + k] == 1):
                continue
            seg = v[a:a + k]
            mean = float(np.mean(seg))
            if abs(mean) > scale and float(np.std(seg)) < 0.07 * abs(mean):
                b = a + k
                while b < n and md[b] == 1 and abs(v[b] - mean) < 0.1 * abs(mean):
                    b += 1
                if best is None or b - a > best[1] - best[0]:
                    best = (a, b, mean)
        if best:
            a, b, mean = best
            add("ramp", a, b, (b - a) * dt / 0.25, f"{name} moves at a constant {mean:+.1f}/s for {(b - a) * dt:.2f} s ({y[a]:.1f} -> {y[min(b, n - 1)]:.1f}): a rate limit, not a muscle")

    # 13. the hand-over to the animation and back
    for i in range(1, n):
        if st[i] != st[i - 1] and t[i] > 0.2:
            a, b = max(i - 3, 0), min(i + 9, n - 1)
            jump = max(float(np.max(np.linalg.norm(np.diff(pos[p][a:b], axis=0), axis=1))) / dt for p in (HDL, HDR, HEAD, FTL, FTR))
            before = max(float(np.linalg.norm(tr.p(p, "vx", 3)[max(i - 4, 0)])) for p in (HDL, HDR, HEAD, FTL, FTR))
            if jump > before + 1.2:
                add("switch_jump", i, b, (jump - before) / 1.2, f"at '{STATE[st[i]]}' a hand, foot or the head jumps to {jump:.1f} m/s (it was at {before:.1f} just before)")

    # 14. where the body ends: not back in its stance
    if st[-1] == 0 and st[0] == 0 and tr.head["outcome"] == "kept":
        odd = []
        for name in ("chest.pitch", "chest.roll", "spine.twist", "head.pitch", "head.roll", "shL.up", "shR.up", "elL", "elR", "kneeL", "kneeR"):
            d = float(c[name][-1] - c[name][0])
            if abs(d) > 12.0:
                odd.append(f"{name} {d:+.0f}")
        if odd:
            add("ends_odd", n - 1, n - 1, len(odd), "back in the animation but not as it stood: " + ", ".join(odd))
    return sorted(out, key=lambda f: -f.score)


# ---- views --------------------------------------------------------------------------------------
SCORE_ROWS = ["com.push", "com.side", "com.h", "cp.out", "sup", "ke", "chest.lean", "chest.leanx", "chest.yaw", "spine.flex", "spine.side", "spine.twist",
              "head.pitch", "head.roll", "head.yaw", "shL.up", "shL.fwd", "shL.out", "elL", "shR.up", "shR.fwd", "shR.out", "elR",
              "hipL.fwd", "hipL.out", "kneeL", "footL.h", "footL.tilt", "hipR.fwd", "hipR.out", "kneeR", "footR.h", "footR.tilt"]
MIN_SPAN = {"com.push": 0.1, "com.side": 0.1, "com.h": 0.1, "cp.out": 0.1, "sup": 60, "ke": 20, "footL.h": 0.06, "footR.h": 0.06}
EV_MARK = {"rise": "u", "HIT": "H", "liftL": "l", "liftR": "r", "landL": "L", "landR": "R", "fall": "F", "ground": "G", "limp": "X", "getup": "U", "anim": "A", "phys": "P",
           "airborne": "^", "balance": "B", "dead": "X"}


def window(tr, args):
    a = float(args.get("from", tr.t[0]))
    b = float(args.get("to", tr.t[-1]))
    return tr.i_at(a), tr.i_at(b) + 1


def header(tr):
    h = tr.head
    kind = ["shove", "thrown", "shot", "off a climb"][h["kind"]]
    return (f"{tr.name}: {kind} on {PART[h['part']]}, {h['impulse']:.0f} N s, pushes towards ({h['dir'][0]:+.2f} left, {h['dir'][2]:+.2f} fwd), "
            f"dv {h['dv']:.2f} m/s = {100 * h['dv'] / h['limit']:.0f}% of what a person takes -> {h['outcome']}; {tr.t[0]:.2f}..{tr.t[-1]:.2f} s")


def events_line(tr, i0=0, i1=None):
    i1 = i1 or tr.n
    return " | ".join(f"{t:.2f} {e}" for t, e in tr.events() if tr.t[i0] <= t <= tr.t[i1 - 1])


def score(tr, args):
    c = tr.ch()
    i0, i1 = window(tr, args)
    width = int(args.get("w", 96))
    rows = SCORE_ROWS
    if "rows" in args:
        rows = []
        for p in args["rows"].split(","):  # an exact name, or "elL.*" for everything of that joint
            rows += [r for r in c if r == p or (p.endswith("*") and r.startswith(p[:-1]))]
    edges = np.linspace(i0, i1, width + 1).astype(int)
    span = tr.t[i1 - 1] - tr.t[i0]
    # ruler and events
    ruler, marks = [" "] * width, [" "] * width
    step = 0.1 if span <= 3 else 0.5 if span <= 12 else 1.0
    k = np.ceil(tr.t[i0] / step)
    while k * step <= tr.t[i1 - 1]:
        col = int((k * step - tr.t[i0]) / max(span, 1e-6) * (width - 1))
        lab = f"{k * step:g}"
        if all(ruler[col + j] == " " for j in range(min(len(lab) + 1, width - col))):
            for j, ch in enumerate(lab):
                if col + j < width:
                    ruler[col + j] = ch
        k += 1
    for t, e in tr.events():
        if tr.t[i0] <= t <= tr.t[i1 - 1]:
            col = int((t - tr.t[i0]) / max(span, 1e-6) * (width - 1))
            m = EV_MARK.get(e, "t" if e.startswith("touch") else "?")
            while col < width - 1 and marks[col] != " ":
                col += 1
            marks[col] = m
    print(f"{'t (s)':12s}{''.join(ruler)}")
    print(f"{'events':12s}{''.join(marks)}  H hit l/r lift L/R land F fall G ground U getup A anim t touch")
    for r in rows:
        y = c[r][i0:i1]
        if np.all(np.isnan(y)):
            continue
        lo, hi = float(np.nanmin(y)), float(np.nanmax(y))
        ms = MIN_SPAN.get(r, 0.3 if (".h" in r or ".out" in r and r.startswith("hand")) else 20.0)
        if hi - lo < ms:
            mid = 0.5 * (hi + lo)
            lo, hi = mid - ms / 2, mid + ms / 2
        s = []
        for j in range(width):
            seg = y[edges[j] - i0:max(edges[j + 1], edges[j] + 1) - i0]
            if len(seg) == 0 or np.all(np.isnan(seg)):
                s.append(".")
            else:
                s.append(str(int(np.clip(round((np.nanmean(seg) - lo) / (hi - lo) * 9), 0, 9))))
        fmt = ".2f" if abs(hi) < 10 and abs(lo) < 10 else ".0f"
        print(f"{r:12s}{''.join(s)}  {lo:{fmt}}..{hi:{fmt}}")


def moves(tr, args):
    c = tr.ch()
    i0, i1 = window(tr, args)
    scale = float(args.get("min", 1.0))
    out = []
    for name in SCORE_ROWS + ["pel.h", "neck.turn", "neck.flex"]:
        if name in ("sup", "ke", "cp.out"):
            continue
        y = smooth(np.where(np.isnan(c[name]), 0.0, c[name])[i0:i1], 3)
        thr = (0.05 if (name.startswith("com") or name.endswith(".h")) else 10.0) * scale
        for a, b in zigzag(y, thr):
            v = np.abs(np.gradient(y[a:b + 1])) / tr.dt if b > a + 1 else np.array([abs(y[b] - y[a]) / tr.dt])
            mean = abs(y[b] - y[a]) / max((b - a) * tr.dt, tr.dt)
            out.append((tr.t[i0 + a], tr.t[i0 + b], name, y[a], y[b], float(np.max(v)), float(np.max(v)) / max(mean, 1e-6), abs(y[b] - y[a]) / thr))
    out.sort(key=lambda m: m[0])
    top = int(args.get("n", 60))
    if len(out) > top:
        keep = sorted(out, key=lambda m: -m[7])[:top]
        out = sorted(keep, key=lambda m: m[0])
    print("t0-t1  channel  from->to (change)  peak/s  peak:mean (a reach is ~1.9; 1.0-1.2 is a ramp)")
    md = tr.mode()
    for t0, t1, name, a, b, pk, ratio, _ in out:
        f = ".2f" if (name.startswith("com") or name.endswith(".h")) else ".0f"
        print(f"{t0:5.2f}-{t1:5.2f} {MODE[md[tr.i_at(t0)]][:3]} {name:12s} {a:{f}}->{b:{f}} ({b - a:+{f}}) pk {pk:{f}} r{ratio:.1f}")


def strip(tr, args):
    tr.ch()
    pos, R = tr._pos, tr._R
    i0, i1 = window(tr, args)
    nf = int(args.get("n", 8))
    view = args.get("view", "side")
    W, H, sy = 22, 12, 0.165
    sx = sy / 2.0
    idx = np.linspace(i0, i1 - 1, nf).astype(int)
    frames = []
    for i in idx:
        g = [[" "] * W for _ in range(H)]
        centre = pos[PEL][i]

        def proj(p):
            if view == "side":
                h = p[2] - centre[2]
            elif view == "top":
                h = -(p[0] - centre[0])
            else:
                h = -(p[0] - centre[0])  # from behind: its left is on the left
            v = (p[2] - centre[2]) if view == "top" else p[1]
            if view == "top":
                return int(round(W / 2 + h / sx)), int(round(H / 2 - v / sy))
            return int(round(W / 2 + h / sx)), int(round(H - 1 - v / sy))

        def line(a, b, ch):
            for k in np.linspace(0, 1, 14):
                x, y = proj(a + (b - a) * k)
                if 0 <= x < W and 0 <= y < H:
                    g[y][x] = ch

        toe = lambda ft: pos[ft][i] + qrot(R[ft][i:i + 1], [0, -0.06, 0.17])[0]
        order = [(THR, SHR, "R"), (SHR, FTR, "R"), (UAR, FAR, "r"), (FAR, HDR, "r"), (PEL, SPINE, "#"), (SPINE, CHEST, "#"), (CHEST, HEAD, "#"),
                 (THL, SHL, "L"), (SHL, FTL, "L"), (UAL, FAL, "l"), (FAL, HDL, "l")]
        for a, b, ch in order:
            line(pos[a][i], pos[b][i], ch)
        line(pos[FTR][i], toe(FTR), "R")
        line(pos[FTL][i], toe(FTL), "L")
        hx, hy = proj(pos[HEAD][i] + qrot(R[HEAD][i:i + 1], [0, 0.12, 0.02])[0])
        if 0 <= hx < W and 0 <= hy < H:
            g[hy][hx] = "O"
        if tr.g("prop")[i] > 0:
            px, py = proj(np.array([tr.g("px")[i], tr.g("py")[i], tr.g("pz")[i]]))
            if 0 <= px < W and 0 <= py < H:
                g[py][px] = "*"
        frames.append(["".join(r) for r in g])
    md = tr.mode()
    per = int(args.get("per", 6))
    axis = {"side": "side view, forward is to the right", "back": "seen from behind, its left is on the left", "top": "from above, forward is up, its left is on the left"}[view]
    print(f"{axis}; L/l left leg/arm, R/r right, # trunk, O head, * the thing thrown; each frame is centred on the pelvis")
    for k in range(0, nf, per):
        chunk = range(k, min(k + per, nf))
        print(" ".join(f"{tr.t[idx[j]]:5.2f}s {MODE[md[idx[j]]][:4]:<4s}".ljust(W) for j in chunk))
        for r in range(H):
            print("|".join(frames[j][r] for j in chunk).rstrip())
        if view != "top":
            print("|".join("-" * W for _ in chunk))


def see(tr, args):
    print(header(tr))
    i0, i1 = window(tr, args)
    print("events: " + events_line(tr, i0, i1))
    if "noscore" not in args:
        score(tr, args)
    findings(tr, args)


def findings(tr, args):
    fs = check(tr)
    if "all" in args:
        for f in sorted(fs, key=lambda f: f.t0):
            print(f"  ! {f.code} [{f.t0:.2f}-{f.t1:.2f}] {f.text}")
        return
    by = {}
    for f in fs:
        by.setdefault(f.code, []).append(f)
    print(f"findings: {len(fs)} of {len(by)} kinds (worst of each; -all lists every one in time order)")
    for code, xs in sorted(by.items(), key=lambda kv: -kv[1][0].score):
        more = f" (+{len(xs) - 1}: " + " ".join(f"{x.t0:.2f}" for x in sorted(xs[1:], key=lambda x: x.t0)[:8]) + ")" if len(xs) > 1 else ""
        print(f"  ! {code} [{xs[0].t0:.2f}-{xs[0].t1:.2f}] {xs[0].text}{more}")


def query(tr, chans, args):
    c = tr.ch()
    i0, i1 = window(tr, args)
    every = max(int(round(float(args.get("every", 0.1)) / tr.dt)), 1)
    names = []
    for p in chans.split(","):
        names += [k for k in c if k == p or (p.endswith("*") and k.startswith(p[:-1]))] or ([p] if p in tr.gi or ":" in p else [])
    wd = [max(len(x), 6) for x in names]
    print("t     mode " + " ".join(f"{x:>{w}s}" for x, w in zip(names, wd)))
    md = tr.mode()
    for i in range(i0, i1, every):
        vals = [c[x][i] if x in c else tr.p(PART.index(x.split(":")[0]), x.split(":")[1])[i] if ":" in x else tr.g(x)[i] for x in names]
        print(f"{tr.t[i]:5.2f} {MODE[md[i]][:4]:4s} " + " ".join(f"{v:{w}.{1 if abs(v) >= 10 else 2}f}" for v, w in zip(vals, wd)))


# ---- many cases ---------------------------------------------------------------------------------
def find(case, d=None):
    d = d or latest_dir()
    path = os.path.join(d, case + ".trc")
    if os.path.exists(path):
        return path
    hits = sorted(f for f in os.listdir(d) if f.endswith(".trc") and case in f)
    if not hits:
        sys.exit(f"no trace matching '{case}' in {d}")
    return os.path.join(d, hits[0])


def latest_dir():
    p = os.path.join(TRACES, "latest.txt")
    return open(p).read().strip() if os.path.exists(p) else TRACES


def scan(d, flt="", per_case=True, brief=False):
    files = sorted(f for f in os.listdir(d) if f.endswith(".trc") and flt in f)
    tally, rows = {}, []
    for f in files:
        tr = Trace(os.path.join(d, f))
        tr.ch()
        fs = check(tr)
        codes = {}
        for x in fs:
            codes.setdefault(x.code, []).append(x)
        for code, xs in codes.items():
            e = tally.setdefault(code, [0, 0, None, None])
            e[0] += 1
            e[1] += len(xs)
            if e[2] is None or xs[0].score > e[2].score:
                e[2], e[3] = xs[0], tr.name
        rows.append((tr.name, tr.head["outcome"], tr.head["dv"] / tr.head["limit"], codes))
    oc = {}
    for _, o, _, _ in rows:
        oc[o[:4]] = oc.get(o[:4], 0) + 1
    with open(os.path.join(d, "checks.json"), "w") as f:
        json.dump({"n": len(files), "outcomes": oc, "checks": {k: [v[0], v[1]] for k, v in tally.items()},
                   "cases": {name: [o[:4], sorted(codes)] for name, o, _, codes in rows}}, f)
    print(f"{len(files)} cases in {d}: " + ", ".join(f"{k} {v}" for k, v in sorted(oc.items())))
    if brief:
        return
    print("cases  hits  check            worst case: what")
    for code, (nc, nh, worst, name) in sorted(tally.items(), key=lambda kv: -kv[1][0]):
        print(f"{nc:5d} {nh:5d}  {code:16s} {name} [{worst.t0:.2f}-{worst.t1:.2f}] {worst.text}")
    if per_case:
        print("case  outcome  share%  checks(hits)")
        for name, outcome, share, codes in rows:
            print(f"{name:24s} {outcome[:4]:4s} {share * 100:3.0f}  " + " ".join(f"{k}({len(v)})" if len(v) > 1 else k for k, v in sorted(codes.items())))


def cmp(a, b):
    """Check counts of two recordings side by side: cases (hits), and which cases changed outcome."""
    A, B = [json.load(open(os.path.join(TRACES, x, "checks.json"))) for x in (a, b)]
    print(f"{a} -> {b}   outcomes: {A['outcomes']} -> {B['outcomes']}")
    for k in sorted(set(A["checks"]) | set(B["checks"]), key=lambda k: -(A["checks"].get(k, [0])[0])):
        x, y = A["checks"].get(k, [0, 0]), B["checks"].get(k, [0, 0])
        mark = "" if x == y else ("  better" if (y[0], y[1]) < (x[0], x[1]) else "  WORSE")
        print(f"  {k:16s} {x[0]:3d} ({x[1]:3d}) -> {y[0]:3d} ({y[1]:3d}){mark}")
    ch = [f"{n}: {A['cases'][n][0]}->{B['cases'][n][0]}" for n in A["cases"] if n in B["cases"] and A["cases"][n][0] != B["cases"][n][0]]
    print("outcome changed: " + (", ".join(ch) if ch else "none"))


def run(flt, args, sets):
    tag = args.get("o", time.strftime("%m%d_%H%M%S"))
    d = os.path.join(TRACES, tag)
    os.makedirs(d, exist_ok=True)
    j = int(args.get("j", 16))
    env = dict(os.environ)
    env["LOCO_ANIMSET"] = args.get("animset", "animsets/novo.json")
    procs = []
    t0 = time.time()
    for i in range(j):
        cmd = [EXE, "balance"] + ([flt] if flt else []) + ["-v", "-trace", d.replace("\\", "/"), "-shard", f"{i}/{j}"]
        for kv in sets:
            cmd += ["-t", kv]
        procs.append(subprocess.Popen(cmd, cwd=RUN_DIR, env=env, stdout=open(os.path.join(d, f"audit_{i:02d}.txt"), "w"), stderr=subprocess.STDOUT))
    for p in procs:
        p.wait()
    with open(os.path.join(TRACES, "latest.txt"), "w") as f:
        f.write(d)
    print(f"recorded in {time.time() - t0:.1f} s -> {d}")
    scan(d, "", "quiet" not in args, "brief" in args)
    if "vs" in args:
        cmp(args["vs"], tag)


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(__doc__)
    cmd, rest = a[0], a[1:]
    args, posn, sets = {}, [], []
    i = 0
    while i < len(rest):
        if rest[i] == "-t":
            sets.append(rest[i + 1])
            i += 2
        elif rest[i].startswith("-") and not rest[i][1:2].isdigit():
            if i + 1 < len(rest) and (not rest[i + 1].startswith("-") or rest[i + 1][1:2].isdigit() or rest[i + 1][1:2] == "."):
                args[rest[i][1:]] = rest[i + 1]
                i += 2
            else:
                args[rest[i][1:]] = "1"
                i += 1
        else:
            posn.append(rest[i])
            i += 1
    if cmd == "run":
        return run(posn[0] if posn else "", args, sets)
    if cmd == "cmp":
        return cmp(posn[0], posn[1])
    if cmd == "scan":
        d = posn[0] if posn and os.path.isdir(posn[0]) else latest_dir()
        flt = posn[-1] if posn and not os.path.isdir(posn[-1]) else ""
        return scan(d, flt, "quiet" not in args)
    if not posn:
        sys.exit("which case?")
    tr = Trace(find(posn[0], args.get("d")))
    if cmd == "see":
        see(tr, args)
    elif cmd == "moves":
        print(header(tr))
        moves(tr, args)
    elif cmd == "strip":
        print(header(tr))
        strip(tr, args)
    elif cmd == "q":
        query(tr, posn[1], args)
    elif cmd == "chans":
        print(" ".join(tr.ch().keys()))
        print("globals: " + " ".join(tr.gi.keys()))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
