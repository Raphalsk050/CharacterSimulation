#pragma once
// TestKit - tiny headless test harness: run the Simulation with scripted controls, collect
// distributions of the character's quality metrics, assert on them, print one line per check.
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "sim/Simulation.h"
#include "world/WeaponBake.h"

namespace kit {

using namespace loco;

constexpr float kDt = 1.0f / 60.0f;

struct Stat {
    std::vector<float> v;
    void               Add(float x) { v.push_back(x); }
    bool               Empty() const { return v.empty(); }
    float Mean() const {
        if (v.empty()) return 0.0f;
        double s = 0.0;
        for (float x : v) s += x;
        return static_cast<float>(s / v.size());
    }
    float Max() const { return v.empty() ? 0.0f : *std::max_element(v.begin(), v.end()); }
    float Min() const { return v.empty() ? 0.0f : *std::min_element(v.begin(), v.end()); }
    float Pct(float p) const {
        if (v.empty()) return 0.0f;
        std::vector<float> s = v;
        std::sort(s.begin(), s.end());
        return s[static_cast<size_t>(p * (s.size() - 1))];
    }
};

// Distributions of everything Character::Metrics() reports, over a run.
struct Recorder {
    Stat slide, footError, penetration, stretch, poseSpeed, poseAccel, aimError, speedError, handError, headTilt, speed, pelvis;
    Stat gripError, roll, stockGap, aimMiss, muzzleInWall, itemGap, recoil, wallBlock, supportError, upperLeak, eyeOffSight;
    Stat plateGap, plateIn;  // a shouldered long gun's butt plate against the skin
    int  plateOff = 0;       // steady aimed ticks with no shoulder behind the plate
    int  frames = 0, nanFrames = 0;
    int  resteps = 0, restepsFrom = -1;  // corrective steps of a planted foot during the recording

    void Sample(const Character& c) {
        const auto& m = c.Metrics();
        ++frames;
        if (restepsFrom < 0) restepsFrom = c.Debug().resteps;
        resteps = c.Debug().resteps - restepsFrom;
        for (int s = 0; s < 2; ++s) {
            if (m.footPlanted[s]) slide.Add(m.footSlide[s]);  // every planted tick, the perfectly still ones too
            footError.Add(std::abs(m.footError[s]));
            penetration.Add(std::min(m.footError[s], 0.0f));
            stretch.Add(m.legStretch[s]);
            handError.Add(m.handError[s]);
        }
        poseSpeed.Add(m.poseSpeed);
        poseAccel.Add(m.poseAccel);
        // LOCO_ACCEL_TRACE=<rad/s2>: every tick the pose turns faster than that, said: when, which
        // bone, what the body was doing (the feet's locks and steps, the height over the ground).
        if (static const float over = std::getenv("LOCO_ACCEL_TRACE") ? static_cast<float>(std::atof(std::getenv("LOCO_ACCEL_TRACE"))) : 0.0f; over > 0.0f && m.poseAccel > over) {
            const auto& d = c.Debug();
            const glm::vec3 fl = d.footTarget[0] - c.Position(), fr = d.footTarget[1] - c.Position();
            std::printf("## accel t %5.2f %6.0f rad/s2 %-9s state %d v %.1f y %.2f lock %d%d contact %.0f%.0f pelvis %.3f | L %.2f %.2f %.2f R %.2f %.2f %.2f stretch %.3f %.3f%c", static_cast<float>(frames) / 60.0f,
                        m.poseAccel, d.accelBone >= 0 ? c.Skel()[d.accelBone].name.c_str() : "-", static_cast<int>(c.State()), glm::length(c.Velocity()), c.Position().y, d.locked[0] ? 1 : 0, d.locked[1] ? 1 : 0,
                        d.contact[0], d.contact[1], m.pelvisOffset, fl.x, fl.y, fl.z, fr.x, fr.y, fr.z, m.legStretch[0], m.legStretch[1], 10);
        }
        if (c.Aiming()) aimError.Add(m.aimErrorDeg);
        gripError.Add(m.gripError);
        muzzleInWall.Add(m.muzzleInWall);
        recoil.Add(m.recoil);
        wallBlock.Add(m.wallBlock);
        itemGap.Add(std::max(m.itemGap[0], m.itemGap[1]));
        supportError.Add(m.handError[kLeft]);
        if (m.eyeOffSight >= 0.0f) eyeOffSight.Add(m.eyeOffSight);
        if (m.weaponRollDeg > 0.0f || m.aimMiss > 0.0f) {
            roll.Add(m.weaponRollDeg);
            aimMiss.Add(m.aimMiss);
            if (m.stockGap > 0.0f) {
                stockGap.Add(m.stockGap);
                if (m.plateIn > -0.5f) plateGap.Add(m.plateGap), plateIn.Add(m.plateIn);
                else ++plateOff;
            }
        }
        speedError.Add(m.speedError);
        upperLeak.Add(m.upperLeak);
        headTilt.Add(m.headTilt);
        pelvis.Add(m.pelvisOffset);
        speed.Add(glm::length(Flatten(c.Velocity())));
        for (const auto& g : c.Globals()) {
            if (!std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w + g.rot.x + g.rot.y + g.rot.z)) {
                ++nanFrames;
                break;
            }
        }
    }
};

struct Report {
    std::string scenario, prefix;  // prefix: the case inside a matrix scenario
    int         passed = 0, failed = 0;
    bool        quiet = false;     // matrix scenarios print only failures and one summary line per case

    void Info(const char* key, float value, const char* unit = "") {
        if (!quiet) std::printf("##   %-34s %10.4f %s\n", Key(key).c_str(), value, unit);
    }
    // value must be <= limit
    void Max(const char* key, float value, float limit, const char* unit = "") { Check(key, value, value <= limit, "<=", limit, unit); }
    void Min(const char* key, float value, float limit, const char* unit = "") { Check(key, value, value >= limit, ">=", limit, unit); }
    void Near(const char* key, float value, float target, float tol, const char* unit = "") {
        bool ok = std::abs(value - target) <= tol;
        if (!ok || !quiet) std::printf("## %s %-34s %10.4f %s (want %.3f +- %.3f)\n", ok ? "  ok" : "FAIL", Key(key).c_str(), value, unit, target, tol);
        ok ? ++passed : ++failed;
    }
    void True(const char* key, bool ok) {
        if (!ok || !quiet) std::printf("## %s %-34s\n", ok ? "  ok" : "FAIL", Key(key).c_str());
        ok ? ++passed : ++failed;
    }
    // One line of numbers for a case (always printed).
    void Summary(const char* text) { std::printf("##   %-44s %s\n", prefix.c_str(), text); }

   private:
    std::string Key(const char* key) const { return prefix.empty() ? std::string(key) : prefix + ": " + key; }
    void        Check(const char* key, float value, bool ok, const char* op, float limit, const char* unit) {
        if (!ok || !quiet) std::printf("## %s %-34s %10.4f %s (want %s %.3f)\n", ok ? "  ok" : "FAIL", Key(key).c_str(), value, unit, op, limit);
        ok ? ++passed : ++failed;
    }
};

struct Scenario {
    const char*                               name;
    std::function<void(Simulation&, Report&)> run;
};

using Script = std::function<PlayerControls(float t)>;

// Steps the simulation for `seconds`, sampling the player's metrics every tick.
inline void Run(Simulation& sim, float seconds, const Script& script, Recorder* rec = nullptr, const std::function<void(float)>& each = {}) {
    int n = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < n; ++i) {
        float t = static_cast<float>(i) * kDt;
        sim.Step(script ? script(t) : PlayerControls{}, kDt);
        if (rec) rec->Sample(sim.Player());
        if (each) each(t);
    }
}

// Bend at each of the three joints of a finger (degrees), read from where its bones point.
inline void FingerBends(const Skeleton& sk, const std::vector<Xform>& g, int side, int f, float out[3]) {
    const auto& m = sk.Map();
    int         a = m.finger[side][f][0], b = m.finger[side][f][1], c = m.finger[side][f][2];
    out[0] = out[1] = out[2] = 0.0f;
    if (a < 0 || b < 0 || c < 0) return;
    int       base = sk[a].parent;
    glm::vec3 d0   = base == m.hand[side] ? g[a].pos - g[m.hand[side]].pos : g[a].pos - g[base].pos;
    glm::vec3 d1 = g[b].pos - g[a].pos, d2 = g[c].pos - g[b].pos;
    glm::vec3 d3 = g[c].rot * (glm::conjugate(sk[c].bindGlobal.rot) * (sk[c].bindGlobal.pos - sk[b].bindGlobal.pos));
    auto      bend = [](glm::vec3 u, glm::vec3 v) { return Degrees(std::acos(std::clamp(glm::dot(glm::normalize(u), glm::normalize(v)), -1.0f, 1.0f))); };
    out[0]         = bend(d0, d1);
    out[1]         = bend(d1, d2);
    out[2]         = bend(d2, d3);
}

// The triangles of a weapon's model as it rests (every piece), in its frame: what is drawn.
// handle: only those near the grip the hand closes on.
struct ModelSurface {
    std::vector<glm::vec3> corners;
    std::vector<glm::vec4> spheres;  // each triangle's middle and the radius round its corners

    static const ModelSurface& Of(WeaponModel model, bool handle = false) {
        static std::map<int, ModelSurface> made;
        const int key = static_cast<int>(model) * 2 + (handle ? 1 : 0);
        auto      it  = made.find(key);
        if (it != made.end()) return it->second;
        ModelSurface                 s;
        const glm::vec3              grip = PropLibrary::Weapon(model).grip;
        const std::vector<glm::vec3> all  = WeaponBakes::Get(model).Corners({WeaponPiece::Body, WeaponPiece::Slide, WeaponPiece::Charger, WeaponPiece::Magazine, WeaponPiece::Trigger});
        for (size_t t = 0; t + 2 < all.size(); t += 3) {
            const glm::vec3 c = (all[t] + all[t + 1] + all[t + 2]) / 3.0f;
            if (handle && glm::distance(c, grip) > 0.07f) continue;
            s.corners.insert(s.corners.end(), {all[t], all[t + 1], all[t + 2]});
            s.spheres.emplace_back(c, std::max({glm::distance(c, all[t]), glm::distance(c, all[t + 1]), glm::distance(c, all[t + 2])}));
        }
        return made.emplace(key, std::move(s)).first->second;
    }

    // How far p is from the surface: + outside, - inside (by the side of the nearest triangle).
    float Distance(const glm::vec3& p) const {
        float best = 1e9f, sign = 1.0f, lean = 0.0f;
        for (size_t t = 0; t < spheres.size(); ++t) {
            const glm::vec4& sp = spheres[t];
            if (glm::distance(p, glm::vec3(sp)) - sp.w > best + 1e-6f) continue;
            const glm::vec3 a = corners[t * 3], b = corners[t * 3 + 1], c = corners[t * 3 + 2];
            const glm::vec3 q = Closest(p, a, b, c);
            const float     d = glm::distance(p, q);
            const glm::vec3 n = glm::cross(b - a, c - a);
            const float     l = glm::length(n);
            if (l < 1e-12f) continue;
            const float side = glm::dot(p - q, n / l);
            // (where two triangles are as near, at the edge they share, the one p is more clearly on a side of)
            if (d < best - 1e-7f || (d <= best + 1e-7f && std::abs(side) > lean)) best = d, sign = side < 0.0f ? -1.0f : 1.0f, lean = std::abs(side);
        }
        return best * sign;
    }

    static glm::vec3 Closest(const glm::vec3& p, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
        const glm::vec3 ab = b - a, ac = c - a, ap = p - a;
        const float     d1 = glm::dot(ab, ap), d2 = glm::dot(ac, ap);
        if (d1 <= 0.0f && d2 <= 0.0f) return a;
        const glm::vec3 bp = p - b;
        const float     d3 = glm::dot(ab, bp), d4 = glm::dot(ac, bp);
        if (d3 >= 0.0f && d4 <= d3) return b;
        const float vc = d1 * d4 - d3 * d2;
        if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) return a + ab * (d1 / (d1 - d3));
        const glm::vec3 cp = p - c;
        const float     d5 = glm::dot(ab, cp), d6 = glm::dot(ac, cp);
        if (d6 >= 0.0f && d5 <= d6) return c;
        const float vb = d5 * d2 - d1 * d6;
        if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) return a + ac * (d2 / (d2 - d6));
        const float va = d3 * d6 - d5 * d4;
        if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
        const float den = 1.0f / (va + vb + vc);
        return a + ab * (vb * den) + ac * (vc * den);
    }
};

// The same two measures against the model itself (the drawn weapon) rather than its boxes.
inline float InModel(WeaponModel model, const glm::vec3& p) { return std::max(0.0f, 0.009f - ModelSurface::Of(model).Distance(p)); }
inline float OffModelGrip(WeaponModel model, const glm::vec3& p) { return std::abs(ModelSurface::Of(model, true).Distance(p) - 0.009f); }

// How far a finger bone (9 mm round its line from `from` to `to`, in the weapon's frame) is from
// just touching the model's grip, either way. (Its joints alone do not tell: on a rounded handle a
// straight bone touches with its middle and its ends stand off.)
inline float BoneOffModelGrip(WeaponModel model, const glm::vec3& from, const glm::vec3& to) {
    const ModelSurface& s     = ModelSurface::Of(model, true);
    float               least = 1.0f;
    for (int i = 0; i <= 8; ++i) least = std::min(least, s.Distance(from + (to - from) * (static_cast<float>(i) / 8.0f)));
    return std::abs(least - 0.009f);
}

// The far end of a finger bone: the next joint, or past the last one its tip (as the hand's own
// wrap takes it, Character::WrapFingers).
inline glm::vec3 FingerBoneEnd(const Skeleton& sk, const std::vector<Xform>& g, Side s, int f, int k) {
    const auto& m = sk.Map();
    const int   b = m.finger[s][f][k];
    if (k < 2 && m.finger[s][f][k + 1] >= 0) return g[m.finger[s][f][k + 1]].pos;
    const int prev = m.finger[s][f][std::max(k - 1, 0)];
    return g[b].Apply(glm::conjugate(sk[b].bindGlobal.rot) * ((sk[b].bindGlobal.pos - sk[prev].bindGlobal.pos) * 0.8f));
}

// How far into the weapon's boxes (Props.h WeaponPart) a finger bone of radius 9 mm reaches: 0 when it only touches.
inline float InWeapon(bool rifle, const glm::vec3& p) {
    float deepest = 0.0f;
    for (const WeaponPart& part : PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol)) deepest = std::max(deepest, 0.009f - PartDistance(part, p));
    return deepest;
}

// How far a finger bone is from just touching the grip box (either way).
inline float OffGrip(bool rifle, const glm::vec3& p) { return std::abs(PartDistance(PropLibrary::Parts(rifle ? WeaponKind::Rifle : WeaponKind::Pistol).front(), p) - 0.009f); }

inline PlayerControls Move(float forward, float right = 0.0f) {
    PlayerControls c;
    c.move = {right, forward};
    return c;
}

// The standard quality gates for a stretch of locomotion.
inline void GaitChecks(Report& r, const Recorder& rec, float slideP95 = 0.25f, float accelMax = 900.0f, float headTilt = 28.0f, float stretchMax = 1.02f) {
    r.True("no NaN in pose", rec.nanFrames == 0);
    r.Max("foot slide p95", rec.slide.Pct(0.95f), slideP95, "m/s");
    r.Info("foot slide mean", rec.slide.Mean(), "m/s");
    r.Info("corrective steps", static_cast<float>(rec.resteps));
    r.Max("foot error p95", rec.footError.Pct(0.95f), 0.04f, "m");
    r.Min("foot penetration min", rec.penetration.Min(), -0.05f, "m");
    r.Max("leg stretch max", rec.stretch.Max(), stretchMax);
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), accelMax, "rad/s2");
    r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
    r.Info("pose speed max", rec.poseSpeed.Max(), "rad/s");
    r.Max("head tilt p95", rec.headTilt.Pct(0.95f), headTilt, "deg");
    r.Info("anim/capsule speed err mean", rec.speedError.Mean(), "m/s");
}

// The pose acceleration a clip has on its own, played at `rate` times its pace: per tick the
// fastest change of any bone's turning speed, as CharacterMetrics::poseAccel measures it (trunk,
// neck, arms, legs). (ScenariosMatch.cpp)
Stat ClipAccel(const loco::Clip& c, const loco::Skeleton& sk, float rate = 1.0f);

}  // namespace kit
