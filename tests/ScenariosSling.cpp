// The guns carried on the body: the rifle on its strap on the back (Sling.h) and the pistol in its
// holster on the belt (Pendulum.h). Each swings as the body moves under it and no further than a
// gun on a strap or in a holster does, never goes into the body, and keeps doing so through what
// a body does brusquely: a sprint started and stopped, a turn right round, a jump, a fall on any
// side and getting up, a jump across the map (a teleport), the gun taken out and put back, death.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

glm::vec3 OnSegment(const glm::vec3& a, const glm::vec3& b, const glm::vec3& p) {
    const glm::vec3 ab = b - a;
    const float     l2 = glm::dot(ab, ab);
    if (l2 < 1e-12f) return a;
    return a + ab * std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f);
}

// Points along each gun, in its frame (+Z the muzzle): butt (or the back of the slide) to muzzle.
const std::vector<glm::vec3> kRiflePoints  = {{0.0f, 0.0f, -0.41f}, {0.0f, -0.03f, -0.20f}, {0.0f, -0.03f, 0.0f}, {0.0f, 0.0f, 0.20f}, {0.0f, 0.02f, 0.42f}};
const std::vector<glm::vec3> kPistolPoints = {{0.0f, 0.0f, -0.08f}, {0.0f, -0.01f, 0.02f}, {0.0f, 0.0f, 0.10f}};

// How far a gun is into capsules (m, > 0 inside), keeping its half thickness off them.
float Into(const std::vector<se::RopeCapsule>& caps, const Xform& gun, const std::vector<glm::vec3>& pts, float half) {
    float deepest = -1.0f;
    for (const glm::vec3& at : pts) {
        const glm::vec3 p = gun.Apply(at);
        for (const se::RopeCapsule& c : caps) deepest = std::max(deepest, c.radius + half - glm::distance(p, OnSegment(c.a, c.b, p)));
    }
    return deepest;
}

// The angle between two frames, degrees.
float TurnDeg(const glm::quat& a, const glm::quat& b) {
    glm::quat d = glm::normalize(glm::conjugate(a) * b);
    return Degrees(2.0f * std::acos(std::clamp(std::abs(d.w), 0.0f, 1.0f)));
}

// How far the strap hangs below the lower of its two held ends (m; 0 if none of it does).
float StrapBelowGun(const se::Rope& rope) {
    const auto& q = rope.Points();
    if (q.size() < 3) return 0.0f;
    const float ends = std::min(q.front().y, q.back().y);
    float       most = 0.0f;
    for (size_t i = 1; i + 1 < q.size(); ++i) most = std::max(most, ends - q[i].y);
    return most;
}

// Worn: how far the strap's lowest point is under the lowest place on the body it is leashed to
// (m; 0 if not under it). A loop hanging off the strap shows here; the body crouched or the hip
// under the front swivel does not (the places go down with it).
float StrapBelowPath(const Sling& s) {
    const auto& q  = s.Rope().Points();
    const auto& at = s.Places();
    if (q.size() < 3 || at.size() != q.size()) return 0.0f;
    float lowRope = 1e9f, lowPlace = 1e9f;
    for (size_t i = 1; i + 1 < q.size(); ++i) lowRope = std::min(lowRope, q[i].y), lowPlace = std::min(lowPlace, at[i].y);
    return std::max(0.0f, lowPlace - lowRope);
}

// The most stretched piece of a rope (its index from the stock end).
int WorstPiece(const se::Rope& rope) {
    int   worst = 0;
    float most  = -1.0f;
    for (int i = 1; i < rope.Count(); ++i) {
        const float d = glm::distance(rope.Points()[static_cast<size_t>(i - 1)], rope.Points()[static_cast<size_t>(i)]);
        if (d > most) most = d, worst = i - 1;
    }
    return worst;
}


// The rifle as modelled, flattened onto its side: for each 1 cm cell across it (its y and z), how
// far its faces go each way along x (+x: towards the back it lies on).
struct GunDepth {
    float              y0 = 0.0f, z0 = 0.0f, cell = 0.01f;
    int                ny = 0, nz = 0;
    std::vector<float> lo, hi;  // its outer face, its face on the back (+-1e9 where it is not)

    int At(float y, float z) const {
        const int i = static_cast<int>(std::floor((y - y0) / cell)), j = static_cast<int>(std::floor((z - z0) / cell));
        return i < 0 || j < 0 || i >= ny || j >= nz ? -1 : i * nz + j;
    }
};

const GunDepth& RifleDepth() {
    static GunDepth d;
    if (d.ny > 0) return d;
    const WeaponBake& bake = WeaponBakes::Get(WeaponModel::Rifle);
    const std::vector<glm::vec3> tri = bake.Corners({WeaponPiece::Body, WeaponPiece::Slide, WeaponPiece::Charger, WeaponPiece::Magazine, WeaponPiece::Trigger});
    glm::vec3 lo(1e9f), hi(-1e9f);
    for (const glm::vec3& v : tri) lo = glm::min(lo, v), hi = glm::max(hi, v);
    d.y0 = lo.y, d.z0 = lo.z;
    d.ny = std::max(1, static_cast<int>(std::ceil((hi.y - lo.y) / d.cell)) + 1);
    d.nz = std::max(1, static_cast<int>(std::ceil((hi.z - lo.z) / d.cell)) + 1);
    d.lo.assign(static_cast<size_t>(d.ny * d.nz), 1e9f);
    d.hi.assign(static_cast<size_t>(d.ny * d.nz), -1e9f);
    for (size_t t = 0; t + 2 < tri.size(); t += 3) {
        const glm::vec3 a = tri[t], b = tri[t + 1], c = tri[t + 2];
        const float     edge = std::max({glm::distance(a, b), glm::distance(b, c), glm::distance(c, a)});
        const int       n    = std::max(1, static_cast<int>(std::ceil(edge / 0.004f)));
        for (int i = 0; i <= n; ++i)
            for (int j = 0; i + j <= n; ++j) {
                const float     u = static_cast<float>(i) / n, v = static_cast<float>(j) / n;
                const glm::vec3 p = a + u * (b - a) + v * (c - a);
                const int       k = d.At(p.y, p.z);
                if (k < 0) continue;
                d.lo[static_cast<size_t>(k)] = std::min(d.lo[static_cast<size_t>(k)], p.x);
                d.hi[static_cast<size_t>(k)] = std::max(d.hi[static_cast<size_t>(k)], p.x);
            }
    }
    return d;
}

// How far the rifle as modelled is under the skin as skinned (m, > 0 under it): the skin points
// of the trunk (hips, spine, chest, neck, collarbones) over the gun's outline, against its face
// on the back. `gap`: the nearest of them off that face (how far the gun stands off the back).
struct SkinDepth {
    float deepest = -1.0f, gap = 9.0f;
    float atZ     = 0.0f;  // where along the gun the deepest is (m, + = towards the muzzle)
    int   over    = 0;     // skin points over the gun's outline
};

SkinDepth RifleIntoSkin(const Character& p, const Xform& gun) {
    const Skeleton& sk = p.Skel();
    static const Skeleton* cachedFor = nullptr;
    static std::vector<int> trunk;
    if (cachedFor != &sk) {
        cachedFor = &sk;
        trunk.clear();
        const auto& m = sk.Map();
        std::vector<int> bones = {m.hips, m.chest, m.clavicle[0], m.clavicle[1]};
        bones.insert(bones.end(), m.spineChain.begin(), m.spineChain.end());
        bones.insert(bones.end(), m.neckChain.begin(), m.neckChain.end());
        for (size_t i = 0; i < sk.BodySkin().size(); ++i) {
            const SkinVertex& v = sk.BodySkin()[i];
            int               k = 0;
            for (int w = 1; w < 4; ++w) if (v.weight[w] > v.weight[k]) k = w;
            if (std::find(bones.begin(), bones.end(), v.bone[k]) != bones.end()) trunk.push_back(static_cast<int>(i));
        }
    }
    const GunDepth& d     = RifleDepth();
    const Xform     w     = p.World();
    const Xform     toGun = gun.Inverse();
    SkinDepth       out;
    for (int i : trunk) {
        const glm::vec3 q = toGun.Apply(w.pos + w.rot * sk.Skinned(sk.BodySkin()[static_cast<size_t>(i)], p.Globals()));
        const int       k = d.At(q.y, q.z);
        if (k < 0 || d.hi[static_cast<size_t>(k)] < -1e8f || q.x < d.lo[static_cast<size_t>(k)] - 0.05f) continue;
        ++out.over;
        if (d.hi[static_cast<size_t>(k)] - q.x > out.deepest) out.deepest = d.hi[static_cast<size_t>(k)] - q.x, out.atZ = q.z;
        out.gap     = std::min(out.gap, q.x - d.hi[static_cast<size_t>(k)]);
    }
    return out;
}

// A gun shaking tick to tick against the trunk: its turn or its move reversing within a few ticks,
// each time over a least size, three times running (a swing reverses twice a second; a bounce off
// the back once; a shake, ten times a second or more, on and on).
struct Tremble {
    glm::vec3 wasTurn{0.0f}, wasMove{0.0f};
    glm::quat wasRot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 wasPos{0.0f};
    int       ticks = 0, lastTurnFlip = -99, lastMoveFlip = -99;
    int       turnFast = 0, moveFast = 0;     // reversals within 4 ticks of the one before
    int       turnRun = 0, moveRun = 0, turnRunMost = 0, moveRunMost = 0;  // ... one after another
    float     turnMost = 0.0f, moveMost = 0.0f;  // the largest turn (deg/tick), move (mm/tick) in one of those

    void Add(const Xform& inTrunk) {
        if (ticks > 0) {
            const glm::quat dq   = glm::normalize(glm::conjugate(wasRot) * inTrunk.rot);
            const float     ang  = 2.0f * std::acos(std::clamp(std::abs(dq.w), 0.0f, 1.0f));
            const glm::vec3 turn = ang > 1e-6f ? SafeNormalize(glm::vec3(dq.x, dq.y, dq.z) * (dq.w < 0.0f ? -1.0f : 1.0f), kUp) * Degrees(ang) : glm::vec3(0.0f);
            const glm::vec3 move = (inTrunk.pos - wasPos) * 1000.0f;
            if (ticks > 1) {
                if (glm::dot(turn, wasTurn) < 0.0f && glm::length(turn) > 0.25f && glm::length(wasTurn) > 0.25f) {
                    if (ticks - lastTurnFlip <= 4) ++turnFast, ++turnRun, turnMost = std::max(turnMost, std::min(glm::length(turn), glm::length(wasTurn)));
                    else turnRun = 0;
                    turnRunMost = std::max(turnRunMost, turnRun);
                    lastTurnFlip = ticks;
                }
                if (glm::dot(move, wasMove) < 0.0f && glm::length(move) > 1.0f && glm::length(wasMove) > 1.0f) {
                    if (ticks - lastMoveFlip <= 4) ++moveFast, ++moveRun, moveMost = std::max(moveMost, std::min(glm::length(move), glm::length(wasMove)));
                    else moveRun = 0;
                    moveRunMost = std::max(moveRunMost, moveRun);
                    lastMoveFlip = ticks;
                }
            }
            wasTurn = turn, wasMove = move;
        }
        wasRot = inTrunk.rot, wasPos = inTrunk.pos;
        ++ticks;
    }
};

struct Gait {
    const char* name;
    float       move   = 0.0f;
    bool        walk   = false, sprint = false, crouch = false;
    float       turn   = 0.0f;   // rad/s of camera swing, one way and back every 0.8 s
    float       flip   = 0.0f;   // s: the way it goes turned right round this often
    float       jump   = 0.0f;   // s: a jump this often
    float       sideTo = 0.0f;   // s: going left, then right, this often (a dodge)
};

PlayerControls Drive(const Gait& g, float t) {
    float fwd = g.move;
    if (g.flip > 0.0f && std::fmod(t, 2.0f * g.flip) >= g.flip) fwd = -fwd;
    PlayerControls c = g.sideTo > 0.0f ? Move(0.0f, std::fmod(t, 2.0f * g.sideTo) < g.sideTo ? 1.0f : -1.0f) : Move(fwd);
    c.walk           = g.walk;
    c.sprint         = g.sprint;
    c.crouch         = g.crouch;
    c.lookYaw        = (std::fmod(t, 0.8f) < 0.4f ? 1.0f : -1.0f) * g.turn * kDt;
    c.jump           = g.jump > 0.0f && std::fmod(t, g.jump) < kDt * 0.5f && t > 0.5f;
    return c;
}

const std::vector<Gait>& Gaits() {
    static const std::vector<Gait> all = {
        {"standing"},
        {"walking", 1.0f, true},
        {"jogging", 1.0f},
        {"sprinting", 1.0f, false, true},
        {"sprinting, turned right round", 1.0f, false, true, false, 0.0f, 1.1f},
        {"jogging, dodging left and right", 1.0f, false, false, false, 0.0f, 0.0f, 0.0f, 0.5f},
        {"jogging, camera swung", 1.0f, false, false, false, 5.0f},
        {"crouched, walking", 1.0f, true, false, true},
        {"jogging, jumping", 1.0f, false, false, false, 0.0f, 0.0f, 1.3f},
    };
    return all;
}

// ---------------------------------------------------------------------------------------------
// The rifle on the back.
void RifleSling(Simulation& sim, Report& r) {
    r.quiet = true;
    // At rest: muzzle down on the right of the back, the stock up at the shoulder blade, the
    // strap from it over the LEFT shoulder.
    {
        r.prefix = "at rest";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Rifle, false);
        Run(sim, 1.5f, nullptr);
        const Sling& s = p.GunSling();
        r.True("slung on its strap", s.Ready() && s.StrapShown());
        const Prop& gun  = sim.Props()[p.WeaponProp(WeaponKind::Rifle)];
        const Xform pose = sim.Physics().GetPose(gun.body);
        const Xform toCh = p.World().Inverse();
        const glm::vec3 butt = toCh.Apply(pose.Apply({0.0f, 0.0f, -0.41f})), muzzle = toCh.Apply(pose.Apply({0.0f, 0.02f, 0.42f}));
        const auto&     m    = p.Skel().Map();
        const glm::vec3 chest = p.Globals()[m.chest].pos;
        r.Min("muzzle under the stock", butt.y - muzzle.y, 0.55f, "m");
        r.Max("on the right of the back (mid gun, + = left)", 0.5f * (butt.x + muzzle.x), -0.04f, "m");
        r.Max("behind the chest", 0.5f * (butt.z + muzzle.z) - chest.z, -0.08f, "m");
        r.Max("into the trunk", Into(s.Body(), pose, kRiflePoints, 0.028f), 0.008f, "m");
        {
            // Against the skin as drawn, not the capsules the strap lies on.
            const SkinDepth sd = RifleIntoSkin(p, pose);
            std::printf("##     skin: %d trunk points over the gun, deepest %.0f mm, nearest off its back face %.0f mm\n", sd.over, sd.deepest * 1000.0f, sd.gap * 1000.0f);
            r.Max("into the skin", sd.deepest, 0.005f, "m");
            r.Max("off the skin (lies on the back)", sd.gap, 0.03f, "m");
        }
        // The strap's highest point (over the shoulder) on the left.
        glm::vec3 top(0.0f, -9.0f, 0.0f);
        for (const glm::vec3& q : s.Rope().Points()) {
            const glm::vec3 c = toCh.Apply(q);
            if (c.y > top.y) top = c;
        }
        r.Min("strap over the left shoulder (its top, + = left)", top.x, 0.06f, "m");
        r.Max("strap over the shoulder, under the neck's top", top.y - p.Globals()[m.head].pos.y, 0.0f, "m");
        r.Max("swing at rest", std::max(std::abs(s.SwingOut()), std::abs(s.SwingSide())), 0.03f, "rad");
        {
            const auto& q = s.Rope().Points();
            std::printf("##     strap pieces over rest (%%):");
            for (size_t i = 1; i < q.size(); ++i) std::printf(" %.0f", (glm::distance(q[i - 1], q[i]) / s.Rope().Spacing() - 1.0f) * 100.0f);
            std::printf("  length %.3f of %.3f m\n", s.Rope().Length(), s.Rope().RestLength());
        }
    }

    // Every gait, brusque changes included.
    for (const Gait& g : Gaits()) {
        r.prefix = g.name;
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Rifle, false);
        Run(sim, 0.6f, nullptr);
        const Sling& s       = p.GunSling();
        const int    body    = sim.Props()[p.WeaponProp(WeaponKind::Rifle)].body;
        const int    resets0 = s.Rope().Resets() + s.Resets();
        float        out = 0.0f, outIn = 0.0f, side = 0.0f, give = 0.0f, turn = 0.0f, into = -1.0f, stretch = 0.0f, deep = 0.0f, fastest = 0.0f;
        int          worstPiece = -1;
        float        raw = 0.0f, felt = 0.0f, frameTurn = 0.0f;
        glm::quat    was;
        bool         have = false;
        float        skin = -1.0f, skinAt = -1.0f, skinZ = 0.0f, clock = 0.0f, sag = 0.0f, letOut = 0.0f, sagWhen = 0.0f, offPath = 0.0f;
        float        underPath = 0.0f, slack = 0.0f;
        int          sagAt = -1;
        Tremble      shake;
        Run(sim, 3.6f, [&](float t) { return Drive(g, t); }, nullptr, [&](float) {
            clock += kDt;
            if (const float b = StrapBelowGun(s.Rope()); b > sag) sag = b, sagWhen = clock;
            if (s.OffPath() > offPath) offPath = s.OffPath(), sagAt = s.OffPathAt();
            letOut = std::max(letOut, s.LetOut());
            if (s.Worn() > 0.99f) underPath = std::max(underPath, StrapBelowPath(s)), slack = std::max(slack, s.Slack());
            if (std::getenv("LOCO_STRAP_TRACE") && std::string(g.name) == std::getenv("LOCO_STRAP_TRACE")) {
                const Xform F = s.Trunk(p.World(), p.Globals());
                std::printf("##     t %.2f off %.3f at %d letout %.3f stretch %+.0f%% |", clock, s.OffPath(), s.OffPathAt(), s.LetOut(), s.Rope().MaxStretch() * 100.0f);
                for (size_t i = 1; i + 1 < s.Rope().Points().size() && i < s.Places().size(); ++i) {
                    const glm::vec3 q = glm::conjugate(F.rot) * (s.Rope().Points()[i] - s.Places()[i]);
                    std::printf(" %zu:%+.0f,%+.0f,%+.0f", i, q.x * 100.0f, q.y * 100.0f, q.z * 100.0f);
                }
                float route = 0.0f;
                {
                    const auto& q = s.Rope().Points();
                    glm::vec3   w = q.front();
                    for (size_t i = 1; i + 1 < q.size() && i < s.Places().size(); ++i) route += glm::distance(w, s.Places()[i]), w = s.Places()[i];
                    route += glm::distance(w, q.back());
                }
                std::printf(" | len %.3f rest %.3f route %.3f", s.Rope().Length(), s.Rope().RestLength(), route);
                std::printf("\n");
            }
            const Xform pose = sim.Physics().GetPose(body);
            const Xform F    = s.Trunk(p.World(), p.Globals());
            const glm::quat inF = glm::conjugate(F.rot) * pose.rot;
            const SkinDepth sd  = RifleIntoSkin(p, pose);
            if (sd.deepest > skin) skin = sd.deepest, skinAt = clock, skinZ = sd.atZ;
            shake.Add(F.Inverse() * pose);
            if (have) turn = std::max(turn, TurnDeg(was, inF));
            was = inF, have = true;
            out     = std::max(out, s.SwingOut());
            outIn   = std::min(outIn, s.SwingOut());
            side    = std::max(side, std::abs(s.SwingSide()));
            give    = std::max(give, s.Give());
            into    = std::max(into, Into(s.Body(), pose, kRiflePoints, 0.028f));
            if (s.Rope().MaxStretch() > stretch) stretch = s.Rope().MaxStretch(), worstPiece = WorstPiece(s.Rope());
            deep    = std::max(deep, s.Rope().DeepestContact());
            fastest = std::max(fastest, s.Rope().FastestPoint());
            if (std::getenv("LOCO_SLING_TRACE") && std::string(g.name) == std::getenv("LOCO_SLING_TRACE")) {
                const Pendulum& q = s.Swinging();
                std::printf("##     out %+.3f side %+.3f | felt along %+5.1f off %+5.1f side %+5.1f | grav off %+4.2f side %+4.2f | turn %4.1f raw %5.1f\n", q.Out(), q.Side(), q.FeltLocal().x,
                            q.FeltLocal().y, q.FeltLocal().z, q.GravityLocal().y, q.GravityLocal().z, q.FrameTurn(), q.RawAccel());
            }
            raw       = std::max(raw, s.Swinging().RawAccel());
            felt      = std::max(felt, s.Swinging().FeltAccel());
            frameTurn = std::max(frameTurn, s.Swinging().FrameTurn());
        });
        std::printf("##     (chest: %.0f m/s2 animated, %.1f felt, turns %.1f deg/tick)\n", raw, felt, frameTurn);
        char line[200];
        std::snprintf(line, sizeof(line), "out %.2f (in %.2f) side %.2f rad, give %.1f mm, %.1f deg/tick, into %.0f mm, strap +%.0f%% in %.0f mm %.1f m/s", out, outIn, side, give * 1000.0f, turn, into * 1000.0f,
                      stretch * 100.0f, deep * 1000.0f, fastest);
        r.Summary(line);
        // (A slung gun swings well off the back only when the body stops or turns hard, and the
        // strap round the flank holds its muzzle in: some 20 degrees out, 11 to the side.)
        r.Max("swung out off the back", out, 0.36f, "rad");
        // (Turned right round at a sprint, the trunk swings through half a turn in under half a
        // second: a slung gun swings some 13 degrees to the side there. Jogging and cutting left
        // and right the capsule comes round at the turn clips' quickest rate (it leads, the clip
        // follows), felt at the chest at 8-10 m/s2: hanging free a gun would lean 40 degrees to
        // that, strapped round the flank it swings 13. The 0.20 it was held to before was met by a
        // capsule that came round at the clips' mean rate, and late.)
        r.Max("swung to the side", side, 0.25f, "rad");
        r.Max("turned in a tick against the trunk", turn, 4.0f, "deg");
        r.Max("into the trunk", into, 0.010f, "m");
        std::printf("##     skin: deepest %.0f mm at %.2fs (%+.2f m along the gun); shakes: %d turn (most %.2f deg/tick), %d move (most %.1f mm/tick)\n", skin * 1000.0f, skinAt, skinZ, shake.turnFast, shake.turnMost, shake.moveFast,
                    shake.moveMost);
        r.Max("into the skin as drawn", skin, 0.010f, "m");
        r.Max("shaking against the trunk (turn reversed within 4 ticks, times running)", static_cast<float>(shake.turnRunMost), 2.0f);
        r.Max("shaking against the trunk (move reversed within 4 ticks, times running)", static_cast<float>(shake.moveRunMost), 2.0f);
        std::printf("##     most stretched piece %d of 25 (from the stock)\n", worstPiece);
        r.Max("strap stretched", stretch, 0.10f);
        r.Max("strap into the body", deep, 0.015f, "m");
        // Worn, the strap lies on the body, round the flank to the front swivel: none of it hangs
        // off in a loop. (Let out every time the gun's swing pulled it, and taken in slower than it
        // was let out, it gathered by the front swivel in a loop hanging to the thigh.)
        // (Below the gun's lower end is not that: the hip under the front swivel, crouched, counts there.)
        std::printf("##     strap hanging lowest below the gun %.3f m at %.2f s; off its path on the body %.0f mm at the most, point %d of 25 (from the stock)\n", sag, sagWhen, offPath * 1000.0f, sagAt);
        // (Off the body, by the swivels, it is leashed 5 cm loose and hangs that much; the loop hung
        // 15 to 30 cm.)
        r.Max("strap's lowest point under its path's lowest, worn", underPath, 0.06f, "m");
        // Taken in to the way it is leashed along (a little over it), not a strap's length more.
        r.Max("strap let out over the way it lies, worn", slack, 1.08f);
        // (It goes with that way: crouched, the hips turned under the chest, the way is longer. Let
        // out at every pull and never taken in, it was held at 1.28.)
        r.Max("strap let out over its worn length, worn", letOut, 1.25f);
        r.Max("strap or swing laid back after going bad", static_cast<float>(s.Rope().Resets() + s.Resets() - resets0), 0.0f);
    }

    // Falls on every side, standing and running, and up again.
    struct Fall {
        const char* name;
        glm::vec3   push;  // in the body's frame: x left, z forward
        bool        run;
    };
    for (const Fall& f : {Fall{"falls on its back", {0.0f, 10.0f, -70.0f}, false}, Fall{"falls on its face", {0.0f, 10.0f, 70.0f}, false}, Fall{"falls on its left", {70.0f, 10.0f, 0.0f}, false},
                          Fall{"falls on its right", {-70.0f, 10.0f, 0.0f}, false}, Fall{"sprinting, knocked back", {0.0f, 15.0f, -110.0f}, true}}) {
        r.prefix = f.name;
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Rifle, false);
        Run(sim, f.run ? 0.4f : 1.0f, nullptr);
        if (f.run) {
            Run(sim, 1.5f, [](float) {
                PlayerControls c = Move(1.0f);
                c.sprint         = true;
                return c;
            });
        }
        const Sling& s      = p.GunSling();
        const int    body   = sim.Props()[p.WeaponProp(WeaponKind::Rifle)].body;
        const auto&  parts  = p.GetRagdoll().Parts();
        const float  floorY = p.Mover().Feet().y;
        const int    resets0 = s.Rope().Resets();
        p.ForceRagdoll(p.World().rot * f.push);
        r.True("goes down", p.State() == BodyState::Ragdoll);
        const int torso = parts.size() > Ragdoll::Torso ? parts[Ragdoll::Torso].body : -1;
        // The gun's lie on the chest the joint holds it at (as SlingPhysics set it, just now).
        const Xform     rest     = s.Trunk(p.World(), p.Globals()) * s.RestBind();
        const Xform     torso0   = sim.Physics().GetPose(torso);
        const glm::vec3 hang     = SafeNormalize(Sling::CentreOfMass() - Sling::RearSwivel(), -kFwd);
        const glm::vec3 hangRest = glm::conjugate(torso0.rot) * (rest.rot * hang);
        const glm::vec3 swivel0  = torso0.Inverse().Apply(rest.Apply(Sling::RearSwivel()));
        float off = 0.0f, drift = 0.0f, under = 9.0f, overlap = -1.0f, head = 9.0f, speed = 0.0f, down = 0.0f, upAt = -1.0f, clock = 0.0f;
        bool  finite = true;
        // (The new pack's get-ups take 4.3 to 5 s: down 3 s, it was still getting up at 7.)
        Run(sim, 10.0f, nullptr, nullptr, [&](float) {
            clock += kDt;
            const Xform pose = sim.Physics().GetPose(body);
            for (const glm::vec3& at : kRiflePoints) finite = finite && std::isfinite(pose.Apply(at).x + pose.Apply(at).y + pose.Apply(at).z);
            if (p.State() != BodyState::Ragdoll) {
                if (upAt < 0.0f && p.State() == BodyState::Locomotion) upAt = clock;
                return;
            }
            down += kDt;
            const Xform T = sim.Physics().GetPose(torso);
            off           = std::max(off, Degrees(std::acos(std::clamp(glm::dot(glm::conjugate(T.rot) * (pose.rot * hang), hangRest), -1.0f, 1.0f))));
            drift         = std::max(drift, glm::distance(T.Inverse().Apply(pose.Apply(Sling::RearSwivel())), swivel0));
            for (const glm::vec3& at : kRiflePoints) under = std::min(under, pose.Apply(at).y - floorY);
            for (size_t i = 0; i < parts.size(); ++i) {
                if (static_cast<int>(i) == Ragdoll::Torso || parts[i].body < 0) continue;
                overlap = std::max(overlap, sim.Physics().Overlap(body, parts[i].body));
            }
            if (parts.size() > Ragdoll::Head) {
                const glm::vec3 hd = sim.Physics().GetPose(parts[Ragdoll::Head].body).pos;
                for (const glm::vec3& at : kRiflePoints) head = std::min(head, glm::distance(pose.Apply(at), hd));
            }
            speed = std::max(speed, glm::length(sim.Physics().LinearVelocity(body)) );
        });
        // Up again: back on its strap, worn.
        Run(sim, 1.0f, nullptr);
        const Xform pose = sim.Physics().GetPose(body);
        const Xform hung = s.Hung(p.World(), p.Globals());
        char line[200];
        std::snprintf(line, sizeof(line), "down %.1fs: off its lie %.0f deg, swivel moved %.0f mm, lowest %.0f mm, into a limb %.0f mm, head %.2f m, %.1f m/s; up at %.1fs", down, off, drift * 1000.0f, under * 1000.0f,
                      overlap * 1000.0f, head, speed, upAt);
        r.Summary(line);
        r.True("the gun stays a number", finite);
        r.Max("off its lie on the chest (the strap's 35 degree hold)", off, 45.0f, "deg");
        r.Max("swivel moved off the chest", drift, 0.04f, "m");
        r.Min("through the ground (lowest point over it)", under, -0.01f, "m");
        r.Max("into a limb or the hips", overlap, 0.03f, "m");
        r.Info("nearest the head's middle (it collides with the head: into a limb above)", head, "m");
        r.Max("speed (not flung)", speed, 9.0f, "m/s");
        r.True("up again", upAt >= 0.0f);
        r.Max("up, back on its strap (off where it hangs)", glm::distance(pose.pos, hung.pos), 0.02f, "m");
        r.Min("up, the strap worn", s.Worn(), 0.99f);
        r.Max("strap laid back after going bad", static_cast<float>(s.Rope().Resets() - resets0), 0.0f);
    }

    // A jump across the map: the gun and its strap go with the body as they were.
    {
        r.prefix = "teleport";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Rifle, false);
        const glm::vec3 start = p.Mover().Feet();
        Run(sim, 2.0f, [](float) { return Move(1.0f); });
        const Sling& s       = p.GunSling();
        const int    resets0 = s.Rope().Resets() + s.Resets();
        const float  moved   = glm::distance(p.Mover().Feet(), start);
        sim.TeleportPlayerTo("track");
        float swing = 0.0f, stretch = 0.0f, apart = 0.0f;
        int          worstPiece = -1;
        Run(sim, 0.3f, nullptr, nullptr, [&](float) {
            swing   = std::max(swing, std::max(std::abs(s.SwingOut()), std::abs(s.SwingSide())));
            if (s.Rope().MaxStretch() > stretch) stretch = s.Rope().MaxStretch(), worstPiece = WorstPiece(s.Rope());
            for (const glm::vec3& q : s.Rope().Points()) apart = std::max(apart, glm::distance(q, p.ChestWorld()));
        });
        r.Min("moved by the jump", moved, 2.0f, "m");
        r.Max("swing after the jump", swing, 0.15f, "rad");
        std::printf("##     most stretched piece %d of 25 (from the stock)\n", worstPiece);
        r.Max("strap stretched", stretch, 0.10f);
        r.Max("strap's farthest point from the chest", apart, 0.9f, "m");
        r.Max("laid back after going bad", static_cast<float>(s.Rope().Resets() + s.Resets() - resets0), 0.0f);
    }

    // Taken out and put back, jogging: the strap goes from the body to hanging off the gun and back.
    {
        r.prefix = "drawn and put back";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Rifle, false);
        Run(sim, 0.8f, nullptr);
        const Sling& s       = p.GunSling();
        const int    resets0 = s.Rope().Resets() + s.Resets();
        float        stretch = 0.0f, stretchOnWay = 0.0f, deep = 0.0f, low = 9.0f, sinceDraw = 9.0f;
        float        lowAt = 0.0f, lowEnds = 0.0f, sag = 0.0f;  // when it was lowest, its lower end then; below that end, the most
        int          worstPiece = -1;
        bool         shown   = true;
        float        sagBack = 0.0f, letOutBack = 0.0f;  // back on the back, from a second after
        Run(sim, 4.0f, [](float t) {
            PlayerControls c = Move(1.0f);
            if (t < kDt * 1.5f) c.equip = 2;
            if (t > 2.0f && t < 2.0f + kDt * 1.5f) c.equip = 0;
            return c;
        }, nullptr, [&](float t) {
            if (t > 3.0f && s.Worn() > 0.99f) sagBack = std::max(sagBack, StrapBelowPath(s)), letOutBack = std::max(letOutBack, s.Slack());
            if (std::getenv("LOCO_SLING_TRACE") && std::string(std::getenv("LOCO_SLING_TRACE")) == "back" && t > 1.9f && static_cast<int>(t * 60.0f) % 3 == 0)
                std::printf("##     t %.2f worn %.2f drawing %d let out %.2f slack %.2f under path %.3f\n", t, s.Worn(), p.Drawing() ? 1 : 0, s.LetOut(), s.Slack(), StrapBelowPath(s));
            // On its way: in the draw or the putting back, and a moment after (the strap still
            // swinging round); held: the gun still in the hands, or on the back.
            sinceDraw = p.Drawing() ? 0.0f : sinceDraw + kDt;
            if (sinceDraw < 0.15f) stretchOnWay = std::max(stretchOnWay, s.Rope().MaxStretch());
            else if (s.Rope().MaxStretch() > stretch) stretch = s.Rope().MaxStretch(), worstPiece = WorstPiece(s.Rope());
            deep    = std::max(deep, s.Rope().DeepestContact());
            shown   = shown && s.StrapShown();
            float most = 0.0f;
            int   mostAt = -1;
            for (int i = 0; i < s.Rope().Count(); ++i)
                if (const float d = glm::distance(s.Rope().Points()[static_cast<size_t>(i)], p.ChestWorld()); d > most) most = d, mostAt = i;
            const glm::vec3 r0 = s.Rope().Points().front(), f0 = s.Rope().Points().back();
            for (int i = 1; i + 1 < s.Rope().Count(); ++i) {
                const float y = s.Rope().Points()[static_cast<size_t>(i)].y;
                if (y - p.Mover().Feet().y < low) low = y - p.Mover().Feet().y, lowAt = t, lowEnds = std::min(r0.y, f0.y) - p.Mover().Feet().y;
                sag = std::max(sag, std::min(r0.y, f0.y) - y);
            }
            const bool fine = std::getenv("LOCO_SLING_TRACE") && std::string(std::getenv("LOCO_SLING_TRACE")) == "drawfine" && s.Rope().MaxStretch() > 0.06f;
            if (fine) {
                // How deep each held end is inside the body, and what the worst piece's ends lie on.
                auto inside = [&](const glm::vec3& q, int& which) {
                    float most = -1.0f;
                    for (size_t c = 0; c < s.Body().size(); ++c) {
                        const se::RopeCapsule& b = s.Body()[c];
                        const float d = b.radius - glm::distance(q, OnSegment(b.a, b.b, q));
                        if (d > most) most = d, which = static_cast<int>(c);
                    }
                    return most;
                };
                const int w = WorstPiece(s.Rope());
                int       c0 = -1, c1 = -1, cw0 = -1, cw1 = -1;
                const float d0 = inside(r0, c0), d1 = inside(f0, c1);
                const float e0 = inside(s.Rope().Points()[static_cast<size_t>(w)], cw0), e1 = inside(s.Rope().Points()[static_cast<size_t>(w + 1)], cw1);
                std::printf("##     t %.3f stretch %+.0f%% at %d (on %d %+.0f mm, %d %+.0f mm), ends in %d %+.0f mm, %d %+.0f mm, of %zu, length %.2f of %.2f, worn %.2f\n", t,
                            s.Rope().MaxStretch() * 100.0f, w, cw0, e0 * 1000.0f, cw1, e1 * 1000.0f, c0, d0 * 1000.0f, c1, d1 * 1000.0f, s.Body().size(),
                            s.Rope().RestLength(), s.Rope().Length(), s.Worn());
            }
            if (std::getenv("LOCO_SLING_TRACE") && std::string(std::getenv("LOCO_SLING_TRACE")) == "draw" && static_cast<int>(t * 60.0f) % 3 == 0)
                std::printf("##     t %.2f worn %.2f length %.2f of %.2f stretch %+.0f%% at %d, most %.2f at %d, drawing %d\n", t, s.Worn(), s.Rope().RestLength(), s.Rope().Length(),
                            s.Rope().MaxStretch() * 100.0f, WorstPiece(s.Rope()), most, mostAt, p.Drawing() ? 1 : 0);
        });
        r.True("strap shown all along", shown);
        std::printf("##     most stretched piece %d of 25 (from the stock)\n", worstPiece);
        r.Max("strap stretched, the gun held", stretch, 0.12f);
        // On its way the gun goes round the body at up to 5 m/s, the strap held at both its ends and
        // over the shoulder, wrapped on the trunk: a piece or two by the stock is pulled long for a
        // few ticks (19% at the most, 0.05 s, as the gun comes up into the hands). On a 4 mm strap
        // that is a straight bit 1 cm longer; what would show, the strap into the body or hanging
        // low, is held as tight as the rest.
        r.Max("strap stretched, the gun on its way", stretchOnWay, 0.25f);
        r.Max("strap into the body", deep, 0.015f, "m");
        // It stays on the body, over the shoulder, or hangs in a loop off the gun held: no further
        // below the gun than such a loop hangs (0.16 m). Not the middle of the thigh off the feet,
        // as it was: on its way from the back to the hands the gun goes by the hip muzzle down, its
        // front swivel 0.59 m off the feet, the strap's lowest point 3 cm under that. Above the
        // knee, whatever the gun does.
        r.Max("strap hanging below the gun's lower end", sag, 0.25f, "m");
        r.Min("strap's lowest point above the feet", low, 0.5f, "m");
        std::printf("##     lowest at %.2f s, its lower end then %.3f m above the feet; the most it hung below its lower end %.3f m\n", lowAt, lowEnds, sag);
        r.Min("back on the back, strap worn", s.Worn(), 0.99f);
        r.Max("back on the back, strap's lowest point under its path's lowest", sagBack, 0.06f, "m");
        r.Max("back on the back, strap let out over the way it lies", letOutBack, 1.08f);
        r.Max("laid back after going bad", static_cast<float>(s.Rope().Resets() + s.Resets() - resets0), 0.0f);
    }

    // Killed: the gun comes off with its strap and lands.
    {
        r.prefix = "killed";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Rifle, false);
        Run(sim, 1.0f, nullptr);
        const int   prop   = p.WeaponProp(WeaponKind::Rifle);
        const float floorY = p.Mover().Feet().y;
        HitInfo     h;
        h.part    = Ragdoll::Torso;
        h.point   = p.ChestWorld();
        h.dir     = -p.Forward();
        h.impulse = 8.0f;
        h.damage  = 500.0f;
        p.OnHit(h);
        Run(sim, 0.1f, nullptr);
        r.True("dead", p.State() == BodyState::Dead || p.Health() <= 0.0f);
        r.True("strap gone with it", !p.GunSling().StrapShown());
        r.True("the gun let go", p.WeaponProp(WeaponKind::Rifle) < 0 && sim.Props()[prop].heldBy < 0);
        Run(sim, 3.0f, nullptr);
        float low = 9.0f;
        for (const glm::vec3& at : kRiflePoints) low = std::min(low, sim.Physics().GetPose(sim.Props()[prop].body).Apply(at).y - floorY);
        r.Min("landed on the ground, not through it", low, -0.01f, "m");
    }
}

// ---------------------------------------------------------------------------------------------
// The pistol in its holster.
void PistolHolster(Simulation& sim, Report& r) {
    r.quiet = true;
    for (const Gait& g : Gaits()) {
        r.prefix = g.name;
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Pistol, false);
        Run(sim, 0.6f, nullptr);
        const Pendulum& h    = p.PistolHolster();
        const int       body = sim.Props()[p.WeaponProp(WeaponKind::Pistol)].body;
        const auto&     m    = p.Skel().Map();
        const float     sc   = p.Skel().Height() / 1.8f;
        const int       resets0 = h.Resets();
        float           out = 0.0f, side = 0.0f, turn = 0.0f, into = -1.0f, swingAny = 0.0f;
        float           raw = 0.0f, felt = 0.0f, frameTurn = 0.0f;
        glm::quat       was;
        bool            have = false;
        r.True("in its holster, swinging", h.Ready());
        Run(sim, 3.6f, [&](float t) { return Drive(g, t); }, nullptr, [&](float) {
            const Xform     pose = sim.Physics().GetPose(body);
            const Xform     F    = h.Frame(p.World(), p.Globals());
            const glm::quat inF  = glm::conjugate(F.rot) * pose.rot;
            const float tick = have ? TurnDeg(was, inF) : 0.0f;
            turn             = std::max(turn, tick);
            was = inF, have = true;
            if (std::getenv("LOCO_HOLSTER_TRACE") && std::string(g.name) == std::getenv("LOCO_HOLSTER_TRACE"))
                std::printf("##     out %+.3f side %+.3f give %.4f | turned %.2f deg, thigh %.1f | felt %+5.1f %+5.1f %+5.1f | stops %d\n", h.Out(), h.Side(), h.Give(), tick,
                            h.FrameTurn(), h.FeltLocal().x, h.FeltLocal().y, h.FeltLocal().z, h.Stops());
            out      = std::max(out, h.Out());
            side     = std::max(side, std::abs(h.Side()));
            swingAny = std::max(swingAny, std::max(std::abs(h.Out()), std::abs(h.Side())));
            const glm::vec3 a = p.BoneWorld(m.thigh[kRight]).pos, b = p.BoneWorld(m.calf[kRight]).pos;
            into              = std::max(into, Into({{a, b, 0.075f * sc}}, pose, kPistolPoints, 0.018f));
            raw               = std::max(raw, h.RawAccel());
            felt              = std::max(felt, h.FeltAccel());
            frameTurn         = std::max(frameTurn, h.FrameTurn());
        });
        std::printf("##     (thigh: %.0f m/s2 animated, %.1f felt, turns %.1f deg/tick)\n", raw, felt, frameTurn);
        char line[160];
        std::snprintf(line, sizeof(line), "out %.2f side %.2f rad, %.1f deg/tick, into the thigh %.0f mm", out, side, turn, into * 1000.0f);
        r.Summary(line);
        // (Strapped to the thigh and hung from the belt: it swings a few degrees on the thigh.)
        r.Max("swung out off the thigh", out, 0.15f, "rad");
        r.Max("swung along the leg", side, 0.18f, "rad");
        r.Max("turned in a tick against the thigh", turn, 3.0f, "deg");
        r.Max("into the thigh", into, 0.012f, "m");
        r.Max("laid back after going bad", static_cast<float>(h.Resets() - resets0), 0.0f);
        if (std::string(g.name) != "standing") r.Min("it swings at all", swingAny, 0.01f, "rad");
    }
    // A fall with it holstered: it stays in the holster, in its limits.
    {
        r.prefix = "falls with it holstered";
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        sim.GiveWeapon(p, WeaponModel::Pistol, false);
        Run(sim, 1.0f, nullptr);
        const Pendulum& h    = p.PistolHolster();
        const int       body = sim.Props()[p.WeaponProp(WeaponKind::Pistol)].body;
        p.ForceRagdoll(p.World().rot * glm::vec3(0.0f, 10.0f, -70.0f));
        float off = 0.0f, apart = 0.0f;
        bool  finite = true;
        Run(sim, 4.0f, nullptr, nullptr, [&](float) {
            const Xform pose = sim.Physics().GetPose(body);
            finite           = finite && std::isfinite(pose.pos.x + pose.pos.y + pose.pos.z);
            off              = std::max(off, std::max(std::abs(h.Out()), std::abs(h.Side())));
            apart            = std::max(apart, glm::distance(pose.pos, p.BoneWorld(p.Skel().Map().hips).pos));
        });
        r.True("stays a number", finite);
        r.Max("swing in the fall", off, 0.19f, "rad");
        r.Max("off the hips", apart, 0.40f, "m");
    }
}

}  // namespace

std::vector<kit::Scenario> SlingScenarios() { return {{"rifle_sling", RifleSling}, {"pistol_holster", PistolHolster}}; }
