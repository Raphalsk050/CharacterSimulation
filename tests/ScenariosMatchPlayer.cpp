// Motion matching played as a player plays (character/CharacterMatch.cpp): not one clean swing of
// the stick, but the camera turned all the time, keys mashed, the stick wandering.
//   e2e   match_player   each case played matched and with the blend, and compared:
//                        circles      the camera turned steadily while running: a curve, which no
//                                     clip records; the body must run it on its gait, not on turns
//                        a/d mashed   the keys swapped every few tenths of a second
//                        slalom       the stick swung 35 degrees either way, twice a second
//                        stop and go  the key tapped
//                        wandering    the stick and the camera as a player moves them (seeded)
//                        Judged on what shows: how often the clip changes, a turn cut before it
//                        is round, the same clip begun again, the body facing away from where it
//                        goes, the facing jerking, pops (pose acceleration) and sliding feet.
//   e2e   aim_player     aiming a rifle or a pistol and strafing as a player does: A held then D,
//                        A and D swapped, the stick going round, the camera turned while sideways,
//                        the run key held. Judged on the legs: one through the other, a knee bent
//                        off its hinge, the feet crossed over, sliding feet and pops.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>

#include "TestKit.h"
#include "anim/PoseAudit.h"

using namespace kit;
using namespace loco;

namespace {

// What a run of play looked like, tick by tick.
struct Watch {
    struct Seg {
        float from = 0.0f, to = 0.0f;
    };
    std::map<const Clip*, Seg> turns;  // each turning clip's turn (from BuildTurns)
    int                        entry = -1, switches0 = 0;
    float                      time = 0.0f, now = 0.0f;
    int                        switches = 0, cuts = 0, restarts = 0, repeats = 0, turnsEntered = 0, turnsLate = 0;
    std::map<int, std::pair<float, float>> left;     // entry: when it was left, and at what clip time
    std::map<int, float>                   entered;  // turning entries: when last entered
    Stat                                   facing, yawJerk;
    float                                  yawWas = 0.0f, yawVelWas = 0.0f;
    int                                    ticks = 0;
    std::string                            log;

    void Begin(const Character& p) {
        for (const auto& tc : p.Turns()) turns[tc.clip] = {tc.from, tc.to};
        switches0 = p.Debug().switches;
        entry     = p.Debug().match.on ? p.Debug().match.entry : -1;
        time      = p.Debug().match.time;
        yawWas    = p.Yaw();
    }
    void Tick(const Character& p, float dt) {
        now += dt;
        ++ticks;
        const auto& md = p.Debug().match;
        const auto* db = p.Motion();
        // The facing: against where the body goes, and how hard it is swung.
        const float yawVel = AngleDiff(p.Yaw(), yawWas) / dt;
        if (ticks > 2) yawJerk.Add(std::abs(yawVel - yawVelWas) / dt);
        yawWas = p.Yaw(), yawVelWas = yawVel;
        const glm::vec3 v = Flatten(p.Velocity());
        if (glm::length(v) > 1.0f && !p.Aiming()) facing.Add(std::abs(Degrees(AngleDiff(YawOf(v), p.Yaw()))));
        if (!db || !md.on) {
            entry = -1;
            return;
        }
        const int total = p.Debug().switches - switches0;
        if (total > switches && md.entry >= 0) {
            // A switch: what was left, and what was taken.
            const auto& E   = db->Entries();
            const auto  was = entry;
            if (was >= 0) {
                const Clip* wc = E[static_cast<size_t>(was)].clip;
                if (auto it = turns.find(wc); it != turns.end() && time >= it->second.from && time < it->second.to - 0.05f) ++cuts;
                left[was] = {now, time};
            }
            // (Within the second, not at its end: begun again 1.0000 s after, the two clocks' sums
            // of sixtieths rounded either side of it.)
            if (auto it = left.find(md.entry); it != left.end() && !E[static_cast<size_t>(md.entry)].clip->loop && now - it->second.first < 1.0f - 0.5f * dt &&
                                               md.time < it->second.second - 0.05f)
                ++restarts;
            if (E[static_cast<size_t>(md.entry)].slot.rfind("turn_", 0) == 0) {
                ++turnsEntered;
                if (now > 2.5f) ++turnsLate;
                if (auto it = entered.find(md.entry); it != entered.end() && now - it->second < 2.0f && md.entry != was) ++repeats;
                entered[md.entry] = now;
            }
            if (log.size() < 900) {
                char line[96];
                std::snprintf(line, sizeof(line), " %.1f:%s%+.0f@%.2f", now, E[static_cast<size_t>(md.entry)].slot.c_str(), Degrees(E[static_cast<size_t>(md.entry)].bend), md.time);
                log += line;
            }
            switches = total;
        }
        entry = md.entry;
        time  = md.time;
    }
};

struct Case {
    const char*                                 name;
    float                                       seconds;
    std::function<PlayerControls(float, float)> input;  // (t, dt) -> controls
};

PlayerControls Gaited(PlayerControls c, int gait) {  // 0 walk, 1 jog, 2 sprint
    c.walk   = gait == 0;
    c.sprint = gait == 2;
    return c;
}

std::vector<Case> Cases() {
    std::vector<Case> out;
    // Circles: running ahead with the camera turned steadily (the stick held forward).
    for (int gait = 0; gait < 3; ++gait) {
        for (float rate : {60.0f, 120.0f}) {
            static char names[16][64];
            static int  n = 0;
            char*       name = names[n++ % 16];
            std::snprintf(name, 64, "circles %s, camera %.0f deg/s", gait == 0 ? "walking" : gait == 1 ? "jogging" : "sprinting", rate);
            out.push_back({name, 8.0f, [gait, rate](float t, float dt) {
                               PlayerControls c = Gaited(Move(1.0f), gait);
                               if (t > 1.5f) c.lookYaw = Radians(rate) * dt;
                               return c;
                           }});
        }
    }
    // A and D mashed, jogging and sprinting, at a few paces.
    for (int gait = 1; gait < 3; ++gait) {
        for (float every : {0.25f, 0.45f, 0.8f}) {
            static char names[16][64];
            static int  n = 0;
            char*       name = names[n++ % 16];
            std::snprintf(name, 64, "a/d mashed every %.2f s, %s", every, gait == 1 ? "jogging" : "sprinting");
            out.push_back({name, 7.0f, [gait, every](float t, float) {
                               if (t < 1.0f) return Gaited(Move(0.0f, -1.0f), gait);
                               const int k = static_cast<int>((t - 1.0f) / every);
                               return Gaited(Move(0.0f, k % 2 == 0 ? 1.0f : -1.0f), gait);
                           }});
        }
    }
    // W held with A and D swapped: the diagonals, 90 degrees apart.
    out.push_back({"w+a / w+d swapped every 0.4 s, jogging", 7.0f, [](float t, float) {
                       const int k = static_cast<int>(t / 0.4f);
                       return Gaited(Move(0.707f, k % 2 == 0 ? 0.707f : -0.707f), 1);
                   }});
    // Slalom: the stick swung 35 degrees either way, twice a second.
    out.push_back({"slalom 35 deg at 2 Hz, jogging", 7.0f, [](float t, float) {
                       const float a = Radians(35.0f) * std::sin(t * 2.0f * kPi * 2.0f);
                       return Gaited(Move(std::cos(a), std::sin(a)), 1);
                   }});
    // Stop and go: the key tapped.
    out.push_back({"w tapped 0.35 s on / 0.3 s off, jogging", 7.0f, [](float t, float) {
                       return std::fmod(t, 0.65f) < 0.35f ? Gaited(Move(1.0f), 1) : PlayerControls{};
                   }});
    // Wandering: the stick's direction and the camera drift as a player's do (seeded).
    for (int seed = 1; seed <= 3; ++seed) {
        static char names[4][64];
        char*       name = names[seed];
        std::snprintf(name, 64, "wandering, seed %d", seed);
        auto rng   = std::make_shared<std::mt19937>(seed);
        auto state = std::make_shared<std::array<float, 6>>();  // angle, angle rate, cam rate, gait, hold, time
        (*state)[5] = 1e9f;
        out.push_back({name, 15.0f, [rng, state, seed](float t, float dt) {
                           auto& s = *state;
                           // Each play from the start (the matched run, then the blend): the same
                           // player, seed and all. (Carried on, the blend was given other keys.)
                           if (t < s[5]) {
                               rng->seed(static_cast<unsigned>(seed));
                               s = {0.0f, 0.0f, 0.0f, 1.0f, 1.0f, t};
                           }
                           s[5] = t;
                           std::uniform_real_distribution<float> u(-1.0f, 1.0f);
                           s[4] -= dt;
                           if (s[4] <= 0.0f) {  // every so often the player changes their mind
                               s[4] = 0.3f + 1.2f * (0.5f + 0.5f * u(*rng));
                               s[1] = Radians(200.0f) * u(*rng);
                               s[2] = Radians(150.0f) * u(*rng);
                               if (u(*rng) > 0.6f) s[3] = static_cast<float>(static_cast<int>(1.5f + 1.5f * u(*rng)));
                               if (u(*rng) > 0.85f) s[0] += kPi * (u(*rng) > 0.0f ? 0.5f : -0.5f);  // a key swapped
                           }
                           s[0] += s[1] * dt;
                           PlayerControls c = Gaited(Move(std::cos(s[0]), std::sin(s[0])), static_cast<int>(s[3]));
                           c.lookYaw        = s[2] * dt;
                           return c;
                       }});
    }
    return out;
}

struct Played {
    Watch    w;
    Recorder rec;
    int      swings = 0;  // the stick swung (a key pressed or let go, swapped)
};

Played Play(Simulation& sim, const Case& k, bool matched) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Character& p             = sim.Player();
    p.tuning.motionMatching = matched;
    Played out;
    Run(sim, 0.5f, [&](float) { return PlayerControls{}; });
    out.w.Begin(p);
    glm::vec2 was(0.0f);
    Run(
        sim, k.seconds,
        [&](float t) {
            const PlayerControls c = k.input(t, kDt);
            if (glm::length(c.move - was) > 0.5f) ++out.swings;
            was = c.move;
            return c;
        },
        &out.rec, [&](float) { out.w.Tick(p, kDt); });
    return out;
}

void PlayerLike(Simulation& sim, Report& r) {
    const char* only = std::getenv("LOCO_MM_CASE");  // (a part of a case's name: that case alone)
    const bool  logs = std::getenv("LOCO_MM_LOG") != nullptr;
    std::printf("##   %-42s %42s | %32s\n", "", "matched", "blend");
    std::printf("##   %-42s %5s %4s %4s %4s %4s %6s %6s %5s %5s | %6s %6s %5s %5s\n", "case", "sw/s", "swng", "cut", "rest", "rep", "accel", "jerk", "face", "slide", "accel", "jerk", "face", "slide");
    for (const Case& k : Cases()) {
        if (only && std::string(k.name).find(only) == std::string::npos) continue;
        const Played m = Play(sim, k, true);
        const Played b = Play(sim, k, false);
        const float  perS = static_cast<float>(m.w.switches) / k.seconds;
        std::printf("##   %-42s %5.2f %4d %4d %4d %4d %6.0f %6.0f %5.0f %5.2f | %6.0f %6.0f %5.0f %5.2f\n", k.name, perS, m.swings, m.w.cuts, m.w.restarts, m.w.repeats, m.rec.poseAccel.Pct(0.99f),
                    m.w.yawJerk.Pct(0.99f), m.w.facing.Pct(0.95f), m.rec.slide.Pct(0.95f), b.rec.poseAccel.Pct(0.99f), b.w.yawJerk.Pct(0.99f), b.w.facing.Pct(0.95f), b.rec.slide.Pct(0.95f));
        if (logs) std::printf("##     %s\n", m.w.log.c_str());
        r.prefix = k.name;
        r.quiet  = true;
        const bool steady = std::string(k.name).rfind("circles", 0) == 0;
        // Running a curve, the clip seldom changes and no turning clip plays once the curve is
        // steady (the camera starts at 1.5 s): the gait runs it, bent. Otherwise a change for each
        // swing of the stick, and half as many again, and one a second besides at most.
        if (steady) {
            r.Max("clip changes per second", perS, 0.5f);
            r.Max("turning clips played on the steady curve", static_cast<float>(m.w.turnsLate), 0.0f);
        } else {
            r.Max("clip changes", static_cast<float>(m.w.switches), 1.5f * static_cast<float>(m.swings) + k.seconds);
        }
        r.Info("stick swings", static_cast<float>(m.swings));
        r.Max("a turning clip begun again within a second", static_cast<float>(m.w.restarts), 0.0f);
        r.Info("a turning clip played twice within 2 s", static_cast<float>(m.w.repeats));
        r.Info("turns cut before they were round", static_cast<float>(m.w.cuts));
        // (No worse than the blend, give or take, and never pops.)
        r.Max("pose accel p99", m.rec.poseAccel.Pct(0.99f), std::max(900.0f, 1.15f * b.rec.poseAccel.Pct(0.99f)), "rad/s2");
        r.Max("facing swung (yaw accel p99)", m.w.yawJerk.Pct(0.99f), std::max(200.0f, 1.25f * b.w.yawJerk.Pct(0.99f)), "rad/s2");
        r.Max("facing away from the way it goes p95", m.w.facing.Pct(0.95f), std::max(25.0f, 1.25f * b.w.facing.Pct(0.95f)), "deg");
        r.Max("foot slide p95", m.rec.slide.Pct(0.95f), 0.3f, "m/s");
        r.True("no NaN in pose", m.rec.nanFrames == 0);
        r.quiet  = false;
        r.prefix.clear();
    }
}

// ---------------------------------------------------------------------------------------------
// Aiming and strafing.

// What the legs did, tick by tick.
struct Legs {
    Stat through, kneeSide, crossed;  // m one leg inside the other, deg a knee off its hinge, m the feet crossed over
    int  kneeBack = 0;
    void Tick(const Character& p, const BodyModel& body) {
        const Skeleton&                     sk = p.Skel();
        const auto&                         g  = p.Globals();
        const auto&                         m  = sk.Map();
        thread_local std::vector<PoseFault> faults;
        faults.clear();
        CheckPose(sk, body, g, faults);
        auto leg = [&](int cap, int& side) {
            for (int s = 0; s < 2; ++s)
                if (cap == body.thigh[s] || cap == body.shin[s] || cap == body.foot[s]) return side = s, true;
            return false;
        };
        float in = 0.0f, side = 0.0f;
        for (const PoseFault& f : faults) {
            if (f.kind == FaultKind::SelfHit) {
                const BodyPair& pr = body.pairs[static_cast<size_t>(f.subject)];
                int             sa = -1, sb = -1;
                if (leg(pr.a, sa) && leg(pr.b, sb) && sa != sb) in = std::max(in, f.value);
            }
            if (f.kind == FaultKind::KneeSide) side = std::max(side, f.value);
            if (f.kind == FaultKind::KneeBack) ++kneeBack;
        }
        through.Add(in);
        kneeSide.Add(side);
        // The feet crossed: the left foot on the right of the right one, across the hips.
        glm::vec3 across = g[static_cast<size_t>(m.thigh[kLeft])].pos - g[static_cast<size_t>(m.thigh[kRight])].pos;
        across.y         = 0.0f;
        if (glm::length(across) > 1e-3f) {
            const glm::vec3 apart = g[static_cast<size_t>(m.foot[kLeft])].pos - g[static_cast<size_t>(m.foot[kRight])].pos;
            crossed.Add(std::max(0.0f, -glm::dot(apart, glm::normalize(across))));
        }
    }
};

std::vector<Case> AimCases() {
    std::vector<Case> out;
    auto              aimed = [](PlayerControls c) {
        c.aim = true;
        return c;
    };
    out.push_back({"a held then d held, walking", 6.0f, [aimed](float t, float) { return aimed(Move(0.0f, t < 3.0f ? -1.0f : 1.0f)); }});
    out.push_back({"a and d swapped every 0.5 s", 6.0f, [aimed](float t, float) { return aimed(Move(0.0f, static_cast<int>(t / 0.5f) % 2 == 0 ? -1.0f : 1.0f)); }});
    out.push_back({"the stick round, 90 deg/s", 8.0f, [aimed](float t, float) {
                       const float a = Radians(90.0f) * t;
                       return aimed(Move(std::cos(a), std::sin(a)));
                   }});
    out.push_back({"a held, camera turned 60 deg/s", 6.0f, [aimed](float t, float dt) {
                       PlayerControls c = aimed(Move(0.0f, -1.0f));
                       if (t > 1.0f) c.lookYaw = Radians(60.0f) * dt;
                       return c;
                   }});
    out.push_back({"w+a and s+a swapped every 0.6 s", 6.0f, [aimed](float t, float) { return aimed(Move(static_cast<int>(t / 0.6f) % 2 == 0 ? 0.707f : -0.707f, -0.707f)); }});
    out.push_back({"a and d swapped every 0.5 s, run key", 6.0f, [aimed](float t, float) {
                       PlayerControls c = aimed(Move(0.0f, static_cast<int>(t / 0.5f) % 2 == 0 ? -1.0f : 1.0f));
                       c.sprint         = true;
                       return c;
                   }});
    return out;
}

struct AimPlayed {
    Recorder rec;
    Legs     legs;
    bool     armed = false;
};

AimPlayed PlayAimed(Simulation& sim, const Case& k, bool rifle, bool matched, const BodyModel& body) {
    AimPlayed out;
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Character& p = sim.Player();
    Run(sim, 0.3f, nullptr);
    {
        const PropDef def = rifle ? PropLibrary::Rifle() : PropLibrary::Pistol();
        sim.AddProp(def, {p.Position() + p.Forward() * 0.6f + kUp * 0.9f, kQuatIdentity});
        PlayerControls c;
        c.interact = true;
        sim.Step(c, kDt);
        Run(sim, 1.3f, nullptr);
    }
    out.armed               = p.Equipped() == (rifle ? WeaponKind::Rifle : WeaponKind::Pistol);
    p.tuning.motionMatching = matched;
    Run(sim, 0.6f, [](float) {  // the gun up
        PlayerControls c;
        c.aim = true;
        return c;
    });
    Run(sim, k.seconds, [&](float t) { return k.input(t, kDt); }, &out.rec, [&](float) { out.legs.Tick(p, body); });
    return out;
}

void AimLike(Simulation& sim, Report& r) {
    const char* only = std::getenv("LOCO_MM_CASE");
    BodyModel   body;
    body.Build(sim.Skel());
    if (const Clip* idle = sim.Anims().Get("idle")) {
        Pose               pose;
        std::vector<Xform> g;
        for (int i = 0; i < 8; ++i) {
            idle->Sample(idle->duration * static_cast<float>(i) / 8.0f, pose, sim.Skel());
            ComputeGlobals(sim.Skel(), pose, g);
            body.Calibrate(sim.Skel(), g);
        }
    }
    // The strafing clips on their own, as authored: how far the feet cross and the legs meet.
    float authoredCross = 0.0f;  // the most any strafing clip played aimed crosses the feet on its own
    {
        const Skeleton& sk = sim.Skel();
        std::printf("##   %-24s %6s %6s\n", "clip on its own", "cross", "thru");
        for (const AnimSlot& slot : sim.Anims().Slots()) {
            const std::string& n = slot.name;
            const bool side = n.find("_l") == n.size() - 2 || n.find("_r") == n.size() - 2 || n.find("_b") == n.size() - 2;
            if (!slot.clip || !slot.clip->loop || !side || n.find("crouch") != std::string::npos) continue;
            Pose               pose;
            std::vector<Xform> g;
            Legs               l;
            float              cross = 0.0f, thru = 0.0f;
            for (int i = 0; i < 60; ++i) {
                slot.clip->Sample(slot.clip->duration * static_cast<float>(i) / 60.0f, pose, sk);
                ComputeGlobals(sk, pose, g);
                const auto& m      = sk.Map();
                glm::vec3   across = g[static_cast<size_t>(m.thigh[kLeft])].pos - g[static_cast<size_t>(m.thigh[kRight])].pos;
                across.y           = 0.0f;
                const glm::vec3 apart = g[static_cast<size_t>(m.foot[kLeft])].pos - g[static_cast<size_t>(m.foot[kRight])].pos;
                cross                 = std::max(cross, -glm::dot(apart, glm::normalize(across)));
                std::vector<PoseFault> faults;
                CheckPose(sk, body, g, faults);
                for (const PoseFault& f : faults)
                    if (f.kind == FaultKind::SelfHit) {
                        const BodyPair& pr  = body.pairs[static_cast<size_t>(f.subject)];
                        auto            leg = [&](int c) { return c == body.thigh[0] || c == body.shin[0] || c == body.foot[0] ? 0 : c == body.thigh[1] || c == body.shin[1] || c == body.foot[1] ? 1 : -1; };
                        if (leg(pr.a) >= 0 && leg(pr.b) >= 0 && leg(pr.a) != leg(pr.b)) thru = std::max(thru, f.value);
                    }
            }
            std::printf("##   %-24s %6.2f %6.3f\n", n.c_str(), cross, thru);
            if (n.find("carry") == std::string::npos) authoredCross = std::max(authoredCross, cross);
        }
    }
    std::printf("##   %-46s %38s | %38s\n", "", "matched", "blend");
    std::printf("##   %-46s %6s %5s %5s %5s %5s %6s | %6s %5s %5s %5s %5s %6s\n", "case", "thru", "knee", "kbk", "cross", "slide", "accel", "thru", "knee", "kbk", "cross", "slide", "accel");
    for (int rifle = 1; rifle >= 0; --rifle) {
        for (const Case& k : AimCases()) {
            char name[96];
            std::snprintf(name, sizeof(name), "%s: %s", rifle ? "rifle" : "pistol", k.name);
            if (only && std::string(name).find(only) == std::string::npos) continue;
            const AimPlayed m   = PlayAimed(sim, k, rifle != 0, true, body);
            const AimPlayed b   = PlayAimed(sim, k, rifle != 0, false, body);
            auto            row = [](const AimPlayed& a) {
                char s[96];
                std::snprintf(s, sizeof(s), "%6.3f %5.0f %5d %5.2f %5.2f %6.0f", a.legs.through.Pct(0.99f), a.legs.kneeSide.Pct(0.99f), a.legs.kneeBack, a.legs.crossed.Pct(0.99f), a.rec.slide.Pct(0.95f),
                              a.rec.poseAccel.Pct(0.99f));
                return std::string(s);
            };
            std::printf("##   %-46s %s | %s\n", name, row(m).c_str(), row(b).c_str());
            r.prefix = name;
            r.quiet  = true;
            r.True("armed", m.armed && b.armed);
            for (int matched = 1; matched >= 0; --matched) {
                const AimPlayed&  a  = matched ? m : b;
                const std::string by = matched ? "matched: " : "blend: ";
                // (Legs strafing pass close, they do not pass through: a centimetre is the skin.)
                r.Max((by + "one leg through the other p99").c_str(), a.legs.through.Pct(0.99f), 0.01f, "m");
                r.Max((by + "knee off its hinge p99").c_str(), a.legs.kneeSide.Pct(0.99f), 0.0f, "deg");
                r.Max((by + "knee bent back (ticks)").c_str(), static_cast<float>(a.legs.kneeBack), 0.0f);
                // No further than the clips cross on their own: the strafing cycles have a crossover
                // step in them (0.26 m walking sideways, 0.32 m running), and 2 cm is for blending
                // two of them.
                r.Max((by + "feet crossed over p99").c_str(), a.legs.crossed.Pct(0.99f), authoredCross + 0.02f, "m");
                r.Max((by + "foot slide p95").c_str(), a.rec.slide.Pct(0.95f), 0.3f, "m/s");
                r.Max((by + "pose accel p99").c_str(), a.rec.poseAccel.Pct(0.99f), 900.0f, "rad/s2");
                r.True((by + "no NaN in pose").c_str(), a.rec.nanFrames == 0);
            }
            r.quiet = false;
            r.prefix.clear();
        }
    }
}

}  // namespace

std::vector<kit::Scenario> MatchPlayerScenarios() {
    return {
        {"match_player", PlayerLike},
        {"aim_player", AimLike},
    };
}
