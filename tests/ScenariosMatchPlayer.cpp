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
        // (Not while it side-steps to keys swapped to and fro: it faces as it faced, on purpose.)
        if (glm::length(v) > 1.0f && !p.Aiming() && !p.Debug().match.sideStep) facing.Add(std::abs(Degrees(AngleDiff(YawOf(v), p.Yaw()))));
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
            // (A turning clip: a stop is begun again as often as the key is tapped.)
            if (auto it = left.find(md.entry); it != left.end() && turns.count(E[static_cast<size_t>(md.entry)].clip) && now - it->second.first < 1.0f - 0.5f * dt &&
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

// ---------------------------------------------------------------------------------------------
// Standing still while the view moves.

// Standing with the stick let go, the mouse moves the camera and nothing else: the body plays its
// idle, one clip, and does not turn. (The prediction carried the view's turning on into the facing
// asked for, and a stand with the mouse moved was matched as a turn: clips picked one after
// another.)
void StandStill(Simulation& sim, Report& r) {
    struct Look {
        const char*                 name;
        std::function<float(float)> rate;  // rad/s the view turns at time t
    };
    const std::vector<Look> looks = {
        {"view still", [](float) { return 0.0f; }},
        {"view turned 60 deg/s", [](float) { return Radians(60.0f); }},
        {"view turned 180 deg/s", [](float) { return Radians(180.0f); }},
        {"view turned 400 deg/s", [](float) { return Radians(400.0f); }},
        {"view swept to and fro, 2 Hz", [](float t) { return Radians(240.0f) * std::sin(t * 4.0f * kPi); }},
        {"view flicked 40 deg every 0.5 s", [](float t) { return std::fmod(t, 0.5f) < kDt ? Radians(40.0f) / kDt : 0.0f; }},
        {"view jittered (a hand on the mouse)", [](float t) { return Radians(25.0f) * std::sin(t * 37.0f) + Radians(12.0f) * std::sin(t * 91.0f); }},
    };
    // Standing, matched or not, is the same stand: the same idle at the same moment of it. (What
    // is tuned on a body standing, how it takes a shove or lands a drop, is tuned on this pose.)
    {
        std::vector<Xform> stand[2];
        for (int matched = 0; matched < 2; ++matched) {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            sim.Player().tuning.motionMatching = matched != 0;
            Run(sim, 1.0f, nullptr);
            stand[matched] = sim.Player().Globals();
            if (std::getenv("LOCO_MM_LOG")) {
                const Character& q = sim.Player();
                const auto&      m = q.Skel().Map();
                std::printf("##     %s yaw %.2f at %.3f %.3f %.3f | clip %s | foot L %.3f %.3f %.3f R %.3f %.3f %.3f | lock %d%d contact %.0f%.0f pelvis %.3f\n", matched ? "matched" : "blend  ",
                            Degrees(q.Yaw()), q.Position().x, q.Position().y, q.Position().z, q.Debug().clipName.c_str(), stand[matched][m.foot[0]].pos.x, stand[matched][m.foot[0]].pos.y,
                            stand[matched][m.foot[0]].pos.z, stand[matched][m.foot[1]].pos.x, stand[matched][m.foot[1]].pos.y, stand[matched][m.foot[1]].pos.z, q.Debug().locked[0] ? 1 : 0,
                            q.Debug().locked[1] ? 1 : 0, q.Debug().contact[0], q.Debug().contact[1], q.Metrics().pelvisOffset);
            }
        }
        if (std::getenv("LOCO_MM_LOG")) {
            const Character& q = sim.Player();
            const auto&      md = q.Debug().match;
            if (const Clip* idle = q.Motion() && md.entry >= 0 ? q.Motion()->Entries()[static_cast<size_t>(md.entry)].clip : nullptr) {
                Pose               pose;
                std::vector<Xform> g;
                for (float t : {0.0f, 0.5f, 1.0f, md.time}) {
                    idle->Sample(t, pose, q.Skel());
                    ComputeGlobals(q.Skel(), pose, g);
                    std::printf("##     the idle at %.2f s: foot L z %.3f R z %.3f (playing at %.2f)\n", t, g[static_cast<size_t>(q.Skel().Map().foot[0])].pos.z, g[static_cast<size_t>(q.Skel().Map().foot[1])].pos.z, md.time);
                }
            }
        }
        float apart = 0.0f, turned = 0.0f;
        int   worst = 0;
        for (size_t i = 0; i < stand[0].size() && i < stand[1].size(); ++i) {
            const float d = glm::distance(stand[0][i].pos, stand[1][i].pos);
            if (d > apart) apart = d, worst = static_cast<int>(i);
            turned = std::max(turned, Degrees(2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(stand[0][i].rot, stand[1][i].rot))))));
        }
        std::printf("##   standing 1 s, matched against the blend: bones apart by %.4f m at most (%s), turned by %.2f deg\n", apart, sim.Player().Skel()[worst].name.c_str(), turned);
        r.Max("standing: matched and blended poses apart", apart, 0.005f, "m");
    }
    // Each from a stand, and just after a jog let go (the stop still playing when the mouse moves).
    for (int after = 0; after < 2; ++after) {
        for (const Look& k : looks) {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Character& p            = sim.Player();
            p.tuning.motionMatching = true;
            if (after) Run(sim, 1.5f, [](float) { return Gaited(Move(1.0f), 1); });
            // (Out of a jog, the stop is played out with the view moving already.)
            Run(sim, after ? 2.5f : 1.0f, [&](float t) {
                PlayerControls c;
                if (after) c.lookYaw = k.rate(t) * kDt;
                return c;
            });
            const int   switches0 = p.Debug().switches;
            const float yaw0      = p.Yaw();
            float       turned    = 0.0f;
            int         notIdle   = 0, ticks = 0;
            glm::vec3   at0       = p.Position();
            Recorder    rec;
            Run(
                sim, 5.0f,
                [&](float t) {
                    PlayerControls c;
                    c.lookYaw = k.rate(t) * kDt;
                    return c;
                },
                &rec, [&](float) {
                    const auto& md = p.Debug().match;
                    const auto* db = p.Motion();
                    ++ticks;
                    if (!db || !md.on || md.entry < 0 || !(db->Entries()[static_cast<size_t>(md.entry)].tags & MotionDatabase::kIdle)) ++notIdle;
                    turned = std::max(turned, std::abs(Degrees(AngleDiff(p.Yaw(), yaw0))));
                });
            char name[96];
            std::snprintf(name, sizeof(name), "%s%s", after ? "after a jog: " : "", k.name);
            r.prefix = name;
            r.quiet  = true;
            std::printf("##   %-52s changes %2d  not idle %3d/%d  turned %5.1f deg  moved %.3f m  pose speed p99 %.2f\n", name, p.Debug().switches - switches0, notIdle, ticks, turned,
                        glm::distance(p.Position(), at0), rec.poseSpeed.Pct(0.99f));
            r.Max("clip changes standing", static_cast<float>(p.Debug().switches - switches0), 0.0f);
            r.Max("ticks not on the idle", static_cast<float>(notIdle), 0.0f);
            r.Max("the body turned", turned, 1.0f, "deg");
            r.Max("the body moved", glm::distance(p.Position(), at0), 0.02f, "m");
            r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.05f, "m/s");
            r.True("no NaN in pose", rec.nanFrames == 0);
            r.quiet = false;
            r.prefix.clear();
        }
    }
}

// Coming to a stand and setting off, on the feet themselves: a foot the clip has planted stays
// where it is in the world, and no foot is drawn back. Matched and with the blend, side by side.
void StopsAndStarts(Simulation& sim, Report& r) {
    struct Feet {
        float       slide = 0.0f, back = 0.0f, ankle = 0.0f, went = 0.0f, settle = -1.0f;
        std::string log;
    };
    auto play = [&](int gait, bool matched, float held, bool start) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p            = sim.Player();
        p.tuning.motionMatching = matched;
        // (LOCO_MM_STOP_PACE / LOCO_MM_STOP_EASE: to weigh one against the other.)
        if (const char* v = std::getenv("LOCO_MM_STOP_PACE")) p.tuning.mmStopPace = static_cast<float>(std::atof(v));
        if (const char* v = std::getenv("LOCO_MM_STOP_EASE")) p.tuning.mmStopEase = static_cast<float>(std::atof(v));
        Run(sim, 0.5f, nullptr);
        Watch w;
        w.Begin(p);
        const auto& m = p.Skel().Map();
        Feet        f;
        glm::vec3   p1[2], p2[2], at0(0.0f);
        float       back[2] = {0.0f, 0.0f};
        int         n       = 0;
        const float total   = start ? 2.0f : held + 3.0f;
        Run(
            sim, total, [&](float t) { return t < held || start ? Gaited(Move(1.0f), gait) : PlayerControls{}; }, nullptr,
            [&](float t) {
                w.Tick(p, kDt);
                const bool measured = start ? true : t >= held;
                if (measured && at0 == glm::vec3(0.0f)) at0 = p.Position();
                for (int s = 0; s < 2; ++s) {
                    const glm::vec3 at = p.BoneWorld(m.foot[s]).pos;
                    if (measured && n >= 2) {
                        const float along = glm::dot(at - p1[s], p.Forward());
                        back[s]           = along < -0.002f ? back[s] - along : 0.0f;
                        f.back            = std::max(f.back, back[s]);
                        f.ankle           = std::max(f.ankle, glm::length(at - 2.0f * p1[s] + p2[s]) / (kDt * kDt));
                        if (p.Debug().contact[s] > 0.5f) f.slide += glm::length(Flatten(at - p1[s]));
                    }
                    p2[s] = p1[s], p1[s] = at;
                }
                ++n;
                if (!start && t >= held && f.settle < 0.0f && glm::length(Flatten(p.Velocity())) < 0.05f) f.settle = t - held;
            });
        f.went = glm::distance(Flatten(p.Position()), Flatten(at0));
        f.log  = w.log;
        return f;
    };
    const bool logs = std::getenv("LOCO_MM_LOG") != nullptr;
    // The stops on their own, as authored: how far each goes, and how far it draws a foot back.
    float authoredBack = 0.0f, authoredStart = 0.0f;  // (the stops; the starts)
    {
        sim.Reset();
        Character& p            = sim.Player();
        p.tuning.motionMatching = true;
        Run(sim, 0.2f, nullptr);
        const Skeleton& sk = p.Skel();
        if (const MotionDatabase* db = p.Motion()) {
            for (const auto& e : db->Entries()) {
                const bool isStart = (e.tags & MotionDatabase::kStart) != 0 && e.slot.rfind("mm_start_", 0) == 0;
                if ((!(e.tags & MotionDatabase::kStop) && !isStart) || !(e.tags & MotionDatabase::kFree) || e.slot.find("reface") != std::string::npos) continue;
                const Clip&        c = *e.clip;
                Pose               pose;
                std::vector<Xform> g;
                glm::vec3          was[2];
                float              back[2] = {0.0f, 0.0f}, worst = 0.0f, worstAt = 0.0f;
                for (float t = 0.0f; t <= c.duration; t += 1.0f / 60.0f) {
                    c.Sample(t, pose, sk);
                    ComputeGlobals(sk, pose, g);
                    const RootSample rs = c.RootAt(t);
                    const Xform      root{rs.pos, YawQuat(rs.yaw)};
                    for (int s = 0; s < 2; ++s) {
                        const glm::vec3 at = root.Apply(g[static_cast<size_t>(sk.Map().foot[s])].pos);
                        if (t > 0.0f) {
                            const float along = (at - was[s]).z;
                            back[s]           = along < -0.002f ? back[s] - along : 0.0f;
                            if (back[s] > worst) worst = back[s], worstAt = t;
                        }
                        was[s] = at;
                    }
                }
                (isStart ? authoredStart : authoredBack) = std::max(isStart ? authoredStart : authoredBack, worst);
                if (logs) {
                    const Stat own = ClipAccel(c, sk, e.rate);
                    std::printf("##   %-28s pose accel as recorded, at its rate %.2f: p99 %.0f, most %.0f rad/s2\n", e.slot.c_str(), e.rate, own.Pct(0.99f), own.Max());
                }
                if (logs) std::printf("##   %-28s %.2f s  goes %.2f m  draws a foot back %.3f m (by %.2f s)\n", e.slot.c_str(), c.duration, glm::length(c.RootDelta(0.0f, c.duration).pos), worst, worstAt);
            }
        }
        r.Info("stops as authored: a foot drawn back, most", authoredBack, "m");
        r.Info("starts as authored: a foot drawn back, most", authoredStart, "m");
    }
    std::printf("##   %-34s %28s | %28s\n", "", "matched", "blend");
    std::printf("##   %-34s %6s %6s %6s %6s | %6s %6s %6s %6s\n", "case", "slide", "back", "ankle", "went", "slide", "back", "ankle", "went");
    for (int start = 0; start < 2; ++start) {
        for (int gait = 0; gait < 3; ++gait) {
            // (Let go at several moments of the stride: a stop finds either foot ahead.)
            for (float held : {2.0f, 2.13f, 2.27f, 2.4f}) {
                if (start && held != 2.0f) continue;
                char name[96];
                if (start) std::snprintf(name, sizeof(name), "start, %s", gait == 0 ? "walking" : gait == 1 ? "jogging" : "sprinting");
                else std::snprintf(name, sizeof(name), "stop, %s, let go at %.2f s", gait == 0 ? "walking" : gait == 1 ? "jogging" : "sprinting", held);
                const Feet a = play(gait, true, held, start != 0), b = play(gait, false, held, start != 0);
                std::printf("##   %-34s %6.3f %6.3f %6.0f %6.2f | %6.3f %6.3f %6.0f %6.2f\n", name, a.slide, a.back, a.ankle, a.went, b.slide, b.back, b.ankle, b.went);
                if (logs) std::printf("##     %s\n", a.log.c_str());
                r.prefix = name;
                r.quiet  = true;
                // (A sprint's feet are seldom down and never long: more is let through.)
                r.Max("planted feet slid", a.slide, std::max(start ? 0.25f : 0.15f, 1.25f * b.slide), "m");
                // (No further than the stops draw one back on their own: the lead foot brought back
                // under the body as it settles, up to 0.44 m in Epic's walking stop.)
                // (Setting off likewise: the starts push off a foot set back, as recorded.)
                // (From a stand into a sprint a foot is dropped back to push off, as sprinters do off no
                // blocks: 0.38 m here, 0.24 m with the blend. Held to 0.40 m.)
                r.Max("a foot drawn back", a.back, std::max(start ? std::max(authoredStart + 0.10f, 0.40f) : 1.25f * authoredBack, 1.25f * b.back), "m");
                r.Max("ankle acceleration", a.ankle, std::max(250.0f, 1.25f * b.ankle), "m/s2");
                r.quiet = false;
                r.prefix.clear();
            }
        }
    }
}

// Getting into a car matched: the walk to the door is locomotion with the stick taken over, and it
// ends turned to the door on the spot. (Matched, the body's facing was the matching's own: the turn
// to the door was undone every tick and the door never opened.)
void CarMatched(Simulation& sim, Report& r) {
    struct From {
        const char* name;
        glm::vec3   at;     // in the car's frame, from the driver's door (x out of the car, z along it)
        float       yaw;    // facing, against the car's
        int         gait;   // -1 standing, else walked up to the key press at this gait
        float       look;   // rad/s the view turns all along
    };
    const std::vector<From> froms = {
        {"standing behind the door", {1.3f, 0.0f, -2.5f}, 0.0f, -1, 0.0f},
        {"standing ahead, facing away", {1.5f, 0.0f, 2.5f}, 0.0f, -1, 0.0f},
        {"standing at the door, back to it", {0.9f, 0.0f, 0.0f}, kPi * 0.5f, -1, 0.0f},
        {"standing on the other side", {-4.0f, 0.0f, 0.0f}, 0.0f, -1, 0.0f},
        {"jogging up", {4.0f, 0.0f, -4.0f}, 0.0f, 1, 0.0f},
        {"sprinting past", {2.0f, 0.0f, -6.0f}, 0.0f, 2, 0.0f},
        {"standing, the view turned 120 deg/s", {1.3f, 0.0f, -2.5f}, 0.0f, -1, Radians(120.0f)},
        {"jogging up, the view swept", {4.0f, 0.0f, -4.0f}, 0.0f, 1, Radians(90.0f)},
    };
    for (const char* model : {"hatchback", "truck"}) {
        for (const From& f : froms) {
            sim.Reset();
            Car* car = nullptr;
            if (const auto* m = sim.GetLevel().FindMarker(std::string("car_") + model)) {
                float d = 6.0f;
                for (auto& c : sim.Cars())
                    if (const float dist = glm::distance(Flatten(c->vehicle.Origin().pos), Flatten(m->pos)); dist < d) d = dist, car = c.get();
            }
            char name[96];
            std::snprintf(name, sizeof(name), "%s, %s", model, f.name);
            r.prefix = name;
            r.quiet  = true;
            r.True("car is in the car park", car != nullptr);
            if (!car) continue;
            Character& p            = sim.Player();
            p.tuning.motionMatching = true;
            const float     carYaw  = YawOfQuat(car->vehicle.Origin().rot);
            const float     side    = car->model->wheelCentre[0].x;
            const glm::vec3 start   = car->vehicle.ToWorld({side + (side > 0.0f ? f.at.x : -f.at.x), 0.0f, f.at.z});
            sim.TeleportPlayer({start.x, 0.0f, start.z}, carYaw + f.yaw);
            Run(sim, 0.4f, nullptr);
            if (f.gait >= 0) Run(sim, 0.8f, [&](float) { return Gaited(Move(1.0f), f.gait); });
            float tSeated = -1.0f, tDoor = -1.0f;
            bool  matched = false;
            Run(
                sim, 12.0f,
                [&](float t) {
                    PlayerControls c;
                    c.vehicle = t < kDt * 0.5f;
                    c.lookYaw = f.look * kDt * std::sin(t * 3.0f);
                    return c;
                },
                nullptr, [&](float t) {
                    if (p.VehiclePhase() == CarPhase::Approach && p.Debug().match.on) matched = true;
                    if (tDoor < 0.0f && p.VehiclePhase() != CarPhase::Approach && p.VehiclePhase() != CarPhase::None) tDoor = t;
                    if (tSeated < 0.0f && p.VehiclePhase() == CarPhase::Seated) tSeated = t;
                });
            std::printf("##   %-52s door at %5.2f s  seated at %5.2f s  %s\n", name, tDoor, tSeated, p.Driving() ? "driving" : "NOT IN");
            r.True("the walk to the door was matched", matched);
            r.True("ends up at the wheel", p.Driving());
            r.Max("time from the key to the door", tDoor < 0.0f ? 99.0f : tDoor, 7.0f, "s");
            r.Max("time from the key to seated", tSeated < 0.0f ? 99.0f : tSeated, 10.0f, "s");
            r.quiet = false;
            r.prefix.clear();
        }
    }
}

}  // namespace

std::vector<kit::Scenario> MatchPlayerScenarios() {
    return {
        {"match_player", PlayerLike},
        {"match_still", StandStill},
        {"match_car", CarMatched},
        {"match_feet", StopsAndStarts},
        {"aim_player", AimLike},
    };
}
