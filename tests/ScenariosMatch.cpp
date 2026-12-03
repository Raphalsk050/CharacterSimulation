// Motion matching (character/CharacterMatch.cpp, anim/MotionMatcher.h): the standing locomotion
// played from whichever clip frame goes where the capsule is about to go.
//   audit match_database      what is in the database; every frame, asked with its own features,
//                             finds itself
//   e2e   match_steady        standing, walking, jogging, sprinting, strafing aimed: the clip that
//                             plays is that gait's own, it stays (no flicker), the feet hold
//   e2e   match_on_the_move   walk / jog / sprint, the stick swung 90 and 180 degrees: the capsule
//                             answers as it does with no clip at all, a turn about plays a turning
//                             clip, the body is round in time, the feet hold, no pops
//   e2e   match_start_stop    off from a standstill and back to it, again and again: the feet hold,
//                             no pops, it ends on the idle
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

enum class Gait { Walk, Jog, Sprint };

PlayerControls Ctl(Gait g, float forward, float right) {
    PlayerControls c = Move(forward, right);
    c.walk           = g == Gait::Walk;
    c.sprint         = g == Gait::Sprint;
    return c;
}

const std::string& Slot(const Character& p) {
    static const std::string none = "-";
    const auto*              db   = p.Motion();
    const int                e    = p.Debug().match.entry;
    return db && e >= 0 && p.Debug().match.on ? db->Entries()[static_cast<size_t>(e)].slot : none;
}

// The pose acceleration a clip has on its own, played at its pace: per tick the fastest change of
// any bone's turning speed, as CharacterMetrics::poseAccel measures it (trunk, neck, arms, legs).
Stat ClipAccel(const Clip& c, const Skeleton& sk) {
    const auto&      m = sk.Map();
    std::vector<int> bones{m.hips};
    bones.insert(bones.end(), m.spineChain.begin(), m.spineChain.end());
    bones.insert(bones.end(), m.neckChain.begin(), m.neckChain.end());
    for (int s = 0; s < 2; ++s)
        for (int b : {m.upperArm[s], m.lowerArm[s], m.thigh[s], m.calf[s]}) bones.push_back(b);
    const float            dt = 1.0f / 60.0f;
    Pose                   p;
    std::vector<Xform>     g, was;
    std::vector<glm::vec3> vel(static_cast<size_t>(sk.Count()), glm::vec3(0.0f));
    Stat                   out;
    for (int i = 0; static_cast<float>(i) * dt <= c.duration; ++i) {
        c.Sample(static_cast<float>(i) * dt, p, sk);
        ComputeGlobals(sk, p, g);
        float most = 0.0f;
        for (int b : bones) {
            if (b < 0 || i == 0) continue;
            const glm::vec3 w = QuatToScaledAxis(g[static_cast<size_t>(b)].rot * glm::conjugate(was[static_cast<size_t>(b)].rot)) / dt;
            if (i >= 2) most = std::max(most, glm::length(w - vel[static_cast<size_t>(b)]) / dt);
            vel[static_cast<size_t>(b)] = w;
        }
        if (i >= 2) out.Add(most);
        was = g;
    }
    return out;
}

Character& Matched(Simulation& sim) {
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Character& p             = sim.Player();
    p.tuning.motionMatching = true;
    return p;
}

void Database(Simulation& sim, Report& r) {
    Character& p = Matched(sim);
    Run(sim, 0.2f, [&](float) { return PlayerControls{}; });
    const MotionDatabase* db = p.Motion();
    r.True("a database was built", db && !db->Empty());
    if (!db || db->Empty()) return;
    int turns = 0, cycles = 0;
    for (const auto& e : db->Entries()) {
        std::printf("##   %-28s %-44s x%.2f  %4d frames  tags %2u\n", e.slot.c_str(), e.clip->name.c_str(), e.rate, e.count, e.tags);
        turns += (e.tags & MotionDatabase::kTurn) ? 1 : 0;
        cycles += (e.tags & MotionDatabase::kCycle) ? 1 : 0;
    }
    r.Info("frames", static_cast<float>(db->FrameCount()));
    for (const auto& e : db->Entries())
        if (e.slot.find("180") != std::string::npos || (e.tags & MotionDatabase::kCycle)) {
            const Stat a = ClipAccel(*e.clip, p.Skel());
            std::printf("##   %-22s on its own: pose accel p99 %6.0f, max %6.0f rad/s2\n", e.slot.c_str(), a.Pct(0.99f), a.Max());
        }
    r.Min("turning clips in it", static_cast<float>(turns), 40.0f);
    r.Min("gait cycles in it", static_cast<float>(cycles), 8.0f);
    // Asked with its own features, a frame finds itself (or one that is the same to the search).
    int   missed = 0, asked = 0;
    float worst  = 0.0f;
    // (Without the turning clips' bias: what is asked is that every frame can be found.)
    MotionDatabase plain = *db;
    plain.SetBias(0xffffffffu, 0.0f);
    for (int f = 0; f < plain.FrameCount(); f += 7) {
        const auto& fr = plain.FrameAt(f);
        float       raw[MotionDatabase::kDims], q[MotionDatabase::kDims];
        plain.Features(p.Skel(), fr.entry, fr.time, raw);
        plain.Normalize(raw, q);
        const auto res = plain.Search(q, 0xffffffffu);
        ++asked;
        worst = std::max(worst, res.cost);
        if (res.cost > 1e-4f) ++missed;
    }
    r.Max("frames that did not find themselves", static_cast<float>(missed), 0.0f, ("of " + std::to_string(asked)).c_str());
    r.Info("worst self cost", worst);
}

void Steady(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        Gait        gait;
        float       forward, right;
        bool        aim;
        const char* want;  // the slot that should play (prefix)
    };
    const Case cases[] = {
        {"standing", Gait::Jog, 0.0f, 0.0f, false, "idle"},  {"walking", Gait::Walk, 1.0f, 0.0f, false, "walk_f"},
        {"jogging", Gait::Jog, 1.0f, 0.0f, false, "jog_f"},  {"sprinting", Gait::Sprint, 1.0f, 0.0f, false, "sprint_f"},
        {"aimed, strafing left", Gait::Walk, 0.0f, -1.0f, true, "walk_l"},
        // (Aimed with the run key held, a jog: the legs are the pistol's own, Lyra's walk goes at its pace.)
        {"aimed, jogging left", Gait::Sprint, 0.0f, -1.0f, true, "pistol_walk_l"},
    };
    for (const Case& k : cases) {
        auto ctl = [&](float) {
            PlayerControls c = Ctl(k.gait, k.forward, k.right);
            c.aim            = k.aim;
            return c;
        };
        // The blend, for comparison.
        Recorder blend;
        {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            if (k.aim) sim.GiveWeapon(sim.Player(), WeaponModel::Pistol, true);
            Run(sim, 2.5f, ctl);
            Run(sim, 3.0f, ctl, &blend);
        }
        Character& p = Matched(sim);
        if (k.aim) sim.GiveWeapon(p, WeaponModel::Pistol, true);
        Run(sim, 2.5f, ctl);
        Recorder rec;
        int      right = 0, ticks = 0;
        const int switches = p.Debug().switches;
        Run(sim, 3.0f, ctl, &rec, [&](float) {
            ++ticks;
            right += Slot(p).rfind(k.want, 0) == 0 ? 1 : 0;
        });
        std::printf("##   %-22s plays %s (%s), %d switches in 3 s, speed %.2f m/s\n", k.name, Slot(p).c_str(), p.Debug().match.clip.c_str(), p.Debug().switches - switches, glm::length(Flatten(p.Velocity())));
        r.prefix = k.name;
        r.True("matched", p.Debug().match.on);
        r.Min((std::string("share of ticks on ") + k.want).c_str(), static_cast<float>(right) / static_cast<float>(std::max(ticks, 1)), 0.9f);
        r.Max("switches in 3 s", static_cast<float>(p.Debug().switches - switches), 3.0f);
        r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.15f, "m/s");
        // (No worse than the blend, give or take a tenth: the sprint clip played alone is at some
        // 735 rad/s2 in the blend too, its arms' swing.)
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), std::max(600.0f, 1.1f * blend.poseAccel.Pct(0.99f)), "rad/s2");
        r.Info("... the blend's", blend.poseAccel.Pct(0.99f), "rad/s2");
        r.prefix.clear();
    }
}

void OnTheMove(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        Gait        gait;
        float       degrees;  // the swing, positive to the left
        float       roundBy;  // s: the body faces the new way by then (as turn_on_the_move)
    };
    const Case cases[] = {
        {"walking, turned about", Gait::Walk, 180.0f, 1.5f}, {"walking, 90 left", Gait::Walk, 90.0f, 1.25f},       {"jogging, turned about", Gait::Jog, 180.0f, 1.45f},
        {"jogging, 90 right", Gait::Jog, -90.0f, 1.15f},     {"jogging, 135 left", Gait::Jog, 135.0f, 1.35f},      {"sprinting, turned about", Gait::Sprint, 180.0f, 1.65f},
        {"sprinting, 90 left", Gait::Sprint, 90.0f, 1.35f},
    };
    for (const Case& k : cases) {
        const float a = Radians(k.degrees);
        const float f = std::cos(a), rt = -std::sin(a);
        auto        halfWay = [&](Character& who, float t, float& at) {
            const glm::vec3 want = Flatten(who.Debug().desiredVelocity);
            if (at < 0.0f && glm::length(want) > 0.3f && glm::dot(Flatten(who.Velocity()), glm::normalize(want)) >= 0.5f * glm::length(want)) at = t;
        };
        // The capsule with no clip of any kind turning it (the blend, no turning clips).
        float alone = -1.0f;
        {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Character& q        = sim.Player();
            q.tuning.turnClips = false;
            Run(sim, 2.2f, [&](float) { return Ctl(k.gait, 1.0f, 0.0f); });
            Run(sim, 2.4f, [&](float) { return Ctl(k.gait, f, rt); }, nullptr, [&](float t) { halfWay(q, t, alone); });
        }
        Character& p = Matched(sim);
        Run(sim, 2.2f, [&](float) { return Ctl(k.gait, 1.0f, 0.0f); });
        const float     pace = glm::length(Flatten(p.Velocity()));
        const glm::vec3 was  = SafeNormalize(Flatten(p.Velocity()), Flatten(p.Forward()));
        Recorder        rec;
        float           roundAt = -1.0f, facingErr = 180.0f, half = -1.0f, oldWay = 0.0f;
        std::string     turnClip = "-", seen;
        std::set<std::string> turnsSeen;
        int             switches = p.Debug().switches;
        Run(sim, 2.4f, [&](float) { return Ctl(k.gait, f, rt); }, &rec, [&](float t) {
            const std::string& s = Slot(p);
            if (s.rfind("turn_", 0) == 0) {
                if (turnClip == "-") turnClip = s;
                turnsSeen.insert(s);
            }
            if (seen.empty() || seen.rfind(s) != seen.size() - s.size()) seen += (seen.empty() ? "" : " > ") + s;
            const glm::vec3 want = Flatten(p.Debug().desiredVelocity);
            const glm::vec3 v    = Flatten(p.Velocity());
            halfWay(p, t, half);
            oldWay += std::max(glm::dot(v, was), 0.0f) * kDt;
            if (glm::length(want) > 0.3f) {
                facingErr = std::abs(Degrees(AngleDiff(YawOf(want), p.Yaw())));
                if (roundAt < 0.0f && facingErr < 15.0f) roundAt = t;
                if (facingErr > 25.0f) roundAt = -1.0f;
            }
        });
        switches = p.Debug().switches - switches;
        std::printf("##   %-24s pace %.2f, plays %s; round after %.2f s, half way after %.2f s (%.2f s no clip), old way %.2f m, %d switches\n", k.name, pace, seen.c_str(), roundAt, half, alone,
                    oldWay, switches);
        r.prefix = k.name;
        if (std::abs(k.degrees) >= 130.0f && k.gait != Gait::Walk) r.True("a turning clip was matched", turnClip != "-");
        r.True("the capsule came half way round", half >= 0.0f && alone >= 0.0f);
        // (A little later at most: matched, speeding up against the way the body faces is held
        // to tuning.mmBackPush while the turning clip brings it round, the small brake the user
        // allowed; a sprint turned about comes half way round a tenth of a second later.)
        r.Max("... later than with no clip by", half - alone, 0.15f, "s");
        r.Max("ran on the old way after the swing", oldWay, 0.3f * pace, "m");
        r.Min("round in time (s; -1 never)", roundAt >= 0.0f ? k.roundBy - roundAt : -1.0f, 0.0f, "s to spare");
        r.Max("facing off the stick at the end", facingErr, 10.0f, "deg");
        r.True("no NaN in pose", rec.nanFrames == 0);
        r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.30f, "m/s");
        // (Held to 900 rad/s2, or to the turning clip played as recorded when that is more: the
        // sprinter's turn about is at some 1000 on its own, braking from 6 m/s.)
        float own = 0.0f;
        for (const auto& e : p.Motion()->Entries())
            if (turnsSeen.count(e.slot)) own = std::max(own, ClipAccel(*e.clip, p.Skel()).Pct(0.99f));
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), std::max(900.0f, 1.1f * own), "rad/s2");
        r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
        if (own > 0.0f) r.Info("... the turning clip's own p99", own, "rad/s2");
        r.Max("switches in 2.4 s", static_cast<float>(switches), 8.0f);
        r.prefix.clear();
    }
}

void StartStop(Simulation& sim, Report& r) {
    Character& p = Matched(sim);
    Run(sim, 1.0f, [&](float) { return PlayerControls{}; });
    Recorder rec;
    const int switches = p.Debug().switches;
    for (int i = 0; i < 4; ++i) {
        const Gait g = i % 2 == 0 ? Gait::Jog : Gait::Walk;
        Run(sim, 1.2f, [&](float) { return Ctl(g, i < 2 ? 1.0f : -1.0f, 0.0f); }, &rec);
        Run(sim, 1.3f, [&](float) { return PlayerControls{}; }, &rec);
    }
    std::printf("##   ends on %s, %d switches\n", Slot(p).c_str(), p.Debug().switches - switches);
    r.True("ends on the idle", Slot(p).rfind("idle", 0) == 0);
    r.True("no NaN in pose", rec.nanFrames == 0);
    r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.25f, "m/s");
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 900.0f, "rad/s2");
    r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
}

}  // namespace

std::vector<kit::Scenario> MatchScenarios() {
    return {
        {"match_database", Database},
        {"match_steady", Steady},
        {"match_on_the_move", OnTheMove},
        {"match_start_stop", StartStop},
    };
}
