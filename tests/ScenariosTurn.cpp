// Turning on the move (character/CharacterTurn.cpp): walking, jogging or sprinting one way, the stick
// swung round. Turned about, the body slows, plants and turns over a foot (a turn_* clip), and runs
// on; less than that it bends round on the move. Either way the capsule answers the stick as it
// does on the run: the clip never carries the body on the old way.
//   e2e   turn_on_the_move     walk / jog / sprint, 90 to 180 degrees either way: a turning clip plays
//                              turned about (none at 90), the capsule comes round as soon as it does
//                              with no clip, the body is round in time, never goes backwards, the
//                              feet hold, it runs on at its pace
//         turn_not_when        aiming (the legs strafe), or a gentle swing of the stick: no turning clip
//   audit turn_clips           what BuildTurns read off each turn_* clip: angle, when the turn begins
//                              and ends, the run-in speed and steps, and how the root goes meanwhile
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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

void Clips(Simulation& sim, Report& r) {
    const auto&     turns = sim.Player().Turns();
    const Skeleton& sk    = sim.Player().Skel();
    const auto&     m     = sk.Map();
    int             read  = 0;
    Pose               pose;
    std::vector<Xform> g;
    for (const Character::TurnClip& tc : turns) {
        const Clip& c = *tc.clip;
        const int   n = static_cast<int>(c.motion.size());
        // The pelvis (the line through the hips, square to it) against the root: the way the body
        // faces, against the way the clip's root does.
        float lag = 0.0f, lagAt = 0.0f, rootHalf = -1.0f, bodyHalf = -1.0f, root90 = -1.0f, body90 = -1.0f, bodyBack = 0.0f;
        float bodyYaw0 = 0.0f;
        for (int f = 0; f < n; ++f) {
            const float t = static_cast<float>(f) / c.sampleRate;
            c.Sample(t, pose, sk);
            ComputeGlobals(sk, pose, g);
            const glm::vec3 across = g[static_cast<size_t>(m.thigh[kRight])].pos - g[static_cast<size_t>(m.thigh[kLeft])].pos;
            const float     off    = YawOf(Flatten(glm::cross(kUp, across)));  // (pose space: the root faces +Z, +X its left)
            const float     body   = tc.yaw[static_cast<size_t>(f)] + off;
            if (f == 0) bodyYaw0 = body;
            // (LOCO_TURN_DUMP=<part of a clip's name>: that clip frame by frame.)
            static const char* dump = std::getenv("LOCO_TURN_DUMP");
            if (dump && c.name.find(dump) != std::string::npos && f % 3 == 0 && f > 0) {
                const glm::vec3 v = Flatten(c.motion[static_cast<size_t>(f)].pos - c.motion[static_cast<size_t>(f - 1)].pos) * c.sampleRate;
                std::printf("##       %.2f s  root yaw %7.1f (unwrapped %7.1f)  pelvis off %7.1f  speed %.2f m/s going %7.1f\n", t, Degrees(c.motion[static_cast<size_t>(f)].yaw), Degrees(tc.yaw[static_cast<size_t>(f)]),
                            Degrees(off), glm::length(v), glm::length(v) > 0.05f ? Degrees(YawOf(v)) : 0.0f);
            }
            if (std::abs(off) > std::abs(lag)) lag = off, lagAt = t;
            const float turned = std::abs(tc.yaw[static_cast<size_t>(f)] - tc.yaw[0]), bodyTurned = std::abs(body - bodyYaw0);
            if (rootHalf < 0.0f && turned >= 0.5f * std::abs(tc.angle)) rootHalf = t;
            if (bodyHalf < 0.0f && bodyTurned >= 0.5f * std::abs(tc.angle)) bodyHalf = t;
            if (root90 < 0.0f && turned >= 0.9f * std::abs(tc.angle)) root90 = t;
            if (body90 < 0.0f && bodyTurned >= 0.9f * std::abs(tc.angle)) body90 = t;
            if (f > 0) {
                const glm::vec3 v = Flatten(c.motion[static_cast<size_t>(f)].pos - c.motion[static_cast<size_t>(f - 1)].pos) * c.sampleRate;
                bodyBack          = std::max(bodyBack, -glm::dot(v, glm::vec3(std::sin(c.motion[static_cast<size_t>(f)].yaw + off), 0.0f, std::cos(c.motion[static_cast<size_t>(f)].yaw + off))));
            }
        }

        // The root as it goes: its speed against the way it faces (backwards: negative), and its
        // speed when it is half way round.
        float back = 0.0f, slowest = 1e9f, half = -1.0f;
        for (int f = 1; f < n; ++f) {
            const glm::vec3 v   = Flatten(c.motion[static_cast<size_t>(f)].pos - c.motion[static_cast<size_t>(f - 1)].pos) * c.sampleRate;
            const float     yaw = c.motion[static_cast<size_t>(f)].yaw;
            const glm::vec3 fwd = {std::sin(yaw), 0.0f, std::cos(yaw)};
            back                = std::max(back, -glm::dot(v, fwd));
            if (static_cast<float>(f) / c.sampleRate >= tc.from && static_cast<float>(f) / c.sampleRate <= tc.to) slowest = std::min(slowest, glm::length(v));
            if (half < 0.0f && std::abs(tc.yaw[static_cast<size_t>(f)] - tc.yaw[0]) >= 0.5f * std::abs(tc.angle)) half = glm::length(v);
        }
        std::printf("##   %-44s %5.0f deg  %.2f s  turn %.2f..%.2f s  in %.2f m/s  stride %.2f s  plant %.2f s  slowest %.2f  half-round %.2f  backwards %.2f m/s\n", c.name.c_str(), Degrees(tc.angle), c.duration, tc.from, tc.to,
                    tc.speedIn, tc.stride, tc.leftPlant, slowest, half, back);
        std::printf("##     pelvis off the root at most %4.0f deg (at %.2f s); half round: root %.2f s, body %.2f s; 90%%: root %.2f s, body %.2f s; backwards against the pelvis %.2f m/s\n", Degrees(lag), lagAt, rootHalf,
                    bodyHalf, root90, body90, bodyBack);
        read += tc.to > tc.from ? 1 : 0;
    }
    r.Min("turning clips read (begin before end)", static_cast<float>(read), 40.0f);
}

void OnTheMove(Simulation& sim, Report& r) {
    struct Case {
        const char* name;
        Gait        gait;
        float       degrees;  // the swing, positive to the left
        float       roundBy;  // s: the body faces the new way by then
    };
    // (A person comes round in about the time the recorded turns take: turned about, 1.1 to 1.3 s
    // from the swing of the stick walking or jogging, 1.0 to 1.2 s at a run; 90 degrees some 0.9 to
    // 1.1 s. Sprinting, braking alone takes 0.6 to 0.75 s (6 m/s at 8 to 10 m/s2): the recorded
    // sprinter is round 1.3 to 1.5 s after the swing, 1.2 s at 90 degrees. What the body may not do
    // is wait, or swing round faster than a person can.)
    const Case cases[] = {
        {"walking, turned about", Gait::Walk, 180.0f, 1.5f},   {"walking, 90 left", Gait::Walk, 90.0f, 1.25f},
        {"jogging, turned about", Gait::Jog, 180.0f, 1.45f},   {"jogging, 90 right", Gait::Jog, -90.0f, 1.15f},
        {"jogging, 90 left", Gait::Jog, 90.0f, 1.15f},
        {"jogging, 135 left", Gait::Jog, 135.0f, 1.35f},       {"sprinting, turned about", Gait::Sprint, 180.0f, 1.65f},
        {"sprinting, 90 left", Gait::Sprint, 90.0f, 1.35f},
    };
    for (const Case& k : cases) {
        const bool  turnAbout = std::abs(k.degrees) >= 130.0f;
        const float a = Radians(k.degrees);
        const float f = std::cos(a), rt = -std::sin(a);
        // When the capsule's velocity is half of what the stick asks, along the way it asks: the
        // capsule on its own (no clip), then with the clip as it plays.
        auto halfWay = [&](Character& who, float t, float& at) {
            const glm::vec3 want = Flatten(who.Debug().desiredVelocity);
            if (at < 0.0f && glm::length(want) > 0.3f && glm::dot(Flatten(who.Velocity()), glm::normalize(want)) >= 0.5f * glm::length(want)) at = t;
        };
        float alone = -1.0f;
        {
            sim.Reset();
            sim.TeleportPlayerTo("track");
            Character& q        = sim.Player();
            q.tuning.turnClips = false;
            q.tuning.motionMatching = false;  // (the blend: these are the turning clips played as actions)
            Run(sim, 2.2f, [&](float) { return Ctl(k.gait, 1.0f, 0.0f); });
            Run(sim, 2.4f, [&](float) { return Ctl(k.gait, f, rt); }, nullptr, [&](float t) { halfWay(q, t, alone); });
        }
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        p.tuning.motionMatching = false;
        Run(sim, 2.2f, [&](float) { return Ctl(k.gait, 1.0f, 0.0f); });
        const float pace  = glm::length(Flatten(p.Velocity()));
        const int   turns = p.Debug().turns;
        // The stick swung (camera relative: forward, right).
        const glm::vec3 was = SafeNormalize(Flatten(p.Velocity()), Flatten(p.Forward()));
        Recorder        rec;
        float           roundAt = -1.0f, backward = 0.0f, facingErr = 180.0f, half = -1.0f, oldWay = 0.0f;
        bool        played = false;
        int         reversed = 0;  // ticks of the gait played backwards
        std::string clip   = "-";
        float       began  = -1.0f;
        int         which  = -1;
        Run(sim, 2.4f, [&](float) { return Ctl(k.gait, f, rt); }, &rec, [&](float t) {
            played |= p.Action() == ActionKind::Turn;
            reversed += p.Action() != ActionKind::Turn && p.Debug().gaitReversed ? 1 : 0;
            if (p.TurnPlaying() >= 0 && began < 0.0f) began = t, which = p.TurnPlaying(), clip = p.Turns()[static_cast<size_t>(which)].clip->name;
            const glm::vec3 want = Flatten(p.Debug().desiredVelocity);
            const glm::vec3 v    = Flatten(p.Velocity());
            halfWay(p, t, half);
            oldWay += std::max(glm::dot(v, was), 0.0f) * kDt;
            // Going backwards: velocity against the way the body faces.
            backward = std::max(backward, -glm::dot(v, Flatten(p.Forward())));
            if (glm::length(want) > 0.3f) {
                facingErr = std::abs(Degrees(AngleDiff(YawOf(want), p.Yaw())));
                if (roundAt < 0.0f && facingErr < 15.0f) roundAt = t;
                if (facingErr > 25.0f) roundAt = -1.0f;  // (round only once it stays round)
            }
        });
        const float after = glm::length(Flatten(p.Velocity()));
        std::printf("##   %-26s pace %.2f m/s, %s (%s at %.2f s), round after %.2f s, backwards at most %.2f m/s, facing off by %.0f deg at the end, %.2f m/s after\n", k.name, pace,
                    played ? "turning clip played" : "no turning clip", clip.c_str(), began, roundAt, backward, facingErr, after);
        // The clip on its own, played from just before its turn at its own pace: when its root's
        // velocity is half way round (what the capsule did when the clip's root moved it).
        float recorded = -1.0f;
        if (which >= 0) {
            const Character::TurnClip& tc = p.Turns()[static_cast<size_t>(which)];
            for (size_t i = 0; i < tc.prog.size() && recorded < 0.0f; ++i)
                if (tc.prog[i] >= 0.5f) recorded = began + static_cast<float>(i) / tc.clip->sampleRate - (tc.from - 0.12f);
        }
        std::printf("##     capsule half way to the stick's velocity after %.2f s (%.2f s with no clip, %.2f s the clip on its own); ran on the old way %.2f m\n", half, alone, recorded,
                    oldWay);
        r.prefix = k.name;
        if (turnAbout) r.True("a turning clip played", played && p.Debug().turns > turns);
        else r.True("no turning clip: it bends round on the move", !played);
        // (The player's: the capsule comes round on the stick at once, clip or not. A clip whose root
        // moved the body ran on the old way for up to a stride before it turned. Turned about, the
        // capsule is held to what the clip can be played to keep up with (tuning.turnWarpMax): later
        // than the spring alone, sooner than the recorded body.)
        r.True("the capsule came half way round", half >= 0.0f && alone >= 0.0f);
        if (turnAbout) r.Max("... later than the clip on its own by", half - recorded, 0.0f, "s");
        else r.Max("... later than with no clip by", half - alone, 0.03f, "s");
        // (The spring alone brakes it from its pace in about a quarter second's worth of running.)
        r.Max("ran on the old way after the swing", oldWay, 0.3f * pace, "m");
        r.Min("round in time (s; -1 never)", roundAt >= 0.0f ? k.roundBy - roundAt : -1.0f, 0.0f, "s to spare");
        // (A body coming round does not run backwards: the old swing on the spring played the
        // cycle backwards while the velocity went through zero. Going against the facing for a
        // moment is the clip's own: a body turned about at a run spins as it brakes.)
        r.Max("gait played backwards while it came round (ticks)", static_cast<float>(reversed), 0.0f);
        r.Info("going against the facing at most", backward, "m/s");
        r.Max("facing off the stick at the end", facingErr, 10.0f, "deg");
        r.Min("runs on at its pace after", after, 0.7f * pace, "m/s");
        // (Not faster through the turn than it came in: a jog turned on a running clip went up to
        // 4.8 m/s from 3.2.)
        r.Max("fastest while it came round, of its pace", rec.speed.Max() / std::max(pace, 0.1f), 1.2f);
        r.True("no NaN in pose", rec.nanFrames == 0);
        r.Max("foot slide p95", rec.slide.Pct(0.95f), 0.30f, "m/s");
        // (Held to 900 rad/s2, or to the turning clip played as recorded when that is more, as
        // match_on_the_move is: the sprinter's turn about brakes from 6 m/s at some 1000 on its own.)
        const float own = which >= 0 ? ClipAccel(*p.Turns()[static_cast<size_t>(which)].clip, p.Skel()).Pct(0.99f) : 0.0f;
        r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), std::max(900.0f, 1.1f * own), "rad/s2");
        r.Info("pose accel max", rec.poseAccel.Max(), "rad/s2");
        if (own > 0.0f) r.Info("... the turning clip's own p99", own, "rad/s2");
        r.Info("corrective steps", static_cast<float>(rec.resteps));
        r.prefix.clear();
    }
}

void NotWhen(Simulation& sim, Report& r) {
    // Aiming: the legs strafe under the aim, whichever way the stick goes.
    {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        p.tuning.motionMatching = false;
        sim.GiveWeapon(p, WeaponModel::Pistol, true);
        Run(sim, 1.6f, [&](float) {
            PlayerControls c = Move(1.0f);
            c.aim            = true;
            return c;
        });
        bool played = false;
        Run(sim, 1.5f, [&](float) {
            PlayerControls c = Move(-1.0f);
            c.aim            = true;
            return c;
        }, nullptr, [&](float) { played |= p.Action() == ActionKind::Turn; });
        r.True("aiming, the stick swung back: no turning clip (the legs strafe)", !played);
    }
    // A gentle swing (40 degrees): the body bends its way round on the move.
    {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        p.tuning.motionMatching = false;
        Run(sim, 2.0f, [&](float) { return Move(1.0f); });
        bool played = false;
        Run(sim, 1.5f, [&](float) { return Move(std::cos(Radians(40.0f)), -std::sin(Radians(40.0f))); }, nullptr,
            [&](float) { played |= p.Action() == ActionKind::Turn; });
        r.True("a 40 degree swing jogging: no turning clip", !played);
    }
    // Standing still: the stick swung behind turns the body on its feet, no turning clip.
    {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Character& p = sim.Player();
        p.tuning.motionMatching = false;
        Run(sim, 1.0f, [&](float) { return PlayerControls{}; });
        bool played = false;
        Run(sim, 0.3f, [&](float) { return Move(-1.0f); }, nullptr, [&](float) { played |= p.Action() == ActionKind::Turn; });
        r.True("from a standstill: no turning clip", !played);
    }
}

}  // namespace

std::vector<kit::Scenario> TurnScenarios() {
    return {
        {"turn_on_the_move", OnTheMove},
        {"turn_not_when", NotWhen},
        {"turn_clips", Clips},
    };
}
