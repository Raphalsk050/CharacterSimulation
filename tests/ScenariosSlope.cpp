// Ramps: the slope clips laid over the gait (CharacterSlope.cpp) and the way up taken slower
// (Character::UpdateMotion).
//   e2e   slope_clips      the four ramp clips are in the set, a step found in each, the climb
//                          measured and taken out (25 to 37 degrees, up and down), the level gaits
//                          they are measured against there.
//         slope_ramps      up and down the 10, 20 and 30-degree ramps of the test level, walked and
//                          run, the layer on and off: how much of it plays on the ramp, the pace, how
//                          far the trunk leans into the hill (against the same walk without it), and
//                          the gait's quality gates (feet, pose acceleration) with it on.
//         slope_off_paths  where it must not play or must stop: the level ground, a flight of stairs
//                          (its treads are level), crouched, backing up a ramp aimed, standing on it,
//                          in the air off it; the blend (no matching) gets it too; each switch off.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

void Settle(Simulation& sim) { Run(sim, 0.6f, nullptr); }

constexpr float kTop = 2.0f;  // the ramps' landing (Level.cpp)

// The trunk's lean ahead of upright (degrees, + towards the way the body faces).
float TrunkLean(const Character& c) {
    const auto&     m = c.Rig().Map();
    const glm::vec3 d = c.BoneWorld(m.chest).pos - c.BoneWorld(m.hips).pos;
    return Degrees(std::atan2(glm::dot(d, c.Forward()), d.y));
}

struct Leg {
    Stat     weight, speed, lean, grade, pace;
    Recorder rec;
    bool     reached = false;
};

PlayerControls Gait(PlayerControls c, int gait) {  // 0 walk, 1 jog
    c.walk = gait == 0;
    return c;
}

// Up the ramp at `marker` to its landing, then back down to the floor; what is measured is the
// stretch on the ramp itself (clear of its foot and its top).
void UpAndDown(Simulation& sim, const char* marker, int gait, Leg& up, Leg& down) {
    sim.TeleportPlayerTo(marker);
    Settle(sim);
    Character& c    = sim.Player();
    bool       top  = false;
    float      topZ = 0.0f;
    auto       on   = [&](Leg& l) {
        const float y = c.Position().y;
        if (y < 0.25f || y > kTop - 0.25f) return;
        l.rec.Sample(c);
        l.weight.Add(c.Debug().slopeWeight);
        l.speed.Add(glm::length(Flatten(c.Velocity())));
        l.lean.Add(TrunkLean(c));
        l.grade.Add(c.Debug().slopeGrade);
        l.pace.Add(c.Debug().slopePace);
    };
    Run(sim, 14.0f, [&](float) { return top && c.Position().z > topZ + 1.0f ? PlayerControls{} : Gait(Move(1.0f), gait); }, nullptr, [&](float) {
        on(up);
        if (!top && c.Position().y > kTop - 0.03f) top = true, topZ = c.Position().z;
    });
    up.reached = top;
    Run(sim, 14.0f, [&](float) { return c.Position().y < 0.02f ? PlayerControls{} : Gait(Move(-1.0f), gait); }, nullptr, [&](float) { on(down); });
    down.reached = c.Position().y < 0.06f;
}

void SlopeClips(Simulation& sim, Report& r) {
    const AnimSet& set = sim.Anims();
    for (const char* name : {"slope_walk_up", "slope_run_up", "slope_walk_down", "slope_run_down"}) {
        const Clip* c  = set.Get(name);
        const bool  up = std::string(name).find("_up") != std::string::npos;
        r.True((std::string(name) + ": in the set").c_str(), c != nullptr);
        if (!c) continue;
        r.Min((std::string(name) + ": a step found in it (s)").c_str(), c->strideTime, 0.3f, "s");
        const float deg = Degrees(std::atan(c->grade));
        if (up) r.Near((std::string(name) + ": made on (deg)").c_str(), deg, 31.0f, 6.0f, "deg");
        else r.Near((std::string(name) + ": made on (deg)").c_str(), deg, -31.0f, 6.0f, "deg");
        r.Info((std::string(name) + ": speed").c_str(), c->speed, "m/s");
        // The climb is out of the pose: the hips at its start and at its end are as high.
        Pose               p;
        std::vector<Xform> g;
        const int          hips = sim.Skel().Map().hips;
        c->Sample(0.0f, p, sim.Skel());
        ComputeGlobals(sim.Skel(), p, g);
        const float h0 = g[static_cast<size_t>(hips)].pos.y;
        c->Sample(c->duration, p, sim.Skel());
        ComputeGlobals(sim.Skel(), p, g);
        r.Max((std::string(name) + ": hips start to end").c_str(), std::abs(g[static_cast<size_t>(hips)].pos.y - h0), 0.06f, "m");
    }
    for (const char* name : {"slope_walk_ref", "slope_run_ref"}) {
        const Clip* c = set.Get(name);
        r.True((std::string(name) + ": in the set, a step found").c_str(), c && c->strideTime > 0.0f);
    }
}

void SlopeRamps(Simulation& sim, Report& r) {
    Character&            c    = sim.Player();
    const CharacterTuning keep = c.tuning;
    const char*           gaits[2] = {"walk", "run"};
    const int             angles[3] = {10, 20, 30};
    for (int gait = 0; gait < 2; ++gait) {
        for (int a : angles) {
            const std::string marker = "slope" + std::to_string(a);
            Leg               up, down, upOff, downOff;
            c.tuning = keep;
            UpAndDown(sim, marker.c_str(), gait, up, down);
            c.tuning            = keep;
            c.tuning.slopeClips = false;
            UpAndDown(sim, marker.c_str(), gait, upOff, downOff);
            c.tuning      = keep;
            r.prefix      = std::string(gaits[gait]) + " " + std::to_string(a) + " deg";
            const float k = std::clamp((static_cast<float>(a) - 3.0f) / 27.0f, 0.0f, 1.0f);  // share of the 30-degree clip
            r.True("up: reached the top", up.reached);
            r.True("down: back on the floor", down.reached);
            r.Info("up: the ground's grade read", up.grade.Mean());
            r.Near("up: slope clips laid over (mean)", up.weight.Mean(), k, 0.2f);
            r.Near("down: slope clips laid over (mean)", down.weight.Mean(), k, 0.2f);
            r.Info("up: pace of the level (mean)", up.pace.Mean());
            r.Near("up: speed of the level gait's", up.speed.Mean() / (gait == 0 ? c.tuning.walkSpeed : c.tuning.jogSpeed), 1.0f - (1.0f - c.tuning.slopeUpPace) * k, a >= 30 ? 0.2f : 0.12f);
            r.Info("up: trunk lean, layer on (mean)", up.lean.Mean(), "deg");
            r.Info("up: trunk lean, layer off (mean)", upOff.lean.Mean(), "deg");
            r.Info("down: trunk lean, layer on (mean)", down.lean.Mean(), "deg");
            r.Info("down: trunk lean, layer off (mean)", downOff.lean.Mean(), "deg");
            // Up a steep ramp the body leans into the hill more than on the level gait.
            if (a >= 20) r.Min("up: leans further into the hill than without", up.lean.Mean() - upOff.lean.Mean(), a >= 30 ? 3.0f : 1.5f, "deg");
            r.Max("up: foot slide p95", up.rec.slide.Pct(0.95f), 0.35f, "m/s");
            r.Max("up: foot error p95", up.rec.footError.Pct(0.95f), 0.05f, "m");
            r.Min("up: foot penetration min", up.rec.penetration.Min(), -0.06f, "m");
            r.Max("up: pose accel p99", up.rec.poseAccel.Pct(0.99f), 1000.0f, "rad/s2");
            r.Info("up: pose accel p99, layer off", upOff.rec.poseAccel.Pct(0.99f), "rad/s2");
            r.Max("down: foot slide p95", down.rec.slide.Pct(0.95f), 0.35f, "m/s");
            r.Max("down: foot error p95", down.rec.footError.Pct(0.95f), 0.05f, "m");
            r.Min("down: foot penetration min", down.rec.penetration.Min(), -0.06f, "m");
            r.Max("down: pose accel p99", down.rec.poseAccel.Pct(0.99f), 1000.0f, "rad/s2");
            r.Info("down: pose accel p99, layer off", downOff.rec.poseAccel.Pct(0.99f), "rad/s2");
            r.True("no NaN in pose", up.rec.nanFrames == 0 && down.rec.nanFrames == 0);
        }
    }
    r.prefix = "";
    c.tuning = keep;
}

void SlopeOffPaths(Simulation& sim, Report& r) {
    Character&            c    = sim.Player();
    const CharacterTuning keep = c.tuning;
    auto                  most = [&](const char* marker, float seconds, const std::function<PlayerControls(float)>& script) {
        sim.TeleportPlayerTo(marker);
        Settle(sim);
        float w = 0.0f;
        Run(sim, seconds, script, nullptr, [&](float) { w = std::max(w, c.Debug().slopeWeight); });
        return w;
    };
    // The level and a flight of stairs: nothing of it.
    r.Max("level track: slope clips at most", most("track", 3.0f, [](float) { return Move(1.0f); }), 0.02f);
    r.Max("stairs up: slope clips at most", most("stairs", 4.0f, [](float) { return Move(1.0f); }), 0.15f);
    r.Max("stairs steep up: slope clips at most", most("stairs_steep", 4.0f, [](float) { return Move(1.0f); }), 0.15f);
    // Crouched up the ramp.
    r.Max("crouched up the ramp: at most", most("slope30", 5.0f, [](float t) {
        PlayerControls p = Move(t > 0.4f ? 1.0f : 0.0f);
        p.crouch         = true;
        return p;
    }), 0.05f);
    // Standing on the ramp (walked onto it, then let go).
    {
        sim.TeleportPlayerTo("slope20");
        Settle(sim);
        Run(sim, 3.2f, [](float) {
            PlayerControls p = Move(1.0f);
            p.walk           = true;
            return p;
        });
        r.Info("standing test: height on the ramp", c.Position().y, "m");
        float w = 0.0f;
        Run(sim, 1.5f, nullptr, nullptr, [&](float t) {
            if (t > 0.8f) w = std::max(w, c.Debug().slopeWeight);
        });
        r.Max("standing on the ramp: at most", w, 0.02f);
    }
    // Walked up, then backed down it aimed (facing up the hill, going back): not the way ahead.
    {
        sim.TeleportPlayerTo("slope30");
        Settle(sim);
        Run(sim, 3.0f, [](float) {
            PlayerControls p = Move(1.0f);
            p.walk           = true;
            return p;
        });
        float w = 0.0f, aimed = 0.0f, facing = 0.0f, n = 0.0f;
        // (A pistol out first: aiming needs a weapon.)
        sim.GiveWeapon(c, WeaponModel::Pistol, true);
        Run(sim, 0.8f, [](float t) {
            PlayerControls p;
            p.aim = t > 0.4f;
            return p;
        });
        Run(sim, 1.6f, [](float) {
            PlayerControls p = Move(-1.0f);
            p.aim            = true;
            p.walk           = true;
            return p;
        }, nullptr, [&](float t) {
            if (t > 0.6f && c.Position().y > 0.3f) {
                w = std::max(w, c.Debug().slopeWeight);
                aimed += c.Aiming() ? 1.0f : 0.0f, facing += c.Forward().z, n += 1.0f;
            }
        });
        r.Info("backing aimed: share of the ticks aiming", n > 0.0f ? aimed / n : 0.0f);
        r.Info("backing aimed: facing up the ramp (mean cos)", n > 0.0f ? facing / n : 0.0f);
        r.Max("backing down the ramp aimed: at most", w, 0.1f);
    }
    // Jumped on the ramp: none in the air, and on again after the landing.
    {
        sim.TeleportPlayerTo("slope20");
        Settle(sim);
        float air = 0.0f, after = 0.0f;
        bool  flew = false;
        // (Walked: on the 20-degree ramp, 5.5 m long, it is still on it a second after the landing.)
        Run(sim, 4.5f, [](float t) {
            PlayerControls p = Move(1.0f);
            p.walk           = true;
            p.jump           = t > 1.6f && t < 1.62f;
            return p;
        }, nullptr, [&](float t) {
            if (c.State() == BodyState::Air) air = std::max(air, c.Debug().slopeWeight), flew = true;
            if (t > 2.6f && c.Position().y > 0.3f && c.Position().y < kTop - 0.3f) after = std::max(after, c.Debug().slopeWeight);
        });
        r.True("jump on the ramp: in the air", flew);
        r.Max("jump on the ramp: in the air, at most", air, 0.0f);
        r.Min("jump on the ramp: after the landing, again", after, 0.3f);
    }
    // The blend (no matching: the NPCs' gait) gets it too.
    {
        c.tuning.motionMatching = false;
        Leg up, down;
        UpAndDown(sim, "slope30", 0, up, down);
        r.True("blend, 30 deg up: reached the top", up.reached);
        r.Info("blend, 30 deg up: ticks on the ramp", static_cast<float>(up.weight.v.size()));
        r.Min("blend, 30 deg up: slope clips laid over (mean)", up.weight.Mean(), 0.7f);
        r.Max("blend, 30 deg up: pose accel p99", up.rec.poseAccel.Pct(0.99f), 1000.0f, "rad/s2");
        c.tuning = keep;
    }
    // Each switch off.
    {
        c.tuning.slopeClips = false;
        r.Max("layer off: slope clips at most", most("slope30", 4.0f, [](float) { return Move(1.0f); }), 0.0f);
        c.tuning           = keep;
        c.tuning.slopePace = false;
        Leg up, down;
        UpAndDown(sim, "slope20", 0, up, down);
        r.Near("pace off, 20 deg up: speed of the level walk's", up.speed.Mean() / c.tuning.walkSpeed, 1.0f, 0.1f);
        c.tuning = keep;
    }
    c.tuning = keep;
}

}  // namespace

std::vector<kit::Scenario> SlopeScenarios() {
    return {
        {"slope_clips", SlopeClips},
        {"slope_ramps", SlopeRamps},
        {"slope_off_paths", SlopeOffPaths},
    };
}
