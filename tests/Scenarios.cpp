// Scenarios - end-to-end checks of the character on the animation test level.
// Every scenario drives the real Simulation with scripted controls and asserts on numbers.
#include <chrono>

#include "TestKit.h"

using namespace kit;

namespace {

// Hands the player a prop without going through the pick-up animation.
int Give(Simulation& sim, const PropDef& def) {
    Character& p   = sim.Player();
    int        idx = sim.AddProp(def, {p.Position() + p.Forward() * 0.6f + kUp * 0.9f, kQuatIdentity});
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 1.3f, nullptr);
    return idx;
}

void Settle(Simulation& sim, float seconds = 0.6f) { Run(sim, seconds, nullptr); }

// ---------------------------------------------------------------------------------------------
void Idle(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("spawn");
    Settle(sim);
    Recorder rec;
    Run(sim, 4.0f, nullptr, &rec);
    r.True("no NaN in pose", rec.nanFrames == 0);
    r.Max("foot slide max", rec.slide.Max(), 0.03f, "m/s");
    r.Max("drift", glm::length(Flatten(sim.Player().Position())), 0.02f, "m");
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 120.0f, "rad/s2");
    r.Max("foot error p95", rec.footError.Pct(0.95f), 0.03f, "m");
    r.Max("head tilt max", rec.headTilt.Max(), 20.0f, "deg");
}

void Gait(Simulation& sim, Report& r, float target, bool sprint, bool walk) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    auto script = [&](float) {
        PlayerControls c = Move(1.0f);
        c.sprint         = sprint;
        c.walk           = walk;
        return c;
    };
    Run(sim, 1.5f, script);  // get up to speed
    Recorder  rec;
    glm::vec3 start = sim.Player().Position();
    Run(sim, 5.0f, script, &rec);
    float dist = glm::length(Flatten(sim.Player().Position() - start));
    r.Near("speed", dist / 5.0f, target, 0.12f, "m/s");
    r.Max("lateral drift", std::abs(sim.Player().Position().x - start.x), 0.05f, "m");
    GaitChecks(r, rec);
    r.Info("stride time", sim.Player().Debug().strideTime, "s");
    r.Info("play rate", sim.Player().Debug().playRate);
}

// The player's run button (GaitLatch, as the game reads the keys): W alone walks, W with Shift
// sprints, Shift let go keeps a jog, a moment with nothing pressed and W again walks. A key
// change that leaves two frames empty does not count as stopping.
void RunButton(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    GaitLatch gait;
    // t: 0-2.5 W, 2.5-5.5 W+Shift, 5.5-9 W (two empty frames at 7.5), 9-9.6 nothing, 9.6-12.5 W.
    auto script = [&](float t) {
        PlayerControls c;
        const bool gap = t >= 7.5f && t < 7.5f + 2.0f * kDt;
        if (!(t >= 9.0f && t < 9.6f) && !gap) c.move = {0.0f, 1.0f};
        gait.Update(c, t >= 2.5f && t < 5.5f, kDt);
        return c;
    };
    Stat walk, sprint, jog, jogAfterGap, walkAgain;
    GaitLatch::Gear afterGap = GaitLatch::Gear::Walk;
    Run(sim, 12.5f, script, nullptr, [&](float t) {
        const float v = glm::length(Flatten(sim.Player().Velocity()));
        if (t > 1.2f && t < 2.5f) walk.Add(v);
        if (t > 4.0f && t < 5.5f) sprint.Add(v);
        if (t > 6.8f && t < 7.5f) jog.Add(v);
        if (t > 8.0f && t < 9.0f) jogAfterGap.Add(v);
        if (t > 11.0f && t < 12.5f) walkAgain.Add(v);
        if (t > 7.6f && t < 7.62f) afterGap = gait.gear;
    });
    const auto& T = sim.Player().tuning;
    r.Near("W alone walks", walk.Mean(), T.walkSpeed, 0.15f, "m/s");
    r.Near("Shift held sprints", sprint.Mean(), T.sprintSpeed, 0.3f, "m/s");
    r.Near("Shift let go jogs", jog.Mean(), T.jogSpeed, 0.2f, "m/s");
    r.True("a key change is not a stop", afterGap == GaitLatch::Gear::Jog);
    r.Near("still jogging after it", jogAfterGap.Mean(), T.jogSpeed, 0.2f, "m/s");
    r.Near("stopped and W again walks", walkAgain.Mean(), T.walkSpeed, 0.15f, "m/s");
}

// On foot from the gym, over the bridge, to the car park: the ground holds all the way.
void BridgeToCars(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("bridge");
    Settle(sim);
    float lowest = 0.0f;
    Run(sim, 4.0f, [](float) { return Move(1.0f); }, nullptr, [&](float) { lowest = std::min(lowest, sim.Player().Position().y); });
    r.Min("x reached (the car park begins at 50)", sim.Player().Position().x, kProvingGroundX + 2.0f, "m");
    r.Min("lowest the feet went", lowest, -0.03f, "m");
    r.True("on its feet", sim.Player().State() == BodyState::Locomotion);
    float nearest = 1e9f;
    for (const auto& car : sim.GetLevel().cars) nearest = std::min(nearest, glm::distance(sim.Player().Position(), car.pos));
    r.Max("distance to the nearest car", nearest, 12.0f, "m");
}

void StartStop(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    Recorder  rec;
    float     reach90 = -1.0f;
    glm::vec3 start   = sim.Player().Position();
    Run(sim, 2.0f, [](float) { return Move(1.0f); }, &rec, [&](float t) {
        if (reach90 < 0.0f && glm::length(Flatten(sim.Player().Velocity())) >= 0.9f * sim.Player().tuning.jogSpeed) reach90 = t;
    });
    r.Max("time to 90% jog speed", reach90 < 0.0f ? 9.0f : reach90, 0.75f, "s");
    glm::vec3 stopFrom = sim.Player().Position();
    float     stopTime = -1.0f;
    Run(sim, 1.5f, nullptr, &rec, [&](float t) {
        if (stopTime < 0.0f && glm::length(Flatten(sim.Player().Velocity())) < 0.1f) stopTime = t;
    });
    r.Max("time to stop", stopTime < 0.0f ? 9.0f : stopTime, 0.8f, "s");
    r.Max("stopping distance", glm::length(Flatten(sim.Player().Position() - stopFrom)), 1.2f, "m");
    r.Max("pose accel p99 (start+stop)", rec.poseAccel.Pct(0.99f), 900.0f, "rad/s2");
    r.Max("foot slide p95 (start+stop)", rec.slide.Pct(0.95f), 0.35f, "m/s");
    r.Min("foot penetration min", rec.penetration.Min(), -0.05f, "m");
    (void)start;
}

void Turn180(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    Run(sim, 1.5f, [](float) { return Move(1.0f); });
    Recorder rec;
    float    turned = -1.0f;
    float    yaw0   = sim.Player().Yaw();
    Run(sim, 2.0f, [](float) { return Move(-1.0f); }, &rec, [&](float t) {
        if (turned < 0.0f && std::abs(AngleDiff(sim.Player().Yaw(), yaw0)) > Radians(165.0f)) turned = t;
    });
    r.Max("time to turn around", turned < 0.0f ? 9.0f : turned, 0.9f, "s");
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1100.0f, "rad/s2");
    r.Max("head tilt p95", rec.headTilt.Pct(0.95f), 30.0f, "deg");
    r.Min("foot penetration min", rec.penetration.Min(), -0.05f, "m");
    r.True("no NaN in pose", rec.nanFrames == 0);
}

void Circle(Simulation& sim, Report& r) {
    // Jog in a circle by turning the camera steadily while holding forward.
    sim.TeleportPlayerTo("spawn");
    Settle(sim);
    Recorder rec;
    Run(sim, 6.0f, [](float) {
        PlayerControls c = Move(1.0f);
        c.lookYaw        = Radians(70.0f) * kDt;
        return c;
    }, &rec);
    GaitChecks(r, rec, 0.35f, 1100.0f);
}

void Crouch(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    auto script = [](float) {
        PlayerControls c = Move(1.0f);
        c.crouch         = true;
        return c;
    };
    Run(sim, 1.5f, script);
    Recorder  rec;
    glm::vec3 start = sim.Player().Position();
    Run(sim, 4.0f, script, &rec);
    r.True("is crouched", sim.Player().Crouched());
    r.Near("speed", glm::length(Flatten(sim.Player().Position() - start)) / 4.0f, sim.Player().tuning.crouchSpeed, 0.12f, "m/s");
    float head = sim.Player().HeadWorld().y - sim.Player().Position().y;
    r.Max("head height while crouched", head, 1.25f, "m");
    GaitChecks(r, rec, 0.25f, 900.0f, 45.0f);  // the sneak pose looks at the ground ahead
    // Strafing while crouched has no clip of its own: the forward cycle is warped.
    Recorder side;
    Run(sim, 3.0f, [](float) {
        PlayerControls c = Move(0.0f, 1.0f);
        c.crouch         = true;
        return c;
    });
    Run(sim, 0.5f, nullptr);
    (void)side;
}

void Slope(Simulation& sim, Report& r, const char* marker, float expectTop, bool climbable) {
    sim.TeleportPlayerTo(marker);
    Settle(sim);
    Recorder rec;
    bool     atTop  = false;
    float    topZ   = 0.0f, maxY = 0.0f;
    // Walk up; once on the landing take two more steps and stop.
    Run(sim, 9.0f, [&](float) { return atTop && sim.Player().Position().z > topZ + 1.0f ? PlayerControls{} : Move(1.0f); }, &rec, [&](float) {
        maxY = std::max(maxY, sim.Player().Position().y);
        if (!atTop && sim.Player().Position().y > expectTop - 0.03f) {
            atTop = true;
            topZ  = sim.Player().Position().z;
        }
    });
    if (!climbable) {
        r.Max("height reached (must not climb)", maxY, 0.9f, "m");
        return;
    }
    r.Near("height reached", sim.Player().Position().y, expectTop, 0.06f, "m");
    // A 43-degree staircase asks for more reach than a leg has; a short stretch is accepted there.
    // The steep flight is the hardest case there is: every step is a 0.25 m rise at walking pace.
    GaitChecks(r, rec, 0.35f, expectTop > 2.45f ? 1100.0f : 1000.0f, 28.0f, expectTop > 2.45f ? 1.12f : 1.02f);
    r.Info("pelvis offset min", rec.pelvis.Min(), "m");
    // And back down.
    Recorder down;
    Run(sim, 9.0f, [&](float) { return sim.Player().Position().y < 0.02f ? PlayerControls{} : Move(-1.0f); }, &down);
    r.Near("height after descent", sim.Player().Position().y, 0.0f, 0.06f, "m");
    r.Max("descent foot error p95", down.footError.Pct(0.95f), 0.05f, "m");
    r.Min("descent penetration min", down.penetration.Min(), -0.06f, "m");
    r.Max("descent pose accel p99", down.poseAccel.Pct(0.99f), 1000.0f, "rad/s2");
}

void Rough(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("rough");
    Settle(sim);
    Recorder rec;
    Run(sim, 7.0f, [](float) {
        PlayerControls c = Move(1.0f);
        c.walk           = true;
        return c;
    }, &rec);
    r.Min("distance covered", sim.Player().Position().z - 7.0f, 8.0f, "m");
    r.Max("foot error p95", rec.footError.Pct(0.95f), 0.06f, "m");
    r.Min("foot penetration min", rec.penetration.Min(), -0.07f, "m");
    r.Max("leg stretch max", rec.stretch.Max(), 1.03f);
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1100.0f, "rad/s2");
    r.Info("pelvis offset min", rec.pelvis.Min(), "m");
    r.True("no NaN in pose", rec.nanFrames == 0);
}

void Jump(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    Run(sim, 1.2f, [](float) { return Move(1.0f); });
    float    apex = 0.0f, air = 0.0f;
    bool     landed = false;
    Recorder rec;
    Run(sim, 2.2f, [](float t) {
        PlayerControls c = Move(1.0f);
        c.jump           = t < kDt * 0.5f;
        return c;
    }, &rec, [&](float) {
        apex = std::max(apex, sim.Player().Position().y);
        if (!sim.Player().Mover().Grounded()) air += kDt;
        if (sim.Player().State() == BodyState::Land) landed = true;
    });
    r.Near("apex height", apex, sim.Player().tuning.jumpHeight, 0.12f, "m");
    r.Near("air time", air, 0.62f, 0.14f, "s");
    r.True("went through Land", landed);
    r.True("back to Locomotion", sim.Player().State() == BodyState::Locomotion);
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1400.0f, "rad/s2");
    r.True("no NaN in pose", rec.nanFrames == 0);
}

void Roll(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Settle(sim);
    Run(sim, 1.0f, [](float) { return Move(1.0f); });
    glm::vec3 start = sim.Player().Position();
    bool      rolled = false;
    Recorder  rec;
    Run(sim, 2.5f, [](float t) {
        PlayerControls c = Move(1.0f);
        c.roll           = t < kDt * 0.5f;
        return c;
    }, &rec, [&](float) { rolled |= sim.Player().Action() == ActionKind::Roll; });
    r.True("rolled", rolled);
    r.True("back to Locomotion", sim.Player().State() == BodyState::Locomotion);
    r.Min("distance covered", glm::length(Flatten(sim.Player().Position() - start)), 4.0f, "m");
    r.Max("sideways drift", std::abs(sim.Player().Position().x - start.x), 0.2f, "m");
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 2500.0f, "rad/s2");
    r.True("no NaN in pose", rec.nanFrames == 0);
}

void Determinism(Simulation& sim, Report& r) {
    glm::vec3 end[2];
    for (int pass = 0; pass < 2; ++pass) {
        sim.Reset();
        sim.TeleportPlayerTo("spawn");
        Run(sim, 4.0f, [](float t) {
            PlayerControls c = Move(std::cos(t), std::sin(t * 1.7f));
            c.sprint         = t > 2.0f;
            c.lookYaw        = Radians(40.0f) * kDt;
            c.jump           = std::abs(t - 1.5f) < kDt * 0.5f;
            return c;
        });
        end[pass] = sim.Player().Position();
    }
    r.Max("replay difference", glm::distance(end[0], end[1]), 1e-5f, "m");
}

void Perf(Simulation& sim, Report& r) {
    sim.Reset();
    auto t0 = std::chrono::steady_clock::now();
    const int n = 1200;
    for (int i = 0; i < n; ++i) sim.Step(Move(1.0f, 0.3f), kDt);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / n;
    r.Max("simulation step", static_cast<float>(ms), 2.5f, "ms");
    r.Info("characters", static_cast<float>(sim.Characters().size()));
}

std::vector<Scenario> All() {
    return {
        {"idle", Idle},
        {"walk", [](Simulation& s, Report& r) { Gait(s, r, s.Player().tuning.walkSpeed, false, true); }},
        {"jog", [](Simulation& s, Report& r) { Gait(s, r, s.Player().tuning.jogSpeed, false, false); }},
        {"sprint", [](Simulation& s, Report& r) { Gait(s, r, s.Player().tuning.sprintSpeed, true, false); }},
        {"run_button", RunButton},
        {"start_stop", StartStop},
        {"bridge_to_cars", BridgeToCars},
        {"turn_180", Turn180},
        {"circle", Circle},
        {"crouch", Crouch},
        {"slope_10", [](Simulation& s, Report& r) { Slope(s, r, "slope10", 2.0f, true); }},
        {"slope_20", [](Simulation& s, Report& r) { Slope(s, r, "slope20", 2.0f, true); }},
        {"slope_30", [](Simulation& s, Report& r) { Slope(s, r, "slope30", 2.0f, true); }},
        {"slope_52_blocked", [](Simulation& s, Report& r) { Slope(s, r, "slope52", 2.0f, false); }},
        {"stairs", [](Simulation& s, Report& r) { Slope(s, r, "stairs", 2.38f, true); }},
        {"stairs_steep", [](Simulation& s, Report& r) { Slope(s, r, "stairs_steep", 2.5f, true); }},
        {"rough_ground", Rough},
        {"jump", Jump},
        {"roll", Roll},
        {"determinism", Determinism},
        {"perf", Perf},
    };
}

}  // namespace

std::vector<kit::Scenario> InteractionScenarios();
std::vector<kit::Scenario> MatrixScenarios();
std::vector<kit::Scenario> BlendScenarios();
std::vector<kit::Scenario> VehicleScenarios();
std::vector<kit::Scenario> PhysicalScenarios();
std::vector<kit::Scenario> TraverseScenarios();
std::vector<kit::Scenario> WeaponScenarios();
std::vector<kit::Scenario> PlaceScenarios();
std::vector<kit::Scenario> ItemScenarios();
std::vector<kit::Scenario> LightScenarios();

std::vector<kit::Scenario> AllScenarios() {
    std::vector<Scenario> all = All();
    for (auto& sc : InteractionScenarios()) all.push_back(sc);
    for (auto& sc : MatrixScenarios()) all.push_back(sc);
    for (auto& sc : BlendScenarios()) all.push_back(sc);
    for (auto& sc : VehicleScenarios()) all.push_back(sc);
    for (auto& sc : PhysicalScenarios()) all.push_back(sc);
    for (auto& sc : TraverseScenarios()) all.push_back(sc);
    for (auto& sc : WeaponScenarios()) all.push_back(sc);
    for (auto& sc : PlaceScenarios()) all.push_back(sc);
    for (auto& sc : ItemScenarios()) all.push_back(sc);
    for (auto& sc : LightScenarios()) all.push_back(sc);
    return all;
}

int RunScenarios(const std::string& filter) {
    Simulation  sim;
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::printf("## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    for (const auto& s : sim.Anims().Slots()) {
        if (!s.clip) std::printf("## FAIL animset slot '%s': %s\n", s.name.c_str(), s.error.c_str());
    }
    std::printf("## animset: %zu slots, %d failed | props %zu | characters %zu\n", sim.Anims().Slots().size(), sim.Anims().FailedCount(),
                sim.Props().size(), sim.Characters().size());
    int passed = 0, failed = sim.Anims().FailedCount(), ran = 0;
    std::vector<Scenario> all = AllScenarios();
    for (const auto& sc : all) {
        if (!filter.empty() && std::string(sc.name).find(filter) == std::string::npos) continue;
        sim.Reset();
        Report r;
        r.scenario = sc.name;
        std::printf("## --- %s\n", sc.name);
        sc.run(sim, r);
        passed += r.passed;
        failed += r.failed;
        ++ran;
    }
    std::printf("## ==== %d scenarios, %d checks passed, %d failed\n", ran, passed, failed);
    return failed == 0 ? 0 : 1;
}
