// Swimming (CharacterSwim.cpp) in the pool level (assets/maps/test: a tank 3.57 m deep, its walls
// 0.16 m over the water, steps up to the east wall), measured:
//   - swim_float: stepped off the wall, the body floats with its feet swimFloat under and stays
//     there (no sinking, slow or not); a jump from high up is braked by the water and never goes
//     through the floor; a run and jump in plunges under and comes up again.
//   - swim_dive: down with the key to the bottom (and not through it), let go of it comes up on
//     its own; under, the stick takes it where the camera looks (down, level, up) at the dive's
//     speeds, and the body tips that way.
//   - swim_strokes: on top the slow, swimming and sprinting speeds, each with its clip; a wall
//     stops it.
//   - swim_exit: out over the pool wall from the water (jump at the edge); in the water lab, swum
//     to the beach it stands up on the bottom.
//   - swim_offpath: a weapon in hand going in, teleported out while swimming, knocked limp in the
//     water (comes to and swims), swimming turned off, a bystander pushed in.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "TestKit.h"
#include "physics/Water.h"

using namespace kit;
using namespace loco;

namespace {

// The pool level, as built in Blender (assets/maps/test/scene.json).
constexpr float kFloor   = 0.2587f;   // the tank's floor (the ground's top)
constexpr float kSurface = 3.8302f;   // the water
constexpr float kWallTop = 3.9944f;   // the walls' tops
constexpr float kInWest = -23.616f, kInEast = -7.437f, kInSouth = -3.583f, kInNorth = 12.051f;  // the tank's inside faces
const float     kFacingWest = -0.5f * kPi, kFacingEast = 0.5f * kPi;

bool LoadPool(Simulation& sim, Report& r) {
    SimOptions  opt;
    std::string err;
    opt.level = "scene:maps/test/scene.json";
    if (!sim.Init(opt, &err)) {
        r.True(("the pool level loads: " + err).c_str(), false);
        return false;
    }
    if (!sim.GetWater() || sim.GetWater()->Volumes().empty()) {
        r.True("the pool level has water", false);
        return false;
    }
    return true;
}

// Whether `clip` (a clip's name, as the player reports it) is the one the animation set has in `slot`.
bool Plays(Simulation& sim, const std::string& clip, const char* slot) {
    const Clip* c = sim.Anims().Get(slot);
    return c && clip == c->name;
}

// LOCO_WATER_TRACE=1: a line every tenth of a second of the player in the water.
void Trace(Simulation& sim, float t, const char* what) {
    static const bool on = std::getenv("LOCO_WATER_TRACE") != nullptr;
    if (!on || std::fmod(t + 1e-4f, 0.1f) > 1.0f / 60.0f) return;
    const Character&  p = sim.Player();
    const SwimStatus& s = p.Swim();
    std::printf("##   trace %-8s t %5.2f %-10s feet %6.2f %6.2f %6.2f vy %6.2f depth %5.2f %s pitch %5.1f %s\n", what, t, ToString(p.State()), p.Position().x, p.Position().y,
                p.Position().z, s.vel.y, s.depth, s.under ? "under" : "top  ", Degrees(s.pitch), s.clip.c_str());
}

// The lowest joint of the body as drawn (world height).
float LowestBone(const Character& p) {
    float y = 1e9f;
    for (size_t b = 0; b < p.Globals().size(); ++b) y = std::min(y, p.BoneWorld(static_cast<int>(b)).pos.y);
    return y;
}

// Into the pool at (x, z), the feet `depth` under the water, facing `yaw`: swimming from the start.
void PutIn(Simulation& sim, float x, float z, float depth, float yaw) {
    sim.TeleportPlayer({x, kSurface - depth, z}, yaw);
    sim.Camera().SetAngles(yaw, -0.12f);
    Run(sim, 0.1f, nullptr);
}

// The camera looking `pitchDeg` up (-: down) along `yaw`, held there.
PlayerControls Looking(Simulation& sim, float yaw, float pitchDeg, PlayerControls c) {
    sim.Camera().SetAngles(yaw, Radians(pitchDeg));
    return c;
}

void SwimFloat(Simulation& sim, Report& r) {
    if (!LoadPool(sim, r)) return;
    Character& p = sim.Player();
    // ---- Stepped off the east wall into the water, then let be ----
    sim.TeleportPlayer({-6.4f, kWallTop + 0.02f, 4.4f}, kFacingWest);
    Run(sim, 0.5f, nullptr);
    float enteredAt = -1.0f, onTopAt = -1.0f, low = 1e9f, high = -1e9f, deepest = 1e9f, driftFrom = 0.0f, driftTo = 0.0f;
    bool  stepPlunge = false;
    Run(sim, 14.0f, [](float t) { return t < 1.5f ? Move(1.0f) : PlayerControls{}; }, nullptr, [&](float t) {
        Trace(sim, t, "off wall");
        const float y = p.Position().y;
        if (enteredAt < 0.0f && p.Swimming()) enteredAt = t;
        if (p.Swimming() && onTopAt < 0.0f && std::abs(p.Swim().depth - p.tuning.swimFloat) < 0.05f && std::abs(p.Swim().vel.y) < 0.1f) onTopAt = t;
        stepPlunge |= Plays(sim, p.Swim().clip, "swim_fall_in");
        deepest = std::min(deepest, y);
        if (t > 8.0f) low = std::min(low, y), high = std::max(high, y);
        if (std::abs(t - 9.0f) < 0.5f * kDt) driftFrom = y;
        driftTo = y;
    });
    r.True("off the wall: swimming", p.Swimming());
    r.Max("off the wall: swimming soon after the step", enteredAt, 2.5f, "s");
    r.True("off the wall: a step in, not the plunge from high up", !stepPlunge);
    r.Info("off the wall: settled at the float depth after", onTopAt - enteredAt, "s");
    r.True("off the wall: settled at the float depth within 3 s", onTopAt > 0.0f && onTopAt - enteredAt < 3.0f);
    r.Near("floats: feet under the surface", kSurface - 0.5f * (low + high), p.tuning.swimFloat, 0.1f, "m");
    r.Max("floats: still (up and down over 6 s)", high - low, 0.05f, "m");
    r.Max("floats: no sinking (5 s)", std::abs(driftTo - driftFrom), 0.02f, "m");
    r.Min("floats: the step in went under a little", kSurface - deepest, p.tuning.swimFloat + 0.05f, "m");
    r.True("floats: on top (not under)", !p.Swim().under);
    r.True("floats: treading water (swim_idle)", Plays(sim, p.Swim().clip, "swim_idle"));
    r.True("floats: no weapon, not crouched", p.Equipped() == WeaponKind::None && !p.Mover().Crouched());
    // ---- Dropped from 10 m over the water: braked, and the floor is never gone through ----
    sim.TeleportPlayer({-15.0f, kSurface + 10.0f, 4.0f}, kFacingWest);
    float lowest = 1e9f, splash = 0.0f, upAgain = -1.0f;
    bool  plunged = false;
    Run(sim, 16.0f, nullptr, nullptr, [&](float t) {
        Trace(sim, t, "drop");
        lowest = std::min(lowest, LowestBone(p));
        plunged |= Plays(sim, p.Swim().clip, "swim_fall_in");
        for (const SimEvent& e : sim.Events())
            if (e.type == SimEvent::Splash && e.character == 0) splash = std::max(splash, e.value);
        if (upAgain < 0.0f && p.Swimming() && !p.Swim().under && t > 2.0f) upAgain = t;
    });
    r.Info("drop 10 m: went in at", splash, "m/s");
    r.Min("drop 10 m: a splash", splash, 10.0f, "m/s");
    r.Min("drop 10 m: never through the floor (lowest joint)", lowest, kFloor - 0.02f, "m");
    r.True("drop 10 m: the plunge clip played", plunged);
    r.True("drop 10 m: alive, swimming", p.Alive() && p.Swimming());
    r.Info("drop 10 m: on top again after", upAgain, "s");
    r.True("drop 10 m: kicked up for air, on top within 6 s", upAgain > 0.0f && upAgain < 6.0f);
    r.Near("drop 10 m: floating again", kSurface - p.Position().y, p.tuning.swimFloat, 0.1f, "m");
    // ---- A run and a jump off the wall: in head over, under, up again ----
    sim.TeleportPlayer({-5.9f, kWallTop + 0.02f, 4.4f}, kFacingWest);
    Run(sim, 0.5f, nullptr);
    float deep2 = 1e9f, furthest = 0.0f;
    Run(sim, 10.0f, [](float t) {
        PlayerControls c = t < 1.2f ? Move(1.0f) : PlayerControls{};
        c.sprint         = t < 1.2f;
        c.jump           = t > 0.45f && t < 0.5f;
        return c;
    }, nullptr, [&](float t) {
        Trace(sim, t, "jump in");
        deep2    = std::min(deep2, p.Position().y);
        furthest = std::max(furthest, -7.437f - p.Position().x);
    });
    r.Info("jump in: out from the wall", furthest, "m");
    r.Min("jump in: under the float depth", kSurface - deep2, p.tuning.swimFloat + 0.3f, "m");
    r.True("jump in: on top again", p.Swimming() && !p.Swim().under);
}

void SwimDive(Simulation& sim, Report& r) {
    if (!LoadPool(sim, r)) return;
    Character& p = sim.Player();
    PutIn(sim, -15.0f, 4.0f, 1.3f, kFacingWest);
    Run(sim, 2.0f, nullptr);
    // ---- Down with the key, held: to the bottom and no further ----
    float lowest = 1e9f, downAt1s = 0.0f;
    bool  touched = false;
    const int dives = p.Swim().dives;
    Run(sim, 6.0f, [](float) {
        PlayerControls c;
        c.swimDown = true;
        return c;
    }, nullptr, [&](float t) {
        Trace(sim, t, "down");
        lowest = std::min(lowest, LowestBone(p));
        touched |= p.Mover().TouchedBelow();
        if (std::abs(t - 1.0f) < 0.5f * kDt) downAt1s = kSurface - p.Position().y;
    });
    r.Info("down key: depth after 1 s", downAt1s, "m");
    r.Min("down key: goes down", downAt1s, p.tuning.swimFloat + 0.6f, "m");
    r.True("down key: a dive", p.Swim().dives == dives + 1 && p.Swim().under);
    r.Info("down key: lowest joint over the floor", lowest - kFloor, "m");
    r.True("down key: reached the bottom", touched || lowest < kFloor + 0.15f);
    r.Min("down key: never through the floor (lowest joint)", lowest, kFloor - 0.02f, "m");
    r.True("down key: still swimming (not stood up on the bottom)", p.Swimming());
    // ---- Let go of at the bottom: it comes up, slowly, and floats ----
    float rise = 0.0f, onTop = -1.0f;
    const int surfaced = p.Swim().surfaced;
    Run(sim, 16.0f, nullptr, nullptr, [&](float t) {
        Trace(sim, t, "let go");
        if (p.Swim().under) rise = std::max(rise, p.Swim().vel.y);
        if (onTop < 0.0f && !p.Swim().under) onTop = t;
    });
    r.Info("let go: fastest rise under", rise, "m/s");
    r.Near("let go: rises as a body with air in it", rise, 0.35f, 0.15f, "m/s");
    r.Info("let go: on top after", onTop, "s");
    r.True("let go: up again within 14 s", onTop > 0.0f && onTop < 14.0f);
    r.True("let go: counted as come up", p.Swim().surfaced == surfaced + 1);
    r.Near("let go: floating again", kSurface - p.Position().y, p.tuning.swimFloat, 0.1f, "m");
    // ---- Under, the stick goes where the camera looks ----
    PutIn(sim, -9.0f, 4.0f, 2.2f, kFacingWest);
    Run(sim, 0.3f, [](float) {
        PlayerControls c;
        c.swimDown = true;
        return c;
    });
    r.True("under: under", p.Swim().under);
    // Down at 35 degrees
    float y0 = p.Position().y, pitchDown = 0.0f;
    Run(sim, 1.5f, [&](float) { return Looking(sim, kFacingWest, -35.0f, Move(1.0f)); }, nullptr, [&](float t) {
        Trace(sim, t, "look dn");
        pitchDown = std::min(pitchDown, p.Swim().pitch);
    });
    r.Max("under, looking down: goes down", p.Position().y - y0, -0.4f, "m");
    r.Max("under, looking down: the body tips head down", Degrees(pitchDown), -12.0f, "deg");
    r.True("under, moving: the dive's stroke (swim_dive_run)", Plays(sim, p.Swim().clip, "swim_dive_run"));
    // Level: along at the dive's speed, holding the depth
    y0 = p.Position().y;
    glm::vec3 was = p.Position();
    float     along = 0.0f, pitchLevel = 0.0f;
    Run(sim, 3.0f, [&](float) { return Looking(sim, kFacingWest, 0.0f, Move(1.0f)); }, nullptr, [&](float t) {
        Trace(sim, t, "level");
        if (t > 1.0f) along += glm::length(Flatten(p.Position() - was));
        was = p.Position();
        if (t > 2.0f) pitchLevel = std::max(pitchLevel, std::abs(Degrees(p.Swim().pitch)));
    });
    r.Near("under, level: the dive's speed", along / 2.0f, p.tuning.diveSpeed, 0.25f, "m/s");
    r.Max("under, level: holds its depth (3 s)", std::abs(p.Position().y - y0), 0.35f, "m");
    r.Max("under, level: the body lies level", pitchLevel, 8.0f, "deg");
    r.True("under, level: still under", p.Swim().under);
    // Up at 40 degrees: comes up and is on top again
    y0 = p.Position().y;
    float pitchUp = 0.0f;
    Run(sim, 4.0f, [&](float) { return Looking(sim, kFacingEast, 40.0f, Move(1.0f)); }, nullptr, [&](float t) {
        Trace(sim, t, "look up");
        pitchUp = std::max(pitchUp, p.Swim().pitch);
    });
    r.Min("under, looking up: goes up", p.Position().y - y0, 0.4f, "m");
    r.Min("under, looking up: the body tips head up", Degrees(pitchUp), 12.0f, "deg");
    r.True("under, looking up: on top at the end", !p.Swim().under);
    r.Max("under, looking up: the head not thrown out of the water (feet)", p.Position().y, kSurface - p.tuning.swimFloat + 0.35f, "m");
    // ---- Under and still: the up key takes it up ----
    PutIn(sim, -15.0f, 4.0f, 3.0f, kFacingWest);
    Run(sim, 0.2f, [](float) {
        PlayerControls c;
        c.swimDown = true;
        return c;
    });
    y0 = p.Position().y;
    Run(sim, 1.0f, [](float) {
        PlayerControls c;
        c.swimUp = true;
        return c;
    }, nullptr, [&](float t) { Trace(sim, t, "up key"); });
    r.Min("up key: up 0.7 m in a second (from going down)", p.Position().y - y0, 0.7f, "m");
}

void SwimStrokes(Simulation& sim, Report& r) {
    if (!LoadPool(sim, r)) return;
    Character& p = sim.Player();
    struct Pace {
        const char* name;
        bool        walk, sprint;
        float       want;
        const char* clip;
    };
    const Pace paces[] = {{"slow", true, false, p.tuning.swimSlow, "swim_walk"}, {"swimming", false, false, p.tuning.swimSpeed, "swim_run"}, {"sprint", false, true, p.tuning.swimSprint, "swim_sprint"}};
    for (const Pace& pc : paces) {
        PutIn(sim, -8.6f, 4.0f, 1.3f, kFacingWest);
        Run(sim, 1.0f, nullptr);
        glm::vec3 was = p.Position();
        float     dist = 0.0f, yLow = 1e9f, yHigh = -1e9f;
        std::string clip;
        Run(sim, 4.0f, [&](float) {
            PlayerControls c = Move(1.0f);
            c.walk = pc.walk, c.sprint = pc.sprint;
            return c;
        }, nullptr, [&](float t) {
            Trace(sim, t, pc.name);
            if (t > 2.0f) {
                dist += glm::length(Flatten(p.Position() - was));
                yLow = std::min(yLow, p.Position().y), yHigh = std::max(yHigh, p.Position().y);
                clip = p.Swim().clip;
            }
            was = p.Position();
        });
        const std::string what = std::string("on top, ") + pc.name;
        r.Near((what + ": speed").c_str(), dist / 2.0f, pc.want, 0.15f * pc.want, "m/s");
        r.True((what + ": its clip (" + pc.clip + ")").c_str(), Plays(sim, clip, pc.clip));
        r.True((what + ": stays on top").c_str(), !p.Swim().under);
        r.Max((what + ": level in the water").c_str(), yHigh - yLow, 0.1f, "m");
    }
    // ---- Into the west wall at a sprint for 8 s: stopped by it ----
    PutIn(sim, -20.0f, 4.0f, 1.3f, kFacingWest);
    float west = 1e9f;
    Run(sim, 8.0f, [](float) {
        PlayerControls c = Move(1.0f);
        c.sprint         = true;
        return c;
    }, nullptr, [&](float t) {
        Trace(sim, t, "wall");
        west = std::min(west, p.Position().x);
    });
    r.Min("into the wall: stopped by it (feet's x)", west, kInWest + 0.15f, "m");
    r.Max("into the wall: got to it", west, kInWest + 0.9f, "m");
    r.Near("into the wall: still floating", kSurface - p.Position().y, p.tuning.swimFloat, 0.15f, "m");
    (void)kInSouth, (void)kInNorth;
}

void SwimExit(Simulation& sim, Report& r) {
    if (!LoadPool(sim, r)) return;
    Character& p = sim.Player();
    // ---- At the east wall, facing it: a jump takes it out onto the wall ----
    PutIn(sim, kInEast - 1.2f, 4.4f, 1.3f, kFacingEast);
    Run(sim, 1.5f, [](float) { return Move(1.0f); });
    float top = -1e9f;
    Run(sim, 4.0f, [](float t) {
        PlayerControls c = t < 1.0f ? Move(1.0f) : PlayerControls{};
        c.jump           = t < 0.05f;
        return c;
    }, nullptr, [&](float t) {
        Trace(sim, t, "climb");
        top = std::max(top, p.Position().y);
    });
    r.Info("climb out: highest feet", top, "m");
    r.True("climb out: out of the water", !p.Swimming());
    r.Min("climb out: on the wall (feet)", p.Position().y, kWallTop - 0.1f, "m");
    r.True("climb out: on its feet", p.State() == BodyState::Locomotion || p.State() == BodyState::Land);
    // ---- The water lab: swum to the beach, it stands up on the bottom ----
    SimOptions  opt;
    std::string err;
    opt.level = "water";
    if (!sim.Init(opt, &err)) {
        r.True(("the water lab loads: " + err).c_str(), false);
        return;
    }
    Water*      w = sim.GetWater();
    WaterVolume v = w->Volumes().front();
    v.waves.clear();
    v.current = glm::vec2(0.0f);
    w->Clear();
    w->Add(v);
    Character& q = sim.Player();
    sim.TeleportPlayer({0.0f, 0.3f, 12.0f}, 0.0f);
    Run(sim, 3.0f, nullptr);
    r.True("beach: swimming out there", q.Swimming());
    const int left = q.Swim().left;
    Run(sim, 40.0f, [](float) { return Move(-1.0f); }, nullptr, [&](float t) { Trace(sim, t, "beach"); });
    r.True("beach: stood up", !q.Swimming() && q.Swim().left == left + 1 && q.Swim().why == "stood up");
    r.True("beach: on its feet", q.State() == BodyState::Locomotion);
    r.Max("beach: in the shallows", sim.WaterDepth(q.Position()), 0.6f, "m");
}

void SwimOffPath(Simulation& sim, Report& r) {
    if (!LoadPool(sim, r)) return;
    Character& p = sim.Player();
    // ---- A pistol in hand, stepped in: put away for the strokes ----
    sim.TeleportPlayer({-6.4f, kWallTop + 0.02f, 4.4f}, kFacingWest);
    sim.GiveWeapon(p, WeaponModel::Pistol, true);
    Run(sim, 1.5f, nullptr);
    r.True("pistol: in hand on the wall", p.Equipped() == WeaponKind::Pistol);
    Run(sim, 4.0f, [](float t) {
        PlayerControls c = t < 1.5f ? Move(1.0f) : PlayerControls{};
        c.aim = c.fire = t > 2.0f;  // (aiming and firing while swimming: nothing)
        return c;
    });
    r.True("pistol: swimming", p.Swimming());
    r.True("pistol: put away", p.Equipped() == WeaponKind::None);
    // ---- Teleported out while swimming: on its feet on dry ground, the capsule as it was ----
    sim.TeleportPlayer({0.0f, kFloor + 0.01f, 0.0f}, 0.0f);
    Run(sim, 1.0f, nullptr);
    r.True("teleported out: not swimming", !p.Swimming() && !p.Mover().Swimming());
    r.True("teleported out: on the ground", p.Mover().Grounded() && p.State() == BodyState::Locomotion);
    Run(sim, 2.0f, [](float) { return Move(1.0f); });
    r.Min("teleported out: walks", glm::length(Flatten(p.Velocity())), 0.8f, "m/s");
    // ---- Knocked limp in the water: comes to and swims ----
    PutIn(sim, -15.0f, 4.0f, 1.3f, kFacingWest);
    Run(sim, 1.0f, nullptr);
    p.ForceRagdoll(p.Forward() * 60.0f);
    float limpFor = 0.0f, lowest = 1e9f;
    Run(sim, 8.0f, nullptr, nullptr, [&](float t) {
        Trace(sim, t, "limp");
        if (!p.Swimming()) limpFor = t;
        lowest = std::min(lowest, p.Position().y);
    });
    r.Info("limp: swimming again after", limpFor, "s");
    r.True("limp: swimming again", p.Swimming() && p.Alive());
    r.Max("limp: within 4 s", limpFor, 4.0f, "s");
    r.Min("limp: never through the floor", lowest, kFloor - 0.05f, "m");
    Run(sim, 8.0f, nullptr);
    r.Near("limp: floating again", kSurface - p.Position().y, p.tuning.swimFloat, 0.15f, "m");
    // ---- Swimming turned off: goes to the bottom and walks there, as before swimming was ----
    p.tuning.swimming = false;
    sim.TeleportPlayer({-6.4f, kWallTop + 0.02f, 4.4f}, kFacingWest);
    Run(sim, 0.3f, nullptr);
    bool swam = false;
    float low2 = 1e9f;
    Run(sim, 6.0f, [](float t) { return t < 1.5f ? Move(1.0f) : PlayerControls{}; }, nullptr, [&](float t) {
        Trace(sim, t, "no swim");
        swam |= p.Swimming();
        low2 = std::min(low2, p.Position().y);
    });
    r.True("swimming off: never swims", !swam);
    r.Min("swimming off: stopped by the floor", low2, kFloor - 0.05f, "m");
    r.True("swimming off: alive", p.Alive());
    p.tuning.swimming = true;
    // ---- A bystander put into the water: swims too, and floats ----
    NpcSpawn who;
    who.pos = {-12.0f, kSurface - 1.3f, 8.0f};
    const int id = sim.SpawnNpc(who);
    Run(sim, 8.0f, nullptr);
    Character& n = *sim.Characters()[static_cast<size_t>(id)];
    r.True("bystander: swims", n.Swimming() && n.Alive());
    r.Near("bystander: floats", kSurface - n.Position().y, n.tuning.swimFloat, 0.15f, "m");
}

}  // namespace

std::vector<kit::Scenario> SwimScenarios() {
    return {
        {"swim_float", SwimFloat},
        {"swim_dive", SwimDive},
        {"swim_strokes", SwimStrokes},
        {"swim_exit", SwimExit},
        {"swim_offpath", SwimOffPath},
    };
}
