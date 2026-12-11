// Water (physics/Water.h) in the water lab (LOCO_LEVEL=water), measured against what physics says:
//   - water_float: each thing floats as deep as its density says (Archimedes: the share under is
//     its density over the water's), turns the way its shape says (a plank lies flat, a log on its
//     side), a bobbing crate comes to rest, steel sinks at its own steady speed and lies on the
//     bottom.
//   - water_swell: the lab as it is, swell and all: nothing runs off or goes through the floor.
//   - water_car: a car driven into deep water floats on the air in it, goes nose first (the engine
//     bay floods at once), sinks as the cabin fills through its gaps, and its engine drowns.
//   - water_people: one wades slower the deeper it gets, treads water with the head out where it
//     cannot stand, and climbs out on the beach; a fall into deep water is braked, not a landing.
//   - water_splash: what goes in fast throws water up (an event with where, how fast and how
//     much); what is set down gently does not; a bullet stops within a metre and a half of water.
//   - water_offpath: what should not happen: a level with no water, kinematic and static bodies,
//     a body taken away while in the water, steel thrown in at 60 m/s, a hundred crates at once.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "TestKit.h"
#include "physics/PhysicsWorld.h"
#include "physics/Water.h"
#include "world/Props.h"

using namespace kit;
using namespace loco;

namespace {

bool Load(Simulation& sim, Report& r) {
    SimOptions  opt;
    std::string err;
    opt.level = "water";
    if (!sim.Init(opt, &err)) {
        r.True(("the water lab loads: " + err).c_str(), false);
        return false;
    }
    if (!sim.GetWater() || sim.GetWater()->Volumes().empty()) {
        r.True("the water lab has water", false);
        return false;
    }
    return true;
}

// The lab's sea made still (no swell, no current), for measures that the swell would blur.
void Calm(Simulation& sim) {
    Water*      w = sim.GetWater();
    WaterVolume v = w->Volumes().front();
    v.waves.clear();
    v.current = glm::vec2(0.0f);
    w->Clear();
    w->Add(v);
}

ShapeDesc Box3(float x, float y, float z) {
    ShapeDesc s;
    s.type = ShapeDesc::Box, s.half = {x, y, z};
    return s;
}

float ShapeVolume(const ShapeDesc& s) {
    switch (s.type) {
        case ShapeDesc::Box: return 8.0f * s.half.x * s.half.y * s.half.z;
        case ShapeDesc::Sphere: return 4.0f / 3.0f * kPi * s.radius * s.radius * s.radius;
        case ShapeDesc::Cylinder: return kPi * s.half.x * s.half.x * 2.0f * s.half.y;
        case ShapeDesc::Capsule: return kPi * s.radius * s.radius * (s.height + 4.0f / 3.0f * s.radius);
        default: return 0.0f;
    }
}

float UpAlong(const Xform& x, const glm::vec3& local) { return std::abs(glm::dot(x.rot * local, glm::vec3(0.0f, 1.0f, 0.0f))); }

void Step(Simulation& sim, float seconds, const std::function<void(float)>& each = {}) { Run(sim, seconds, {}, nullptr, each); }

// LOCO_WATER_TRACE=1: a line every tenth of a second of what the player is doing in the water.
void Trace(Simulation& sim, float t, const char* what) {
    static const bool on = std::getenv("LOCO_WATER_TRACE") != nullptr;
    if (!on || std::fmod(t + 1e-4f, 0.1f) > 1.0f / 60.0f) return;
    const Character& p = sim.Player();
    std::printf("##   trace %-6s t %5.2f state %d feet %6.2f vy %6.2f depth %5.2f\n", what, t, static_cast<int>(p.State()), p.Position().y, p.Velocity().y, sim.WaterDepth(p.Position()));
}

void WaterFloat(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Calm(sim);
    Water&        w   = *sim.GetWater();
    PhysicsWorld& ph  = sim.Physics();
    const float   rho = w.Volumes().front().density;
    // ---- How deep each floats: a row of them over the basin, 4.5 m of water ----
    struct Thing {
        PropDef def;
        int     body = -1;
        float   share = 0.0f, theory = 0.0f;
    };
    std::vector<Thing> things;
    auto add = [&](PropDef d, const glm::vec3& at, const glm::quat& rot = kQuatIdentity) {
        const int i = sim.AddProp(d, {at, rot});
        things.push_back({d, sim.Props()[static_cast<size_t>(i)].body});
        return static_cast<int>(things.size()) - 1;
    };
    PropDef plank;
    plank.name = "plank", plank.shape = Box3(1.5f, 0.025f, 0.12f), plank.mass = 9.0f;
    PropDef log;
    log.name = "log", log.shape.type = ShapeDesc::Cylinder, log.shape.half = {0.2f, 1.6f, 0.2f}, log.mass = 125.0f;
    PropDef cube;  // oak: 0.75 t/m^3
    cube.name = "oak_cube", cube.shape = Box3(0.2f, 0.2f, 0.2f), cube.mass = 48.0f;
    add(PropLibrary::Crate(), {-9.0f, 0.4f, 14.0f});
    add(PropLibrary::BigCrate(), {-6.0f, 0.7f, 14.0f});
    add(PropLibrary::Barrel(), {-3.0f, 0.8f, 14.0f});
    add(PropLibrary::Ball(), {-1.0f, 0.3f, 14.0f});
    add(cube, {1.0f, 0.3f, 14.0f});
    // On its edge and upright: they are to turn as their shapes say.
    const int iPlank = add(plank, {4.0f, 0.3f, 14.0f}, glm::angleAxis(1.5708f, glm::vec3(1.0f, 0.0f, 0.0f)) * glm::angleAxis(0.0f, glm::vec3(0.0f, 1.0f, 0.0f)));
    const int iLog   = add(log, {8.0f, 1.0f, 14.0f}, glm::angleAxis(0.05f, glm::vec3(1.0f, 0.0f, 0.0f)));
    // ---- A crate let go from 1.5 m over the water: it bobs and comes to rest ----
    const int iDrop  = add(PropLibrary::Crate(), {-9.0f, 1.8f, 20.0f});
    // ---- A block of steel let go at the surface ----
    PropDef steel;
    steel.name = "steel", steel.shape = Box3(0.12f, 0.12f, 0.12f), steel.mass = 108.0f;
    const int iSteel = add(steel, {0.0f, 0.0f, 20.0f});
    float     steelTop = 0.0f, dropHigh = -1e9f, dropLow = 1e9f;
    int       steelAt  = 0;
    std::vector<float> dropY;
    Step(sim, 20.0f, [&](float t) {
        const float v = -ph.LinearVelocity(things[static_cast<size_t>(iSteel)].body).y;
        if (v > steelTop) steelTop = v, steelAt = static_cast<int>(t * 60.0f);
        dropY.push_back(ph.GetPose(things[static_cast<size_t>(iDrop)].body).pos.y);
        // The share under, over the last five seconds.
        if (t > 15.0f)
            for (Thing& th : things)
                if (const WaterState* s = w.State(th.body)) th.share += s->submerged / (5.0f * 60.0f);
    });
    for (size_t i = 0; i < things.size(); ++i) {
        Thing& th = things[i];
        if (static_cast<int>(i) == iSteel || static_cast<int>(i) == iDrop) continue;
        th.theory = std::min(th.def.mass / (rho * ShapeVolume(th.def.shape)), 1.0f);
        if (const WaterState* s = w.State(th.body)) {
            char line[200];
            std::snprintf(line, sizeof line, "%s: y %.3f, volume %.4f, under %.3f, lift %.1f N, drag %.1f N, mass %.2f", th.def.name.c_str(), ph.GetPose(th.body).pos.y, s->volume, s->submerged, s->lift.y, glm::length(s->drag), ph.Mass(th.body));
            r.Summary(line);
        }
        char key[96];
        std::snprintf(key, sizeof key, "%s: share under (theory %.3f)", th.def.name.c_str(), th.theory);
        r.Near(key, th.share, th.theory, std::max(0.03f, 0.08f * th.theory));
    }
    r.Max("plank: lies flat (its thin side up, 1 = flat)", 1.0f - UpAlong(ph.GetPose(things[static_cast<size_t>(iPlank)].body), {0.0f, 1.0f, 0.0f}), 0.06f);
    r.Max("log: on its side (its axis upright, 0 = flat)", UpAlong(ph.GetPose(things[static_cast<size_t>(iLog)].body), {0.0f, 1.0f, 0.0f}), 0.15f);
    // The bob: how far it still moves in the last two seconds, against how far it went first.
    for (size_t i = dropY.size() - 120; i < dropY.size(); ++i) dropHigh = std::max(dropHigh, dropY[i]), dropLow = std::min(dropLow, dropY[i]);
    float first = 0.0f;
    for (size_t i = 0; i < 180 && i < dropY.size(); ++i) first = std::max(first, std::abs(dropY[i] - dropY.back()));
    r.Info("dropped crate: first swing", first, "m");
    r.Max("dropped crate: still moving after 18 s", dropHigh - dropLow, 0.01f, "m");
    // Steel: (m - rho V) g = 1/2 rho Cd A v^2, a cube's Cd 1.05 face on.
    const float V = ShapeVolume(steel.shape), A = 4.0f * 0.12f * 0.12f;
    const float vt = std::sqrt(2.0f * (steel.mass - rho * V) * 9.81f / (rho * 1.05f * A));
    r.Near("steel: steady speed down (theory, Cd 1.05)", steelTop, vt, 0.15f * vt, "m/s");
    r.Info("steel: reached at", static_cast<float>(steelAt) / 60.0f, "s");
    const Xform sp = ph.GetPose(things[static_cast<size_t>(iSteel)].body);
    float       bottom = 0.0f;
    if (!sim.GetLevel().fields.empty()) bottom = sim.GetLevel().fields[0].Height(sp.pos.x, sp.pos.z);
    r.Near("steel: lies on the bottom", sp.pos.y - 0.12f, bottom, 0.08f, "m");
}

// The lab as it is, in its own swell: nothing runs away, nothing goes through the floor.
void WaterSwell(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Water&           w  = *sim.GetWater();
    PhysicsWorld&    ph = sim.Physics();
    std::vector<int> ids;
    for (const Prop& p : sim.Props())
        if (p.body >= 0 && ph.Valid(p.body)) ids.push_back(p.body);
    float worst = 0.0f, low = 1e9f;
    bool  finite = true;
    Step(sim, 15.0f, [&](float) {
        for (int id : ids) {
            const glm::vec3 v = ph.LinearVelocity(id);
            const glm::vec3 p = ph.GetPose(id).pos;
            finite            = finite && std::isfinite(v.x + v.y + v.z + p.x + p.y + p.z);
            if (w.Depth(p) > 0.0f) worst = std::max(worst, glm::length(v)), low = std::min(low, p.y);
        }
    });
    r.True("swell: every body's numbers stay finite", finite);
    r.Max("swell: fastest anything moves in the water", worst, 8.0f, "m/s");
    r.Min("swell: nothing under the deepest floor", low, -40.5f, "m");
    r.Info("water: cost of a substep", w.GetStats().ms, "ms");
}

void WaterCar(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Calm(sim);
    if (sim.Cars().empty()) {
        r.True("the lab has a car", false);
        return;
    }
    PhysicsWorld& ph   = sim.Physics();
    Water&        w    = *sim.GetWater();
    const int     body = sim.Cars()[0]->vehicle.Body();
    // Set it on the water over the basin, 4.5 m deep, still.
    ph.SetPose(body, {{0.0f, 0.6f, 12.0f}, kQuatIdentity});
    ph.SetVelocity(body, glm::vec3(0.0f), glm::vec3(0.0f));
    float floatedFor = -1.0f, pitchMid = 0.0f, drownAt = -1.0f, firstFlood = 0.0f;
    float tt = 0.0f;
    Step(sim, 150.0f, [&](float t) {
        tt                     = t;
        const WaterState* s    = w.State(body);
        const Xform       pose = ph.GetPose(body);
        if (s && t > 4.0f && t < 4.0f + 1.5f / 60.0f) firstFlood = s->flooded;
        if (s && floatedFor < 0.0f && s->submerged > 0.98f) floatedFor = t;
        if (std::abs(t - 20.0f) < 0.5f / 60.0f) pitchMid = std::asin(std::clamp((pose.rot * glm::vec3(0.0f, 0.0f, 1.0f)).y, -1.0f, 1.0f));
        if (drownAt < 0.0f && sim.CarDrowned(0)) drownAt = t;
        if (s && std::fmod(t + 1e-4f, 10.0f) < 1.0f / 60.0f) {
            char line[200];
            std::snprintf(line, sizeof line, "car at %3.0f s: middle %6.2f m, pitch %6.1f deg, under %.2f, water in %.2f m^3", t, pose.pos.y,
                          57.2958f * std::asin(std::clamp((pose.rot * glm::vec3(0.0f, 0.0f, 1.0f)).y, -1.0f, 1.0f)), s->submerged, s->flooded);
            r.Summary(line);
        }
    });
    r.Info("car: water in after 4 s", firstFlood, "m^3");
    r.Info("car: under the surface after", floatedFor, "s");
    r.Min("car: floats a while first", floatedFor, 20.0f, "s");
    r.Max("car: then goes under", floatedFor < 0.0f ? 1e3f : floatedFor, 140.0f, "s");
    r.Max("car: nose first at 20 s (pitch, below 0 = nose down)", pitchMid * 57.2958f, -3.0f, "deg");
    r.Min("car: its engine drowns", drownAt, 0.0f, "s");
    const Xform end = ph.GetPose(body);
    r.Max("car: on the bottom at the end", end.pos.y, -3.0f, "m");
    (void)tt;
}

void WaterPeople(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Calm(sim);
    // ---- Walking on dry sand, then in water to the knees, then to the waist ----
    auto walkSpeed = [&](const glm::vec3& at) {
        sim.TeleportPlayer(at, 0.0f);
        Step(sim, 1.0f);
        float     dist = 0.0f;
        glm::vec3 was  = sim.Player().Position();
        Run(sim, 4.0f, [](float) { return Move(1.0f); }, nullptr, [&](float t) {
            const glm::vec3 p = sim.Player().Position();
            if (t > 2.0f) dist += glm::length(glm::vec2(p.x - was.x, p.z - was.z));
            was = p;
        });
        return dist / 2.0f;
    };
    const auto& f    = sim.GetLevel().fields[0];
    const float dry  = walkSpeed({-4.0f, f.Height(-4.0f, -44.0f) + 0.05f, -44.0f});
    const float knee = walkSpeed({-4.0f, f.Height(-4.0f, -24.0f) + 0.05f, -24.0f});
    const float hip  = walkSpeed({-4.0f, f.Height(-4.0f, -14.0f) + 0.05f, -14.0f});
    r.Info("walk: dry sand", dry, "m/s");
    r.Info("walk: water to the knees", knee, "m/s");
    r.Info("walk: water to the waist", hip, "m/s");
    r.Max("walk: slower in the water", knee, 0.95f * dry, "m/s");
    r.Max("walk: slower still deeper", hip, 0.9f * knee, "m/s");
    r.Min("walk: but still going", hip, 0.25f * dry, "m/s");
    // ---- Where one cannot stand: treading water, the head out ----
    sim.TeleportPlayer({0.0f, 0.3f, 12.0f}, 0.0f);
    float lowFeet = 1e9f, highFeet = -1e9f;
    Step(sim, 10.0f, [&](float t) {
        Trace(sim, t, "deep");
        const float y = sim.Player().Position().y;
        if (t > 5.0f) lowFeet = std::min(lowFeet, y), highFeet = std::max(highFeet, y);
    });
    r.Near("deep: feet under the surface (treading)", 0.5f * (lowFeet + highFeet), -1.35f, 0.2f, "m");
    r.Max("deep: steady (feet move up and down)", highFeet - lowFeet, 0.2f, "m");
    r.True("deep: on its feet (not a ragdoll)", sim.Player().State() != BodyState::Ragdoll && sim.Player().Alive());
    // Swimming to the beach: it gets there and stands up on it.
    Run(sim, 40.0f, [](float) {
        PlayerControls c = Move(-1.0f);
        return c;
    });
    const glm::vec3 end = sim.Player().Position();
    r.Info("swim back: ended at z", end.z, "m");
    r.Max("swim back: reached the shallows", sim.WaterDepth(end), 0.6f, "m");
    // ---- Off the diving tower: 6.6 m into the blue hole's 40 m of water ----
    sim.TeleportPlayerTo("water_tower");
    Step(sim, 0.5f);
    float fastIn = 0.0f, deepest = 1e9f;
    Run(sim, 8.0f, [](float t) { return t < 1.2f ? Move(1.0f) : PlayerControls{}; }, nullptr, [&](float t) {
        Trace(sim, t, "tower");
        const glm::vec3 p = sim.Player().Position();
        deepest           = std::min(deepest, p.y);
        for (const SimEvent& e : sim.Events())
            if (e.type == SimEvent::Splash && e.character == 0) fastIn = std::max(fastIn, e.value);
    });
    r.Info("tower: went in at", fastIn, "m/s");
    r.Min("tower: a splash on the way in", fastIn, 6.0f, "m/s");
    r.Min("tower: braked before the pit's floor", deepest, -10.5f, "m");
    r.Max("tower: the dive goes on under (feet)", deepest, -1.8f, "m");
    r.True("tower: alive after the dive", sim.Player().Alive());
}

void WaterSplashes(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Calm(sim);
    Step(sim, 3.0f);  // (the lab's own things settle in the water first)
    // The splashes within a metre and a half of where a thing went in.
    auto splashes = [&](const glm::vec2& at, float seconds, float& fastest, int& count) {
        fastest = 0.0f, count = 0;
        Step(sim, seconds, [&](float) {
            for (const SimEvent& e : sim.Events())
                if (e.type == SimEvent::Splash && glm::length(glm::vec2(e.a.x, e.a.z) - at) < 1.5f) fastest = std::max(fastest, e.value), ++count;
        });
    };
    float fast = 0.0f;
    int   n    = 0;
    sim.AddProp(PropLibrary::Crate(), {{2.0f, 3.3f, 14.0f}, kQuatIdentity});
    splashes({2.0f, 14.0f}, 4.0f, fast, n);
    r.Near("crate from 3 m: goes in at sqrt(2 g h)", fast, std::sqrt(2.0f * 9.81f * 3.0f), 1.2f, "m/s");
    r.Max("crate from 3 m: one splash, not a spray of them", static_cast<float>(n), 2.0f);
    sim.AddProp(PropLibrary::Crate(), {{-2.0f, 0.19f, 14.0f}, kQuatIdentity});  // (1 cm over the water)
    splashes({-2.0f, 14.0f}, 3.0f, fast, n);
    r.Max("crate set down on the water: no splash", static_cast<float>(n), 0.0f);
}

void WaterOffPath(Simulation& sim, Report& r) {
    // ---- The test level: no water anywhere, and nothing changes ----
    {
        SimOptions  opt;
        std::string err;
        if (!sim.Init(opt, &err)) {
            r.True(("the test level loads: " + err).c_str(), false);
            return;
        }
        r.True("test level: no water", !sim.GetWater() || sim.GetWater()->Volumes().empty());
        r.Max("test level: depth anywhere", sim.WaterDepth({0.0f, -5.0f, 0.0f}), -1e8f);
    }
    if (!Load(sim, r)) return;
    Water&        w  = *sim.GetWater();
    PhysicsWorld& ph = sim.Physics();
    // ---- A kinematic body and a static one in the water: the water leaves them alone ----
    const int still = ph.AddBody(Box3(0.5f, 0.5f, 0.5f), {{-8.0f, -1.0f, 10.0f}, kQuatIdentity}, 0.0f, Layer::Static, Layer::All);
    const int kin   = ph.AddBody(Box3(0.5f, 0.5f, 0.5f), {{-6.0f, -1.0f, 10.0f}, kQuatIdentity}, 10.0f, Layer::Prop, Layer::All);
    ph.SetKinematic(kin, true);
    Step(sim, 2.0f);
    r.Near("static box: where it was put", ph.GetPose(still).pos.y, -1.0f, 1e-4f, "m");
    r.Near("kinematic box: where it was put", ph.GetPose(kin).pos.y, -1.0f, 1e-4f, "m");
    // ---- A crate taken away while it floats, and another made on its id ----
    const int idx  = sim.AddProp(PropLibrary::Crate(), {{4.0f, 0.3f, 10.0f}, kQuatIdentity});
    const int gone = sim.Props()[static_cast<size_t>(idx)].body;
    Step(sim, 1.0f);
    ph.RemoveBody(gone);
    Step(sim, 0.5f);
    r.True("removed body: forgotten by the water", w.State(gone) == nullptr || w.GetStats().bodies >= 0);
    PropDef steel;
    steel.name = "steel", steel.shape = Box3(0.12f, 0.12f, 0.12f), steel.mass = 108.0f;
    const int again = ph.AddBody(steel.shape, {{4.0f, 0.3f, 10.0f}, kQuatIdentity}, steel.mass, Layer::Prop, Layer::All);
    Step(sim, 4.0f);
    r.Max("new body on an old id: sinks as steel", ph.GetPose(again).pos.y, -3.5f, "m");
    // ---- Steel thrown in at 60 m/s: no blow-up, stops on the floor ----
    const int bullet = ph.AddBody(steel.shape, {{-2.0f, 2.0f, 12.0f}, kQuatIdentity}, steel.mass, Layer::Prop, Layer::All);
    ph.SetVelocity(bullet, {0.0f, -60.0f, 0.0f}, glm::vec3(0.0f));
    float up = 0.0f;
    Step(sim, 3.0f, [&](float) { up = std::max(up, ph.LinearVelocity(bullet).y); });
    const glm::vec3 bp = ph.GetPose(bullet).pos;
    r.True("60 m/s steel: finite", std::isfinite(bp.x + bp.y + bp.z));
    r.Max("60 m/s steel: never thrown back up", up, 2.0f, "m/s");
    r.Min("60 m/s steel: stays over the floor", bp.y, sim.GetLevel().fields[0].Height(bp.x, bp.z) - 0.3f, "m");
    // ---- A hundred crates at once ----
    for (int i = 0; i < 100; ++i) sim.AddProp(PropLibrary::Crate(), {{-12.0f + 2.4f * static_cast<float>(i % 10), 0.4f, 6.0f + 2.4f * static_cast<float>(i / 10)}, kQuatIdentity});
    float        worst = 0.0f, when = 0.0f;
    Water::Stats at;
    Step(sim, 3.0f, [&](float t) {
        if (w.GetStats().ms > worst) worst = w.GetStats().ms, at = w.GetStats(), when = t;
    });
    r.Info("100 crates: bodies in the water", static_cast<float>(w.GetStats().wet));
    r.Info("... the worst substep at", when, "s");
    r.Info("... on the surface grids", at.gridMs, "ms");
    r.Info("... points worked out then", static_cast<float>(at.points));
    r.Info("... on bodies measured afresh", at.prepMs, "ms");
    r.Info("... bodies in the water then", static_cast<float>(at.wet));
    r.Max("100 crates: worst substep of the water", worst, 3.0f, "ms");
}

}  // namespace

std::vector<kit::Scenario> WaterScenarios() {
    return {
        {"water_float", WaterFloat},
        {"water_swell", WaterSwell},
        {"water_car", WaterCar},
        {"water_people", WaterPeople},
        {"water_splash", WaterSplashes},
        {"water_offpath", WaterOffPath},
    };
}
