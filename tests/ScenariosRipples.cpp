// The ripples and the foam on the water (physics/WaterRipples.h, fed by Simulation::UpdateRipples):
// what goes on in the water leaves its mark on it, and nothing else does.
//   e2e   water_ripples   In the water lab, the sea made still: still water stays flat and clean; a
//                         crate dropped from 3 m makes a crater, a ring that runs out at the ripples'
//                         speed and white water that bursts away over seconds; the ripples die down
//                         (no blow-up); the beach stays dry (no ripple on land); someone wading leaves
//                         foam behind and ripples round the legs, standing still makes none; a round
//                         into the water makes a small ring and a fleck of white; the square follows
//                         the eye and what is on the water stays where it is in the world.
//   e2e   water_ripples_off   The test level has none; an eye far over land or far away (more than
//                         the square) is no trouble; the water's current carries the foam with it; a
//                         hundred crates at once: the ripples' step stays cheap and finite; Reset
//                         leaves the water flat.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <functional>

#include "TestKit.h"
#include "physics/WaterRipples.h"
#include "world/Props.h"

using namespace kit;
using namespace loco;

namespace {

bool Load(Simulation& sim, Report& r) {
    SimOptions  opt;
    std::string err;
    opt.level = "water";
    if (!sim.Init(opt, &err) || !sim.GetWater() || sim.GetWater()->Volumes().empty() || !sim.Ripples()) {
        r.True(("the water lab loads, with water and ripples: " + err).c_str(), false);
        return false;
    }
    return true;
}

void Calm(Simulation& sim, const glm::vec2& current = glm::vec2(0.0f)) {
    Water*      w = sim.GetWater();
    WaterVolume v = w->Volumes().front();
    v.waves.clear();
    v.current = current;
    w->Clear();
    w->Add(v);
}

void Step(Simulation& sim, float seconds, const std::function<void(float)>& each = {}) { Run(sim, seconds, {}, nullptr, each); }

// The most foam within `radius` m of a point, and the highest ripple there.
float FoamNear(const WaterRipples& w, const glm::vec2& at, float radius) {
    float most = 0.0f;
    for (float dz = -radius; dz <= radius; dz += 0.25f)
        for (float dx = -radius; dx <= radius; dx += 0.25f)
            if (dx * dx + dz * dz <= radius * radius) most = std::max(most, w.Foam(at.x + dx, at.y + dz));
    return most;
}


// With LOCO_RIPPLE_DUMP=<folder>: the ripples' map as it is now, to <folder>/ripples_<tag>.bin (for the
// material sheets): int cells, then 4 floats (rect: x0, z0, 1/size, 1/size), then cells^2 RGBA floats
// (height m, foam, slope x, slope z), row by row from x0, z0.
void Dump(WaterRipples& w, const char* tag) {
    const char* dir = std::getenv("LOCO_RIPPLE_DUMP");
    if (!dir || !*dir) return;
    const std::string path = std::string(dir) + "/ripples_" + tag + ".bin";
    std::FILE*        f    = std::fopen(path.c_str(), "wb");
    if (!f) return;
    const int                 n    = w.Cells();
    const glm::vec4           rect = w.Rect();
    const std::vector<float>& t    = w.Texels();
    std::fwrite(&n, sizeof n, 1, f);
    std::fwrite(&rect, sizeof rect, 1, f);
    std::fwrite(t.data(), sizeof(float), t.size(), f);
    std::fclose(f);
    std::printf("##     dumped %s\n", path.c_str());
}

void Ripples(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Calm(sim);
    const glm::vec2 drop{2.0f, 14.0f};
    sim.SetRippleFocus({drop.x, 0.0f, drop.y});
    // The lab's own things settle in the water first (each sinks to its waterline and bobs), and
    // their foam bursts. The rings that sends about the walled basin die down, the energy in them
    // halving in ten seconds or so: no endless ripples.
    Step(sim, 10.0f);
    WaterRipples& w       = *sim.Ripples();
    const float   moving0 = w.GetStats().moving;
    Step(sim, 20.0f);
    r.Info("the lab settling: the ripples' motion 10 s after it loads", moving0, "J");
    r.Max("... 30 s after: half of it or less", w.GetStats().moving, 0.5f * moving0, "J");
    // ---- Still water: flat and clean (but for what is left of that, a few mm) ----
    {
        float most = 0.0f;
        for (float dz = -4.0f; dz <= 4.0f; dz += 0.25f)
            for (float dx = -4.0f; dx <= 4.0f; dx += 0.25f) most = std::max(most, std::abs(w.Height(drop.x + dx, drop.y + dz)));
        r.Max("still water: the highest ripple within 4 m", most, 0.005f, "m");
        r.Max("still water: foam within 4 m", FoamNear(w, drop, 4.0f), 0.02f);
    }
    const float energy0 = w.GetStats().energy;  // (with the dents of what floats about the lab)
    r.Min("the square: cells over water", static_cast<float>(w.GetStats().wet), 20000.0f);
    // ---- A crate from 3 m ----
    sim.AddProp(PropLibrary::Crate(), {{drop.x, 3.3f, drop.y}, kQuatIdentity});
    // The ring: when it first reaches 2 m and 4 m out to the south-west (open water).
    float           crater = 0.0f, foamPeak = 0.0f, energyPeak = 0.0f, landMost = 0.0f, at2 = -1.0f, at4 = -1.0f;
    const glm::vec2 out = glm::normalize(glm::vec2(-1.0f, -1.0f));
    const glm::vec2 p2 = drop + out * 2.0f, p4 = drop + out * 4.0f;
    float           h2 = 0.0f, h4 = 0.0f;
    bool dumped = false;
    Step(sim, 6.0f, [&](float t) {
        if (!dumped && crater > 0.01f && t > 2.2f) dumped = true, Dump(w, "crate");
        crater     = std::max(crater, -w.Height(drop.x, drop.y));
        foamPeak   = std::max(foamPeak, FoamNear(w, drop, 1.5f));
        energyPeak = std::max(energyPeak, w.GetStats().energy);
        // The beach: dry sand south of the water's edge (z < -30).
        landMost = std::max(landMost, std::abs(w.Height(drop.x, -34.0f)) + w.Foam(drop.x, -34.0f));
        if (crater < 0.01f) return;  // (from when it is in)
        if (at2 < 0.0f && std::abs(w.Height(p2.x, p2.y)) > 0.002f) at2 = t;
        if (at4 < 0.0f && std::abs(w.Height(p4.x, p4.y)) > 0.002f) at4 = t;
        h2 = std::max(h2, std::abs(w.Height(p2.x, p2.y))), h4 = std::max(h4, std::abs(w.Height(p4.x, p4.y)));
    });
    r.Min("crate from 3 m: the crater", crater, 0.03f, "m");
    r.Max("... not a hole to the floor", crater, 0.6f, "m");
    r.Min("... white water round it", foamPeak, 0.35f);
    std::printf("##     ring: at 2 m t %.2f (highest %.4f m), at 4 m t %.2f (highest %.4f m)\n", at2, h2, at4, h4);
    r.Info("... the ring's front from 2 m to 4 m out", at2 >= 0.0f && at4 > at2 ? 2.0f / (at4 - at2) : 0.0f, "m/s");
    r.Near("... the beach stays dry (no ripple, no foam on land)", landMost, 0.0f, 0.0f);
    float later = 0.0f;
    Step(sim, 8.0f, [&](float) { later = std::max(later, w.GetStats().energy); });
    r.Max("8 s on: the foam mostly gone", FoamNear(w, drop, 2.0f), 0.3f * foamPeak);
    r.Max("... never more energy than the splash put in (no blow-up)", later - energy0, energyPeak - energy0, "J");
    r.Max("... what it put in has died down", w.GetStats().energy - energy0, 0.1f * (energyPeak - energy0), "J");
    // ---- Someone wading ----
    sim.TeleportPlayerTo("water_shallows");
    const glm::vec3 start = sim.Player().Position();
    sim.SetRippleFocus(start);
    Step(sim, 1.0f);
    float wadeMost = 0.0f, fastest = 0.0f;
    Run(sim, 3.0f, [](float) { return Move(1.0f); }, nullptr, [&](float) {
        const glm::vec3 v = sim.Player().Velocity();
        fastest           = std::max(fastest, glm::length(glm::vec2(v.x, v.z)));
        wadeMost          = std::max(wadeMost, w.GetStats().most);
    });
    const glm::vec3 end = sim.Player().Position();
    Dump(w, "wading");
    r.Info("wading: water at the feet", sim.WaterDepth(end), "m");
    const glm::vec2 mid = glm::mix(glm::vec2(start.x, start.z), glm::vec2(end.x, end.z), 0.6f);
    r.Min("wading: foam along the way it went", FoamNear(w, mid, 1.0f), 0.05f);
    r.Info("wading: its speed", fastest, "m/s");
    r.Min("... ripples round the legs", wadeMost, 0.008f, "m");
    // (The water heaps up by the head of the speed, v^2 / 2g, of what goes through it; a walker's
    // arms and legs swing at up to half again its speed.)
    r.Max("... ripples a person makes, not waves (the head of its parts' speed)", wadeMost, 2.25f * fastest * fastest / (2.0f * 9.81f), "m");
    // Standing still: the foam it left bursts, none made anew round the legs.
    Step(sim, 8.0f);
    const glm::vec3 still = sim.Player().Position();
    r.Max("standing still in the water 8 s: no white water round the legs", FoamNear(w, {still.x, still.z}, 0.8f), 0.15f);
    // ---- A round into the water ----
    {
        const glm::vec2 at{-6.0f, 16.0f};
        sim.SetRippleFocus({at.x, 0.0f, at.y});
        Step(sim, 0.2f);
        BulletShot shot;
        shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
        shot.shooter = -1;
        shot.from    = {at.x, 6.0f, at.y - 4.0f};
        shot.dir     = glm::normalize(glm::vec3(0.0f, -6.0f, 4.0f));
        sim.Fire(shot);
        float ring = 0.0f, fleck = 0.0f;
        Step(sim, 0.5f, [&](float) {
            ring  = std::max(ring, std::abs(w.Height(at.x, at.y)));
            fleck = std::max(fleck, FoamNear(w, at, 0.6f));
        });
        r.Min("a round into the water: a small ring", ring, 0.005f, "m");
        r.Max("... small", ring, 0.06f, "m");
        r.Min("... a fleck of white", fleck, 0.1f);
    }
    // ---- The square follows the eye; what is on the water stays put ----
    {
        const glm::vec2 at{-10.0f, 20.0f};
        sim.SetRippleFocus({at.x, 0.0f, at.y});
        Step(sim, 0.2f);
        w.Splash({at.x, 0.0f, at.y}, 0.8f, 0.0f, 1.0f);
        const float was = w.Foam(at.x, at.y);
        sim.SetRippleFocus({at.x + 9.0f, 0.0f, at.y - 7.0f});
        Step(sim, 1.0f / 60.0f);
        r.Near("the eye moved 11 m: the foam where it was", w.Foam(at.x, at.y), was, 0.05f * was + 0.02f);
    }
}

void RipplesOff(Simulation& sim, Report& r) {
    {
        SimOptions  opt;
        std::string err;
        if (!sim.Init(opt, &err)) {
            r.True(("the test level loads: " + err).c_str(), false);
            return;
        }
        r.True("test level: no ripples (no water)", sim.Ripples() == nullptr);
        Step(sim, 0.5f);
    }
    if (!Load(sim, r)) return;
    Calm(sim);
    WaterRipples& w = *sim.Ripples();
    // ---- The eye over land, then a kilometre away, then back ----
    sim.SetRippleFocus({0.0f, 5.0f, -60.0f});
    Step(sim, 0.5f);
    r.Info("eye over the beach: cells over water", static_cast<float>(w.GetStats().wet));
    w.Splash({0.0f, 0.0f, -10.0f}, 1.0f, 0.1f, 1.0f);
    sim.SetRippleFocus({900.0f, 0.0f, 900.0f});
    Step(sim, 0.5f);
    r.Near("eye a kilometre off: what was on the water is not dragged along", w.GetStats().foam + w.GetStats().most, 0.0f, 0.0f);
    sim.SetRippleFocus({0.0f, 0.0f, 12.0f});
    Step(sim, 0.5f);
    r.Min("... back over the bay: water again", static_cast<float>(w.GetStats().wet), 20000.0f);
    // ---- The current carries the foam ----
    {
        Calm(sim, {0.5f, 0.0f});
        const glm::vec2 at{-4.0f, 12.0f};
        w.Splash({at.x, 0.0f, at.y}, 0.6f, 0.0f, 1.2f);
        auto centre = [&] {
            float sum = 0.0f, sx = 0.0f;
            for (float x = at.x - 4.0f; x <= at.x + 8.0f; x += 0.25f)
                for (float z = at.y - 3.0f; z <= at.y + 3.0f; z += 0.25f) sum += w.Foam(x, z), sx += w.Foam(x, z) * x;
            return sum > 0.0f ? sx / sum : 0.0f;
        };
        const float c0 = centre();
        Step(sim, 4.0f);
        r.Near("a current of 0.5 m/s: the foam carried 2 m in 4 s", centre() - c0, 2.0f, 0.5f, "m");
        Calm(sim);
    }
    // ---- A hundred crates at once ----
    {
        for (int i = 0; i < 100; ++i) sim.AddProp(PropLibrary::Crate(), {{-12.0f + 2.4f * static_cast<float>(i % 10), 2.0f, 2.0f + 2.4f * static_cast<float>(i / 10)}, kQuatIdentity});
        sim.SetRippleFocus({0.0f, 0.0f, 12.0f});
        float worst = 0.0f, most = 0.0f;
        bool  finite = true;
        Step(sim, 5.0f, [&](float) {
            worst = std::max(worst, w.GetStats().ms);
            most  = std::max(most, w.GetStats().most);
            finite = finite && std::isfinite(w.GetStats().energy);
        });
        r.True("100 crates: the ripples stay finite", finite);
        r.Max("... no wave higher than a crate could make", most, 0.8f, "m");
        r.Max("... the ripples' worst step", worst, 4.0f, "ms");
    }
    // ---- Reset: what was on the water is gone ----
    {
        const glm::vec2 at{-14.0f, 24.0f};
        w.Splash({at.x, 0.0f, at.y}, 1.0f, 0.0f, 1.0f);
        sim.Reset();
        Calm(sim);
        sim.SetRippleFocus({at.x, 0.0f, at.y});
        Step(sim, 0.2f);
        r.Near("after Reset: no foam where there was", sim.Ripples() ? FoamNear(*sim.Ripples(), at, 1.0f) : 0.0f, 0.0f, 0.0f);
    }
}

}  // namespace

std::vector<kit::Scenario> SplashScenarios();  // (ScenariosSplash.cpp)

std::vector<kit::Scenario> RippleScenarios() {
    std::vector<kit::Scenario> all = {
        {"water_ripples", Ripples},
        {"water_ripples_off", RipplesOff},
    };
    for (auto& sc : SplashScenarios()) all.push_back(sc);
    return all;
}
