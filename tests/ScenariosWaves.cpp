// Real swells: the engine's OceanWaves (Gerstner waves), felt by physics/Water.h and drawn moved by
// them (OceanSurface, ocean_waves.glsl: the same sums).
//   - wave_shape: the wind's waves are as high and as long as a fully grown sea of that wind
//     (Pierson-Moskowitz: Hs = 0.21 U^2 / g, its peak at 0.877 g / U); crests narrower than
//     troughs; the surface found over a point is where the water from its rest place is (the
//     inversion), to the millimetre.
//   - wave_ride: a crate and a barrel out on open water ride the swell, up on the crests and down
//     in the troughs, with the surface over them.
//   - wave_whitecaps: none in a light air, a share near what is measured at sea (Monahan) in a
//     moderate breeze, more in a strong one; none without waves.
//   - wave_shoal: over the shelf no crest stands more than 0.4 of the depth over the level; at the
//     waterline the water hardly moves; out at sea the full height.
//   - wave_time: the waves the physics feels and the ones drawn are of the same moment.
//   - wave_offpath: calm water is flat; dry ground; more waves than the shader takes; a gale's
//     folding crests; a light air; a day and more of time.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "TestKit.h"
#include "engine/physics/OceanWaves.h"
#include "physics/PhysicsWorld.h"
#include "physics/Water.h"
#include "world/Props.h"

using namespace kit;
using namespace loco;

namespace {

constexpr float kG = 9.81f;

bool Load(Simulation& sim, Report& r) {
    SimOptions  opt;
    std::string err;
    opt.level = "water";
    if (!sim.Init(opt, &err)) {
        r.True(("the water lab loads: " + err).c_str(), false);
        return false;
    }
    if (!sim.GetWater() || sim.GetWater()->Volumes().empty() || sim.GetWater()->Volumes().front().waves.empty()) {
        r.True("the water lab has a sea with waves", false);
        return false;
    }
    return true;
}

void Step(Simulation& sim, float seconds, const std::function<void(float)>& each = {}) { Run(sim, seconds, {}, nullptr, each); }

// The surface's height over many points and moments: its mean and its spread.
struct Sea {
    float mean = 0.0f, sd = 0.0f, above = 0.0f;  // m; m; share over the level
};
Sea Measure(const se::OceanWaves& o, float span) {
    double s = 0.0, s2 = 0.0;
    int    n = 0, up = 0;
    for (int k = 0; k < 6; ++k)
        for (int j = 0; j < 40; ++j)
            for (int i = 0; i < 40; ++i) {
                const glm::vec2 p{span * (i + 0.37f) / 40.0f + 13.0f * k, span * (j + 0.61f) / 40.0f - 7.0f * k};
                const float     h = o.Height(p, 5.3f * k + 1.1f) - o.level;
                s += h, s2 += h * h, ++n, up += h > 0.0f ? 1 : 0;
            }
    Sea out;
    out.mean  = static_cast<float>(s / n);
    out.sd    = static_cast<float>(std::sqrt(std::max(s2 / n - (s / n) * (s / n), 0.0)));
    out.above = static_cast<float>(up) / n;
    return out;
}

void WaveShape(Simulation&, Report& r) {
    for (float U : {5.0f, 7.0f, 10.0f}) {
        const se::OceanWaves o = se::OceanWaves::FromWind(U, {0.0f, 1.0f}, 3);
        const float          Lp = 2.0f * kPi * U * U / (0.877f * 0.877f * kG);
        const Sea            m  = Measure(o, 3.0f * Lp);
        char key[160];
        std::snprintf(key, sizeof key, "wind %.0f m/s: significant height (4 sd) over Pierson-Moskowitz's 0.21 U^2/g", U);
        r.Near(key, 4.0f * m.sd / (0.21f * U * U / kG), 1.0f, 0.2f);
        // The highest wave is the one at the spectrum's peak.
        const se::OceanWave* top = &o.waves.front();
        for (const se::OceanWave& w : o.waves)
            if (w.height > top->height) top = &w;
        std::snprintf(key, sizeof key, "wind %.0f m/s: the highest wave's length over the peak's (2 pi g / wp^2)", U);
        r.Near(key, top->length / Lp, 1.0f, 0.3f);
        std::snprintf(key, sizeof key, "wind %.0f m/s: crests narrower than troughs (share of the surface over the level)", U);
        r.Max(key, m.above, 0.48f);
    }
    // The inversion: the water from `rest` is at P; the surface over P.xz is P.y, its rest `rest`.
    const se::OceanWaves o = se::OceanWaves::FromWind(7.0f, {0.3f, -1.0f}, 5);
    float worstH = 0.0f, worstRest = 0.0f;
    for (int i = 0; i < 400; ++i) {
        const glm::vec2 rest{std::fmod(i * 7.31f, 90.0f) - 45.0f, std::fmod(i * 3.17f, 90.0f) - 45.0f};
        const float     t = 0.37f * i;
        const glm::vec3 P = o.Point(rest, t);
        glm::vec2       found;
        const float     h = o.Height({P.x, P.z}, t, &found);
        worstH = std::max(worstH, std::abs(h - P.y)), worstRest = std::max(worstRest, glm::length(found - rest));
    }
    r.Max("the surface over a point: its height against where its water is", worstH, 0.001f, "m");
    r.Max("... and where that water rests", worstRest, 0.01f, "m");
}

void WaveRide(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Water&        w  = *sim.GetWater();
    PhysicsWorld& ph = sim.Physics();
    // Out past the drop-off, 20 m of water and more: the waves' full height.
    struct Floater {
        const char* name;
        int         body = -1;
        std::vector<float> y, s;
    };
    std::vector<Floater> fs(2);
    fs[0].name = "the lab's crate out at sea", fs[1].name = "barrel";
    // (The crate is the level's own, as the game has it, where the render check looks at it.)
    for (const Prop& p : sim.Props())
        if (p.body >= 0 && glm::length(glm::vec2(ph.GetPose(p.body).pos.x + 6.0f, ph.GetPose(p.body).pos.z - 34.0f)) < 1.0f) fs[0].body = p.body;
    if (fs[0].body < 0) {
        r.True("the lab has its crate out at sea (-6, 34)", false);
        return;
    }
    fs[1].body = sim.Props()[static_cast<size_t>(sim.AddProp(PropLibrary::Barrel(), {{6.0f, 0.6f, 36.0f}, kQuatIdentity}))].body;
    float fastest = 0.0f;
    Step(sim, 25.0f, [&](float t) {
        for (Floater& f : fs) {
            const glm::vec3 p = ph.GetPose(f.body).pos;
            float           s = 0.0f;
            w.Surface(p.x, p.z, s);
            fastest = std::max(fastest, glm::length(ph.LinearVelocity(f.body)));
            if (t > 5.0f) f.y.push_back(p.y), f.s.push_back(s);
        }
    });
    for (const Floater& f : fs) {
        const size_t n = f.y.size();
        double my = 0, ms = 0;
        for (size_t i = 0; i < n; ++i) my += f.y[i], ms += f.s[i];
        my /= n, ms /= n;
        double cov = 0, vy = 0, vs = 0;
        for (size_t i = 0; i < n; ++i) cov += (f.y[i] - my) * (f.s[i] - ms), vy += (f.y[i] - my) * (f.y[i] - my), vs += (f.s[i] - ms) * (f.s[i] - ms);
        const float corr = static_cast<float>(cov / std::sqrt(std::max(vy * vs, 1e-12)));
        char key[160];
        std::snprintf(key, sizeof key, "%s: goes up and down with the surface over it (correlation)", f.name);
        r.Min(key, corr, 0.9f);
        std::snprintf(key, sizeof key, "%s: ... by as much as the surface (its rise and fall over the surface's)", f.name);
        r.Near(key, static_cast<float>(std::sqrt(vy / std::max(vs, 1e-12))), 1.0f, 0.3f);
        std::snprintf(key, sizeof key, "%s: the surface's rise and fall over it (sd)", f.name);
        r.Min(key, static_cast<float>(std::sqrt(vs / n)), 0.15f, "m");
        std::snprintf(key, sizeof key, "%s: its own rise and fall (sd)", f.name);
        r.Info(key, static_cast<float>(std::sqrt(vy / n)), "m");
    }
    r.Max("nothing thrown about: fastest a floater moves", fastest, 4.0f, "m/s");
    r.Info("water: cost of a substep", w.GetStats().ms, "ms");
}

void WaveWhitecaps(Simulation& sim, Report& r) {
    auto share = [](float U) {
        const se::OceanWaves o  = se::OceanWaves::FromWind(U, {0.0f, 1.0f}, 3);
        const float          Lp = 2.0f * kPi * U * U / (0.877f * 0.877f * kG);
        float                s  = 0.0f;
        for (int k = 0; k < 4; ++k) s += o.WhitecapShare({50.0f * k, -20.0f * k}, 3.0f * Lp, 11.0f + 2.9f * k, 80);
        return s / 4.0f;
    };
    const float monahan7 = 3.84e-6f * std::pow(7.0f, 3.41f);
    r.Max("light air, 3 m/s: no whitecaps (share of the surface)", share(3.0f), 0.0f);
    r.Near("moderate breeze, 7 m/s: whitecaps' share over Monahan's (3.84e-6 U^3.41)", share(7.0f) / monahan7, 1.0f, 0.6f);
    const float s12 = share(12.0f);
    r.Min("strong breeze, 12 m/s: more of them than at 7", s12, 1.5f * share(7.0f));
    r.Info("strong breeze, 12 m/s: whitecaps' share", s12, "");
    // The lab's sea: the breeze's whitecaps reach its water (the volume carries the fold).
    if (!Load(sim, r)) return;
    const WaterVolume& v = sim.GetWater()->Volumes().front();
    r.True("the lab's sea has whitecaps (its fold set from the wind)", v.foamFold > -1e8f);
    WaterVolume calm = v;
    calm.waves.clear();
    r.Max("no waves: no whitecaps", Swell(calm).WhitecapShare({0.0f, 30.0f}, 40.0f, 3.0f, 32), 0.0f);
}

void WaveShoal(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Water&             w = *sim.GetWater();
    const WaterVolume& v = w.Volumes().front();
    // Along the lab's middle from the beach out: the highest the surface gets at each over 30 s.
    struct Spot {
        float z, depth, top = -1e9f;
    };
    std::vector<Spot> spots;
    for (float z = -27.0f; z <= 40.0f; z += 1.0f) spots.push_back({z, v.level - v.floor.At(0.0f, z)});
    Step(sim, 30.0f, [&](float) {
        for (Spot& s : spots) {
            float h = 0.0f;
            if (w.Surface(0.0f, s.z, h)) s.top = std::max(s.top, h - v.level);
        }
    });
    float worstOver = -1e9f, edge = 0.0f, deep = 0.0f;
    for (const Spot& s : spots) {
        if (s.depth > 0.0f) worstOver = std::max(worstOver, s.top - 0.4f * s.depth);
        if (s.depth > 0.0f && s.depth < 0.15f) edge = std::max(edge, s.top);
        if (s.depth > 15.0f) deep = std::max(deep, s.top);
    }
    r.Max("over the shelf: the highest crest over 0.4 of the depth (they break first)", worstOver, 0.02f, "m");
    r.Max("at the waterline (under 15 cm deep): the highest the water comes", edge, 0.07f, "m");
    r.Min("out at sea (over 15 m deep): the highest crest", deep, 0.5f, "m");
}

void WaveTime(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Step(sim, 12.0f);
    r.Max("the physics' waves and the drawn ones: their clocks apart", static_cast<float>(std::abs(sim.Time() - sim.GetWater()->Time())), 0.02f, "s");
}

void WaveOffPath(Simulation& sim, Report& r) {
    // Calm water: flat, and moving only with its current.
    se::OceanWaves calm;
    calm.level = 1.5f;
    glm::vec2 rest;
    r.Near("calm: the surface is the level", calm.Height({12.0f, -3.0f}, 4.0f, &rest), 1.5f, 1e-6f, "m");
    r.Max("calm: the water does not move", glm::length(calm.Velocity(rest, 4.0f, 0.5f)), 0.0f, "m/s");
    // Dry ground: over a floor above the level the water does not rise.
    se::OceanWaves dry = se::OceanWaves::FromWind(7.0f, {1.0f, 0.0f});
    auto           flat = std::make_shared<std::vector<float>>(4, 2.0f);
    dry.floor.corner = {-10.0f, -10.0f}, dry.floor.spacing = 20.0f, dry.floor.columns = dry.floor.rows = 2, dry.floor.heights = flat;
    float hiDry = -1e9f;
    for (int i = 0; i < 50; ++i) hiDry = std::max(hiDry, std::abs(dry.Height({0.3f * i, -0.2f * i}, 0.7f * i)));
    r.Max("over dry ground: the water's height off its level", hiDry, 1e-5f, "m");
    // More waves than the shader takes: the first eight are the ones felt and drawn.
    se::OceanWaves many = se::OceanWaves::FromWind(7.0f, {1.0f, 0.0f}), eight = many;
    for (int i = 0; i < 4; ++i) many.waves.push_back({{0.0f, 1.0f}, 9.0f + i, 0.3f, 0.5f * i});
    r.Near("twelve waves: the surface as of the first eight", many.Height({3.0f, 4.0f}, 2.0f), eight.Height({3.0f, 4.0f}, 2.0f), 1e-6f, "m");
    r.Near("... and as high at most", many.Reach(), eight.Reach(), 1e-6f, "m");
    // A gale: crests fold over; the inversion still lands near and stays finite.
    se::OceanWaves gale = se::OceanWaves::FromWind(25.0f, {1.0f, 0.0f});
    float          miss = 0.0f;
    bool           finite = true;
    for (int i = 0; i < 300; ++i) {
        const glm::vec2 at{std::fmod(i * 17.3f, 400.0f), std::fmod(i * 5.9f, 400.0f)};
        const float     h = gale.Height(at, 1.3f * i, &rest);
        const glm::vec3 P = gale.Point(rest, 1.3f * i);
        finite = finite && std::isfinite(h) && std::isfinite(rest.x + rest.y);
        miss   = std::max(miss, glm::length(glm::vec2(P.x, P.z) - at));
    }
    r.True("a gale (25 m/s): every height finite", finite);
    r.Max("a gale: where the surface found is off the point asked (folded crests)", miss, 0.5f, "m");
    // A light air (under the 0.5 m/s it is taken as): small waves, no whitecaps.
    const se::OceanWaves air = se::OceanWaves::FromWind(0.1f, {1.0f, 0.0f});
    r.Max("a breath of air (0.1 m/s): the waves' reach", air.Reach(), 0.05f, "m");
    r.True("... and no whitecaps", air.foamFold < -1e8f);
    // A day and more of time: still finite, still as high.
    const float late = se::OceanWaves::FromWind(7.0f, {1.0f, 0.0f}).Height({5.0f, 5.0f}, 1.0e5f);
    r.True("after 28 hours: the height finite and within the reach", std::isfinite(late) && std::abs(late) <= dry.Reach() + 1e-3f);
    // No waves in the lab's sea (Water as the other tests set it): flat.
    if (!Load(sim, r)) return;
    Water*      w = sim.GetWater();
    WaterVolume v = w->Volumes().front();
    v.waves.clear();
    w->Clear();
    w->Add(v);
    Step(sim, 2.0f);
    float h = 0.0f;
    w->Surface(0.0f, 30.0f, h);
    r.Near("the lab's sea with its waves taken off: flat", h, v.level, 1e-6f, "m");
}

}  // namespace

std::vector<kit::Scenario> WaveScenarios() {
    return {
        {"wave_shape", WaveShape},
        {"wave_ride", WaveRide},
        {"wave_whitecaps", WaveWhitecaps},
        {"wave_shoal", WaveShoal},
        {"wave_time", WaveTime},
        {"wave_offpath", WaveOffPath},
    };
}
