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
//   - wave_shoal: over the shelf the waves break down to what the depth holds (significant height
//     about 0.55 of the depth, as in surf zones), go at the speed a wave of their period has there,
//     and turn towards the beach; at the waterline they run up the sand and back about as high
//     as Stockdon's fit to beaches says; out at sea the full height.
//   - wave_time: the waves the physics feels and the ones drawn are of the same moment.
//   - wave_offpath: calm water is flat; dry ground; more waves than the shader takes; a gale's
//     folding crests; a light air; a day and more of time.
#include <algorithm>
#include <chrono>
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
        // The waves' mean frequency (m1 / m0), against Pierson-Moskowitz's: 1.296 wp.
        double m0 = 0.0, m1 = 0.0;
        for (const se::OceanWave& w : o.waves) {
            const double om = std::sqrt(kG * 2.0 * kPi / w.length);
            m0 += 0.5 * w.height * w.height, m1 += 0.5 * w.height * w.height * om;
        }
        std::snprintf(key, sizeof key, "wind %.0f m/s: the mean frequency (m1/m0) over Pierson-Moskowitz's (1.296 wp)", U);
        r.Near(key, static_cast<float>(m1 / m0) / (1.296f * 0.877f * kG / U), 1.0f, 0.1f);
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
    Water&               w = *sim.GetWater();
    const WaterVolume&   v = w.Volumes().front();
    const se::OceanWaves o = Swell(v, kG);  // (as drawn: every wave)
    r.True("the lab's sea is shaped by its floor", o.shore != nullptr);
    if (!o.shore) return;
    // Along the lab's middle from the sand out, over 60 s: the significant height (4 sd) and the
    // highest crest at each point, as the physics feels them; and how high up the sand the water gets.
    struct Spot {
        float  z, depth;
        double s = 0.0, s2 = 0.0;
        int    n = 0;
        float  top = -1e9f;
    };
    std::vector<Spot> spots;
    for (float z = -34.0f; z <= 40.0f; z += 0.5f) spots.push_back({z, v.level - v.floor.At(0.0f, z)});
    float runUp = -1e9f, wetLo = 1e9f, wetHi = -1e9f;
    Step(sim, 60.0f, [&](float) {
        float reach = 1e9f;  // the furthest up the beach (lowest z) the water is now
        for (Spot& s : spots) {
            float h = 0.0f;
            if (!w.Surface(0.0f, s.z, h)) continue;
            const double e = h - v.level;
            s.s += e, s.s2 += e * e, ++s.n, s.top = std::max(s.top, static_cast<float>(e));
            if (h > v.floor.At(0.0f, s.z) + 0.01f) reach = std::min(reach, s.z);
        }
        if (reach < 1e8f) runUp = std::max(runUp, v.floor.At(0.0f, reach) - v.level), wetLo = std::min(wetLo, reach), wetHi = std::max(wetHi, reach);
    });
    float worstCrest = -1e9f, lowSurf = 1e9f, highSurf = -1e9f, deep = 0.0f;
    for (const Spot& s : spots) {
        if (s.n == 0) continue;
        const double m  = s.s / s.n;
        const float  Hs = 4.0f * static_cast<float>(std::sqrt(std::max(s.s2 / s.n - m * m, 0.0)));
        const float  up = o.shore->At(o.shore->waves, {0.0f, s.z}).x;
        if (s.depth > 0.5f) worstCrest = std::max(worstCrest, (s.top - up) / s.depth);
        if (s.depth > 0.6f && s.depth < 1.6f) lowSurf = std::min(lowSurf, Hs / s.depth), highSurf = std::max(highSurf, Hs / s.depth);
        if (s.depth > 15.0f) deep = std::max(deep, s.top);
    }
    // (Measured in surf zones: 0.4 to 0.5 on a beach this steep, Raubenheimer et al. 1996; 0.59 on
    // flatter ones, Thornton and Guza 1982.)
    r.Min("in the surf (0.6 to 1.6 m deep): the least significant height over the depth", lowSurf, 0.33f);
    r.Max("... and the most", highSurf, 0.7f);
    r.Max("... the highest crest over the mean level, over the depth (H/d 0.78 at most: a crest at most about 0.8)", worstCrest, 0.8f);
    r.Min("out at sea (over 15 m deep): the highest crest", deep, 0.5f, "m");
    // Up the sand: Stockdon et al. (2006), R2% = 1.1 (0.35 b sqrt(H0 L0) + sqrt(H0 L0 (0.563 b^2 + 0.004)) / 2),
    // the beach's slope b at the waterline.
    const float H0 = 0.21f * 7.0f * 7.0f / kG, L0 = kG / (2.0f * kPi) * std::pow(2.0f * kPi * 7.0f / (0.877f * kG), 2.0f);
    const float b  = std::abs(v.floor.At(0.0f, -23.0f) - v.floor.At(0.0f, -27.0f)) / 4.0f;
    const float R2 = 1.1f * (0.35f * b * std::sqrt(H0 * L0) + 0.5f * std::sqrt(H0 * L0 * (0.563f * b * b + 0.004f)));
    r.Info("the beach's slope at the waterline", b);
    r.Info("Stockdon's run-up (2% of waves over it)", R2, "m");
    r.Near("the highest the water runs up the sand in a minute, over Stockdon's", runUp / R2, 1.0f, 0.5f);
    r.Min("the waterline comes and goes over the sand (its furthest up and down, m apart)", wetHi - wetLo, 3.0f, "m");
    // How fast the waves go over the shelf: the lag of the best likeness between two points 4 m
    // apart along the wind, against a wave of the peak's period there (linear dispersion).
    {
        const float Tp = 2.0f * kPi * 7.0f / (0.877f * kG);
        const glm::vec2 a{0.0f, -10.0f}, bb = a - glm::vec2(0.0f, 4.0f);
        const float     d = v.level - v.floor.At(0.0f, -12.0f);
        std::vector<float> ha, hb;
        const float dt = 0.02f;
        for (int k = 0; k < 6000; ++k) ha.push_back(o.Height(a, dt * k) - o.level), hb.push_back(o.Height(bb, dt * k) - o.level);
        int    best = 1;
        double bestC = -1e9;
        for (int lag = 1; lag < 200; ++lag) {
            double c = 0.0;
            for (size_t i = 0; i + lag < ha.size(); ++i) c += ha[i] * hb[i + static_cast<size_t>(lag)];
            if (c > bestC) bestC = c, best = lag;
        }
        const float om = 2.0f * kPi / Tp;
        float       k  = om * om / kG;
        for (int it = 0; it < 50; ++it) k = om * om / (kG * std::tanh(k * d));
        r.Near("over the shelf (1.1 m deep): the waves' speed over a real wave's of the peak's period there", 4.0f / (best * dt) / (om / k), 1.0f, 0.15f);
    }
    // They turn towards the beach (refraction): the waves' mean way, weighed by their energy, off the
    // beach's straight-on way (-z), out at sea and over the shelf.
    {
        auto offShore = [&](glm::vec2 p) {
            glm::vec2 m{0.0f};
            for (int i = 0; i < o.shore->waves; ++i) {
                const glm::vec4 e = o.shore->At(i, p);
                const float     a = o.waves[static_cast<size_t>(i)].height * e.y;
                if (glm::length(glm::vec2(e.z, e.w)) > 0.0f) m += a * a * glm::normalize(glm::vec2(e.z, e.w));
            }
            return std::acos(std::clamp(glm::dot(glm::normalize(m), glm::vec2(0.0f, -1.0f)), -1.0f, 1.0f)) * 57.29578f;
        };
        const float out = offShore({0.0f, 20.0f}), in = offShore({0.0f, -16.0f});
        r.Info("the waves' mean way off straight at the beach, out at sea", out, "deg");
        r.Max("... over the shelf, less (turned towards the beach)", in, 0.7f * out, "deg");
    }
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
    // More waves than the shader takes: the first 32 are the ones felt and drawn.
    se::OceanWaves many = se::OceanWaves::FromWind(7.0f, {1.0f, 0.0f}), first = many;
    for (int i = 0; i < 4; ++i) many.waves.push_back({{0.0f, 1.0f}, 9.0f + i, 0.3f, 0.5f * i});
    r.Near("36 waves: the surface as of the first 32", many.Height({3.0f, 4.0f}, 2.0f), first.Height({3.0f, 4.0f}, 2.0f), 1e-6f, "m");
    r.Near("... and as high at most", many.Reach(), first.Reach(), 1e-6f, "m");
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

// ---- wave_life: how alive the sea is, against a real one ----
// A real wind sea is a sum of thousands of waves of every length and of ways spread round the wind:
// no stretch of it looks like another a few wavelengths off, its crests are a wave or two long, its
// whitecaps are streaks along the crests. The reference here is such a sea, made of 1500 waves drawn
// from the same spectrum (Pierson-Moskowitz) and spread round the wind as measured (Mitsuyasu), each
// at a random phase: what the statistics of a real one come to.
struct RefSea {
    std::vector<glm::vec4> w;  // dir x, dir z, k, amp
    std::vector<glm::vec2> wp; // omega, phase
    float Height(glm::vec2 p, float t) const {
        float h = 0.0f;
        for (size_t i = 0; i < w.size(); ++i) h += w[i].w * std::sin(w[i].z * (w[i].x * p.x + w[i].y * p.y) - wp[i].x * t + wp[i].y);
        return h;
    }
};
RefSea MakeRefSea(float U, glm::vec2 way, uint32_t seed) {
    RefSea      s;
    const float wpk = 0.877f * kG / U, lo = 0.6f * wpk, hi = 5.0f * wpk;
    way             = glm::normalize(way);
    uint32_t r      = seed * 2654435761u + 1u;
    auto     rnd    = [&]() {
        r ^= r << 13, r ^= r >> 17, r ^= r << 5;
        return static_cast<float>(r & 0xFFFFFFu) / 16777216.0f;
    };
    const int n = 1500;
    for (int i = 0; i < n; ++i) {
        const float w0 = lo * std::pow(hi / lo, static_cast<float>(i) / n), w1 = lo * std::pow(hi / lo, static_cast<float>(i + 1) / n);
        const float om = w0 + (w1 - w0) * rnd();
        const float S  = 0.0081f * kG * kG / std::pow(om, 5.0f) * std::exp(-1.25f * std::pow(wpk / om, 4.0f));
        // A way off the wind's, drawn by rejection from cos^2s of half the angle, s 10 at the peak
        // and less either side (Mitsuyasu et al. 1975).
        const float sp  = std::max(10.0f * (om < wpk ? std::pow(om / wpk, 5.0f) : std::pow(om / wpk, -2.5f)), 0.6f);
        float       ang = 0.0f;
        for (int tries = 0; tries < 256; ++tries) {
            ang = (rnd() * 2.0f - 1.0f) * 3.14159265f;
            if (rnd() <= std::pow(std::cos(0.5f * ang), 2.0f * sp)) break;
        }
        const glm::vec2 d{std::cos(ang) * way.x - std::sin(ang) * way.y, std::sin(ang) * way.x + std::cos(ang) * way.y};
        s.w.push_back({d.x, d.y, om * om / kG, std::sqrt(2.0f * S * (w1 - w0))});
        s.wp.push_back({om, 6.2831853f * rnd()});
    }
    return s;
}

// The largest likeness (correlation) between the surface here and `lag` m off along `along`, over
// lags from `from` to `to`, sampled over several lines and moments.
float MostAlike(const std::function<float(glm::vec2, float)>& h, glm::vec2 along, float step, float from, float to) {
    along = glm::normalize(along);
    const glm::vec2 side{-along.y, along.x};
    const int       n = static_cast<int>(std::ceil((to + 40.0f * step) / step));
    std::vector<std::vector<float>> lines;
    for (int l = 0; l < 12; ++l) {
        std::vector<float> s(static_cast<size_t>(n));
        const glm::vec2 o = side * (37.0f * l) + along * (11.0f * l);
        for (int i = 0; i < n; ++i) s[static_cast<size_t>(i)] = h(o + along * (step * i), 3.1f * l);
        lines.push_back(std::move(s));
    }
    float most = 0.0f;
    for (int lag = static_cast<int>(from / step); lag <= static_cast<int>(to / step); ++lag) {
        double c = 0.0, a = 0.0, b = 0.0;
        for (const auto& s : lines)
            for (int i = 0; i + lag < n; ++i) c += s[static_cast<size_t>(i)] * s[static_cast<size_t>(i + lag)], a += s[static_cast<size_t>(i)] * s[static_cast<size_t>(i)], b += s[static_cast<size_t>(i + lag)] * s[static_cast<size_t>(i + lag)];
        most = std::max(most, static_cast<float>(std::abs(c) / std::sqrt(std::max(a * b, 1e-12))));
    }
    return most;
}
// The likeness at one lag.
float AlikeAt(const std::function<float(glm::vec2, float)>& h, glm::vec2 along, float lag) { return MostAlike(h, along, lag, lag, lag); }
// The same in time at a few points: the largest likeness over lags from `from` to `to` s.
float MostAlikeInTime(const std::function<float(glm::vec2, float)>& h, float dt, float from, float to) {
    const int n = static_cast<int>(std::ceil(3.0f * to / dt));
    float     most = 0.0f;
    std::vector<std::vector<float>> series;
    for (int p = 0; p < 4; ++p) {
        std::vector<float> s(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) s[static_cast<size_t>(i)] = h({23.0f * p, -17.0f * p}, dt * i);
        series.push_back(std::move(s));
    }
    for (int lag = static_cast<int>(from / dt); lag <= static_cast<int>(to / dt); ++lag) {
        double c = 0.0, a = 0.0, b = 0.0;
        for (const auto& s : series)
            for (int i = 0; i + lag < n; ++i) c += s[static_cast<size_t>(i)] * s[static_cast<size_t>(i + lag)], a += s[static_cast<size_t>(i)] * s[static_cast<size_t>(i)], b += s[static_cast<size_t>(i + lag)] * s[static_cast<size_t>(i + lag)];
        most = std::max(most, static_cast<float>(std::abs(c) / std::sqrt(std::max(a * b, 1e-12))));
    }
    return most;
}

// Whitecaps over a square: how many patches, and how drawn out they are (the long way over the short
// way of each patch, from its spread: 1 round).
void WhitecapPatches(const se::OceanWaves& o, glm::vec2 at, float size, float t, int cells, int& count, float& aspect) {
    std::vector<int> white(static_cast<size_t>(cells * cells), 0);
    for (int j = 0; j < cells; ++j)
        for (int i = 0; i < cells; ++i) {
            float f = 1.0f;
            o.Surface(at + size * glm::vec2((i + 0.5f) / cells, (j + 0.5f) / cells), t, nullptr, &f);
            white[static_cast<size_t>(j * cells + i)] = f < o.foamFold ? 1 : 0;
        }
    count = 0;
    double sum = 0.0;
    std::vector<int> stack;
    for (int s = 0; s < cells * cells; ++s) {
        if (white[static_cast<size_t>(s)] != 1) continue;
        double mx = 0, mz = 0, xx = 0, zz = 0, xz = 0;
        int    m = 0;
        stack.push_back(s), white[static_cast<size_t>(s)] = 2;
        while (!stack.empty()) {
            const int c = stack.back();
            stack.pop_back();
            const int i = c % cells, j = c / cells;
            mx += i, mz += j, xx += i * i, zz += j * j, xz += i * j, ++m;
            const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto& d : nb) {
                const int a = i + d[0], b = j + d[1];
                if (a < 0 || b < 0 || a >= cells || b >= cells || white[static_cast<size_t>(b * cells + a)] != 1) continue;
                white[static_cast<size_t>(b * cells + a)] = 2, stack.push_back(b * cells + a);
            }
        }
        if (m < 4) continue;
        mx /= m, mz /= m;
        const double cxx = xx / m - mx * mx + 1.0 / 12.0, czz = zz / m - mz * mz + 1.0 / 12.0, cxz = xz / m - mx * mz;
        const double tr = cxx + czz, det = cxx * czz - cxz * cxz, root = std::sqrt(std::max(tr * tr / 4.0 - det, 0.0));
        sum += std::sqrt((tr / 2.0 + root) / std::max(tr / 2.0 - root, 1e-6));
        ++count;
    }
    aspect = count > 0 ? static_cast<float>(sum / count) : 0.0f;
}

void WaveLife(Simulation& sim, Report& r) {
    const float          U   = 7.0f;
    const glm::vec2      way = {0.2f, -1.0f};
    const se::OceanWaves o   = se::OceanWaves::FromWind(U, way, 3);
    const RefSea         ref = MakeRefSea(U, way, 7);
    const float          Lp  = 2.0f * kPi * U * U / (0.877f * 0.877f * kG), Tp = 2.0f * kPi * U / (0.877f * kG);
    auto ours   = [&](glm::vec2 p, float t) { return o.Height(p, t) - o.level; };
    auto theirs = [&](glm::vec2 p, float t) { return ref.Height(p, t); };
    const glm::vec2 down = glm::normalize(way), across{-down.y, down.x};
    r.Info("wind 7 m/s: the peak wave's length", Lp, "m");
    r.Info("... its period", Tp, "s");
    r.Info("... waves summed", static_cast<float>(std::min<size_t>(o.waves.size(), se::OceanWaves::kMaxWaves)));
    // The same look again further on: a real sea is not like itself 2 to 8 peak lengths off.
    r.Info("down the wind, the most alike 2-8 peak lengths off: ours", MostAlike(ours, down, Lp / 16.0f, 2.0f * Lp, 8.0f * Lp));
    r.Info("... a real sea", MostAlike(theirs, down, Lp / 16.0f, 2.0f * Lp, 8.0f * Lp));
    r.Info("across the wind, 2-8 peak lengths off: ours", MostAlike(ours, across, Lp / 16.0f, 2.0f * Lp, 8.0f * Lp));
    r.Info("... a real sea", MostAlike(theirs, across, Lp / 16.0f, 2.0f * Lp, 8.0f * Lp));
    r.Info("in time, the most alike 3-60 periods later: ours", MostAlikeInTime(ours, Tp / 12.0f, 3.0f * Tp, 60.0f * Tp));
    r.Info("... a real sea", MostAlikeInTime(theirs, Tp / 12.0f, 3.0f * Tp, 60.0f * Tp));
    // How long the crests are: the likeness half a peak length along a crest (1: endless ridges).
    r.Info("along a crest, half a peak length off: ours", AlikeAt(ours, across, 0.5f * Lp));
    r.Info("... a real sea", AlikeAt(theirs, across, 0.5f * Lp));
    // Whitecaps: patches, and how drawn out.
    int   count = 0;
    float aspect = 0.0f;
    WhitecapPatches(o, {0.0f, 0.0f}, 4.0f * Lp, 7.0f, 240, count, aspect);
    r.Info("whitecaps over 4 x 4 peak lengths: patches", static_cast<float>(count));
    r.Info("... the long way over the short way, on average", aspect);
    // How steep the surface is (its mean square slope) against a clean sea's (Cox and Munk,
    // 0.003 + 5.12e-3 U, every ripple down to the smallest).
    {
        double s2 = 0.0;
        int    n  = 0;
        for (int j = 0; j < 60; ++j)
            for (int i = 0; i < 60; ++i) {
                glm::vec3 nrm;
                o.Surface({i * Lp / 23.0f, j * Lp / 19.0f}, 2.3f, &nrm, nullptr);
                s2 += (nrm.x * nrm.x + nrm.z * nrm.z) / std::max(nrm.y * nrm.y, 1e-4f), ++n;
            }
        r.Info("mean square slope of the shape: ours", static_cast<float>(s2 / n));
        r.Info("... a clean sea (Cox-Munk, all ripples)", 0.003f + 5.12e-3f * U);
    }
    // What floats feels only the highest waves (Water): how far that surface is off the drawn one.
    {
        const se::OceanWaves felt = o.Felt(kFeltWaves);
        double               d2   = 0.0;
        for (int i = 0; i < 400; ++i) {
            const glm::vec2 p{std::fmod(i * 7.31f, 90.0f), std::fmod(i * 3.17f, 90.0f)};
            const float     e = o.Height(p, 0.41f * i) - felt.Height(p, 0.41f * i);
            d2 += e * e;
        }
        r.Info("what floats feels: off the drawn surface (rms)", static_cast<float>(std::sqrt(d2 / 400.0)), "m");
    }
    // ---- The beach: the lab's sea over its floor ----
    if (!Load(sim, r)) return;
    const se::OceanWaves lab = Swell(sim.GetWater()->Volumes().front(), kG);
    if (lab.shore) r.Info("the shore worked out in", static_cast<float>(lab.shore->ms), "ms");
    // What floats feels and what it costs: the first m waves of the lab's sea (a height and the flow
    // under it, as Water asks for each point) against all of them, as drawn.
    for (int m : {8, 12, 16, 24, 32}) {
        const se::OceanWaves felt = lab.Felt(m);
        double               d2 = 0.0, sink = 0.0;
        const auto           t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 2000; ++i) {
            const glm::vec2 p{std::fmod(i * 7.31f, 80.0f) - 40.0f, std::fmod(i * 3.17f, 60.0f) - 20.0f};
            glm::vec2       rest;
            const float     h = felt.Height(p, 0.37f * i, &rest);
            sink += h + felt.Velocity(rest, 0.37f * i, 0.5f).y;
        }
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / 2000.0;
        for (int i = 0; i < 400; ++i) {
            const glm::vec2 p{std::fmod(i * 5.71f, 80.0f) - 40.0f, std::fmod(i * 2.93f, 50.0f) - 10.0f};
            const float     e = lab.Height(p, 0.53f * i) - felt.Height(p, 0.53f * i);
            d2 += e * e;
        }
        std::printf("##     felt: %2d waves  off the drawn surface %.3f m rms  a height and its flow %.1f us%s\n", m, std::sqrt(d2 / 400.0), us, sink == 1e30 ? "!" : "");
    }
    // Along the middle (x 0) from the sand out: the significant height (4 sd) at each depth, and how
    // high the water runs up the sand.
    struct Spot {
        float z, depth;
        double s = 0.0, s2 = 0.0;
        int    n = 0;
        float  top = -1e9f;
    };
    std::vector<Spot> spots;
    for (float z = -30.0f; z <= 20.0f; z += 2.0f) spots.push_back({z, lab.level - lab.floor.At(0.0f, z)});
    for (int k = 0; k < 600; ++k) {
        const float t = 0.25f * k;
        for (Spot& s : spots) {
            const float h = lab.Height({0.0f, s.z}, t) - lab.level;
            s.s += h, s.s2 += h * h, ++s.n, s.top = std::max(s.top, h);
        }
    }
    for (const Spot& s : spots) {
        const double m  = s.s / s.n;
        const float  Hs = 4.0f * static_cast<float>(std::sqrt(std::max(s.s2 / s.n - m * m, 0.0)));
        std::printf("##     z %6.1f  depth %5.2f m  Hs %.2f m  (Hs/depth %.2f)  highest %.2f m\n", s.z, s.depth, Hs, s.depth > 0.0f ? Hs / s.depth : 0.0f, s.top);
    }
    // How fast the waves go over the shelf (1.2 to 1.5 m deep): the lag of the best likeness between
    // two points 4 m apart along the wind, against the speed of a wave of the peak's period there.
    {
        const glm::vec2 a{0.0f, -10.0f}, b = a - 4.0f * glm::vec2(0.0f, 1.0f);
        const float     d = lab.level - lab.floor.At(0.0f, -12.0f);
        std::vector<float> ha, hb;
        const float dt = 0.02f;
        for (int k = 0; k < 6000; ++k) ha.push_back(lab.Height(a, dt * k) - lab.level), hb.push_back(lab.Height(b, dt * k) - lab.level);
        int    best = 0;
        double bestC = -1e9;
        for (int lag = 1; lag < 200; ++lag) {
            double c = 0.0;
            for (size_t i = 0; i + lag < ha.size(); ++i) c += ha[i] * hb[i + static_cast<size_t>(lag)];
            if (c > bestC) bestC = c, best = lag;
        }
        // The speed of a wave of period Tp over depth d: omega^2 = g k tanh(k d), solved for k.
        const float om = 2.0f * kPi / Tp;
        float       k  = om * om / kG;
        for (int it = 0; it < 50; ++it) k = om * om / (kG * std::tanh(k * d));
        r.Info("over the shelf: depth", d, "m");
        r.Info("... the waves' speed: ours", 4.0f / (best * dt), "m/s");
        r.Info("... a real wave of the peak's period there", om / k, "m/s");
        r.Info("... in deep water it would go", kG * Tp / (2.0f * kPi), "m/s");
    }
}

}  // namespace

std::vector<kit::Scenario> WaveScenarios() {
    return {
        {"wave_life", WaveLife},
        {"wave_shape", WaveShape},
        {"wave_ride", WaveRide},
        {"wave_whitecaps", WaveWhitecaps},
        {"wave_shoal", WaveShoal},
        {"wave_time", WaveTime},
        {"wave_offpath", WaveOffPath},
    };
}
