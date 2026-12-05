// How the water answers what goes into it and through it (physics/WaterRipples.h, fed by
// Simulation::UpdateRipples), measured event by event against what real water does
// (docs/agua_reacoes.md has the numbers and where they come from):
//   e2e   water_react   In the water lab, the sea made still. For each event (someone walking and
//                       running knee deep, someone dropping in from 1.5 m, a crate from 3 m, a car
//                       from 2 m, a pistol round) a table: the crater, the rings at 1, 2, 4 and 8 m
//                       (when they get there, how high), how fast they run out, how long the water
//                       stays moved, the white water, the share of the fall's energy that went into
//                       waves.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "TestKit.h"
#include "physics/WaterRipples.h"
#include "physics/WaterSpray.h"
#include "world/Props.h"

using namespace kit;
using namespace loco;

namespace {

constexpr float kRho = 1025.0f, kG = 9.81f;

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

void Calm(Simulation& sim) {
    Water*      w = sim.GetWater();
    WaterVolume v = w->Volumes().front();
    v.waves.clear();
    v.current = glm::vec2(0.0f);
    w->Clear();
    w->Add(v);
}

void Step(Simulation& sim, float seconds, const std::function<void(float)>& each = {}) { Run(sim, seconds, {}, nullptr, each); }

// The water round a point, tick by tick: the rings at a few distances, what is left of it all.
struct Watch {
    static constexpr int kRings = 4;
    const float          radii[kRings] = {1.0f, 2.0f, 4.0f, 8.0f};
    glm::vec2            at{0.0f};
    float                crater = 0.0f, heap = 0.0f;   // the lowest and highest at the middle (within 0.5 m), m
    float                first[kRings] = {-1, -1, -1, -1}, most[kRings] = {0, 0, 0, 0};
    float                steep = 0.0f;                 // the steepest ripple within 4 m
    float                foamPeak = 0.0f;              // m^2 of white within 4 m, at its most
    float                foamLast = -1.0f;             // s: the last time it was over 0.5 m^2
    float                movedLast = -1.0f;            // s: the last time a ripple within 8 m was over 3 mm
    float                energyPeak = 0.0f;            // J in the ripples within 10 m, at their most (twice their rise's)
    float                start = 0.0f;
    float                sprayHigh = 0.0f, sprayKg = 0.0f, sprayLast = -1.0f, thrown0 = 0.0f, thrown = 0.0f;
    int                  train = 0;                    // crests over 2 mm along a ray when the highest one is about 4 m out
    float                trainAt = 0.0f, trainBest = 0.0f;
    float                rippleMs = 0.0f, sprayMs = 0.0f;
    // The crests along the +x ray between 2 and 7 m out, every tenth of a second: how fast each one
    // runs against how fast real water runs a wave as long as the gap to its neighbour.
    std::vector<float>   crests;
    float                crestsAt = -1.0f, depth = 4.5f, ratioSum = 0.0f;
    int                  ratioN = 0, ticks = 0;
    // The water as it was just before (what floats about holds its own dents): taken off what is read.
    std::vector<float>   base;
    void Base(const WaterRipples& w) {
        base.resize(81 * 81);
        for (int j = 0; j < 81; ++j)
            for (int i = 0; i < 81; ++i) base[static_cast<size_t>(j * 81 + i)] = w.Height(at.x + 0.25f * static_cast<float>(i - 40), at.y + 0.25f * static_cast<float>(j - 40));
    }
    float H(const WaterRipples& w, float x, float z) const {
        const float h = w.Height(x, z);
        const int   i = static_cast<int>(std::lround((x - at.x) / 0.25f)) + 40, j = static_cast<int>(std::lround((z - at.y) / 0.25f)) + 40;
        if (base.empty() || i < 0 || j < 0 || i > 80 || j > 80) return h;
        return h - base[static_cast<size_t>(j * 81 + i)];
    }

    void Sample(const WaterRipples& w, const WaterSpray* sp, float t) {
        rippleMs = std::max(rippleMs, w.GetStats().ms);
        if (sp) {
            sprayMs = std::max(sprayMs, sp->GetStats().ms);
            const auto& st = sp->GetStats();
            sprayHigh = std::max(sprayHigh, st.highest), sprayKg = std::max(sprayKg, st.aloft);
            if (st.aloft > 0.05f) sprayLast = t - start;
            thrown = st.thrown - thrown0;
        }
        {
            // Along a ray to +x: the crests, and where the highest one is.
            int   crests = 0;
            float best = 0.0f, bestAt = 0.0f, prev2 = 0.0f, prev = 0.0f;
            for (float d = 0.5f; d <= 10.0f; d += 0.05f) {
                const float h = H(w, at.x + d, at.y);
                if (prev > prev2 && prev >= h && prev > 0.002f) ++crests;
                if (h > best) best = h, bestAt = d;
                prev2 = prev, prev = h;
            }
            if (std::abs(bestAt - 4.0f) < 0.5f && best > trainBest) trainBest = best, train = crests, trainAt = t - start;
        }
        if (ticks++ % 6 == 0) {
            std::vector<float> now;
            for (float d = 1.8f; d <= 7.2f; d += 0.05f) {
                const float a = H(w, at.x + d - 0.05f, at.y), b = H(w, at.x + d, at.y), c = H(w, at.x + d + 0.05f, at.y);
                if (b > a && b >= c && b > 0.0015f) {
                    const float den = a - 2.0f * b + c;
                    now.push_back(d + (den < 0.0f ? 0.5f * 0.05f * (a - c) / den : 0.0f));
                }
            }
            if (crestsAt >= 0.0f && now.size() >= 2) {
                const float dt = t - crestsAt;
                for (size_t k = 0; k < now.size(); ++k) {
                    const float x = now[k];
                    if (x < 2.0f || x > 7.0f) continue;
                    float from = -1.0f;
                    for (float p : crests)
                        if (x - p > 0.0f && x - p < 0.4f && (from < 0.0f || p > from)) from = p;
                    if (from < 0.0f) continue;
                    // (the gap to the crests either side: the wave's length there)
                    float gap = 0.0f;
                    int   gaps = 0;
                    if (k > 0) gap += x - now[k - 1], ++gaps;
                    if (k + 1 < now.size()) gap += now[k + 1] - x, ++gaps;
                    const float lambda = gap / static_cast<float>(gaps);
                    if (lambda < 0.6f || lambda > 6.0f) continue;
                    const float kk   = 6.2831853f / lambda;
                    const float real = std::sqrt(kG / kk * std::tanh(kk * depth));
                    ratioSum += (x - from) / dt / real, ++ratioN;
                }
            }
            crests = now, crestsAt = t;
        }
        {
            float e = 0.0f;
            for (float dz = -10.0f; dz <= 10.0f; dz += 0.25f)
                for (float dx = -10.0f; dx <= 10.0f; dx += 0.25f)
                    if (dx * dx + dz * dz <= 100.0f) {
                        const float h = H(w, at.x + dx, at.y + dz);
                        e += h * h;
                    }
            if (t - start > 1.0f) energyPeak = std::max(energyPeak, kRho * kG * e * 0.0625f);  // (once it runs: rise and motion, twice the rise)
        }
        for (float dz = -0.5f; dz <= 0.5f; dz += 0.25f)
            for (float dx = -0.5f; dx <= 0.5f; dx += 0.25f) {
                const float h = H(w, at.x + dx, at.y + dz);
                crater = std::min(crater, h), heap = std::max(heap, h);
            }
        // A ring is the mean round the circle (what bobs about on one side of it, a floating crate,
        // someone treading water, averages out).
        float moved = 0.0f;
        for (int k = 0; k < kRings; ++k) {
            float sum = 0.0f;
            for (int a = 0; a < 48; ++a) {
                const float ang = 6.2831853f * static_cast<float>(a) / 48.0f;
                sum += H(w, at.x + radii[k] * std::cos(ang), at.y + radii[k] * std::sin(ang));
            }
            const float m = std::abs(sum / 48.0f);
            most[k] = std::max(most[k], m);
            if (first[k] < 0.0f && m > 0.002f) first[k] = t - start;
            moved = std::max(moved, m);
        }
        float white = 0.0f;
        for (float dz = -4.0f; dz <= 4.0f; dz += 0.25f)
            for (float dx = -4.0f; dx <= 4.0f; dx += 0.25f) {
                if (dx * dx + dz * dz > 16.0f) continue;
                white += std::min(w.Foam(at.x + dx, at.y + dz), 1.0f) * 0.0625f;
                if (dx * dx + dz * dz < 16.0f) {
                    const glm::vec2 s = w.Slope(at.x + dx, at.y + dz);
                    steep = std::max(steep, glm::length(s));
                }
            }
        foamPeak = std::max(foamPeak, white);
        if (white > 0.5f) foamLast = t - start;
        if (moved > 0.003f) movedLast = t - start;
    }
    float Speed() const { return ratioN > 0 ? ratioSum / static_cast<float>(ratioN) : 0.0f; }
    float Share(float impactJ) const { return impactJ > 0.0f ? energyPeak / impactJ : 0.0f; }
    void Print(Report& r, const char* what, float impactJ) const {
        std::printf("##   %s\n", what);
        std::printf("##     middle: crater %.3f m, heap %.3f m | steepest within 4 m %.3f\n", -crater, heap, steep);
        for (int k = 0; k < kRings; ++k) std::printf("##     ring at %4.1f m: reaches at %6.2f s, highest %.4f m\n", radii[k], first[k], most[k]);
        const float speed = first[1] > 0.0f && first[2] > first[1] ? 2.0f / (first[2] - first[1]) : 0.0f;
        std::printf("##     front 2 m -> 4 m: %.2f m/s | moved (>3 mm within 8 m) for %.1f s\n", speed, movedLast);
        std::printf("##     white water: %.2f m^2 at most, over 0.5 m^2 for %.1f s\n", foamPeak, foamLast);
        std::printf("##     rings: %d crests along a ray when the highest is 4 m out (t %.1f s)\n", train, trainAt);
        std::printf("##     crests 2-7 m out run at %.2f x the speed real water runs a wave that long (%d looks)\n", Speed(), ratioN);
        std::printf("##     spray: up to %.2f m over the water, %.2f kg in the air at most, %.2f kg thrown, in the air for %.2f s\n", sprayHigh, sprayKg, thrown, sprayLast);
        std::printf("##     cost: ripples' step %.2f ms, spray's %.2f ms at most\n", rippleMs, sprayMs);
        std::printf("##     energy in ripples within 10 m: %.1f J at most%s", energyPeak, impactJ > 0.0f ? "" : "\n");
        if (impactJ > 0.0f) std::printf(" = %.2f%% of the %.0f J it came in with\n", 100.0f * energyPeak / impactJ, impactJ);
        (void)r;
    }
};

void React(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    Calm(sim);
    WaterRipples& w = *sim.Ripples();
    auto settle = [&](const glm::vec2& at) {
        sim.SetRippleFocus({at.x, 0.0f, at.y});
        w.Reset();
        if (sim.Spray()) sim.Spray()->Clear();
        Step(sim, 0.2f);
    };
    sim.SetRippleFocus({0.0f, 0.0f, 14.0f});
    Step(sim, 8.0f);  // (the lab's own things settle in the water)
    // ---- Walking and running knee deep, along the beach (the depth stays the same) ----
    static const char* kGait[] = {"walking", "jogging", "sprinting"};
    float              jogHigh = 0.0f, jogRate = 0.0f;
    for (int run = 0; run < 3; ++run) {
        const float z0 = -19.5f, x0 = -16.0f + 4.0f * static_cast<float>(run);
        sim.TeleportPlayer({x0, sim.GetLevel().fields[0].Height(x0, z0) + 0.05f, z0}, 1.5707963f);
        settle({x0 + 5.0f, z0});
        Step(sim, 1.5f);
        // Standing still first: nothing round the legs.
        float still = 0.0f;
        Step(sim, 2.0f);
        {
            const glm::vec3 p = sim.Player().Position();
            for (float dz = -1.0f; dz <= 1.0f; dz += 0.25f)
                for (float dx = -1.0f; dx <= 1.0f; dx += 0.25f) still = std::max(still, std::abs(w.Height(p.x + dx, p.z + dz)));
        }
        const float thrown0 = sim.Spray() ? sim.Spray()->GetStats().thrown : 0.0f;
        float vSum = 0.0f, depth = 0.0f, bow = 0.0f, lee = 0.0f, side1 = 0.0f, side2 = 0.0f, high = 0.0f, white = 0.0f;
        int   moving = 0;
        struct Mark { glm::vec2 p, side; float t; };
        std::vector<Mark> path;
        Run(sim, 4.0f, [&](float) {
            PlayerControls c = Move(1.0f);
            c.walk   = run == 0;
            c.sprint = run == 2;
            return c;
        }, nullptr, [&](float t) {
            const glm::vec3 p = sim.Player().Position();
            const glm::vec2 v{sim.Player().Velocity().x, sim.Player().Velocity().z};
            depth = std::max(depth, sim.WaterDepth(p));
            if (sim.Spray()) high = std::max(high, sim.Spray()->GetStats().highest);
            const float u = glm::length(v);
            if (t < 1.0f || u < 0.3f) return;
            vSum += u, ++moving;
            const glm::vec2 way = v / u, side{-way.y, way.x}, at{p.x, p.z};
            // The heap in front of the legs, the hollow behind them.
            for (float a = 0.2f; a <= 1.0f; a += 0.1f)
                for (float b = -0.3f; b <= 0.3f; b += 0.15f) {
                    const glm::vec2 q = at + way * a + side * b, q2 = at - way * a + side * b;
                    bow = std::max(bow, w.Height(q.x, q.y));
                    lee = std::min(lee, w.Height(q2.x, q2.y));
                }
            // The wake out to the sides of where it went, half a second to two and a half after.
            if (path.empty() || t - path.back().t > 0.2f) path.push_back({at, side, t});
            for (const Mark& m : path) {
                if (t - m.t < 0.5f || t - m.t > 2.5f) continue;
                for (float sgn : {-1.0f, 1.0f}) {
                    const glm::vec2 q1 = m.p + m.side * sgn, q2 = m.p + m.side * (2.0f * sgn);
                    side1 = std::max(side1, std::abs(w.Height(q1.x, q1.y)));
                    side2 = std::max(side2, std::abs(w.Height(q2.x, q2.y)));
                }
                white = std::max(white, w.Foam(m.p.x, m.p.y));
            }
        });
        const float u      = moving > 0 ? vSum / static_cast<float>(moving) : 0.0f;
        const float thrown = (sim.Spray() ? sim.Spray()->GetStats().thrown : 0.0f) - thrown0;
        std::printf("##   %s knee deep: %.2f m of water, %.2f m/s (v^2/2g %.3f m)\n", kGait[run], depth, u, u * u / (2.0f * kG));
        std::printf("##     standing still before: highest ripple within 1 m %.4f m\n", still);
        std::printf("##     heap in front of the legs %.3f m, hollow behind %.3f m\n", bow, -lee);
        std::printf("##     wake beside the path: %.4f m at 1 m, %.4f m at 2 m | foam on the path %.2f\n", side1, side2, white);
        std::printf("##     spray: up to %.2f m, %.2f kg thrown in 3 s (%.2f kg/s)\n", high, thrown, thrown / 3.0f);
        const std::string g = kGait[run];
        r.Max((g + ": standing still first, the highest ripple within 1 m").c_str(), still, 0.006f, "m");
        r.Min((g + ": the wake 1 m out beside the path").c_str(), side1, 0.005f, "m");
        r.Min((g + ": white water on the path").c_str(), white, 0.1f);
        if (run == 0) {
            // (Slow enough for the water to heap up in front of the legs by about v^2 / 2g.)
            r.Min("walking: the heap in front of the legs, against v^2/2g", bow / (u * u / (2.0f * kG)), 0.3f);
            r.Max("... no more than v^2/2g", bow / (u * u / (2.0f * kG)), 1.2f);
            r.Max("walking: spray no higher than the knee", high, 0.5f, "m");
            r.Max("... and little of it", thrown / 3.0f, 1.5f, "kg/s");
        } else if (run == 1) {
            r.Min("jogging: spray thrown up to the thigh or more", high, 0.4f, "m");
            r.Max("... no higher than the chest", high, 1.5f, "m");
            r.Min("... a litre a second and more", thrown / 3.0f, 1.0f, "kg/s");
            r.Max("... not a fire hose", thrown / 3.0f, 10.0f, "kg/s");
            jogHigh = high, jogRate = thrown / 3.0f;
        } else {
            r.Min("sprinting: spray higher than jogging", high, jogHigh, "m");
            r.Max("... no higher than 2 m", high, 2.0f, "m");
            r.Min("... and more of it", thrown / 3.0f, jogRate, "kg/s");
        }
    }
    // ---- Someone dropping in feet first from 1.5 m, over 4.5 m of water ----
    {
        const glm::vec2 at{-6.0f, 16.0f};
        sim.TeleportPlayer({at.x, 1.5f, at.y}, 0.0f);
        settle(at);
        Watch wt;
        wt.at = at, wt.start = 0.0f;
        wt.Base(w);
        float in = 0.0f;
        Step(sim, 12.0f, [&](float t) {
            wt.Sample(w, sim.Spray(), t);
            for (const SimEvent& e : sim.Events())
                if (e.type == SimEvent::Splash && e.character == 0) in = std::max(in, e.value);
        });
        char what[120];
        std::snprintf(what, sizeof what, "person, 75 kg, feet first from 1.5 m: in at %.1f m/s", in);
        const float J = 75.0f * kG * 1.5f;
        wt.Print(r, what, J);
        // A crown up to about the speed in (5.4 m/s: 1.5 m less the air's drag), its jet after;
        // rings of a few cm, a train of them, still there 8 s on; white water a few m^2.
        r.Min("person from 1.5 m: spray thrown", wt.thrown, 5.0f, "kg");
        r.Max("... not a wall of water", wt.thrown, 30.0f, "kg");
        r.Min("... up to", wt.sprayHigh, 0.6f, "m");
        r.Max("... no higher than it came from", wt.sprayHigh, 1.8f, "m");
        r.Min("... ring 1 m out", wt.most[0], 0.01f, "m");
        r.Max("... no taller than a bucket", wt.most[0], 0.08f, "m");
        r.Min("... ring 2 m out", wt.most[1], 0.008f, "m");
        r.Min("... ring 4 m out", wt.most[2], 0.003f, "m");
        r.Min("... a train of rings, not one", static_cast<float>(wt.train), 2.0f);
        r.Near("... crests run as fast as real water runs a wave that long", wt.Speed(), 1.0f, 0.2f);
        r.Min("... the water still moved 8 s on", wt.movedLast, 8.0f, "s");
        r.Min("... white water", wt.foamPeak, 1.5f, "m^2");
        r.Min("... for some seconds", wt.foamLast, 3.0f, "s");
        r.Min("... share of the fall's energy in the rings (once out)", wt.Share(J), 0.02f);
        r.Max("... no more than went in as waves", wt.Share(J), WaterRipples::kWaveShare * 1.5f);
        r.Max("... ripples' step", wt.rippleMs, 4.0f, "ms");
        r.Max("... spray's step", wt.sprayMs, 1.0f, "ms");
    }
    // (Out of the way, on the beach: no one treading water near what comes next.)
    {
        const glm::vec2 dry{-10.0f, -42.0f};
        sim.TeleportPlayer({dry.x, sim.GetLevel().fields[0].Height(dry.x, dry.y) + 0.05f, dry.y}, 0.0f);
    }
    // ---- A crate from 3 m ----
    {
        const glm::vec2 at{2.0f, 14.0f};
        settle(at);
        sim.AddProp(PropLibrary::Crate(), {{at.x, 3.3f, at.y}, kQuatIdentity});
        Watch wt;
        wt.at = at;
        wt.Base(w);
        Step(sim, 12.0f, [&](float t) { wt.Sample(w, sim.Spray(), t); });
        wt.Print(r, "crate, 9 kg, 0.5 m, from 3 m", PropLibrary::Crate().mass * kG * 3.0f);
        // Small and fast in (7.7 m/s): a narrow crown that goes high, a few kg of it, small rings.
        r.Min("crate from 3 m: spray up to", wt.sprayHigh, 1.0f, "m");
        r.Max("... no higher than it fell from", wt.sprayHigh, 3.0f, "m");
        r.Min("... spray thrown", wt.thrown, 0.5f, "kg");
        r.Max("... a few kg", wt.thrown, 6.0f, "kg");
        r.Min("... crater", -wt.crater, 0.03f, "m");
        r.Min("... ring 1 m out", wt.most[0], 0.005f, "m");
        r.Min("... ring 2 m out", wt.most[1], 0.003f, "m");
    }
    // ---- A car from 2 m, flat ----
    if (!sim.Cars().empty()) {
        const glm::vec2 at{8.0f, 16.0f};
        settle(at);
        const int body = sim.Cars()[0]->vehicle.Body();
        sim.Physics().SetPose(body, {{at.x, 2.6f, at.y}, kQuatIdentity});
        sim.Physics().SetVelocity(body, glm::vec3(0.0f), glm::vec3(0.0f));
        Watch wt;
        wt.at = at;
        wt.Base(w);
        Step(sim, 12.0f, [&](float t) { wt.Sample(w, sim.Spray(), t); });
        wt.Print(r, "car, 2 m drop, flat", sim.Physics().Mass(body) * kG * 2.0f);
        // A flat bottom slapping the water: sheets thrown out sideways faster than it came in, no jet;
        // a wave tens of cm high by it, still a few cm 8 m out; a field of white.
        r.Min("car flat from 2 m: spray up to", wt.sprayHigh, 1.5f, "m");
        r.Max("... no jet up out of a hole that wide", wt.sprayHigh, 5.0f, "m");
        r.Min("... spray thrown", wt.thrown, 30.0f, "kg");
        // (Rings at 4 and 8 m: 1 and 2 m out are under the car's own length.)
        r.Min("... ring 4 m out", wt.most[2], 0.02f, "m");
        r.Max("... less than the car is tall", wt.most[2], 0.6f, "m");
        r.Min("... ring 8 m out", wt.most[3], 0.008f, "m");
        r.Min("... white water", wt.foamPeak, 10.0f, "m^2");
    }
    // ---- A pistol round, steeply in ----
    {
        const glm::vec2 at{-10.0f, 20.0f};
        settle(at);
        BulletShot shot;
        shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
        shot.shooter = -1;
        shot.from    = {at.x, 6.0f, at.y - 4.0f};
        shot.dir     = glm::normalize(glm::vec3(0.0f, -6.0f, 4.0f));
        Watch wt;
        wt.at = at;
        wt.Base(w);
        sim.Fire(shot);
        Step(sim, 6.0f, [&](float t) { wt.Sample(w, sim.Spray(), t); });
        wt.Print(r, "pistol round", 0.0f);
        // A thin plume half a metre to a metre and a half up, a few hundred grams; a ring of mm.
        r.Min("pistol round: plume up to", wt.sprayHigh, 0.4f, "m");
        r.Max("... no higher than", wt.sprayHigh, 1.6f, "m");
        r.Min("... water thrown", wt.thrown, 0.1f, "kg");
        r.Max("... a few hundred grams", wt.thrown, 0.6f, "kg");
        r.Min("... a ring 1 m out", wt.most[0], 0.001f, "m");
        r.Max("... a small one", wt.most[0], 0.01f, "m");
    }
}

// What should not happen, and the edges: no water, something very light, something set down still,
// something falling on the beach, shallow water, a hundred things at once, a body gone limp, someone
// put somewhere else through the water, a Reset with spray in the air.
void ReactOff(Simulation& sim, Report& r) {
    {
        SimOptions  opt;
        std::string err;
        if (!sim.Init(opt, &err)) {
            r.True(("the test level loads: " + err).c_str(), false);
            return;
        }
        r.True("test level: no spray (no water)", sim.Spray() == nullptr);
        Step(sim, 0.3f);
    }
    if (!Load(sim, r)) return;
    Calm(sim);
    WaterRipples& w  = *sim.Ripples();
    WaterSpray&   sp = *sim.Spray();
    auto settle = [&](const glm::vec2& at) {
        sim.SetRippleFocus({at.x, 0.0f, at.y});
        w.Reset();
        sp.Clear();
        Step(sim, 0.2f);
    };
    sim.SetRippleFocus({0.0f, 0.0f, 14.0f});
    Step(sim, 8.0f);
    // ---- Something very light: a ball of 0.45 kg from 0.5 m ----
    {
        const glm::vec2 at{-2.0f, 18.0f};
        settle(at);
        Watch wt;
        wt.at = at;
        wt.Base(w);
        sim.AddProp(PropLibrary::Ball(), {{at.x, 0.62f, at.y}, kQuatIdentity});
        Step(sim, 5.0f, [&](float t) { wt.Sample(w, &sp, t); });
        r.Max("ball 0.45 kg from 0.5 m: spray thrown", wt.thrown, 0.2f, "kg");
        r.Max("... no higher than half a metre or so", wt.sprayHigh, 0.6f, "m");
        r.Max("... a small ring (1 m out)", wt.most[0], 0.006f, "m");
    }
    // ---- Set down still on the water: it settles, and so does the water ----
    {
        const glm::vec2 at{6.0f, 18.0f};
        settle(at);
        // (How much the water there moves before it, of what else floats about in the lab, as long
        // after the ripples were cleared as it will be looked at after.)
        float before = 0.0f;
        Step(sim, 15.0f);
        {
            Watch w0;
            w0.at = at;
            w0.Base(w);
            Step(sim, 2.0f, [&](float) {
                for (float dz = -3.0f; dz <= 3.0f; dz += 0.25f)
                    for (float dx = -3.0f; dx <= 3.0f; dx += 0.25f)
                        if (dx * dx + dz * dz >= 1.0f) before = std::max(before, std::abs(w0.H(w, at.x + dx, at.y + dz)));
            });
        }
        const int crate = sim.AddProp(PropLibrary::Crate(), {{at.x, 0.19f, at.y}, kQuatIdentity});
        int splashes = 0;
        Step(sim, 15.0f, [&](float) {
            for (const SimEvent& e : sim.Events())
                if (e.type == SimEvent::Splash) ++splashes;
        });
        Watch wt;
        wt.at = at;
        wt.Base(w);
        const float     thrown0 = sp.GetStats().thrown;
        const int       body    = sim.Props()[static_cast<size_t>(crate)].body;
        const glm::vec3 was     = sim.Physics().GetPose(body).pos;
        float           most = 0.0f, mostAt = 0.0f, heave = 0.0f, rock = 0.0f;
        Step(sim, 2.0f, [&](float) {
            // (Off the crate's own dent, which goes where it goes.)
            const glm::vec3 c = sim.Physics().GetPose(body).pos;
            heave = std::max(heave, std::abs(sim.Physics().LinearVelocity(body).y));
            rock  = std::max(rock, glm::length(sim.Physics().AngularVelocity(body)));
            for (float dz = -3.0f; dz <= 3.0f; dz += 0.25f)
                for (float dx = -3.0f; dx <= 3.0f; dx += 0.25f) {
                    const glm::vec2 q{at.x + dx, at.y + dz};
                    if (glm::length(q - glm::vec2(c.x, c.z)) < 1.0f || glm::length(q - glm::vec2(was.x, was.z)) < 1.0f) continue;
                    const float m = std::abs(wt.H(w, q.x, q.y));
                    if (m > most) most = m, mostAt = glm::length(q - glm::vec2(c.x, c.z));
                }
        });
        const glm::vec3 now = sim.Physics().GetPose(body).pos;
        // 15 s later again: what moves round it is what its settling sent out, coming back off the
        // shore, and less of it; nothing new from the crate at rest.
        Step(sim, 13.0f);
        Watch wl;
        wl.at = at;
        wl.Base(w);
        float later = 0.0f;
        Step(sim, 2.0f, [&](float) {
            const glm::vec3 c = sim.Physics().GetPose(body).pos;
            heave = std::max(heave, std::abs(sim.Physics().LinearVelocity(body).y));
            rock  = std::max(rock, glm::length(sim.Physics().AngularVelocity(body)));
            for (float dz = -3.0f; dz <= 3.0f; dz += 0.25f)
                for (float dx = -3.0f; dx <= 3.0f; dx += 0.25f) {
                    const glm::vec2 q{at.x + dx, at.y + dz};
                    if (glm::length(q - glm::vec2(c.x, c.z)) >= 1.0f) later = std::max(later, std::abs(wl.H(w, q.x, q.y)));
                }
        });
        r.Info("... the water there before it came (1-3 m round)", before, "m");
        r.Info("... the water moves most this far from it", mostAt, "m");
        r.Max("crate set down still: no splash", static_cast<float>(splashes), 0.0f);
        r.Max("... 15 s on, it lies still on the water", glm::length(glm::vec2(now.x - was.x, now.z - was.z)) / 2.0f, 0.05f, "m/s");
        r.Max("... no heave", heave, 0.005f, "m/s");
        r.Max("... no rocking", rock, 0.02f, "rad/s");
        r.Max("... the water round it moving, 15 s on", most, 0.004f, "m");
        r.Max("... and 30 s on, no more than at 15 s", later, most + 0.0005f, "m");
        r.Max("... and throws nothing up", sp.GetStats().thrown - thrown0, 0.0f, "kg");
    }
    // ---- Onto the beach: no water there, nothing of water ----
    {
        const glm::vec2 at{-10.0f, -42.0f};
        settle({at.x, -30.0f});
        const float ground = sim.GetLevel().fields[0].Height(at.x, at.y);
        sim.AddProp(PropLibrary::Crate(), {{at.x, ground + 3.3f, at.y}, kQuatIdentity});
        int   splashes = 0;
        float most     = 0.0f;
        Step(sim, 3.0f, [&](float) {
            for (const SimEvent& e : sim.Events())
                if (e.type == SimEvent::Splash) ++splashes;
            for (float dz = -3.0f; dz <= 3.0f; dz += 0.5f)
                for (float dx = -3.0f; dx <= 3.0f; dx += 0.5f) most = std::max(most, std::abs(w.Height(at.x + dx, at.y + dz)) + w.Foam(at.x + dx, at.y + dz));
        });
        r.Max("crate onto dry sand: no splash", static_cast<float>(splashes), 0.0f);
        r.Max("... no spray", sp.GetStats().thrown, 0.0f, "kg");
        r.Near("... no ripple or foam on the sand", most, 0.0f, 0.0f);
    }
    // ---- Shallow water: rings slow to sqrt(g d) ----
    {
        // Along the beach (x) the depth stays the same: 0.3 m.
        const glm::vec2 at{12.0f, -21.7f};
        settle(at);
        const float d = 0.0f - sim.GetLevel().fields[0].Height(at.x, at.y);
        // (The splash itself, as a 9 kg crate from 2 m makes it: the wave's speed is the water's.)
        w.Impact({at.x, 0.0f, at.y}, 0.28f, 180.0f);
        // The water 1.5 m and 3.5 m out either way along the beach, tick by tick; the ring is there
        // once it is a third as high as it gets.
        auto at2 = [&](float x) { return 0.5f * (w.Height(at.x + x, at.y) + w.Height(at.x - x, at.y)); };
        const float        b1 = at2(1.5f), b3 = at2(3.5f);
        std::vector<float> s1, s3;
        Step(sim, 4.0f, [&](float) { s1.push_back(std::abs(at2(1.5f) - b1)), s3.push_back(std::abs(at2(3.5f) - b3)); });
        auto arrives = [](const std::vector<float>& s) {
            const float top = s.empty() ? 0.0f : *std::max_element(s.begin(), s.end());
            for (size_t i = 0; i < s.size(); ++i)
                if (top > 0.001f && s[i] >= 0.33f * top) return static_cast<float>(i) * kDt;
            return -1.0f;
        };
        const float t1 = arrives(s1), t3 = arrives(s3);
        const float speed = t1 >= 0.0f && t3 > t1 ? 2.0f / (t3 - t1) : 0.0f;
        r.Info("shallow: water at the drop", d, "m");
        r.Info("shallow: the ring 1.5 m out", s1.empty() ? 0.0f : *std::max_element(s1.begin(), s1.end()), "m");
        r.Info("shallow: ... 3.5 m out", s3.empty() ? 0.0f : *std::max_element(s3.begin(), s3.end()), "m");
        r.Info("shallow: there at 1.5 m", t1, "s");
        r.Info("shallow: there at 3.5 m", t3, "s");
        r.Near("shallow: the ring's front runs at sqrt(g d) (1.5 m to 3.5 m out)", speed, std::sqrt(kG * d), 0.4f * std::sqrt(kG * d), "m/s");
    }
    // ---- Put somewhere else while in the water: no burst of spray, no wave ----
    {
        // (First a step off a low ledge, 30 cm: in at 2.4 m/s, a small splash, not a big one.)
        const glm::vec2 from{-6.0f, 16.0f}, to{2.0f, 18.0f};
        settle(from);
        sim.TeleportPlayer({from.x, 0.3f, from.y}, 0.0f);
        float high = 0.0f, highAt = 0.0f, in = 0.0f, inAt = -1.0f, atSplash = 0.0f;
        Step(sim, 3.0f, [&](float t) {
            if (sp.GetStats().highest > high) high = sp.GetStats().highest, highAt = t;
            for (const SimEvent& e : sim.Events())
                if (e.type == SimEvent::Splash && e.character == 0 && inAt < 0.0f) in = e.value, inAt = t, atSplash = sp.GetStats().thrown;
        });
        r.Info("a 30 cm drop: in at", in, "m/s");
        r.Info("... thrown by the splash itself", atSplash, "kg");
        r.Info("... the highest drop, when", highAt - inAt, "s after");
        r.Max("a 30 cm drop: spray thrown", sp.GetStats().thrown, 8.0f, "kg");
        r.Max("... no higher than the knee", high, 0.6f, "m");
        settle(to);
        Step(sim, 0.5f);
        const float thrown0 = sp.GetStats().thrown;
        sim.TeleportPlayer({to.x, sim.Player().Position().y, to.y}, 0.0f);
        float most = 0.0f;
        Step(sim, 0.4f, [&](float) {
            for (float dz = -1.0f; dz <= 1.0f; dz += 0.25f)
                for (float dx = -1.0f; dx <= 1.0f; dx += 0.25f) most = std::max(most, std::abs(w.Height(to.x + dx, to.y + dz)));
        });
        r.Max("teleported in the water: no burst of spray", sp.GetStats().thrown - thrown0, 0.2f, "kg");
        r.Max("... no wave where it came to", most, 0.04f, "m");
    }
    // ---- A body gone limp, from 2 m: it splashes through its bones, once ----
    {
        const glm::vec2 at{-6.0f, 16.0f};
        settle(at);
        sim.TeleportPlayer({at.x, 2.6f, at.y}, 0.0f);
        Step(sim, 0.05f);  // (the bones come along with it before it goes limp)
        Watch wt;
        wt.at = at;
        wt.Base(w);
        int   splashes = 0, others = 0;
        bool  limp     = false;
        float in = 0.0f, kg = 0.0f;
        Run(sim, 5.0f, [](float t) {
            PlayerControls c;
            c.ragdoll = t < 0.05f;
            return c;
        }, nullptr, [&](float t) {
            wt.Sample(w, &sp, t);
            limp = limp || sim.Player().State() == BodyState::Ragdoll || sim.Player().State() == BodyState::Dead;
            for (const SimEvent& e : sim.Events()) {
                if (e.type != SimEvent::Splash) continue;
                if (e.character == 0) ++splashes, in = std::max(in, e.value), kg += e.b.y;
                else ++others;
            }
        });
        r.Info("limp body: splash speed", in, "m/s");
        r.Info("limp body: mass that splashed", kg, "kg");
        r.Info("limp body: other splashes", static_cast<float>(others));
        r.True("limp body from 2 m: it went limp", limp);
        r.Min("... splashes", static_cast<float>(splashes), 1.0f);
        r.Max("... once (its bones are one body)", static_cast<float>(splashes), 2.0f);
        r.Min("... throws water up", wt.thrown, 1.0f, "kg");
        r.Min("... rings at 2 m", wt.most[1], 0.005f, "m");
    }
    // ---- A hundred crates at once ----
    {
        settle({0.0f, 14.0f});
        for (int i = 0; i < 100; ++i) sim.AddProp(PropLibrary::Crate(), {{-12.0f + 2.4f * static_cast<float>(i % 10), 2.4f, 4.0f + 2.4f * static_cast<float>(i / 10)}, kQuatIdentity});
        float worst = 0.0f, ripple = 0.0f, high = 0.0f;
        int   most  = 0;
        bool  finite = true;
        Step(sim, 4.0f, [&](float) {
            worst  = std::max(worst, sp.GetStats().ms);
            ripple = std::max(ripple, w.GetStats().ms);
            most   = std::max(most, sp.GetStats().count);
            high   = std::max(high, sp.GetStats().highest);
            for (const WaterSpray::Drop& d : sp.Drops()) finite = finite && std::isfinite(d.pos.x + d.pos.y + d.pos.z);
            finite = finite && std::isfinite(w.GetStats().energy);
        });
        r.True("100 crates: spray and ripples stay finite", finite);
        r.Max("... spray particles within the cap", static_cast<float>(most), static_cast<float>(WaterSpray::Settings{}.most));
        r.Max("... spray's worst step", worst, 1.5f, "ms");
        r.Max("... ripples' worst step", ripple, 4.0f, "ms");
        r.Max("... no spray higher than a crate from 2 m throws it", high, 2.5f, "m");
    }
    // ---- Reset with spray in the air: none left. (Last: sim.Reset() makes new ripples and spray,
    // and `w` and `sp` are gone with the old ones.) ----
    {
        settle({2.0f, 14.0f});
        sim.AddProp(PropLibrary::Crate(), {{2.0f, 3.3f, 14.0f}, kQuatIdentity});
        float aloft = 0.0f;
        Step(sim, 1.0f, [&](float) { aloft = std::max(aloft, sp.GetStats().aloft); });
        sim.Reset();
        Calm(sim);
        r.Min("Reset: there was spray in the air", aloft, 0.1f, "kg");
        r.True("... none after it", sim.Spray() && sim.Spray()->Drops().empty() && sim.Spray()->GetStats().thrown == 0.0f);
    }
}

}  // namespace

std::vector<kit::Scenario> SplashScenarios() {
    return {
        {"water_react", React},
        {"water_react_off", ReactOff},
    };
}
