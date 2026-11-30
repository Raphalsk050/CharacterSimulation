// loco_tests perf [filter] - how long a simulation step takes all over the level.
// At every marker the player jogs 3 s, stands 1 s, then aims and fires 1.5 s with the rifle; the
// time of each step is split by part (camera, player, NPCs, cars, physics, the rest). Prints per
// marker the median, p99 and worst step and what the worst one spent its time on, then the ten
// worst steps overall.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;

namespace {

struct Sample {
    std::string marker;
    float       t = 0.0f;
    SimTimes    times;
    BodyState   state = BodyState::Locomotion;
    int         ragdolls = 0;  // characters whose body is physical
};

const char* Worst(const SimTimes& s) {
    const std::pair<const char*, float> parts[] = {{"camera", s.camera}, {"player", s.player}, {"npcs", s.npcs}, {"cars", s.cars}, {"physics", s.physics}, {"after", s.after}};
    const auto* best = &parts[0];
    for (const auto& p : parts) best = p.second > best->second ? &p : best;
    return best->first;
}

}  // namespace

int RunPerfSweep(int argc, char** argv) {
    const std::string filter = argc > 2 ? argv[2] : "";
    Simulation        sim;
    SimOptions        opt;
    std::string       err;
    if (!sim.Init(opt, &err)) {
        std::printf("## FAIL init: %s\n", err.c_str());
        return 1;
    }
    std::vector<Sample> all;
    std::printf("## %-22s %6s %6s %6s  %-8s | %5s %5s %5s %5s %5s %5s | npc max\n", "marker", "p50", "p99", "max", "worst in", "cam", "plyr", "npcs", "cars", "phys", "after");
    for (const auto& m : sim.GetLevel().markers) {
        if (!filter.empty() && m.name.find(filter) == std::string::npos) continue;
        sim.Reset();
        sim.TeleportPlayerTo(m.name);
        Run(sim, 0.5f, nullptr);
        PlayerControls eq;
        eq.equip = 2;
        sim.Step(eq, kDt);
        std::vector<Sample> here;
        Run(sim, 5.5f, [](float t) {
            PlayerControls c;
            if (t < 3.0f) c.move = {0.0f, 1.0f};
            if (t >= 4.0f) c.aim = true, c.fire = std::fmod(t, 0.3f) < 0.1f;
            return c;
        }, nullptr, [&](float t) {
            Sample s;
            s.marker = m.name;
            s.t      = t;
            s.times  = sim.Times();
            s.state  = sim.Player().State();
            for (auto& c : sim.Characters()) s.ragdolls += c->GetRagdoll().Simulated() ? 1 : 0;
            here.push_back(s);
        });
        std::vector<float> tot;
        for (const auto& s : here) tot.push_back(s.times.total);
        std::sort(tot.begin(), tot.end());
        const Sample& w = *std::max_element(here.begin(), here.end(), [](const Sample& a, const Sample& b) { return a.times.total < b.times.total; });
        std::printf("## %-22s %6.2f %6.2f %6.2f  %-8s | %5.2f %5.2f %5.2f %5.2f %5.2f %5.2f | %.2f (#%d) t=%.2f ragdolls=%d\n", m.name.c_str(), tot[tot.size() / 2],
                    tot[static_cast<size_t>(0.99f * (tot.size() - 1))], tot.back(), Worst(w.times), w.times.camera, w.times.player, w.times.npcs, w.times.cars, w.times.physics,
                    w.times.after, w.times.npcMax, w.times.npcSlowest, w.t, w.ragdolls);
        all.insert(all.end(), here.begin(), here.end());
    }
    // Bodies on the floor: every NPC knocked down (they get up), then every NPC dead. Physics time
    // per second after it, while the player jogs past.
    for (int dead = 0; dead < 2 && (filter.empty() || filter == "bodies"); ++dead) {
        sim.Reset();
        sim.TeleportPlayerTo("spawn");
        Run(sim, 0.5f, nullptr);
        for (size_t i = 1; i < sim.Characters().size(); ++i) {
            Character& c = *sim.Characters()[i];
            if (c.InVehicle() || (dead && c.tuning.immortal)) continue;  // the immortals cannot be killed
            if (dead) c.SetHealth(0.0f);
            c.ForceRagdoll(c.Forward() * -120.0f + kUp * 30.0f);
        }
        std::printf("## bodies %s:", dead ? "dead" : "knocked down");
        std::vector<float> sec;
        float              worst = 0.0f;
        Run(sim, 12.0f, [](float t) { return Move(std::fmod(t, 4.0f) < 2.0f ? 1.0f : -1.0f); }, nullptr, [&](float t) {
            sec.push_back(sim.Times().total);
            worst = std::max(worst, sim.Times().total);
            if (sec.size() == 60) {
                float sum = 0.0f;
                for (float v : sec) sum += v;
                int ragdolls = 0;
                for (auto& c : sim.Characters()) ragdolls += c->GetRagdoll().Simulated() ? 1 : 0;
                std::printf(" %.0fs %.2f/%.2f(%d)", t, sum / 60.0f, worst, ragdolls);
                sec.clear();
                worst = 0.0f;
            }
        });
        std::printf("   [mean/max ms (bodies simulated)]\n");
    }
    std::sort(all.begin(), all.end(), [](const Sample& a, const Sample& b) { return a.times.total > b.times.total; });
    std::printf("## worst steps overall\n");
    for (size_t i = 0; i < std::min<size_t>(10, all.size()); ++i) {
        const Sample& s = all[i];
        std::printf("##   %-22s t=%.2f %6.2f ms: cam %.2f player %.2f npcs %.2f (slowest #%d %.2f) cars %.2f physics %.2f after %.2f | %s ragdolls=%d\n", s.marker.c_str(), s.t,
                    s.times.total, s.times.camera, s.times.player, s.times.npcs, s.times.npcSlowest, s.times.npcMax, s.times.cars, s.times.physics, s.times.after,
                    ToString(s.state), s.ragdolls);
    }
    std::vector<float> tot;
    for (const auto& s : all) tot.push_back(s.times.total);
    std::sort(tot.begin(), tot.end());
    if (!tot.empty())
        std::printf("## all: %zu steps, p50 %.2f p99 %.2f p999 %.2f max %.2f ms\n", tot.size(), tot[tot.size() / 2], tot[static_cast<size_t>(0.99f * (tot.size() - 1))],
                    tot[static_cast<size_t>(0.999f * (tot.size() - 1))], tot.back());
    return 0;
}
