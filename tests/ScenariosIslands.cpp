// The archipelago (world/Islands.h, LOCO_LEVEL=islands), checked without drawing:
//   - islands_level: the map is made with what it should have (islands, bridges, boats, plants,
//     its markers), no town: the big island is forest; the physics' ground is the drawn ground to
//     the centimetre; one stands at the start, in the forest, on a beach, a bridge; a car runs the long bridge; the ground under what moves is
//     made and let go as it moves, never too much of it at once; the other levels have none.
//   - islands_cache: the map kept on disk reads back as it was made; made twice from the same
//     seed it is the same; a damaged file is made anew, not read.
//   - islands_offpath: what is not meant to happen: into deep water, off the map's edge, a map of
//     the smallest size, one with no plants, the ground asked for nowhere.
// And `loco_tests islands_perf` runs the game itself on the archipelago (cold, then warm) and
// prints its frame times, memory and load times (GameLayer::IslandsPerf).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "TestKit.h"
#include "physics/PhysicsWorld.h"
#include "world/Islands.h"

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <psapi.h>
#undef near
#undef far
#endif

using namespace kit;
using namespace loco;

namespace {

float Hash01(int i) {
    uint32_t x = static_cast<uint32_t>(i) * 0x9e3779b9U + 0x7f4a7c15U;
    x ^= x >> 16, x *= 0x7feb352dU, x ^= x >> 15, x *= 0x846ca68bU, x ^= x >> 16;
    return static_cast<float>(x & 0xffffffU) / 16777216.0f;
}

uint64_t Checksum(const IslandMap& m) {
    uint64_t h = 1469598103934665603ULL;
    auto     mix = [&](const void* p, size_t n) {
        const auto* b = static_cast<const unsigned char*>(p);
        for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ULL;
    };
    mix(m.heights.data(), m.heights.size() * sizeof(float));
    mix(m.plants.data(), m.plants.size() * sizeof(PlantInstance));
    return h;
}

// What this process has committed of its own, in MB (0 where unknown).
float PrivateMB() {
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS_EX pmc{};
    pmc.cb = sizeof pmc;
    if (K32GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&pmc), sizeof pmc)) return static_cast<float>(pmc.PrivateUsage) / 1048576.0f;
#endif
    return 0.0f;
}

bool Load(Simulation& sim, Report& r) {
    SimOptions  opt;
    std::string err;
    opt.level = "islands";
    if (!sim.Init(opt, &err)) {
        r.True(("the archipelago loads: " + err).c_str(), false);
        return false;
    }
    return sim.GetLevel().islands != nullptr;
}

// Away from everything a box stands on: open ground or sea floor only.
bool Open(const IslandMap& m, const glm::vec2& p) {
    if (glm::length(p - m.mainCentre) < 700.0f || glm::length(p - m.cove) < 250.0f || glm::length(p - m.lighthouse) < 80.0f) return false;
    if (m.RoadDistance(p.x, p.y) < 20.0f) return false;
    for (const IslandBridge& b : m.bridges) {
        const glm::vec2 a{b.a.x, b.a.z}, c{b.b.x, b.b.z}, ab = c - a;
        const float     t = std::clamp(glm::dot(p - a, ab) / std::max(glm::dot(ab, ab), 1e-3f), 0.0f, 1.0f);
        if (glm::length(p - (a + ab * t)) < 40.0f) return false;
    }
    return true;
}

void IslandsLevel(Simulation&, Report& r) {
    const auto  t0     = std::chrono::steady_clock::now();
    const float before = PrivateMB();
    Simulation  sim;
    if (!Load(sim, r)) return;
    const float loadS = std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count();
    r.Info("memory the loaded map takes (simulation side: map, level, physics)", PrivateMB() - before, "MB");
    const Level&     L = sim.GetLevel();
    const IslandMap& m = *L.islands;
    r.Info("load (simulation, map from the cache if kept)", loadS, "s");
    r.Info("map made from the cache", m.timing.fromCache ? 1.0f : 0.0f);
    r.Min("the map's side", 2.0f * m.half, 7900.0f, "m");
    for (const char* name : {"spawn", "ilhas_mata", "ilhas_enseada", "ilhas_praia", "ilhas_ponte", "ilhas_farol"}) r.True((std::string("marker ") + name).c_str(), L.FindMarker(name) != nullptr);
    int keys = 0, islets = 0;
    for (const IslandInfo& i : m.islands) keys += i.kind == IslandKind::Key, islets += i.kind == IslandKind::Mangrove || i.kind == IslandKind::Sandbar || i.kind == IslandKind::Hammock;
    r.Min("keys in the chain", static_cast<float>(keys), 6.0f);
    r.Min("islets and sandbars in the bay", static_cast<float>(islets), 25.0f);
    float longest = 0.0f;
    int   highway = 0;
    for (const IslandBridge& b : m.bridges) highway += !b.old, longest = std::max(longest, glm::length(b.b - b.a));
    r.Min("highway bridges", static_cast<float>(highway), 4.0f);
    r.Min("the longest bridge", longest, 400.0f, "m");
    r.Min("boats", static_cast<float>(m.boats.size()), 8.0f);
    r.Min("plants", static_cast<float>(m.plants.size()), 20000.0f);
    int kinds[static_cast<int>(PlantKind::Count)] = {};
    for (const PlantInstance& p : m.plants) ++kinds[static_cast<int>(p.kind)];
    r.Min("palms", static_cast<float>(kinds[0]), 1500.0f);
    r.Min("mangroves", static_cast<float>(kinds[1]), 1500.0f);
    r.Min("boxes (bridges, the power line, the lighthouse)", static_cast<float>(L.boxes.size()), 3000.0f);
    // No town: nothing built on the big island away from its roads; trees all over it instead.
    {
        int built = 0;
        for (const LevelBox& b : L.boxes) {
            IslandKind  kind = IslandKind::Key;
            const float in   = m.LandMetres(b.center.x, b.center.z, &kind);
            if (kind == IslandKind::Main && in > 20.0f && m.RoadDistance(b.center.x, b.center.z) > 25.0f) ++built;
        }
        r.Near("boxes on the big island away from its roads (no town)", static_cast<float>(built), 0.0f, 0.0f);
        const auto* mk    = L.FindMarker("ilhas_mata");
        int         trees = 0;
        for (const PlantInstance& p : m.plants) {
            if (mk && p.kind != PlantKind::Mangrove && glm::length(glm::vec2(p.pos.x - mk->pos.x, p.pos.z - mk->pos.z)) < 150.0f) ++trees;
        }
        r.Min("the forest: trees and bushes within 150 m of its marker", static_cast<float>(trees), 250.0f);
    }
    float longBox = 0.0f;
    for (const LevelBox& b : L.boxes) {
        if (b.collide) longBox = std::max(longBox, 2.0f * std::max(b.half.x, b.half.z));
    }
    r.Max("the longest solid box (rays keep their footing)", longBox, 48.0f, "m");
    // The water: shallow in the bay, deep past the reef, the channel dredged.
    {
        int   bay = 0, bayShallow = 0;
        float edge = 0.0f;
        for (int i = 0; i < 400; ++i) {
            const glm::vec2 p{std::fmod(i * 97.13f, 1.6f) - 0.8f, std::fmod(i * 61.71f, 1.6f) - 0.8f};
            const glm::vec2 q = p * m.half;
            if (m.Coarse(m.sideField, q.x, q.y) < -400.0f && m.LandMetres(q.x, q.y) < -150.0f) {
                ++bay;
                bayShallow += m.Height(q.x, q.y) > -5.0f && m.Height(q.x, q.y) < -0.5f;
            }
        }
        edge = m.Height(0.95f * m.half, 0.95f * m.half);
        r.Min("open bay that is 0.5 to 5 m deep (share)", bay ? static_cast<float>(bayShallow) / static_cast<float>(bay) : 0.0f, 0.85f);
        r.Max("the sea floor at the map's corner", edge, -25.0f, "m");
        const glm::vec2 c = 0.5f * (m.channel[1] + m.channel[2]);
        r.Max("the channel's floor", m.Height(c.x, c.y), -4.5f, "m");
    }
    // The physics' ground is the drawn ground.
    {
        float worst = 0.0f;
        int   n     = 0;
        for (int i = 0; i < 300 && n < 120; ++i) {
            const glm::vec2 q{(Hash01(i * 3) - 0.5f) * 1.7f * m.half, (Hash01(i * 3 + 1) - 0.5f) * 1.7f * m.half};
            if (!Open(m, q)) continue;
            sim.KeepGround({glm::vec3(q.x, 0.0f, q.y)});
            RayHit hit;
            if (!sim.Physics().Raycast({q.x, 60.0f, q.y}, {q.x, -60.0f, q.y}, hit, Layer::Static)) continue;
            worst = std::max(worst, std::abs(hit.point.y - m.Height(q.x, q.y)));
            ++n;
        }
        r.Min("ground points compared with the physics", static_cast<float>(n), 60.0f);
        r.Max("the physics' ground against the drawn one, worst", worst, 0.02f, "m");
    }
    // Standing: at the start, in the forest, on the cove's beach, on a beach, on the bridge.
    auto stands = [&](const char* marker, float tol) {
        const auto* mk = L.FindMarker(marker);
        if (!mk) return;
        sim.Reset();
        sim.TeleportPlayerTo(marker);
        Run(sim, 2.5f, {});
        const glm::vec3 p = sim.Player().Position();
        r.Near((std::string("stands at ") + marker + " (height)").c_str(), p.y, mk->pos.y - 0.1f, tol, "m");
        r.Max((std::string("stays at ") + marker + " (drift)").c_str(), glm::length(glm::vec2(p.x - mk->pos.x, p.z - mk->pos.z)), 0.3f, "m");
    };
    stands("spawn", 0.15f);
    stands("ilhas_mata", 0.2f);
    stands("ilhas_enseada", 0.2f);
    stands("ilhas_praia", 0.2f);
    stands("ilhas_ponte", 0.2f);
    stands("ilhas_farol", 0.25f);
    // A car along the long bridge, flat out: it stays on the deck, the ground keeps up.
    {
        sim.Reset();
        const auto* mk = L.FindMarker("ilhas_ponte");
        Car*        car = mk ? sim.PutPlayerInCar("sports", mk->pos, mk->yaw) : nullptr;
        r.True("a car is put on the bridge", car != nullptr);
        if (car) {
            float low = 100.0f, fast = 0.0f, worstStep = 0.0f;
            int   most = 0;
            for (int i = 0; i < static_cast<int>(10.0f / kDt); ++i) {
                PlayerControls c;
                c.throttle   = sim.PlayerCar() && sim.Player().VehiclePhase() == CarPhase::Seated ? 1.0f : 0.0f;
                const auto a = std::chrono::steady_clock::now();
                sim.Step(c, kDt);
                worstStep = std::max(worstStep, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - a).count());
                if (i > 60) low = std::min(low, car->vehicle.Origin().pos.y);
                fast = std::max(fast, car->vehicle.Telemetry().speed);
                most = std::max(most, sim.Ground().Tiles());
            }
            r.Min("the car's lowest on the bridge (deck 4.6 m)", low, 3.5f, "m");
            r.Min("its top speed", fast, 20.0f, "m/s");
            r.Max("ground tiles in the physics at once", static_cast<float>(most), 60.0f);
            r.Max("the ground's worst making", sim.Ground().WorstMs(), 4.0f, "ms");
            r.Info("the worst step meanwhile", worstStep, "ms");
        }
    }
    // Moved a kilometre at a time: the ground is made where one is and let go of behind.
    {
        sim.Reset();
        const int before = sim.Ground().Made();
        int       most   = 0;
        for (int i = 0; i < 8; ++i) {
            const glm::vec2 q = glm::mix(m.spine.front(), m.spine.back(), static_cast<float>(i) / 7.0f);
            sim.TeleportPlayer({q.x, m.Height(q.x, q.y) + 0.1f, q.y}, 0.0f);
            Run(sim, 0.2f, {});
            most = std::max(most, sim.Ground().Tiles());
        }
        r.Min("tiles made on the way", static_cast<float>(sim.Ground().Made() - before), 20.0f);
        r.Max("tiles at once on the way", static_cast<float>(most), 50.0f);
    }
    // A step, standing at the start.
    {
        sim.Reset();
        Run(sim, 1.0f, {});
        const auto a = std::chrono::steady_clock::now();
        for (int i = 0; i < 120; ++i) sim.Step(PlayerControls{}, kDt);
        r.Max("simulation step", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - a).count() / 120.0f, 4.0f, "ms");
    }
    // The other levels are as they were.
    r.True("the test level has no height map", BuildAnimationTestLevel().islands == nullptr);
    r.True("the city has no height map", BuildCityLevel().islands == nullptr);
}

void IslandsCache(Simulation&, Report& r) {
    IslandParams p;
    p.sizeKm  = 3.0f;
    p.seed    = 4242;
    p.density = 0.6f;
    p.remakeCache = true;
    auto cold = IslandMap::Make(p);
    r.True("made anew when asked", !cold->timing.fromCache);
    p.remakeCache = false;
    auto warm = IslandMap::Make(p);
    r.True("read back from the cache", warm->timing.fromCache);
    r.True("what is read is what was made", Checksum(*cold) == Checksum(*warm) && cold->cellStart == warm->cellStart);
    r.Info("cold: heights", static_cast<float>(cold->timing.heights), "s");
    r.Info("cold: plants", static_cast<float>(cold->timing.plants), "s");
    r.Info("warm: cache read", static_cast<float>(warm->timing.cacheRead), "s");
    p.useCache = false;
    auto again = IslandMap::Make(p);
    r.True("the same seed makes the same map", Checksum(*again) == Checksum(*cold));
    // A damaged file: cut short. It is made anew.
    const std::string path = "cache/islands_" + p.Key() + ".bin";
    {
        std::error_code ec;
        const auto      size = std::filesystem::file_size(path, ec);
        r.True("the cache file is there", !ec && size > 1000);
        if (!ec) std::filesystem::resize_file(path, size / 3, ec);
    }
    p.useCache = true;
    auto cut   = IslandMap::Make(p);
    r.True("a damaged cache is made anew, not read", Checksum(*cut) == Checksum(*cold));
    std::error_code ec;
    std::filesystem::remove(path, ec);  // (a map of this test's own, not the game's)
}

void IslandsOffPath(Simulation&, Report& r) {
    Simulation sim;
    if (!Load(sim, r)) return;
    const IslandMap& m = *sim.GetLevel().islands;
    // Into deep water: down to the floor, nothing breaks.
    {
        const glm::vec2 q{0.9f * m.half, 0.9f * m.half};
        sim.TeleportPlayer({q.x, 1.0f, q.y}, 0.0f);
        Run(sim, 4.0f, {});
        const glm::vec3 p = sim.Player().Position();
        r.True("in deep water: the position stays a number", std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        r.Min("in deep water: not through the floor", p.y, m.Height(q.x, q.y) - 1.5f, "m");
    }
    // Off the map's edge: no ground there at all.
    {
        sim.TeleportPlayer({m.half + 300.0f, 2.0f, 0.0f}, 0.0f);
        Run(sim, 2.0f, {});
        const glm::vec3 p = sim.Player().Position();
        r.True("off the map: the position stays a number", std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
        sim.Reset();
        Run(sim, 2.0f, {});
        const auto* mk = sim.GetLevel().FindMarker("spawn");
        r.Near("back at the start after it", sim.Player().Position().y, mk ? mk->pos.y - 0.1f : 0.0f, 0.2f, "m");
    }
    // The ground asked for nowhere: all of it let go.
    {
        IslandGround g;
        PhysicsWorld physics;
        g.Keep(physics, m, {glm::vec3(0.0f)});
        r.Min("ground made round a point", static_cast<float>(g.Tiles()), 1.0f);
        g.Keep(physics, m, {});
        r.Max("ground with nowhere asked", static_cast<float>(g.Tiles()), 0.0f);
    }
    // The smallest map, and one with no plants: made, with what a level needs.
    {
        IslandParams p;
        p.sizeKm   = 2.0f;
        p.density  = 0.0f;
        p.useCache = false;
        Level small = BuildIslandsLevel(p);
        r.True("a 2 km map is made", small.islands != nullptr && small.islands->samples > 100);
        r.True("it has somewhere to start", small.FindMarker("spawn") != nullptr);
        r.Max("with density 0: no plants", static_cast<float>(small.islands ? small.islands->plants.size() : 1), 0.0f);
        r.Min("it still has its bridges", static_cast<float>(small.islands ? small.islands->bridges.size() : 0), 1.0f);
    }
}

}  // namespace

std::vector<kit::Scenario> IslandScenarios() {
    return {
        {"islands_level", IslandsLevel},
        {"islands_cache", IslandsCache},
        {"islands_offpath", IslandsOffPath},
    };
}

// loco_tests islands_perf [km]: the game on the archipelago, measured by itself (GameLayer::
// IslandsPerf), twice: cold (the map made anew) and warm (read from the cache). Its window opens
// on the second monitor, unfocused, as every scripted run's does.
int RunIslandsPerf(int argc, char** argv) {
#ifdef _WIN32
    char self[MAX_PATH] = {};
    GetModuleFileNameA(nullptr, self, MAX_PATH);
    const std::string exe = (std::filesystem::path(self).parent_path() / "loco_lab.exe").string();
    _putenv_s("LOCO_LEVEL", "islands");
    _putenv_s("LOCO_ISLANDS_PERF", "1");
    _putenv_s("LOCO_QUIT_AT", "600");  // (a scripted run: another monitor; and a limit, should it hang)
    _putenv_s("LOCO_VSYNC", "0");
    _putenv_s("LOCO_UI", "0");
    if (argc > 2) _putenv_s("LOCO_ISLANDS_KM", argv[2]);
    for (const char* run : {"new", ""}) {
        _putenv_s("LOCO_ISLANDS_CACHE", run);
        std::printf("## islands_perf run: %s\n", *run ? "cold (the map made anew)" : "warm (the map read from the cache)");
        std::fflush(stdout);
        FILE* p = _popen(("\"" + exe + "\" 2>&1").c_str(), "r");
        if (!p) {
            std::printf("## FAIL could not start %s\n", exe.c_str());
            return 1;
        }
        char line[1024];
        while (std::fgets(line, sizeof line, p)) {
            if (std::strncmp(line, "## islands_perf", 15) == 0 || std::strncmp(line, "## start", 8) == 0) std::fputs(line, stdout), std::fflush(stdout);
        }
        _pclose(p);
    }
    return 0;
#else
    (void)argc, (void)argv;
    std::puts("islands_perf: Windows only");
    return 1;
#endif
}
