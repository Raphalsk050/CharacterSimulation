#include "world/SoundField.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <unordered_map>

#include "physics/PhysicsWorld.h"
#include "sim/Simulation.h"
#include "world/Breakables.h"
#include "world/Level.h"
#include "world/SceneFormat.h"
#include "world/Sound.h"

namespace loco {

namespace ac = se::acoustics;

namespace {

int Named(const char* name) { return std::max(ac::MaterialIndex(name), 0); }

// FNV-1a, 64 bits.
struct Hash {
    uint64_t h = 1469598103934665603ull;
    void     Bytes(const void* p, size_t n) {
        const auto* b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
    }
    template <class T>
    void Add(const T& v) {
        Bytes(&v, sizeof v);
    }
    void Add(const std::string& s) { Bytes(s.data(), s.size()), Add(s.size()); }
};

// What a ray meets that stands still: its material by body.
struct Lookup {
    std::unordered_map<int, int> boxes;   // body -> material
    std::unordered_map<int, int> porous;  // bodies sound goes through: a tree's crown, a door (open or not, it moves)
};

}  // namespace

int AcousticMaterial(Surface s) {
    switch (s) {
        case Surface::Floor:
        case Surface::Concrete:
        case Surface::Slab:
        case Surface::Cast: return Named("concrete");
        case Surface::Paint:
        case Surface::Plaster: return Named("plaster");
        case Surface::Metal: return Named("metal");
        case Surface::Wood:
        case Surface::Grain: return Named("wood");
        case Surface::Fabric: return Named("carpet");
        case Surface::Water: return Named("water");
        case Surface::Stone: return Named("rock");
        case Surface::Asphalt: return Named("asphalt");
        case Surface::Brick: return Named("brick");
        case Surface::Grass: return Named("grass");
        case Surface::Rubber: return Named("asphalt");  // (a rubber floor takes in about as little as asphalt)
    }
    return 0;
}

int AcousticMaterial(Ground g) {
    switch (g) {
        case Ground::Concrete: return Named("concrete");
        case Ground::Asphalt: return Named("asphalt");
        case Ground::Tile: return Named("ceramic");
        case Ground::Wood: return Named("wood");
        case Ground::Metal: return Named("metal");
        case Ground::Grass:
        case Ground::Leaves: return Named("grass");  // (a bed of dry leaves: soft as grass)
        case Ground::Dirt:
        case Ground::Mud:
        case Ground::Sand: return Named("soil");
        case Ground::Gravel:
        case Ground::Snow: return Named("gravel");  // (fresh snow takes in as much as loose gravel)
        case Ground::Carpet: return Named("carpet");
        case Ground::Puddle: return Named("water");
        case Ground::Count: break;
    }
    return 0;
}

ac::RayFn SoundField::Rays(Simulation& sim) {
    auto         lookup = std::make_shared<Lookup>();
    const Level& L      = sim.GetLevel();
    for (const LevelBox& b : L.boxes) {
        if (b.body < 0) continue;
        if (b.porosity > 0.0f) lookup->porous[b.body] = 1;
        lookup->boxes[b.body] = b.glass ? Named("glass") : AcousticMaterial(b.surface);
    }
    if (L.scene)
        for (const SceneInstance& inst : L.scene->instances) {
            if (inst.body < 0) continue;
            const SceneArchetype* arch = L.scene->FindArchetype(inst.archetype);
            lookup->boxes[inst.body]   = AcousticMaterial(arch ? arch->surface : Surface::Concrete);
        }
    for (const Breakables::Piece& piece : sim.Breaks().Pieces()) {
        if (piece.body < 0 || piece.loose || piece.panel < 0 || piece.panel >= static_cast<int>(L.panels.size())) continue;
        lookup->boxes[piece.body] = L.panels[static_cast<size_t>(piece.panel)].kind == PanelKind::Glass ? Named("glass") : Named("wood");
    }
    for (const Simulation::Fixture& f : sim.Fixtures())
        for (int body : f.bodies)
            if (body >= 0) lookup->porous[body] = 1;
    PhysicsWorld* physics = &sim.Physics();
    const Level*  level   = &L;
    return [physics, level, lookup](const glm::vec3& from, const glm::vec3& dir, float maxDist, int ignore, ac::Hit& hit) {
        glm::vec3 start = from;
        float     left  = maxDist, gone = 0.0f;
        int       skip  = ignore;
        for (int pass = 0; pass < 8 && left > 0.0f; ++pass) {
            RayHit h;
            if (!physics->Raycast(start, start + dir * left, h, Layer::Static, skip) || !h.hit) return false;
            const float d = h.fraction * left;
            if (lookup->porous.count(h.body)) {
                // (Leaves: on through them.)
                start += dir * (d + 0.01f), left -= d + 0.01f, gone += d + 0.01f, skip = h.body;
                continue;
            }
            hit.distance = gone + d;
            hit.normal   = h.normal;
            hit.body     = h.body;
            const auto box = lookup->boxes.find(h.body);
            if (box != lookup->boxes.end()) hit.material = box->second;
            else {
                Ground g     = Ground::Concrete;
                hit.material = GroundOfTerrain(*level, h.point, g) ? AcousticMaterial(g) : 0;
            }
            return true;
        }
        return false;
    };
}

ac::BakeSettings SoundField::SettingsFor(Simulation& sim) {
    const Level& L = sim.GetLevel();
    glm::vec3    lo(1e9f), hi(-1e9f);
    for (const LevelBox& b : L.boxes) {
        if (!b.collide || b.walkway || b.body < 0) continue;
        const glm::mat3 R = glm::mat3_cast(b.rot);
        const glm::vec3 e = glm::abs(R[0]) * b.half.x + glm::abs(R[1]) * b.half.y + glm::abs(R[2]) * b.half.z;
        lo = glm::min(lo, b.center - e), hi = glm::max(hi, b.center + e);
    }
    for (const LevelHeightfield& f : L.fields) {
        if (!f.heights || f.heights->empty()) continue;
        const auto [mn, mx] = std::minmax_element(f.heights->begin(), f.heights->end());
        lo = glm::min(lo, glm::vec3(f.corner.x, *mn, f.corner.y));
        hi = glm::max(hi, glm::vec3(f.corner.x + static_cast<float>(f.columns - 1) * f.spacing, *mx, f.corner.y + static_cast<float>(f.rows - 1) * f.spacing));
    }
    ac::BakeSettings s;
    s.spacing = 3.0f, s.height = 1.6f, s.rays = 512, s.bounces = 32, s.duration = 2.5f, s.maxProbes = 60000;
    if (lo.x > hi.x) {
        s.min = s.max = glm::vec3(0.0f);  // nothing
        return s;
    }
    // (A level much bigger than a town, the islands: the 600 m round its middle.)
    const glm::vec3 mid = 0.5f * (lo + hi), half = glm::min(0.5f * (hi - lo), glm::vec3(300.0f, 1e4f, 300.0f));
    s.min = mid - half - glm::vec3(0.0f, 1.0f, 0.0f), s.max = mid + half + glm::vec3(0.0f, 2.0f, 0.0f);
    s.focus = L.playerSpawn;  // (more probes than that: those round where one starts)
    return s;
}

uint64_t SoundField::KeyOf(Simulation& sim, const ac::BakeSettings& s) {
    Hash h;
    h.Add(std::string("acoustics 2"));
    // (Not the threads: the same probes come out however many.)
    h.Add(s.min), h.Add(s.max), h.Add(s.spacing), h.Add(s.height), h.Add(s.rays), h.Add(s.bounces), h.Add(s.reach);
    h.Add(s.duration), h.Add(s.linkRange), h.Add(s.maxLinks), h.Add(s.maxProbes), h.Add(s.focus), h.Add(s.seed);
    h.Add(ac::Materials().size());
    const Level& L = sim.GetLevel();
    for (const LevelBox& b : L.boxes) {
        if (!b.collide) continue;
        h.Add(b.center), h.Add(b.half), h.Add(b.rot), h.Add(static_cast<int>(b.surface)), h.Add(b.walkway), h.Add(b.glass), h.Add(b.porosity);
    }
    for (const LevelHeightfield& f : L.fields) {
        h.Add(f.corner), h.Add(f.columns), h.Add(f.rows), h.Add(f.spacing), h.Add(f.look);
        if (f.heights) h.Bytes(f.heights->data(), f.heights->size() * sizeof(float));
        if (f.weights) h.Bytes(f.weights->data(), f.weights->size());
        if (f.paint) h.Bytes(f.paint->data(), f.paint->size());
        for (const auto& layer : f.layers) h.Add(layer.role);
    }
    // What else stands still (a scene's meshes, rocks, trunks): the physics' own answer to a grid of
    // rays down and across, to the centimetre.
    const auto ray = Rays(sim);
    for (int i = 0; i < 32; ++i)
        for (int j = 0; j < 32; ++j) {
            const glm::vec3 top(s.min.x + (s.max.x - s.min.x) * (i + 0.5f) / 32.0f, s.max.y, s.min.z + (s.max.z - s.min.z) * (j + 0.5f) / 32.0f);
            ac::Hit         hit;
            const bool      got = ray(top, {0.0f, -1.0f, 0.0f}, s.max.y - s.min.y, -1, hit);
            h.Add(got ? static_cast<int>(std::lround(hit.distance * 100.0f)) : -1), h.Add(got ? hit.material : -1);
            if ((i + j) % 8 != 0) continue;
            const glm::vec3 side(top.x, top.y - hit.distance + 1.6f, s.min.z);
            const bool      across = got && ray(side, {0.0f, 0.0f, 1.0f}, s.max.z - s.min.z, -1, hit);
            h.Add(across ? static_cast<int>(std::lround(hit.distance * 100.0f)) : -1);
        }
    return h.h;
}

std::string SoundField::CachePath(uint64_t key) {
    char name[64];
    std::snprintf(name, sizeof name, "cache/acoustics_%016llx.bin", static_cast<unsigned long long>(key));
    return name;
}

bool SoundField::Build(Simulation& sim, std::string* report) { return Build(sim, SettingsFor(sim), true, report); }

bool SoundField::Build(Simulation& sim, const ac::BakeSettings& settings, bool useCache, std::string* report) {
    const auto start = std::chrono::steady_clock::now();
    Clear();
    if (settings.max.x <= settings.min.x) {
        if (report) *report = "acoustics: nothing to bake";
        return false;
    }
    key_                   = KeyOf(sim, settings);
    const std::string path = CachePath(key_);
    char              line[320];
    if (useCache && field_.Load(path, key_)) {
        std::snprintf(line, sizeof line, "acoustics: %zu probes read from %s in %.2f s", field_.Probes().size(), path.c_str(),
                      std::chrono::duration<float>(std::chrono::steady_clock::now() - start).count());
        if (report) *report = line;
        return true;
    }
    std::string baked;
    field_ = ac::Field::Bake(Rays(sim), settings, &baked);
    std::error_code ec;
    std::filesystem::create_directories("cache", ec);
    const bool saved = field_.Save(path, key_);
    std::snprintf(line, sizeof line, "%s; %s %s", baked.c_str(), saved ? "saved to" : "NOT saved to", path.c_str());
    if (report) *report = line;
    return Ready();
}

}  // namespace loco
