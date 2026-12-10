// The cluster geometry's lab (LOCO_LEVEL=clusters): the nature set's solid models (rocks, logs,
// roots, a stump) drawn as cluster geometry (Level::clusterLod, se::ClusterRenderer), on a flat
// floor under an open sky.
//   a row of each model, 8 to 16 m in front of the spawn (clusters_near)
//   a field of about 2,000 of them, 20 to 400 m off, each turned and sized at random from a fixed
//   seed (clusters_field): hundreds of millions of triangles whole, what the eye sees of them drawn
// LOCO_CLUSTER_LOD=0 draws the same plants with the LodModel's whole levels, to compare.
#include <cstdint>
#include <string>
#include <vector>

#include "world/Level.h"
#include "world/NatureModels.h"

namespace loco {

namespace {

// The same numbers on every run.
uint32_t Hash(uint32_t x) {
    x ^= x >> 16, x *= 0x7feb352dU;
    x ^= x >> 15, x *= 0x846ca68bU;
    return x ^ (x >> 16);
}
float Unit(uint32_t seed) { return static_cast<float>(Hash(seed) & 0xFFFFFF) / 16777216.0f; }

const char* const kRoles[] = {"model.rock.boulder", "model.rock.boulder_flat", "model.rock.coast", "model.wood.log", "model.wood.roots", "model.wood.stump"};

}  // namespace

Level BuildClusterLabLevel() {
    Level L;
    L.clusterLod = true;
    LevelZone zone{"clusters", {-500.0f, -10.0f, -500.0f}, {500.0f, 200.0f, 500.0f}};
    zone.openSky = true;
    L.zones.push_back(zone);

    LevelBox floor;
    floor.center  = {0.0f, -0.5f, 0.0f};
    floor.half    = {500.0f, 0.5f, 500.0f};
    floor.color   = glm::vec3(0.45f);
    floor.surface = Surface::Floor;
    L.boxes.push_back(floor);

    L.playerSpawn = {0.0f, 0.0f, 0.0f};
    L.playerYaw   = 0.0f;
    L.markers.push_back({"spawn", L.playerSpawn, 0.0f});

    // The row: each variant of each model, side by side, 8 m off and on.
    std::vector<std::pair<std::string, int>> kinds;
    for (const char* role : kRoles) {
        const NatureModel& m = NatureModelFor(role);
        for (int v = 0; v < static_cast<int>(m.variants.size()); ++v) kinds.emplace_back(role, v);
    }
    for (size_t i = 0; i < kinds.size(); ++i) {
        LevelPlant p;
        p.role    = kinds[i].first;
        p.variant = kinds[i].second;
        p.pos     = {-1.5f * static_cast<float>(kinds.size()) + 3.0f * static_cast<float>(i), 0.0f, i % 2 ? 14.0f : 9.0f};
        p.yaw     = 0.6f * static_cast<float>(i);
        L.plants.push_back(p);
    }
    L.markers.push_back({"clusters_near", {0.0f, 0.0f, 0.0f}, 0.0f});

    // The field.
    if (!kinds.empty()) {
        uint32_t n = 0;
        for (float z = 24.0f; z <= 400.0f; z += 8.0f)
            for (float x = -160.0f; x <= 160.0f; x += 8.0f, ++n) {
                LevelPlant p;
                const auto& k = kinds[Hash(n * 7u + 1u) % kinds.size()];
                p.role        = k.first;
                p.variant     = k.second;
                p.pos         = {x + 6.0f * (Unit(n * 7u + 2u) - 0.5f), 0.0f, z + 6.0f * (Unit(n * 7u + 3u) - 0.5f)};
                p.yaw         = 6.2831853f * Unit(n * 7u + 4u);
                p.scale       = 0.6f + 0.9f * Unit(n * 7u + 5u);
                L.plants.push_back(p);
            }
    }
    L.markers.push_back({"clusters_field", {0.0f, 0.0f, 20.0f}, 0.0f});
    // A boulder off to the side, twice its size, to put the eye in (clusters_inside: what is
    // behind the near plane, and the camera inside a cluster's sphere).
    {
        LevelPlant p;
        p.role  = "model.rock.boulder";
        p.pos   = {40.0f, 0.0f, 0.0f};
        p.scale = 2.0f;
        L.plants.push_back(p);
    }
    return L;
}

}  // namespace loco
