// The crowd's lab (LOCO_LEVEL=crowd): figures in rows in front of the spawn, each playing a clip
// in place from its own point in it (Level::extras, posed by app/RenderWorld), on a flat floor
// under an open sky.
//   LOCO_CROWD: how many (400; at most 5,000), 1.4 m apart, rows of 25 from 5 m out
// Every one is the character's model, in one of four tints; a third stand, a third walk, a third
// jog. The same places, clips and phases on every run. They are drawn as skinned cluster geometry
// (se::AutoClusters, SE_SKINNED_CLUSTERS=0: as before) and posed from a bank of poses shared
// between them (LOCO_CROWD_SHARE=0: each posed by itself; LOCO_CROWD_RATE: the bank's frames a
// second, 30; LOCO_CROWD_TIME: all held at that time, for pictures to compare).
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <string>

#include "world/Level.h"

namespace loco {

namespace {

uint32_t Hash(uint32_t x) {
    x ^= x >> 16, x *= 0x7feb352dU;
    x ^= x >> 15, x *= 0x846ca68bU;
    return x ^ (x >> 16);
}
float Unit(uint32_t seed) { return static_cast<float>(Hash(seed) & 0xFFFFFF) / 16777216.0f; }

int CrowdSize() {
    const char* v = std::getenv("LOCO_CROWD");
    const int   n = v && v[0] ? std::atoi(v) : 400;
    return std::clamp(n, 0, 5000);
}

}  // namespace

Level BuildCrowdLevel() {
    Level     L;
    LevelZone zone{"crowd", {-300.0f, -10.0f, -300.0f}, {300.0f, 100.0f, 300.0f}};
    zone.openSky = true;
    L.zones.push_back(zone);

    LevelBox floor;
    floor.center  = {0.0f, -0.5f, 0.0f};
    floor.half    = {300.0f, 0.5f, 300.0f};
    floor.color   = glm::vec3(0.45f);
    floor.surface = Surface::Floor;
    L.boxes.push_back(floor);

    L.playerSpawn = {0.0f, 0.0f, 0.0f};
    L.playerYaw   = 0.0f;
    L.markers.push_back({"spawn", L.playerSpawn, 0.0f});

    static const char* const kClips[] = {"idle", "walk_f", "jog_f"};
    const int   n = CrowdSize(), perRow = 25;
    const float gap = 1.4f;
    for (int i = 0; i < n; ++i) {
        const int  row = i / perRow, col = i % perRow;
        LevelExtra e;
        e.pos   = {(static_cast<float>(col) - 0.5f * static_cast<float>(perRow - 1)) * gap + 0.3f * (Unit(4u * i) - 0.5f), 0.0f,
                   5.0f + static_cast<float>(row) * gap + 0.3f * (Unit(4u * i + 1u) - 0.5f)};
        e.yaw   = 6.2831853f * Unit(4u * i + 2u);
        e.clip  = kClips[Hash(4u * i + 3u) % 3u];
        e.phase = Unit(4u * i + 3u);
        e.look  = i % 4;
        L.extras.push_back(e);
    }
    // Where the tests stand: the crowd's front, and behind its last row looking back.
    L.markers.push_back({"crowd_front", {0.0f, 0.0f, 0.0f}, 0.0f});
    L.markers.push_back({"crowd_back", {0.0f, 0.0f, 5.0f + gap * static_cast<float>((n + perRow - 1) / perRow) + 4.0f}, 3.1415927f});
    return L;
}

}  // namespace loco
