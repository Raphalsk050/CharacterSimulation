// The water lab: a small bay of the ocean, about a hundred metres across, to test water in. A sand
// beach slopes into it from the south (dry, then wet, then a long wading shelf), goes down to 4.5 m,
// then drops off: 18 m at the pier's end, 25 m along the quay at the north, and a blue hole 40 m
// deep under a diving tower on the quay; a wooden pier runs out from the
// beach; a concrete ramp takes a car down into the sea; things that float (crates, a barrel, a log,
// a plank, a ball, a bottle) and things that sink (a brick, a block of steel) are about.
#include <cmath>
#include <cstdlib>

#include "world/Level.h"

namespace loco {

namespace {

constexpr float kHalf = 48.0f;  // the basin's ground: 96 m square, a sample a metre
// The wind over the sea (m/s, the way it blows to); LOCO_WIND=<m/s> for another.
const float kWind = [] {
    const char* v = std::getenv("LOCO_WIND");
    return v && *v ? static_cast<float>(std::atof(v)) : 7.0f;
}();
const glm::vec2 kWindWay = {0.2f, -1.0f};

float Smooth(float a, float b, float x) {
    const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// The ground: the beach's slope along z, banks at the sides, the pit, ripples in the sand.
float Ground(float x, float z) {
    float h;
    if (z < -30.0f) h = glm::mix(1.0f, 0.35f, Smooth(-48.0f, -30.0f, z));
    else if (z < -24.0f) h = glm::mix(0.35f, -0.10f, (z + 30.0f) / 6.0f);
    else if (z < -8.0f) h = glm::mix(-0.10f, -1.50f, (z + 24.0f) / 16.0f);
    else if (z < 2.0f) h = glm::mix(-1.50f, -4.50f, Smooth(-8.0f, 2.0f, z));
    // The drop-off: the shelf's edge, then open water as the ocean is a little way out.
    else if (z < 24.0f) h = glm::mix(-4.50f, -18.0f, Smooth(2.0f, 24.0f, z));
    else h = glm::mix(-18.0f, -25.0f, Smooth(24.0f, 44.0f, z));
    // The blue hole under the tower: 40 m at its middle, its sides steep but not sheer.
    const float pit = glm::length(glm::vec2(x + 20.0f, z - 32.0f));
    h = glm::mix(-40.0f, h, Smooth(3.0f, 14.0f, pit));
    // Rock banks east and west.
    const float bank = std::max(std::abs(x) - 38.0f, 0.0f);
    if (bank > 0.0f) h = std::max(h, std::min(-4.5f + 0.9f * bank, 1.6f));
    // Ripples the swell leaves in sand, finer near the shore.
    if (h < 0.3f) h += 0.035f * std::sin(0.9f * z + 0.6f * std::sin(0.13f * x)) * Smooth(-6.0f, -0.5f, -h);
    return h;
}

ShapeDesc Box3(float x, float y, float z) {
    ShapeDesc s;
    s.type = ShapeDesc::Box, s.half = {x, y, z};
    return s;
}

}  // namespace

Level BuildWaterLevel() {
    using namespace PropLibrary;
    Level L;
    L.finished = true;
    // ---- The ground ----
    LevelHeightfield f;
    f.corner  = {-kHalf, -kHalf};
    f.columns = f.rows = static_cast<int>(2.0f * kHalf) + 1;
    f.spacing = 1.0f;
    f.heights = std::make_shared<std::vector<float>>(static_cast<size_t>(f.columns * f.rows));
    for (int j = 0; j < f.rows; ++j)
        for (int i = 0; i < f.columns; ++i) (*f.heights)[static_cast<size_t>(j * f.columns + i)] = Ground(-kHalf + static_cast<float>(i), -kHalf + static_cast<float>(j));
    L.fields.push_back(f);
    auto ground = [&](float x, float z) { return L.fields[0].Height(x, z); };
    // ---- The sea: out to the horizon, the waves of a moderate breeze off the sea and a slow drift ----
    {
        WaterVolume w;
        w.min = {-4000.0f, -4000.0f}, w.max = {4000.0f, 4000.0f};
        w.level   = 0.0f;
        w.density = 1025.0f;
        // 7 m/s (Beaufort 4) blowing in onto the beach: waves of up to about a metre, 4 to 50 m
        // long, scattered whitecaps; cut down over the shelf and breaking on the beach (the floor).
        WindWaves(w, kWind, kWindWay, 3);
        w.floor.corner = f.corner, w.floor.spacing = f.spacing, w.floor.columns = f.columns, w.floor.rows = f.rows;
        w.floor.heights = f.heights;
        w.current = {0.03f, 0.02f};
        w.tint    = {0.10f, 0.45f, 0.42f};
        w.clarity = 16.0f;
        L.water.push_back(w);
    }
    // ---- Light: a clear day by the sea ----
    {
        LevelZone zone{"water", {-4000.0f, -60.0f, -4000.0f}, {4000.0f, 3000.0f, 4000.0f}};
        zone.bands      = false;
        zone.openSky    = true;
        zone.fogDensity = 0.0004f;
        zone.fogFalloff = 0.004f;
        zone.fogBase    = 0.0f;
        zone.fogFar     = 6000.0f;
        L.zones.push_back(zone);
        LevelClouds c;
        c.min.y    = 900.0f;
        c.max.y    = 1900.0f;
        c.coverage = 0.35f;
        c.wind     = {6.0f, 0.0f, 2.0f};
        L.clouds.push_back(c);
    }
    auto box = [&](const glm::vec3& c, const glm::vec3& half, const glm::vec3& color, Surface s, bool collide = true) -> LevelBox& {
        LevelBox b;
        b.center = c, b.half = half, b.color = color, b.surface = s, b.collide = collide;
        L.boxes.push_back(b);
        return L.boxes.back();
    };
    auto post = [&](const glm::vec3& foot, float radius, float height, const glm::vec3& color, Surface s) {
        LevelBox& b = box(foot + glm::vec3(0.0f, 0.5f * height, 0.0f), {radius, 0.5f * height, radius}, color, s);
        b.shape     = BoxShape::Cylinder;
    };
    const glm::vec3 concrete{0.62f, 0.61f, 0.58f}, wood{0.42f, 0.32f, 0.22f}, darkWood{0.25f, 0.19f, 0.14f};
    // ---- The quay along the north side, 8 m wide, its wall going down to the floor 25 m under ----
    box({0.0f, -12.25f, 48.0f}, {kHalf, 13.75f, 4.0f}, concrete, Surface::Cast).climbable = true;
    box({0.0f, 1.55f, 44.05f}, {kHalf, 0.05f, 0.05f}, {0.85f, 0.75f, 0.20f}, Surface::Paint, false);  // the edge's yellow line
    // The diving tower on the quay, its board out over the pit.
    box({-20.0f, 4.0f, 46.5f}, {1.5f, 2.5f, 1.5f}, concrete, Surface::Cast);
    box({-20.0f, 6.55f, 42.5f}, {0.35f, 0.05f, 2.5f}, {0.85f, 0.86f, 0.84f}, Surface::Paint);
    box({-20.0f, 7.05f, 46.5f}, {1.5f, 0.45f, 0.05f}, {0.78f, 0.78f, 0.76f}, Surface::Metal).climbable = false;
    // ---- The pier from the beach, on posts ----
    {
        const float x = 15.5f, deck = 0.95f;
        auto&       ramp = box({x, 0.5f * (ground(x, -38.0f) + deck) - 0.06f, -35.0f}, {1.5f, 0.06f, 3.05f}, wood, Surface::Wood);
        ramp.rot = glm::angleAxis(-std::atan2(deck - ground(x, -38.0f), 6.0f), glm::vec3(1.0f, 0.0f, 0.0f));
        box({x, deck - 0.06f, -6.0f}, {1.5f, 0.06f, 26.0f}, wood, Surface::Wood);
        box({x, deck - 0.06f, 22.5f}, {3.5f, 0.06f, 2.5f}, wood, Surface::Wood);
        for (float z = -30.0f; z <= 24.0f; z += 4.0f)
            for (float side = -1.0f; side <= 1.0f; side += 2.0f) {
                const float px = x + side * (z > 19.5f ? 3.3f : 1.35f), floor = ground(px, z) - 0.4f;
                post({px, floor, z}, 0.13f, deck - 0.12f - floor, darkWood, Surface::Wood);
            }
        // A rail at the far end.
        box({x, deck + 0.5f, 24.95f}, {3.5f, 0.04f, 0.04f}, darkWood, Surface::Wood).climbable = false;
    }
    // ---- The ramp a car rolls down into the sea ----
    const float rampX = -30.0f;
    {
        const glm::vec3 a{rampX, ground(rampX, -42.0f) + 0.18f, -42.0f}, b{rampX, -1.6f, -10.0f};
        const glm::vec3 d    = b - a;
        auto&           slab = box(0.5f * (a + b) - glm::vec3(0.0f, 0.15f, 0.0f), {3.2f, 0.15f, 0.5f * glm::length(d)}, concrete, Surface::Cast);
        slab.rot             = glm::angleAxis(-std::atan2(d.y, d.z), glm::vec3(1.0f, 0.0f, 0.0f));
        slab.friction        = 0.8f;
    }
    // ---- The edges of the lab: walls no one sees, nothing climbs, from the sea floor up ----
    // (South and north: the beach's end and the quay's back; west and east along the banks.)
    const glm::vec3 walls[4][2] = {{{0.0f, -16.0f, -kHalf - 0.5f}, {kHalf + 1.0f, 25.0f, 0.5f}},
                                   {{0.0f, -16.0f, 52.5f}, {kHalf + 1.0f, 25.0f, 0.5f}},
                                   {{-kHalf - 0.5f, -16.0f, 2.5f}, {0.5f, 25.0f, 51.0f}},
                                   {{kHalf + 0.5f, -16.0f, 2.5f}, {0.5f, 25.0f, 51.0f}}};
    for (const auto& w : walls) {
        LevelBox& wall = box(w[0], w[1], concrete, Surface::Cast);
        wall.visible = false, wall.climbable = false;
    }
    // ---- What floats and what sinks ----
    auto prop = [&](PropDef d, const glm::vec3& at, const glm::quat& rot = kQuatIdentity) { L.props.push_back({d, {at, rot}}); };
    prop(BigCrate(), {4.0f, 0.6f, -4.0f});
    prop(Crate(), {-6.0f, 0.4f, 34.0f});  // out over deep water, riding the waves
    prop(Crate(), {1.0f, 0.3f, -9.0f});
    prop(Crate(), {6.5f, 0.3f, -11.0f});
    prop(Barrel(), {8.0f, 0.7f, -2.0f}, glm::angleAxis(1.5708f, glm::vec3(0.0f, 0.0f, 1.0f)));
    prop(Ball(), {-1.0f, 0.3f, -13.0f});
    prop(Bottle(), {-3.0f, 0.2f, -10.0f});
    {
        PropDef plank;  // pine: 0.5 t/m^3
        plank.name = "plank", plank.shape = Box3(1.5f, 0.025f, 0.12f), plank.mass = 9.0f, plank.color = {0.66f, 0.52f, 0.34f};
        prop(plank, {-6.0f, 0.2f, 0.0f}, glm::angleAxis(0.4f, glm::vec3(0.0f, 1.0f, 0.0f)));
        PropDef log;  // a wet log: 0.62 t/m^3
        log.name = "log", log.shape.type = ShapeDesc::Cylinder, log.shape.half = {0.2f, 1.6f, 0.2f}, log.mass = 125.0f, log.color = {0.36f, 0.28f, 0.20f};
        prop(log, {-11.0f, 0.4f, 4.0f}, glm::angleAxis(1.5708f, glm::vec3(1.0f, 0.0f, 0.0f)));
        PropDef steel;  // 7.8 t/m^3
        steel.name = "steel_block", steel.shape = Box3(0.12f, 0.12f, 0.12f), steel.mass = 108.0f, steel.color = {0.45f, 0.46f, 0.48f}, steel.metallic = 1.0f, steel.roughness = 0.4f;
        prop(steel, {16.5f, 1.1f, 21.0f});
        prop(Brick(), {14.5f, 1.0f, 21.0f});
    }
    // ---- A car at the top of the ramp, facing the sea ----
    L.cars.push_back({"hatchback", {rampX, ground(rampX, -38.0f) + 0.5f, -38.0f}, 0.0f});
    // ---- Where one starts, and the places the tests and the tour go to ----
    L.playerSpawn = {0.0f, ground(0.0f, -40.0f) + 0.05f, -40.0f};
    L.playerYaw   = 0.0f;
    L.markers.push_back({"spawn", L.playerSpawn, 0.0f});
    L.markers.push_back({"water_beach", {0.0f, ground(0.0f, -27.0f) + 0.05f, -27.0f}, 0.0f});
    L.markers.push_back({"water_shallows", {0.0f, ground(0.0f, -14.0f) + 0.05f, -14.0f}, 0.0f});
    L.markers.push_back({"water_deep", {0.0f, 0.2f, 10.0f}, 0.0f});
    L.markers.push_back({"water_pier", {15.5f, 0.95f, 22.0f}, 0.0f});
    L.markers.push_back({"water_tower", {-20.0f, 6.65f, 41.0f}, 3.14159f});
    L.markers.push_back({"water_well", {-20.0f, 0.2f, 32.0f}, 0.0f});
    L.markers.push_back({"water_ramp", {rampX, ground(rampX, -38.0f) + 0.5f, -38.0f}, 0.0f});
    L.markers.push_back({"water_quay", {0.0f, 1.55f, 45.0f}, 3.14159f});
    L.markers.push_back({"water_quay_car", {25.0f, 2.0f, 49.5f}, 3.14159f});  // a car on the quay, facing the edge
    return L;
}

}  // namespace loco
