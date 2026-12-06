// The shooting lab (LOCO_LEVEL=range): lanes side by side along x, each shot along +z from its
// marker. What a round goes through (two boards, glass then a wall, a board met nearly edge on, a
// row of eight boards, a car's sides), what breaks where it is struck (panes, a plank held at its
// ends, a sheet of plywood), a long wall to fill with holes, and an 85 m lane for trails.
#include <cmath>

#include "world/Level.h"

namespace loco {

namespace {

const glm::vec3 kConcrete{0.55f, 0.54f, 0.52f}, kPine{0.62f, 0.47f, 0.30f}, kFrame{0.22f, 0.22f, 0.24f};

LevelBox& Box(Level& L, const glm::vec3& c, const glm::vec3& half, const glm::vec3& color, Surface surface, const glm::quat& rot = kQuatIdentity) {
    LevelBox b;
    b.center  = c;
    b.half    = half;
    b.rot     = rot;
    b.color   = color;
    b.surface = surface;
    L.boxes.push_back(b);
    return L.boxes.back();
}

// A pane, board or panel standing upright facing z, with a frame round the edges it is held by.
void Panel(Level& L, const std::string& name, const glm::vec3& c, const glm::vec2& size, float thick, PanelKind kind, int held, const glm::vec3& color = kPine) {
    LevelPanel p;
    p.name      = name;
    p.center    = c;
    p.size      = size;
    p.thickness = thick;
    p.kind      = kind;
    p.held      = held;
    p.color     = color;
    p.strength  = -1.0f;
    L.panels.push_back(p);
    const float hx = size.x * 0.5f, hy = size.y * 0.5f, f = 0.04f, d = std::max(thick * 0.5f + 0.02f, 0.03f);
    if (held & 1) Box(L, c + glm::vec3(-hx - f, 0.0f, 0.0f), {f, hy + 2.0f * f, d}, kFrame, Surface::Metal);
    if (held & 2) Box(L, c + glm::vec3(hx + f, 0.0f, 0.0f), {f, hy + 2.0f * f, d}, kFrame, Surface::Metal);
    if (held & 4) Box(L, c + glm::vec3(0.0f, -hy - f, 0.0f), {hx, f, d}, kFrame, Surface::Metal);
    if (held & 8) Box(L, c + glm::vec3(0.0f, hy + f, 0.0f), {hx, f, d}, kFrame, Surface::Metal);
    // What it stands on: posts down to the floor from the frame's foot.
    const float foot = c.y - hy - 2.0f * f;
    if (foot > 0.05f) {
        for (float side : {-1.0f, 1.0f}) Box(L, glm::vec3(c.x + side * (hx + f), foot * 0.5f, c.z), {f, foot * 0.5f, d}, kFrame, Surface::Metal);
    }
}

void Marker(Level& L, const char* name, const glm::vec3& at, float yaw = 0.0f) { L.markers.push_back({name, at, yaw}); }

}  // namespace

Level BuildRangeLevel() {
    Level L;
    L.playerSpawn = {0.0f, 0.0f, -3.0f};
    L.playerYaw   = 0.0f;
    Marker(L, "spawn", L.playerSpawn);
    Box(L, {30.0f, -0.5f, 40.0f}, {62.0f, 0.5f, 62.0f}, glm::vec3(0.42f), Surface::Floor);

    // Lane A (x 0): two pine boards 25 mm thick, 2 m apart, then a concrete wall.
    Marker(L, "range_boards", {0.0f, 0.0f, 0.0f});
    Box(L, {0.0f, 1.2f, 6.0f}, {0.6f, 0.5f, 0.0125f}, kPine, Surface::Wood);
    Box(L, {0.0f, 1.2f, 8.0f}, {0.6f, 0.5f, 0.0125f}, kPine, Surface::Wood);
    for (float z : {6.0f, 8.0f}) {
        for (float side : {-1.0f, 1.0f}) Box(L, {side * 0.65f, 0.85f, z}, {0.05f, 0.85f, 0.05f}, kFrame, Surface::Metal);
    }
    Box(L, {0.0f, 1.5f, 12.2f}, {1.4f, 1.5f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane B (x 4): a pane of glass, then the wall 4 m behind it.
    Marker(L, "range_glass", {4.0f, 0.0f, 0.0f});
    Panel(L, "glass_wall", {4.0f, 1.3f, 6.0f}, {1.0f, 1.2f}, 0.006f, PanelKind::Glass, 0xF);
    Box(L, {4.0f, 1.5f, 10.2f}, {1.4f, 1.5f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane C (x 8): a board turned nearly edge on to the lane (8 degrees off it), then the wall.
    Marker(L, "range_angle", {8.0f, 0.0f, 0.0f});
    Box(L, {8.0f, 1.2f, 7.0f}, {0.0125f, 0.5f, 1.2f}, kPine, Surface::Wood, glm::angleAxis(glm::radians(8.0f), kUp));
    Box(L, {8.0f, 1.5f, 12.2f}, {1.4f, 1.5f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane D (x 12): eight boards a metre apart: a pistol's round is spent before the last.
    Marker(L, "range_row", {12.0f, 0.0f, 0.0f});
    for (int i = 0; i < 8; ++i) Box(L, {12.0f, 1.2f, 4.0f + static_cast<float>(i)}, {0.45f, 0.4f, 0.0125f}, kPine, Surface::Wood);
    Box(L, {12.0f, 1.5f, 14.2f}, {1.4f, 1.5f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane E (x 17): a car side on (its doors to the lane), the wall behind it.
    Marker(L, "range_car", {17.0f, 0.0f, 0.0f});
    CarSpawn car;
    car.car = "hatchback";
    car.pos = {17.0f, 0.0f, 7.0f};
    car.yaw = glm::radians(90.0f);
    L.cars.push_back(car);
    Box(L, {17.0f, 1.5f, 13.2f}, {2.4f, 1.5f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane F (x 22 to 29): what breaks. Two panes of glass, a plank held at its two ends, a sheet
    // of plywood; a wall well behind them.
    Marker(L, "range_break", {25.5f, 0.0f, 0.0f});
    Panel(L, "glass_a", {22.0f, 1.3f, 6.0f}, {1.0f, 1.2f}, 0.006f, PanelKind::Glass, 0xF);
    Panel(L, "glass_b", {23.6f, 1.3f, 6.0f}, {1.0f, 1.2f}, 0.006f, PanelKind::Glass, 0xF);
    Panel(L, "plank", {25.9f, 1.1f, 6.0f}, {1.6f, 0.2f}, 0.025f, PanelKind::Wood, 1 | 2);
    Panel(L, "plywood", {28.6f, 1.3f, 6.0f}, {1.2f, 1.2f}, 0.018f, PanelKind::Board, 0xF, glm::vec3(0.70f, 0.58f, 0.40f));
    Box(L, {25.5f, 1.5f, 14.2f}, {4.5f, 1.5f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane G (x 33 to 53): a long wall to fill with holes.
    Marker(L, "range_wall", {43.0f, 0.0f, 3.0f});
    Box(L, {43.0f, 2.0f, 15.2f}, {10.0f, 2.0f, 0.2f}, kConcrete, Surface::Concrete);

    // Lane H (x 60): 85 m to a wall, for the trails rounds leave.
    Marker(L, "range_tracer", {60.0f, 0.0f, 0.0f});
    Box(L, {60.0f, 2.5f, 85.2f}, {4.0f, 2.5f, 0.2f}, kConcrete, Surface::Concrete);
    return L;
}

}  // namespace loco
