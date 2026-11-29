#include "world/Level.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace loco {

namespace {

const glm::vec3 kFloorCol{0.36f, 0.37f, 0.39f};
const glm::vec3 kConcrete{0.55f, 0.55f, 0.54f};
const glm::vec3 kDark{0.20f, 0.21f, 0.23f};
const glm::vec3 kOrange{0.93f, 0.46f, 0.10f};
const glm::vec3 kBlue{0.14f, 0.38f, 0.78f};
const glm::vec3 kGreen{0.20f, 0.62f, 0.32f};
const glm::vec3 kYellow{0.93f, 0.78f, 0.12f};
const glm::vec3 kRed{0.78f, 0.16f, 0.14f};
const glm::vec3 kWood{0.50f, 0.36f, 0.22f};
const glm::vec3 kWhite{0.88f, 0.88f, 0.86f};

struct Builder {
    Level& L;

    LevelBox& Box(const glm::vec3& center, const glm::vec3& half, const glm::vec3& color, Surface surface = Surface::Concrete,
                  const glm::quat& rot = kQuatIdentity, bool collide = true) {
        LevelBox b;
        b.center  = center;
        b.half    = half;
        b.rot     = rot;
        b.color   = color;
        b.surface = surface;
        b.collide = collide;
        L.boxes.push_back(b);
        return L.boxes.back();
    }
    // Painted line on the floor (no collision).
    void Line(const glm::vec3& center, float halfX, float halfZ, const glm::vec3& color) {
        Box({center.x, center.y + 0.004f, center.z}, {halfX, 0.004f, halfZ}, color, Surface::Paint, kQuatIdentity, false);
    }
    void Label(const glm::vec3& pos, const std::string& text) { L.labels.push_back({pos, text}); }
    void Marker(const std::string& name, const glm::vec3& pos, float yaw) { L.markers.push_back({name, pos, yaw}); }
    void Prop(const PropDef& def, const glm::vec3& pos, const glm::quat& rot = kQuatIdentity) { L.props.push_back({def, {pos, rot}}); }

    // Ramp rising along +Z from `start` (centre of its lower edge) to height `rise`.
    float Ramp(const glm::vec3& start, float width, float angleDeg, float rise, const glm::vec3& color) {
        float     a      = Radians(angleDeg);
        float     len    = rise / std::sin(a);
        float     thick  = 0.30f;
        glm::vec3 along(0.0f, std::sin(a), std::cos(a));
        glm::vec3 normal(0.0f, std::cos(a), -std::sin(a));
        glm::vec3 centre = start + along * (len * 0.5f) - normal * (thick * 0.5f);
        Box(centre, {width * 0.5f, thick * 0.5f, len * 0.5f}, color, Surface::Concrete, glm::angleAxis(-a, glm::vec3(1, 0, 0)));
        float run = len * std::cos(a);
        // Landing at the top, with a solid block underneath.
        Box({start.x, start.y + rise * 0.5f, start.z + run + 1.5f}, {width * 0.5f, rise * 0.5f, 1.5f}, color * 0.9f);
        return run;
    }
    // Staircase rising along +Z.
    float Stairs(const glm::vec3& start, float width, int steps, float stepH, float stepD, const glm::vec3& color) {
        for (int i = 0; i < steps; ++i) {
            float h = stepH * static_cast<float>(i + 1);
            Box({start.x, start.y + h * 0.5f, start.z + stepD * (static_cast<float>(i) + 0.5f)}, {width * 0.5f, h * 0.5f, stepD * 0.5f},
                i % 2 ? color : color * 0.88f);
        }
        float top = stepH * static_cast<float>(steps), run = stepD * static_cast<float>(steps);
        Box({start.x, start.y + top * 0.5f, start.z + run + 1.5f}, {width * 0.5f, top * 0.5f, 1.5f}, color * 0.9f);
        // Capsules do not climb step by step: they ride an invisible ramp through the step
        // edges (what every character controller does), and foot IK puts the feet on the treads.
        {
            float     a   = std::atan2(stepH, stepD);
            float     len = std::sqrt(top * top + run * run);
            float     thick = 0.30f;
            glm::vec3 along(0.0f, std::sin(a), std::cos(a));
            glm::vec3 normal(0.0f, std::cos(a), -std::sin(a));
            glm::vec3 from = start + glm::vec3(0.0f, 0.0f, -stepD);
            LevelBox& ramp = Box(from + along * (len * 0.5f) - normal * (thick * 0.5f), {width * 0.5f, thick * 0.5f, len * 0.5f}, color, Surface::Concrete,
                                 glm::angleAxis(-a, glm::vec3(1, 0, 0)));
            ramp.walkway = true;
        }
        return run;
    }
    void Table(const glm::vec3& centre, float topHeight, float halfX, float halfZ) {
        float t = 0.035f;
        Box({centre.x, centre.y + topHeight - t, centre.z}, {halfX, t, halfZ}, kWood, Surface::Wood);
        for (int sx = -1; sx <= 1; sx += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                float h = (topHeight - 2.0f * t) * 0.5f;
                Box({centre.x + sx * (halfX - 0.06f), centre.y + h, centre.z + sz * (halfZ - 0.06f)}, {0.035f, h, 0.035f}, kDark, Surface::Metal);
            }
        }
    }
};

uint32_t Hash(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return x;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Vehicle proving ground. Everything a car has to be tried on, each with a named marker the
// tests (and the tour) teleport to. `ox` is the x of its west edge; it runs from z = -220 to 220.
// ---------------------------------------------------------------------------------------------
void AddProvingGround(Level& L, float ox) {
    Builder b{L};
    const glm::vec3 kTarmac{0.20f, 0.21f, 0.22f}, kIce{0.70f, 0.86f, 0.95f}, kWet{0.12f, 0.16f, 0.22f}, kGravel{0.48f, 0.43f, 0.36f};
    // Ground in 40 m tiles (ray casts lose precision on very large boxes, and wheels are rays).
    for (int ix = 0; ix < 5; ++ix) {
        for (int iz = -6; iz <= 5; ++iz) {
            b.Box({ox + 20.0f + ix * 40.0f, -0.5f, iz * 40.0f + 20.0f}, {20.0f, 0.5f, 20.0f}, (ix + iz) % 2 ? kTarmac : kTarmac * 1.08f, Surface::Floor);
        }
    }
    // Outer wall: the edge of the map, not to be climbed. In pieces of 40 m at most, like the
    // ground: someone running into one box hundreds of metres long sank into it.
    const float x0 = ox, x1 = ox + 200.0f, z0 = -220.0f, z1 = 220.0f;
    auto        wall = [&](float ax, float az, float bx, float bz) {
        const float len    = std::max(std::abs(bx - ax), std::abs(bz - az));
        const bool  alongX = std::abs(bx - ax) > std::abs(bz - az);
        const int   n      = std::max(1, static_cast<int>(std::ceil(len / 40.0f - 1e-3f)));
        const float h      = 0.5f * len / static_cast<float>(n);
        for (int i = 0; i < n; ++i) {
            float f = (static_cast<float>(i) + 0.5f) / static_cast<float>(n);
            b.Box({ax + (bx - ax) * f, 1.0f, az + (bz - az) * f}, alongX ? glm::vec3(h, 1.0f, 0.4f) : glm::vec3(0.4f, 1.0f, h), kDark).climbable = false;
        }
    };
    wall(x0, z0, x1, z0);
    wall(x0, z1, x1, z1);
    wall(x1, z0, x1, z1);
    wall(x0, z0, x0, -8.0f);  // a gate towards the gym at z = +-8
    wall(x0, 8.0f, x0, z1);

    // --- Car park, just through the gate ---------------------------------------------------
    {
        b.Label({ox + 10.0f, 3.0f, 0.0f}, "CAR PARK  F: get in / out");
        // Five bays, 6 m apart; the truck's is the outer one on the right, and longer.
        const char* names[5] = {"hatchback", "pickup", "sports", "suv", "truck"};
        const float bays[5]  = {-6.0f, 0.0f, 6.0f, -12.0f, 12.0f};
        for (int i = 0; i < 5; ++i) {
            float z = bays[i];
            L.cars.push_back({names[i], {ox + 10.0f, 0.0f, z}, Radians(90.0f)});
            b.Marker(std::string("car_") + names[i], {ox + 10.0f, 0.0f, z}, Radians(90.0f));
        }
        for (int k = 0; k <= 5; ++k) b.Line({ox + 10.0f, 0.0f, -15.0f + 6.0f * static_cast<float>(k)}, k >= 4 ? 4.2f : 3.2f, 0.06f, kWhite);
        b.Marker("carpark", {ox + 4.0f, 0.0f, 0.0f}, Radians(90.0f));
    }
    // --- Drag strip: 400 m with a sign every 50 m and a braking box --------------------------
    {
        const float x = ox + 30.0f;
        b.Label({x, 3.0f, -206.0f}, "DRAG STRIP  0-100, top speed, braking");
        b.Marker("strip", {x, 0.0f, -206.0f}, 0.0f);
        for (float side : {-1.0f, 1.0f}) b.Line({x + side * 4.0f, 0.0f, 0.0f}, 0.07f, 206.0f, kWhite);
        for (int i = 0; i <= 8; ++i) {
            float z = -200.0f + 50.0f * i;
            b.Line({x, 0.0f, z}, 4.0f, 0.10f, i == 0 ? kGreen : kYellow);
            b.Label({x + 5.0f, 0.6f, z}, std::to_string(i * 50) + " m");
        }
    }
    // --- Skid pad: a 20 m circle to hold as fast as the tyres allow --------------------------
    {
        const glm::vec3 c{ox + 80.0f, 0.0f, -160.0f};
        b.Label({c.x, 3.0f, c.z}, "SKID PAD  lateral grip, under/oversteer");
        b.Marker("skidpad", {c.x + 20.0f, 0.0f, c.z}, 0.0f);
        for (int i = 0; i < 48; ++i) {
            float     a = kTwoPi * i / 48.0f;
            glm::vec3 p = c + glm::vec3(std::cos(a), 0.0f, std::sin(a)) * 20.0f;
            b.Box({p.x, 0.004f, p.z}, {0.07f, 0.004f, 1.25f}, kOrange, Surface::Paint, YawQuat(-a), false);
        }
    }
    // --- Slalom: cones every 18 m --------------------------------------------------------
    {
        const float x = ox + 60.0f;
        b.Label({x, 3.0f, -100.0f}, "SLALOM  weight transfer");
        b.Marker("slalom_car", {x, 0.0f, -112.0f}, 0.0f);
        for (int i = 0; i < 8; ++i) b.Prop(PropLibrary::Cone(), {x, 0.25f, -94.0f + 18.0f * i});
    }
    // --- Low grip: ice, a wet patch and gravel ---------------------------------------------
    {
        const float x = ox + 100.0f;
        b.Label({x, 3.0f, -60.0f}, "LOW GRIP  ice / wet / gravel");
        b.Box({x, 0.01f, -30.0f}, {12.0f, 0.01f, 24.0f}, kIce, Surface::Paint).friction = 0.10f;
        b.Box({x + 28.0f, 0.01f, -30.0f}, {12.0f, 0.01f, 24.0f}, kWet, Surface::Paint).friction = 0.55f;
        b.Box({x + 56.0f, 0.01f, -30.0f}, {12.0f, 0.01f, 24.0f}, kGravel, Surface::Concrete).friction = 0.62f;
        b.Marker("ice", {x, 0.0f, -70.0f}, 0.0f);
        b.Marker("wet", {x + 28.0f, 0.0f, -70.0f}, 0.0f);
        b.Marker("gravel", {x + 56.0f, 0.0f, -70.0f}, 0.0f);
    }
    // --- Bumps and kerbs: suspension travel, damping, wheels leaving the ground --------------
    {
        const float x = ox + 60.0f;
        b.Label({x, 3.0f, 60.0f}, "BUMPS  speed bumps / washboard / kerbs");
        b.Marker("bumps", {x, 0.0f, 52.0f}, 0.0f);
        for (int i = 0; i < 5; ++i) b.Box({x, 0.02f, 64.0f + 6.0f * i}, {4.0f, 0.04f, 0.30f}, kYellow, Surface::Rubber);
        // Washboard: left and right wheels take the bumps in turn, twisting the body.
        for (int i = 0; i < 10; ++i) b.Box({x + (i % 2 ? 1.0f : -1.0f), 0.02f, 100.0f + 2.2f * i}, {0.9f, 0.05f, 0.35f}, kOrange, Surface::Rubber);
        // Kerbs of 8, 15 and 22 cm.
        const float kerb[3] = {0.08f, 0.15f, 0.22f};
        for (int i = 0; i < 3; ++i) {
            b.Box({x + 14.0f, kerb[i] * 0.5f, 62.0f + 14.0f * i}, {4.0f, kerb[i] * 0.5f, 3.0f}, kConcrete);
            b.Label({x + 19.0f, 0.6f, 62.0f + 14.0f * i}, std::to_string(static_cast<int>(kerb[i] * 100.0f + 0.5f)) + " cm kerb");
        }
        b.Marker("kerbs", {x + 14.0f, 0.0f, 50.0f}, 0.0f);
    }
    // --- Hills: 10, 20 and 30 degrees --------------------------------------------------------
    {
        b.Label({ox + 110.0f, 4.0f, 30.0f}, "HILLS  10 / 20 / 30 deg: climb, hold, roll back");
        const float angles[3] = {10.0f, 20.0f, 30.0f};
        for (int i = 0; i < 3; ++i) {
            float x = ox + 100.0f + 12.0f * i;
            b.Ramp({x, 0.0f, 40.0f}, 8.0f, angles[i], 3.0f, i % 2 ? kConcrete : kConcrete * 0.9f);
            b.Marker("hill" + std::to_string(static_cast<int>(angles[i])), {x, 0.0f, 28.0f}, 0.0f);
        }
    }
    // --- Jumps: a table top and a kicker -----------------------------------------------------
    {
        const float x = ox + 150.0f;
        b.Label({x, 4.0f, 30.0f}, "JUMPS  flight, landing, bottoming out");
        b.Ramp({x, 0.0f, 50.0f}, 8.0f, 12.0f, 1.2f, kBlue);
        b.Marker("jump", {x, 0.0f, 0.0f}, 0.0f);
        b.Ramp({x + 14.0f, 0.0f, 50.0f}, 8.0f, 20.0f, 1.8f, kOrange);
        b.Marker("jump_big", {x + 14.0f, 0.0f, -20.0f}, 0.0f);
    }
    // --- Roll-over ramp: one side of the car goes up -----------------------------------------
    {
        const float x = ox + 180.0f;
        b.Label({x, 3.0f, 30.0f}, "ROLL OVER  one-sided ramp");
        float     a = Radians(24.0f), len = 6.0f;
        glm::vec3 along(0.0f, std::sin(a), std::cos(a));
        b.Box(glm::vec3(x + 0.9f, 0.0f, 50.0f) + along * (len * 0.5f) - glm::vec3(0.0f, std::cos(a), -std::sin(a)) * 0.15f, {0.6f, 0.15f, len * 0.5f}, kRed, Surface::Metal,
              glm::angleAxis(-a, glm::vec3(1, 0, 0)));
        b.Marker("rollramp", {x, 0.0f, 10.0f}, 0.0f);
    }
    // --- Crash test: a wall, a post and an offset barrier --------------------------------------
    {
        const float z = 180.0f;
        b.Label({ox + 110.0f, 4.0f, z}, "CRASH TEST  wall / post / offset barrier / another car");
        b.Box({ox + 90.0f, 1.5f, z + 2.0f}, {7.0f, 1.5f, 2.0f}, kConcrete * 0.8f);
        b.Marker("crashwall", {ox + 90.0f, 0.0f, z - 90.0f}, 0.0f);
        b.Box({ox + 112.0f, 1.5f, z}, {0.22f, 1.5f, 0.22f}, kYellow, Surface::Metal);
        b.Marker("crashpost", {ox + 112.0f, 0.0f, z - 90.0f}, 0.0f);
        b.Box({ox + 130.0f + 2.2f, 0.6f, z + 1.0f}, {1.6f, 0.6f, 1.0f}, kOrange);  // catches one half of the nose
        b.Marker("crashoffset", {ox + 130.0f, 0.0f, z - 90.0f}, 0.0f);
        // Two cars to run into: one side on, one tail on.
        L.cars.push_back({"hatchback", {ox + 150.0f, 0.0f, z - 10.0f}, Radians(90.0f), false, {0.75f, 0.62f, 0.10f}});
        b.Marker("tbone", {ox + 150.0f, 0.0f, z - 80.0f}, 0.0f);
        L.cars.push_back({"pickup", {ox + 170.0f, 0.0f, z - 10.0f}, 0.0f, false, {0.30f, 0.34f, 0.30f}});
        b.Marker("rearend", {ox + 170.0f, 0.0f, z - 80.0f}, 0.0f);
    }
    // --- Things to plough through --------------------------------------------------------------
    {
        const float x = ox + 150.0f, z = -120.0f;
        b.Label({x, 3.0f, z}, "LOOSE OBJECTS  crates, barrels");
        b.Marker("crates", {x, 0.0f, z - 40.0f}, 0.0f);
        for (int row = 0; row < 3; ++row) {
            for (int i = -2; i <= 2; ++i) b.Prop(PropLibrary::Crate(), {x + 0.62f * i, 0.26f + 0.52f * row, z});
        }
        for (int i = -3; i <= 3; ++i) b.Prop(PropLibrary::Barrel(), {x + 1.0f * i, 0.46f, z + 14.0f});
    }
    // --- People: a crossing with bystanders, and a car with someone at the wheel ----------------
    {
        const float x = ox + 30.0f, z = 30.0f;
        b.Label({ox + 16.0f, 3.0f, z}, "PEOPLE  someone to pull out, someone in the road");
        for (int i = 0; i < 5; ++i) b.Line({x - 3.2f + 1.6f * i, 0.0f, z}, 0.4f, 1.6f, kWhite);
        L.npcs.push_back({{x - 1.0f, 0.0f, z}, Radians(90.0f), NpcBehaviour::Idle, {}, {0.75f, 0.35f, 0.30f}});
        L.npcs.push_back({{x + 1.2f, 0.0f, z + 0.6f}, Radians(-90.0f), NpcBehaviour::Idle, {}, {0.30f, 0.45f, 0.70f}});
        L.cars.push_back({"hatchback", {ox + 12.0f, 0.0f, z}, Radians(90.0f), true, {0.12f, 0.36f, 0.20f}});
        b.Marker("carjack", {ox + 12.0f, 0.0f, z + 5.0f}, kPi);
        b.Marker("crossing", {x, 0.0f, z - 30.0f}, 0.0f);
    }
}

Level BuildVehicleTestLevel() {
    Level L;
    AddProvingGround(L, kProvingGroundX);
    L.playerSpawn = {kProvingGroundX + 4.0f, 0.0f, 0.0f};
    L.playerYaw   = Radians(90.0f);
    L.markers.push_back({"spawn", L.playerSpawn, L.playerYaw});
    return L;
}

Level BuildFlatLevel() {
    Level   L;
    Builder b{L};
    b.Box({0.0f, -0.5f, 0.0f}, {60.0f, 0.5f, 60.0f}, kFloorCol, Surface::Floor);
    b.Marker("spawn", {0.0f, 0.0f, 0.0f}, 0.0f);
    return L;
}

Level BuildAnimationTestLevel() {
    Level   L;
    Builder b{L};
    L.playerSpawn = {0.0f, 0.0f, 0.0f};
    L.playerYaw   = 0.0f;
    b.Marker("spawn", L.playerSpawn, 0.0f);

    // --- Ground and boundary (the walls are the edge of the map: not to be climbed) ----------
    b.Box({0.0f, -0.5f, 0.0f}, {46.0f, 0.5f, 46.0f}, kFloorCol, Surface::Floor);
    for (int i = 0; i < 4; ++i) {
        bool  alongX = i < 2;
        float sign   = i % 2 ? 1.0f : -1.0f;
        if (i == 3) {
            // The east wall has a gate to the vehicle proving ground.
            for (float side : {-1.0f, 1.0f}) b.Box({46.0f, 1.2f, side * 27.0f}, {0.4f, 1.2f, 19.0f}, kDark).climbable = false;
            continue;
        }
        b.Box(alongX ? glm::vec3(0.0f, 1.2f, sign * 46.0f) : glm::vec3(sign * 46.0f, 1.2f, 0.0f),
              alongX ? glm::vec3(46.0f, 1.2f, 0.4f) : glm::vec3(0.4f, 1.2f, 46.0f), kDark)
            .climbable = false;
    }
    // Spawn pad.
    b.Line({0.0f, 0.0f, 0.0f}, 1.2f, 0.05f, kYellow);
    b.Line({0.0f, 0.0f, 0.0f}, 0.05f, 1.2f, kYellow);
    b.Label({0.0f, 2.4f, 0.0f}, "ANIMATION TEST LEVEL");

    // --- 1. Running track: distance markers every 5 m, a slalom and a 90-degree corner ------
    {
        const float x = 26.0f;
        b.Label({x, 2.2f, -30.0f}, "TRACK  walk / jog / sprint / stop");
        b.Marker("track", {x, 0.0f, -30.0f}, 0.0f);
        b.Line({x - 2.0f, 0.0f, 0.0f}, 0.05f, 32.0f, kWhite);
        b.Line({x + 2.0f, 0.0f, 0.0f}, 0.05f, 32.0f, kWhite);
        for (int i = 0; i <= 12; ++i) {
            float z = -30.0f + 5.0f * static_cast<float>(i);
            b.Line({x, 0.0f, z}, 2.0f, 0.06f, i % 2 ? kWhite : kOrange);
            b.Label({x + 2.4f, 0.4f, z}, std::to_string(i * 5) + " m");
        }
        // Slalom posts.
        for (int i = 0; i < 6; ++i) b.Box({x - 5.5f + (i % 2 ? 1.2f : -1.2f), 0.6f, -20.0f + 3.2f * static_cast<float>(i)}, {0.09f, 0.6f, 0.09f}, kOrange, Surface::Rubber);
        b.Marker("slalom", {x - 5.5f, 0.0f, -24.0f}, 0.0f);
    }

    // --- 2. Slopes: 10, 20, 30 and 40 degrees (the last one is too steep to walk) ------------
    {
        const float z = 9.0f;
        b.Label({12.0f, 3.4f, z}, "SLOPES  10 / 20 / 30 / 52 deg");
        const float angles[4] = {10.0f, 20.0f, 30.0f, 52.0f};
        for (int i = 0; i < 4; ++i) {
            float x = 6.0f + 4.0f * static_cast<float>(i);
            b.Ramp({x, 0.0f, z}, 3.2f, angles[i], 2.0f, i == 3 ? kRed * 0.8f : kConcrete);
            b.Label({x, 0.5f, z - 0.6f}, std::to_string(static_cast<int>(angles[i])) + " deg");
            b.Marker("slope" + std::to_string(static_cast<int>(angles[i])), {x, 0.0f, z - 2.0f}, 0.0f);
        }
    }

    // --- 3. Stairs: comfortable and steep ----------------------------------------------------
    {
        const float z = 9.0f;
        b.Label({-8.0f, 3.6f, z}, "STAIRS");
        b.Stairs({-6.0f, 0.0f, z}, 3.0f, 14, 0.17f, 0.30f, kConcrete);
        b.Stairs({-10.5f, 0.0f, z}, 3.0f, 10, 0.25f, 0.27f, kConcrete * 0.92f);
        b.Marker("stairs", {-6.0f, 0.0f, z - 2.0f}, 0.0f);
        b.Marker("stairs_steep", {-10.5f, 0.0f, z - 2.0f}, 0.0f);
    }

    // --- 4. Rough ground: random tiles up to 24 cm --------------------------------------------
    {
        const float x0 = -24.0f, z0 = 9.0f, tile = 0.7f;
        b.Label({x0 + 4.0f, 2.0f, z0}, "ROUGH GROUND  foot placement");
        b.Marker("rough", {x0 + 4.2f, 0.0f, z0 - 2.0f}, 0.0f);
        for (int ix = 0; ix < 12; ++ix) {
            for (int iz = 0; iz < 14; ++iz) {
                float h = 0.02f + 0.22f * static_cast<float>(Hash(static_cast<uint32_t>(ix * 131 + iz * 17 + 7)) % 1000) / 1000.0f;
                glm::vec3 col = glm::mix(kConcrete * 0.8f, kConcrete, static_cast<float>((ix + iz) % 2));
                b.Box({x0 + tile * (static_cast<float>(ix) + 0.5f), h * 0.5f, z0 + tile * (static_cast<float>(iz) + 0.5f)}, {tile * 0.5f, h * 0.5f, tile * 0.5f}, col);
            }
        }
    }

    // --- 5. Obstacles: kerb, low wall, 1 m block, tall cover --------------------------------
    {
        const float z = -10.0f;
        b.Label({0.0f, 2.6f, z}, "OBSTACLES");
        b.Marker("obstacles", {0.0f, 0.0f, z + 4.0f}, kPi);
        b.Box({-4.5f, 0.09f, z}, {1.2f, 0.09f, 0.6f}, kYellow, Surface::Paint);    // kerb 18 cm
        b.Box({-1.5f, 0.17f, z}, {1.2f, 0.17f, 0.5f}, kOrange, Surface::Paint);    // step 34 cm
        b.Box({1.5f, 0.50f, z}, {1.2f, 0.50f, 0.6f}, kBlue, Surface::Paint);       // 1 m block
        b.Box({4.8f, 1.10f, z}, {1.4f, 1.10f, 0.25f}, kDark);                       // cover wall
        b.Box({0.0f, 0.55f, z - 4.0f}, {5.0f, 0.55f, 0.15f}, kConcrete);            // waist-high wall
    }

    // --- 6. Pick-up station: the same objects at floor, knee, table and shoulder height ----
    {
        const float x = 9.0f, z = -7.0f;
        b.Label({x, 2.4f, z}, "PICK UP  floor / low / table / high");
        b.Marker("pickup", {x, 0.0f, z + 2.2f}, kPi);
        b.Table({x - 3.0f, 0.0f, z}, 0.45f, 0.7f, 0.4f);
        b.Table({x, 0.0f, z}, 0.80f, 0.9f, 0.45f);
        b.Table({x + 3.2f, 0.0f, z}, 1.12f, 0.7f, 0.4f);
        b.Prop(PropLibrary::Ball(), {x - 3.3f, 0.45f + 0.12f, z});
        b.Prop(PropLibrary::Brick(), {x - 2.7f, 0.45f + 0.04f, z});
        b.Prop(PropLibrary::Pistol(), {x - 0.5f, 0.80f + 0.03f, z}, glm::angleAxis(Radians(90.0f), glm::vec3(0, 0, 1)));
        b.Prop(PropLibrary::Can(), {x + 0.15f, 0.80f + 0.07f, z});
        b.Prop(PropLibrary::Bottle(), {x + 0.5f, 0.80f + 0.14f, z + 0.1f});
        b.Prop(PropLibrary::SmallBox(), {x + 0.5f, 0.80f + 0.10f, z - 0.25f});
        b.Prop(PropLibrary::Rifle(), {x + 3.2f, 1.12f + 0.03f, z}, glm::angleAxis(Radians(90.0f), glm::vec3(0, 1, 0)) * glm::angleAxis(Radians(90.0f), glm::vec3(0, 0, 1)));
        b.Prop(PropLibrary::Can(), {x + 3.6f, 1.12f + 0.07f, z + 0.2f});
        // On the floor.
        b.Prop(PropLibrary::Ball(), {x - 1.5f, 0.12f, z + 1.2f});
        b.Prop(PropLibrary::Brick(), {x - 0.8f, 0.04f, z + 1.3f});
        b.Prop(PropLibrary::Bottle(), {x + 1.4f, 0.14f, z + 1.2f});
        b.Prop(PropLibrary::Crate(), {x + 2.2f, 0.19f, z + 1.6f});
        b.Prop(PropLibrary::Crate(), {x - 4.6f, 0.19f, z + 1.4f});
        b.Prop(PropLibrary::SmallBox(), {x + 0.4f, 0.10f, z + 1.4f});
    }

    // --- 7. Shooting range: people and props down-range, shooting towards -Z ---------------
    {
        const float x = -12.0f, z = -8.0f;
        b.Label({x, 2.6f, z}, "RANGE  shoot standing / moving / crouched");
        b.Marker("range", {x, 0.0f, z + 1.0f}, kPi);
        b.Line({x, 0.0f, z}, 5.0f, 0.06f, kRed);
        b.Box({x - 5.4f, 1.0f, z - 14.0f}, {0.15f, 1.0f, 16.0f}, kDark);
        b.Box({x + 5.4f, 1.0f, z - 14.0f}, {0.15f, 1.0f, 16.0f}, kDark);
        b.Box({x, 2.0f, z - 30.5f}, {5.6f, 2.0f, 0.4f}, kDark * 1.3f);  // backstop
        // Shelf with cans and bottles at 8 m.
        b.Table({x + 3.2f, 0.0f, z - 8.0f}, 1.0f, 1.2f, 0.25f);
        for (int i = 0; i < 5; ++i) b.Prop(i % 2 ? PropLibrary::Bottle() : PropLibrary::Can(), {x + 2.4f + 0.4f * static_cast<float>(i), 1.0f + (i % 2 ? 0.14f : 0.07f), z - 8.0f});
        b.Prop(PropLibrary::Barrel(), {x - 3.6f, 0.45f, z - 12.0f});
        b.Prop(PropLibrary::Barrel(), {x - 2.8f, 0.45f, z - 12.6f});
        b.Prop(PropLibrary::Crate(), {x - 3.2f, 1.08f, z - 12.3f});
        // Target boards.
        for (int i = 0; i < 3; ++i) b.Box({x - 3.0f + 3.0f * static_cast<float>(i), 1.1f, z - 29.6f}, {0.5f, 0.8f, 0.05f}, kWhite, Surface::Paint);
        // People standing in the lane.
        L.npcs.push_back({{x - 0.8f, 0.0f, z - 8.0f}, 0.0f, NpcBehaviour::Idle, {}, {0.75f, 0.30f, 0.25f}});
        L.npcs.push_back({{x + 0.9f, 0.0f, z - 14.0f}, 0.0f, NpcBehaviour::Idle, {}, {0.25f, 0.45f, 0.75f}});
        L.npcs.push_back({{x - 0.2f, 0.0f, z - 21.0f}, 0.0f, NpcBehaviour::Patrol, {{x - 3.5f, 0.0f, z - 21.0f}, {x + 3.5f, 0.0f, z - 21.0f}}, {0.30f, 0.65f, 0.35f}});
        b.Marker("range_npc", {x - 0.8f, 0.0f, z - 8.0f}, 0.0f);
    }

    // --- 8. Physics pile: things to push, throw and shoot ------------------------------------
    {
        const float x = 0.0f, z = 22.0f;
        b.Label({x, 2.8f, z}, "PHYSICS  push / throw / knock over");
        b.Marker("pile", {x, 0.0f, z - 4.0f}, 0.0f);
        for (int layer = 0; layer < 3; ++layer) {
            for (int i = 0; i < 3 - layer; ++i) {
                b.Prop(PropLibrary::Crate(), {x - 0.5f + 0.47f * static_cast<float>(i) + 0.23f * static_cast<float>(layer), 0.19f + 0.365f * static_cast<float>(layer), z});
            }
        }
        b.Prop(PropLibrary::BigCrate(), {x + 3.0f, 0.46f, z});
        b.Prop(PropLibrary::BigCrate(), {x + 3.0f, 1.38f, z});
        b.Prop(PropLibrary::Barrel(), {x - 3.0f, 0.45f, z + 0.5f});
        for (int i = 0; i < 5; ++i) b.Prop(PropLibrary::Ball(), {x - 1.0f + 0.5f * static_cast<float>(i), 0.12f, z - 2.0f});
        for (int i = 0; i < 3; ++i) b.Prop(PropLibrary::Brick(), {x + 1.0f + 0.3f * static_cast<float>(i), 0.04f, z - 2.4f});
        // Bystanders to throw things at.
        L.npcs.push_back({{x - 5.0f, 0.0f, z - 1.0f}, Radians(90.0f), NpcBehaviour::Talk, {}, {0.70f, 0.60f, 0.25f}});
        L.npcs.push_back({{x - 3.8f, 0.0f, z - 1.0f}, Radians(-90.0f), NpcBehaviour::Talk, {}, {0.55f, 0.30f, 0.65f}});
    }

    // --- 9. Reactions: a pad to shove people on, and drops of 0.4 to 10 m ---------------------
    {
        const float x = -36.0f;
        b.Label({x, 3.0f, -30.0f}, "REACTIONS  shove / stagger / fall");
        b.Line({x, 0.0f, -30.0f}, 3.0f, 3.0f, kOrange * 0.6f);
        b.Line({x, 0.0f, -30.0f}, 0.4f, 0.4f, kYellow);
        b.Marker("shove", {x, 0.0f, -30.0f}, 0.0f);
        // Towers along -X, stepped off towards +X onto open floor. Each top has a marker a step
        // from its edge, facing it.
        const float heights[5] = {0.4f, 1.0f, 2.5f, 5.0f, 10.0f};
        const char* names[5]   = {"drop0_4", "drop1", "drop2_5", "drop5", "drop10"};
        const char* labels[5]  = {"0.4 m", "1 m", "2.5 m", "5 m", "10 m"};
        for (int i = 0; i < 5; ++i) {
            float z = -20.0f + 8.0f * static_cast<float>(i), h = heights[i];
            b.Box({x - 4.0f, h * 0.5f, z}, {1.5f, h * 0.5f, 1.5f}, i % 2 ? kConcrete : kConcrete * 0.85f);
            b.Line({x - 2.55f, h, z}, 0.04f, 1.5f, kYellow);
            b.Label({x - 4.0f, h + 1.2f, z}, labels[i]);
            b.Marker(names[i], {x - 3.1f, h, z}, Radians(90.0f));
            // Distance lines on the floor below, every metre from the edge.
            for (int k = 1; k <= 4; ++k) b.Line({x - 2.5f + static_cast<float>(k), 0.0f, z}, 0.03f, 1.2f, k % 2 ? kWhite : kOrange);
        }
    }

    // --- 10. A walker doing laps near the spawn ----------------------------------------------
    L.npcs.push_back({{7.0f, 0.0f, 3.0f}, 0.0f, NpcBehaviour::Patrol, {{7.0f, 0.0f, 3.0f}, {7.0f, 0.0f, -3.0f}, {-5.0f, 0.0f, -3.0f}, {-5.0f, 0.0f, 3.0f}}, {0.35f, 0.35f, 0.38f}});
    // --- 11. The bridge to the cars ---------------------------------------------------------------
    // The gym floor ends at its east wall (x = 46) and the proving ground begins at kProvingGroundX:
    // between the two gates there was nothing to stand on, and the cars could not be reached on
    // foot. A deck as wide as the gates, level with both floors, with a parapet on each side.
    {
        const float x0 = 46.0f, x1 = kProvingGroundX, mid = 0.5f * (x0 + x1), half = 0.5f * (x1 - x0);
        const glm::vec3 kDeck{0.42f, 0.40f, 0.36f};
        b.Box({mid, -0.5f, 0.0f}, {half, 0.5f, 8.0f}, kDeck, Surface::Floor);
        for (float side : {-1.0f, 1.0f}) {
            b.Box({mid, 0.6f, side * 8.2f}, {half - 0.4f, 0.6f, 0.2f}, kDark).climbable = false;  // parapet, between the two walls' ends; a drop behind
            b.Line({mid, 0.0f, side * 7.6f}, half, 0.08f, kYellow);                   // edge lines
        }
        b.Label({x0, 3.0f, 0.0f}, "BRIDGE TO THE CARS");
        b.Marker("bridge", {x0 - 4.0f, 0.0f, 0.0f}, Radians(90.0f));
    }
    // --- 12. Climb and vault course ---------------------------------------------------------
    // Lanes side by side along the north wall, each run towards +Z: start line 7 m from the
    // obstacle's face (marker "trav_<lane>"), a standing mark 0.7 m from it ("trav_<lane>_near"),
    // floor lines every metre in front. Ledges to mantle (0.5 - 1.5 m) and to climb (1.75 - 2.9 m),
    // one too high, thin walls to hurdle (0.6 - 1.2 m, and a thick one), a ledge under a low
    // ceiling, a ledge met at an angle, and two steps one behind the other.
    {
        const float zFace = 34.0f, zStart = zFace - 7.0f, gap = 3.6f, halfW = 1.2f;
        b.Label({-12.0f, 4.6f, zStart - 1.0f}, "CLIMB & VAULT  jump at an obstacle");
        b.Marker("parkour", {-12.0f, 0.0f, zStart - 1.0f}, 0.0f);
        struct Lane {
            const char* name;
            const char* label;
            float       height, depth;  // depth along +Z: thin walls are hurdled, deep ledges stood on
        };
        const Lane lanes[] = {
            {"mantle0_5", "0.5 m", 0.5f, 6.0f},   {"mantle0_75", "0.75 m", 0.75f, 6.0f}, {"mantle1", "1 m", 1.0f, 6.0f},
            {"mantle1_25", "1.25 m", 1.25f, 6.0f}, {"mantle1_5", "1.5 m", 1.5f, 6.0f},   {"climb1_75", "1.75 m", 1.75f, 6.0f},
            {"climb2", "2 m", 2.0f, 6.0f},         {"climb2_5", "2.5 m", 2.5f, 6.0f},     {"climb2_9", "2.9 m", 2.9f, 6.0f},
            {"toohigh", "3.4 m  too high", 3.4f, 6.0f}, {"hurdle0_6", "wall 0.6 m", 0.6f, 0.25f}, {"hurdle0_9", "wall 0.9 m", 0.9f, 0.25f},
            {"hurdle1", "wall 1 m", 1.0f, 0.25f},  {"hurdle1_2", "wall 1.2 m", 1.2f, 0.25f}, {"hurdle_thick", "wall 1 m, 0.5 thick", 1.0f, 0.5f},
            {"ceiling", "1 m, ceiling above", 1.0f, 6.0f}, {"steps", "0.75 m then 1.5 m", 0.75f, 1.6f}, {"angled", "1 m at 35 deg", 1.0f, 6.0f},
        };
        float x = -42.0f;
        for (const Lane& ln : lanes) {
            const std::string name = ln.name;
            glm::vec3 col = ln.depth < 1.0f ? kWood : ln.height > 3.0f ? kRed * 0.8f : ln.height > 1.6f ? kConcrete * 0.85f : kConcrete;
            if (name == "angled") {
                // Turned 35 degrees about the middle of its front face: met at an angle. Last lane,
                // so the turned block reaches out over open floor, not into a neighbour.
                glm::quat q = glm::angleAxis(Radians(35.0f), kUp);
                glm::vec3 c = glm::vec3(x, ln.height * 0.5f, zFace) + q * glm::vec3(0.0f, 0.0f, ln.depth * 0.5f);
                b.Box(c, {halfW, ln.height * 0.5f, ln.depth * 0.5f}, col, Surface::Concrete, q);
            } else {
                b.Box({x, ln.height * 0.5f, zFace + ln.depth * 0.5f}, {halfW, ln.height * 0.5f, ln.depth * 0.5f}, col, ln.depth < 1.0f ? Surface::Wood : Surface::Concrete);
            }
            if (name == "ceiling") b.Box({x, ln.height + 1.0f + 0.1f, zFace + 0.5f}, {halfW + 0.3f, 0.1f, 2.5f}, kDark);  // 1.0 m of room above the top
            if (name == "steps") b.Box({x, 0.75f, zFace + 1.6f + 1.5f}, {halfW, 0.75f, 1.5f}, kConcrete * 0.9f);    // 1.5 m block right behind
            b.Label({x, std::min(ln.height, 3.0f) + 1.0f, zFace - 0.3f}, ln.label);
            b.Marker("trav_" + name, {x, 0.0f, zStart}, 0.0f);
            b.Marker("trav_" + name + "_near", {x, 0.0f, zFace - 0.7f}, 0.0f);
            for (int k = 1; k <= 6; ++k) b.Line({x, 0.0f, zFace - static_cast<float>(k)}, halfW * 0.8f, 0.025f, k % 2 ? kWhite : kOrange);
            x += gap;
        }
    }

    AddProvingGround(L, kProvingGroundX);
    return L;
}

}  // namespace loco
