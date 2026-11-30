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
    // A box from its lower and upper corners.
    LevelBox& Span(const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& color, Surface surface = Surface::Concrete, bool collide = true) {
        return Box(0.5f * (lo + hi), 0.5f * (hi - lo), color, surface, kQuatIdentity, collide);
    }
    // Lit and not solid: a lamp's shade, an LED strip, a screen.
    LevelBox& Glow(const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& color, const glm::vec3& glow) {
        LevelBox& b = Span(lo, hi, color, Surface::Paint, false);
        b.glow      = glow;
        return b;
    }
    // Solid and not drawn (glass, the one collider behind a row of bars); never climbed.
    void Pane(const glm::vec3& lo, const glm::vec3& hi) {
        LevelBox& b = Span(lo, hi, glm::vec3(0.5f), Surface::Paint, true);
        b.visible   = false;
        b.climbable = false;
    }
    void Lamp(const glm::vec3& pos, const glm::vec3& color, float intensity, float range) { L.lights.push_back({pos, color, intensity, range}); }
    // A lamp that lights a cone: straight down unless told, `cone` degrees to either side.
    LevelLight& Spot(const glm::vec3& pos, const glm::vec3& color, float intensity, float range, float cone, const glm::vec3& dir = glm::vec3(0.0f, -1.0f, 0.0f)) {
        L.lights.push_back({pos, color, intensity, range, dir, cone});
        return L.lights.back();
    }
    // Round things. Disc: a cylinder that is drawn and not solid. Drum: what is solid of it, not
    // drawn: four boxes through the middle, 45 degrees apart, whose ends are the eight sides of
    // the octagon inside the circle. Round: both.
    LevelBox& Disc(const glm::vec3& base, float radius, float y0, float y1, const glm::vec3& color, Surface surface = Surface::Paint) {
        LevelBox& d = Box({base.x, base.y + 0.5f * (y0 + y1), base.z}, {radius, 0.5f * (y1 - y0), radius}, color, surface, kQuatIdentity, false);
        d.shape     = BoxShape::Cylinder;
        d.shade     = true;
        return d;
    }
    void Drum(const glm::vec3& base, float radius, float y0, float y1, bool climbable = true) {
        const float along = radius * std::cos(kPi / 8.0f), across = radius * std::sin(kPi / 8.0f);
        for (int k = 0; k < 4; ++k) {
            LevelBox& c = Box({base.x, base.y + 0.5f * (y0 + y1), base.z}, {along, 0.5f * (y1 - y0), across}, glm::vec3(0.5f), Surface::Paint,
                              glm::angleAxis(Radians(45.0f * static_cast<float>(k)), kUp), true);
            c.visible   = false;
            c.climbable = climbable;
        }
    }
    void Round(const glm::vec3& base, float radius, float y0, float y1, const glm::vec3& color, Surface surface = Surface::Paint, bool climbable = true) {
        Disc(base, radius, y0, y1, color, surface);
        Drum(base, radius, y0, y1, climbable);
    }
    // A ball, drawn and not solid (a lamp's globe, a vase).
    LevelBox& Ball(const glm::vec3& centre, float radius, const glm::vec3& color, const glm::vec3& glow = glm::vec3(0.0f), Surface surface = Surface::Paint) {
        LevelBox& s = Box(centre, glm::vec3(radius), color, surface, kQuatIdentity, false);
        s.shape     = BoxShape::Sphere;
        s.glow      = glow;
        s.shade     = glm::length(glow) <= 0.0f;
        return s;
    }
    // A pipe along +Z: `n` slabs round a circle of inner radius `r` about (x, y), from z0 to z1.
    void Pipe(float x, float y, float z0, float z1, float r, float thick, int n, const glm::vec3& color) {
        const float w = 2.0f * (r + thick) * std::tan(kPi / static_cast<float>(n));
        for (int i = 0; i < n; ++i) {
            const float     a = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(n);
            const glm::vec3 radial(std::sin(a), std::cos(a), 0.0f);
            LevelBox&       b = Box(glm::vec3(x, y, 0.5f * (z0 + z1)) + radial * (r + 0.5f * thick), {0.5f * w, 0.5f * thick, 0.5f * (z1 - z0)},
                                    i % 2 ? color : color * 0.93f, Surface::Cast, glm::angleAxis(-a, glm::vec3(0.0f, 0.0f, 1.0f)));
            b.climbable = false;
        }
    }
    // A pad that takes the player to marker `to`: a lit ring on the floor and a frame over it.
    void Portal(const std::string& name, const glm::vec3& pos, const std::string& to, const std::string& label, const glm::vec3& tint) {
        L.portals.push_back({name, pos, 0.55f, to});
        const float r = 0.6f, w = 0.05f;
        for (int s = -1; s <= 1; s += 2) {
            Glow(pos + glm::vec3(-r, 0.0f, s * r - w), pos + glm::vec3(r, 0.012f, s * r + w), tint, tint * 2.5f);
            Glow(pos + glm::vec3(s * r - w, 0.0f, -r), pos + glm::vec3(s * r + w, 0.012f, r), tint, tint * 2.5f);
        }
        Glow(pos + glm::vec3(-0.35f, 0.0f, -0.35f), pos + glm::vec3(0.35f, 0.006f, 0.35f), tint * 0.5f, tint * 0.6f);
        if (!label.empty()) Label(pos + glm::vec3(0.0f, 2.3f, 0.0f), label);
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

// ---------------------------------------------------------------------------------------------
// A flat by the sea, on the 10th floor of a tower, by day: one room for cooking, eating and
// sitting, a hall to the front door, a balcony over the beach. At the sizes such rooms have, so
// that a body meets what it meets at home: 7.4 x 6.8 m under a 2.7 m ceiling, a 1.2 m hall,
// worktops at 0.92 m with 1.05 m between the run and the island, a table at 0.75 m, seats at
// 0.44 m, a 1.1 m glass railing. Solid all round but the balcony (the neighbours' flats): the
// baked light has no way in but the windows.
// In its own frame: x to the right, z towards the sea, y up, the floor at 0; the front door at
// z = -3.6.
// ---------------------------------------------------------------------------------------------
void AddApartment(Level& L, const glm::vec3& O) {
    Builder     b{L};
    const auto  P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    const float W = 7.4f, D = 6.8f, H = 2.7f;        // the room, inside: width (x), depth (z), height
    const float hx0 = 5.7f, hx1 = 6.9f, hz = -3.6f;  // the hall: from x to x, and its far end
    const float T = 0.15f;                           // walls
    const glm::vec3 kStone{0.74f, 0.69f, 0.60f}, kWall{0.84f, 0.82f, 0.78f}, kCabinet{0.050f, 0.075f, 0.125f}, kQuartz{0.88f, 0.88f, 0.86f};
    const glm::vec3 kBrass{0.80f, 0.58f, 0.24f}, kOak{0.50f, 0.34f, 0.19f}, kWalnut{0.26f, 0.15f, 0.08f}, kSofa{0.50f, 0.48f, 0.45f};
    const glm::vec3 kOchre{0.62f, 0.42f, 0.12f}, kTerracotta{0.62f, 0.27f, 0.16f}, kNavy{0.07f, 0.11f, 0.22f}, kCream{0.78f, 0.74f, 0.66f};
    const glm::vec3 kBlack{0.03f, 0.03f, 0.035f}, kSteel{0.72f, 0.72f, 0.75f}, kFrame{0.10f, 0.10f, 0.11f}, kLeaf{0.10f, 0.34f, 0.14f};
    const glm::vec3 kWarm{1.0f, 0.84f, 0.66f}, kLed{3.0f, 2.85f, 2.6f};
    auto wall = [&](const glm::vec3& lo, const glm::vec3& hi) { b.Span(lo, hi, kWall, Surface::Plaster).climbable = false; };
    // A detail that is drawn and not solid.
    auto trim = [&](const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& color, Surface s = Surface::Paint) -> LevelBox& { return b.Span(lo, hi, color, s, false); };

    {
        LevelZone zone{"apartment", O + glm::vec3(-90.0f, -40.0f, -90.0f), O + glm::vec3(90.0f, 60.0f, 640.0f)};
        zone.bands        = false;
        zone.openSky      = true;
        // Probes half a spacing either side of each wall (the walls stand on whole half metres
        // but the right one, at 7.4, where the last probe inside is 15 cm from it).
        zone.probeMin     = O + glm::vec3(-0.5f, 0.0f, -4.0f);
        zone.probeMax     = O + glm::vec3(8.0f, H, 9.0f);
        zone.probeSpacing = {0.5f, 0.45f, 0.5f};
        zone.haze         = 0.004f;
        zone.skyLight     = 1.2f;
        zone.exposure     = 1.1f;   // indoors the eye opens up: the view outside goes bright
        L.zones.push_back(zone);
    }
    b.Label(P(6.3f, 2.25f, -2.9f), "EXIT  back to the test level");
    b.Portal("apartment_exit", P(6.3f, 0.0f, -2.9f), "apartment_door", "", {0.3f, 0.8f, 1.0f});
    b.Marker("apartment", P(6.3f, 0.0f, -1.3f), 0.0f);
    b.Marker("apartment_kitchen", P(1.15f, 0.0f, 3.0f), Radians(-90.0f));   // in the aisle, facing the run of worktop
    b.Marker("apartment_island", P(3.5f, 0.0f, 3.4f), Radians(-90.0f));     // on the room's side, facing the island
    b.Marker("apartment_sofa", P(4.95f, 0.0f, 4.45f), Radians(-90.0f));     // facing the sofa's front
    b.Marker("apartment_balcony", P(2.1f, 0.0f, 7.4f), 0.0f);               // out of the sliding door, facing the railing
    b.Marker("apartment_hall", P(6.3f, 0.0f, 0.4f), kPi);                   // in the hall's mouth, facing the front door

    // --- The tower under it, its neighbours, the beach and the sea -----------------------------
    b.Span(P(-6.0f, -O.y, -9.0f), P(W + 6.0f, -0.3f, D + T), {0.72f, 0.71f, 0.68f}, Surface::Cast).climbable = false;
    for (int i = 1; i < 10; ++i) trim(P(-6.05f, -O.y + 3.0f * i - 0.15f, -9.05f), P(W + 6.05f, -O.y + 3.0f * i, D + T + 0.05f), {0.55f, 0.55f, 0.53f});
    b.Span(P(-34.0f, -O.y, -8.0f), P(-20.0f, 12.0f, 8.0f), {0.78f, 0.74f, 0.66f}).climbable = false;
    b.Span(P(30.0f, -O.y, -12.0f), P(46.0f, 22.0f, 9.0f), {0.62f, 0.66f, 0.70f}).climbable = false;
    b.Span({O.x - 70.0f, -0.5f, O.z - 40.0f}, {O.x + 70.0f, 0.0f, O.z + 20.0f}, {0.20f, 0.20f, 0.21f}, Surface::Asphalt);  // the street
    b.Span({O.x - 120.0f, -0.5f, O.z + 20.0f}, {O.x + 90.0f, 0.0f, O.z + 46.0f}, {0.80f, 0.72f, 0.55f}, Surface::Rubber);  // sand
    b.Span({O.x - 250.0f, -0.6f, O.z + 46.0f}, {O.x + 90.0f, -0.1f, O.z + 620.0f}, {0.04f, 0.20f, 0.30f}, Surface::Water);  // the sea
    // The flats beside, behind and above: solid (what a building is round one flat).
    wall(P(-6.0f, -0.3f, -T), P(-T, H + 3.0f, D + T));                 // left of the room
    wall(P(W + T, -0.3f, -9.0f), P(W + 6.0f, H + 3.0f, D + T));        // right of the room and of the hall
    wall(P(-6.0f, -0.3f, -9.0f), P(hx0 - T, H + 3.0f, -T));            // behind the room, left of the hall
    wall(P(hx0 - T, -0.3f, -9.0f), P(W + T, H + 3.0f, hz - T));        // behind the hall
    wall(P(-6.0f, H + 0.2f, -9.0f), P(W + 6.0f, H + 3.0f, D + T));     // above

    // --- Shell ---------------------------------------------------------------------------------
    b.Span(P(-T, -0.3f, -T), P(W + T, 0.0f, D + T), kStone, Surface::Stone);             // the room's floor
    b.Span(P(hx0, -0.3f, hz), P(hx1, 0.0f, -T), kStone, Surface::Stone);                 // the hall's
    wall(P(-T, H, -T), P(W + T, H + 0.2f, D + T));                                       // ceilings
    wall(P(hx0 - T, H, hz - T), P(hx1 + T, H + 0.2f, -T));
    wall(P(-T, 0.0f, -T), P(hx0, H, 0.0f));          // back wall, left of the hall
    wall(P(hx1, 0.0f, -T), P(W + T, H, 0.0f));       // ... and right of it
    wall(P(-T, 0.0f, 0.0f), P(0.0f, H, D));          // left
    wall(P(W, 0.0f, 0.0f), P(W + T, H, D));          // right
    wall(P(-T, 0.0f, D), P(0.9f, H, D + T));         // the sea wall: solid by the kitchen ...
    wall(P(0.9f, 2.35f, D), P(W + T, H, D + T));     // ... and over the sliding door and the glass
    wall(P(hx0 - T, 0.0f, hz - T), P(hx0, H, -T));   // the hall
    wall(P(hx1, 0.0f, hz - T), P(hx1 + T, H, -T));
    wall(P(hx0, 0.0f, hz - T), P(hx1, H, hz));
    // The sea wall's glazing: the sliding door stands open (x 0.9 to 3.3), fixed glass beyond.
    for (float x : {0.9f, 3.3f, 4.65f, 6.0f, W - 0.03f}) b.Span(P(x - 0.03f, 0.0f, D), P(x + 0.03f, 2.35f, D + T), kFrame, Surface::Metal).climbable = false;
    trim(P(0.9f, 2.29f, D), P(W, 2.35f, D + T), kFrame, Surface::Metal);
    trim(P(3.3f, 0.0f, D), P(W, 0.05f, D + T), kFrame, Surface::Metal);
    trim(P(3.36f, 0.05f, D + 0.10f), P(3.41f, 2.29f, D + 0.14f), kFrame, Surface::Metal);  // the door's leaf, slid behind the first pane
    trim(P(4.54f, 0.05f, D + 0.10f), P(4.59f, 2.29f, D + 0.14f), kFrame, Surface::Metal);
    b.Pane(P(3.3f, 0.0f, D + 0.05f), P(W, 2.29f, D + 0.10f));
    trim(P(0.06f, 0.05f, D - 0.22f), P(0.72f, 2.32f, D - 0.04f), kCream, Surface::Fabric).bevel = 0.05f;  // the curtain, drawn back
    // Balcony: decking, a glass railing 1.1 m high on steel posts, a small table and two chairs.
    const float by = -0.02f, bz0 = D + T, bz1 = D + T + 1.5f;
    b.Span(P(-T, -0.3f, bz0), P(W + T, by, bz1), {0.42f, 0.33f, 0.25f}, Surface::Grain);
    auto railing = [&](const glm::vec3& lo, const glm::vec3& hi) {
        b.Pane(lo, {hi.x, lo.y + 1.08f, hi.z});
        b.Span({lo.x, lo.y + 1.05f, lo.z}, {hi.x, lo.y + 1.10f, hi.z}, kSteel, Surface::Metal).climbable = false;
    };
    railing(P(-T, by, bz1 - 0.05f), P(W + T, by, bz1));
    railing(P(-T, by, bz0), P(-T + 0.05f, by, bz1));
    railing(P(W + T - 0.05f, by, bz0), P(W + T, by, bz1));
    for (float x = -T + 0.02f; x < W + T; x += 1.5f) trim(P(x - 0.02f, by, bz1 - 0.045f), P(x + 0.02f, by + 1.05f, bz1 - 0.005f), kSteel, Surface::Metal);
    b.Round(P(6.3f, by, 7.75f), 0.30f, 0.50f, 0.54f, kOak, Surface::Grain);
    b.Disc(P(6.3f, by, 7.75f), 0.03f, 0.0f, 0.50f, kBlack, Surface::Metal);
    b.Disc(P(6.3f, by, 7.75f), 0.20f, 0.0f, 0.02f, kBlack, Surface::Metal);
    for (float x : {5.55f, 7.02f}) {
        b.Span(P(x - 0.24f, by, 7.50f), P(x + 0.24f, by + 0.42f, 8.0f), kCream, Surface::Fabric).bevel = 0.03f;
        b.Span(P(x - 0.24f, by + 0.42f, 7.50f), P(x + 0.24f, by + 0.80f, 7.58f), kCream * 0.94f, Surface::Fabric).bevel = 0.03f;
    }

    // --- Kitchen, along the left wall ------------------------------------------------------------
    // The fridge: a hollow column, shelves and a light inside (its door is put on by the
    // interactables). Beside it the oven tower. Both to 2.3 m, a bulkhead above.
    const glm::vec3 kInside{0.84f, 0.86f, 0.88f};
    b.Span(P(0.0f, 0.0f, 0.05f), P(0.03f, 2.3f, 0.70f), kInside).climbable = false;                  // back
    b.Span(P(0.03f, 0.0f, 0.05f), P(0.60f, 2.3f, 0.08f), kCabinet, Surface::Paint).climbable = false;  // sides
    b.Span(P(0.03f, 0.0f, 0.67f), P(0.60f, 2.3f, 0.70f), kCabinet, Surface::Paint).climbable = false;
    b.Span(P(0.03f, 0.0f, 0.08f), P(0.60f, 0.74f, 0.67f), kCabinet, Surface::Paint).climbable = false;  // the freezer drawer below
    b.Span(P(0.03f, 2.22f, 0.08f), P(0.60f, 2.3f, 0.67f), kCabinet, Surface::Paint).climbable = false;
    trim(P(0.03f, 0.74f, 0.08f), P(0.05f, 2.22f, 0.67f), kInside);
    for (float y : {1.10f, 1.45f, 1.80f}) trim(P(0.04f, y, 0.085f), P(0.52f, y + 0.012f, 0.665f), {0.75f, 0.80f, 0.84f});
    b.Glow(P(0.06f, 2.20f, 0.12f), P(0.40f, 2.215f, 0.63f), {1.0f, 1.0f, 1.0f}, {1.2f, 1.25f, 1.3f});
    for (int i = 0; i < 3; ++i) b.Disc(P(0.20f + 0.11f * i, 1.112f, 0.22f + 0.13f * i), 0.033f, 0.0f, 0.12f, i == 1 ? kTerracotta : glm::vec3(0.75f, 0.76f, 0.78f), Surface::Metal);
    for (int i = 0; i < 2; ++i) b.Disc(P(0.22f + 0.14f * i, 1.462f, 0.48f - 0.2f * i), 0.04f, 0.0f, 0.24f, {0.10f, 0.30f, 0.16f});
    trim(P(0.10f, 0.76f, 0.14f), P(0.46f, 0.92f, 0.60f), {0.80f, 0.82f, 0.80f});   // a crisper drawer
    b.Span(P(0.0f, 0.0f, 0.70f), P(0.62f, 2.3f, 1.35f), kCabinet, Surface::Paint).climbable = false;  // the oven tower
    trim(P(0.62f, 0.78f, 0.76f), P(0.628f, 1.38f, 1.29f), {0.015f, 0.015f, 0.018f}, Surface::Metal);      // the oven's glass
    trim(P(0.628f, 1.30f, 0.80f), P(0.655f, 1.32f, 1.25f), kBrass, Surface::Metal);
    trim(P(0.62f, 0.02f, 0.085f), P(0.625f, 0.72f, 0.665f), kCabinet * 1.35f);                            // the freezer drawer's front
    trim(P(0.625f, 0.62f, 0.14f), P(0.652f, 0.64f, 0.61f), kBrass, Surface::Metal);
    wall(P(0.0f, 2.3f, 0.0f), P(0.62f, H, 1.35f));
    wall(P(0.0f, 2.3f, 1.35f), P(0.35f, H, 4.4f));
    // The run: cabinets with brass handles, a quartz top at 0.92 m, a hob, a coffee machine.
    b.Span(P(0.0f, 0.0f, 1.35f), P(0.60f, 0.88f, 4.4f), kCabinet, Surface::Paint);
    b.Span(P(0.0f, 0.88f, 1.35f), P(0.62f, 0.92f, 4.4f), kQuartz, Surface::Slab).bevel = 0.004f;
    for (float z = 1.35f; z < 4.39f; z += 0.61f) {
        trim(P(0.60f, 0.10f, z - 0.003f), P(0.603f, 0.88f, z + 0.003f), kBlack);
        trim(P(0.603f, 0.76f, z + 0.12f), P(0.628f, 0.775f, z + 0.49f), kBrass, Surface::Metal);
    }
    trim(P(0.0f, 0.0f, 1.35f), P(0.56f, 0.10f, 4.4f), kBlack);                                  // the plinth
    trim(P(0.06f, 0.92f, 2.05f), P(0.56f, 0.926f, 2.85f), {0.012f, 0.012f, 0.014f}, Surface::Slab);  // the hob
    for (int i = 0; i < 4; ++i) {
        LevelBox& ring = b.Box(P(0.19f + 0.24f * (i % 2), 0.927f, 2.26f + 0.38f * (i / 2)), {0.085f, 0.0008f, 0.085f}, {0.20f, 0.20f, 0.21f}, Surface::Paint, kQuatIdentity, false);
        ring.shape     = BoxShape::Cylinder;
    }
    b.Span(P(0.08f, 0.92f, 3.70f), P(0.46f, 1.34f, 4.05f), {0.10f, 0.10f, 0.11f}, Surface::Metal).bevel = 0.012f;  // the coffee machine
    b.Glow(P(0.46f, 1.20f, 3.80f), P(0.465f, 1.26f, 3.90f), {0.2f, 0.6f, 0.9f}, {0.4f, 1.2f, 2.0f});
    b.Span(P(0.46f, 0.92f, 3.80f), P(0.60f, 0.935f, 3.95f), kSteel, Surface::Metal).climbable = false;  // its drip tray, out in front
    trim(P(0.12f, 0.92f, 3.18f), P(0.34f, 1.12f, 3.42f), kSteel, Surface::Metal).bevel = 0.02f;  // a toaster
    // Wall units, light under them, a quartz splashback.
    b.Span(P(0.0f, 1.50f, 1.35f), P(0.35f, 2.3f, 4.4f), kCabinet, Surface::Paint).climbable = false;
    for (float z = 1.96f; z < 4.39f; z += 0.61f) trim(P(0.35f, 1.50f, z - 0.003f), P(0.353f, 2.3f, z + 0.003f), kBlack);
    b.Glow(P(0.04f, 1.488f, 1.40f), P(0.30f, 1.50f, 4.35f), {0.9f, 0.9f, 0.9f}, kLed * 0.8f);
    trim(P(0.0f, 0.92f, 1.35f), P(0.012f, 1.50f, 4.4f), kQuartz, Surface::Slab);
    b.Spot(P(0.26f, 1.47f, 2.2f), {0.95f, 0.97f, 1.0f}, 1.1f, 2.4f, 78.0f);
    b.Spot(P(0.26f, 1.47f, 3.6f), {0.95f, 0.97f, 1.0f}, 1.1f, 2.4f, 78.0f);
    // The island: a quartz top over cabinets, a sink, a strip of light at its foot, two stools.
    b.Span(P(1.70f, 0.0f, 1.74f), P(2.54f, 0.88f, 3.86f), kCabinet, Surface::Paint);
    b.Span(P(1.67f, 0.88f, 1.70f), P(2.57f, 0.92f, 3.90f), kQuartz, Surface::Slab).bevel = 0.004f;
    trim(P(1.90f, 0.92f, 2.50f), P(2.34f, 0.924f, 3.00f), {0.42f, 0.43f, 0.45f}, Surface::Metal);
    trim(P(1.80f, 0.92f, 2.73f), P(1.84f, 1.24f, 2.77f), kBrass, Surface::Metal);
    trim(P(1.80f, 1.20f, 2.73f), P(2.04f, 1.24f, 2.77f), kBrass, Surface::Metal);
    for (float x : {1.705f, 2.515f}) b.Glow(P(x, 0.0f, 1.76f), P(x + 0.02f, 0.012f, 3.84f), {0.9f, 0.9f, 0.9f}, kLed * 0.6f);
    for (float z : {2.10f, 2.80f}) {
        const glm::vec3 s = P(2.97f, 0.0f, z);
        b.Disc(s, 0.17f, 0.0f, 0.02f, kBlack, Surface::Metal);
        b.Disc(s, 0.022f, 0.02f, 0.62f, kBlack, Surface::Metal);
        b.Disc(s, 0.19f, 0.62f, 0.68f, kOchre, Surface::Fabric);
        b.Drum(s, 0.19f, 0.0f, 0.68f, false);
    }
    for (float z : {2.25f, 3.35f}) {  // two pendants over the island
        const glm::vec3 p = P(2.12f, 0.0f, z);
        trim(p + glm::vec3(-0.004f, 1.95f, -0.004f), p + glm::vec3(0.004f, H, 0.004f), kBlack);
        b.Disc(p, 0.09f, 1.75f, 1.95f, kBlack, Surface::Metal);
        b.Ball(p + glm::vec3(0.0f, 1.76f, 0.0f), 0.045f, {1.0f, 0.95f, 0.85f}, {5.0f, 4.3f, 3.4f});
        b.Spot(p + glm::vec3(0.0f, 1.70f, 0.0f), kWarm, 2.6f, 4.0f, 62.0f);
    }
    b.Prop(PropLibrary::Can(), P(0.30f, 0.92f + 0.07f, 3.52f));
    b.Prop(PropLibrary::Bottle(), P(0.30f, 0.92f + 0.14f, 1.65f));
    b.Prop(PropLibrary::Pistol(), P(2.15f, 0.92f + 0.03f, 1.98f), glm::angleAxis(Radians(90.0f), glm::vec3(0, 0, 1)));
    b.Prop(PropLibrary::SmallBox(), P(2.20f, 0.92f + 0.10f, 2.75f));

    // --- Oak slats on the back wall, from the kitchen to the hall ---------------------------------
    trim(P(0.62f, 0.0f, 0.0f), P(hx0 - T, H, 0.012f), kOak * 0.28f);
    for (float x = 0.66f; x < hx0 - T - 0.05f; x += 0.12f) trim(P(x, 0.0f, 0.012f), P(x + 0.05f, H, 0.045f), kOak, Surface::Grain);

    // --- Hall: the front door, a closed door to a bedroom, a picture, one light --------------------
    trim(P(5.85f, 0.0f, hz), P(6.75f, 2.1f, hz + 0.04f), kWalnut, Surface::Grain);
    trim(P(5.80f, 0.0f, hz), P(5.85f, 2.15f, hz + 0.05f), kWall * 0.9f);
    trim(P(6.75f, 0.0f, hz), P(6.80f, 2.15f, hz + 0.05f), kWall * 0.9f);
    trim(P(5.80f, 2.10f, hz), P(6.80f, 2.15f, hz + 0.05f), kWall * 0.9f);
    trim(P(6.60f, 0.98f, hz + 0.04f), P(6.72f, 1.01f, hz + 0.10f), kSteel, Surface::Metal);
    trim(P(hx0, 0.0f, -2.75f), P(hx0 + 0.04f, 2.1f, -1.85f), kWall * 0.93f);          // the bedroom's door
    trim(P(hx0 + 0.04f, 0.98f, -1.98f), P(hx0 + 0.10f, 1.01f, -1.90f), kSteel, Surface::Metal);
    trim(P(hx1 - 0.03f, 1.00f, -2.35f), P(hx1, 2.00f, -1.25f), kBlack);               // a picture: fields of colour
    trim(P(hx1 - 0.035f, 1.05f, -2.30f), P(hx1 - 0.03f, 1.95f, -1.30f), kCream);
    trim(P(hx1 - 0.04f, 1.15f, -2.20f), P(hx1 - 0.035f, 1.60f, -1.70f), kNavy);
    trim(P(hx1 - 0.04f, 1.45f, -1.85f), P(hx1 - 0.035f, 1.85f, -1.40f), kOchre);
    {
        LevelBox& d = b.Box(P(6.3f, H - 0.004f, -1.8f), {0.045f, 0.004f, 0.045f}, glm::vec3(1.0f), Surface::Paint, kQuatIdentity, false);
        d.shape     = BoxShape::Cylinder;
        d.glow      = kLed * 1.2f;
        b.Spot(P(6.3f, H - 0.06f, -1.8f), kWarm, 3.0f, 4.5f, 55.0f);
    }

    // --- Dining: a round oak table, four tub chairs, a sideboard, shelves, a pendant ---------------
    const glm::vec3 table = P(4.4f, 0.0f, 1.75f);
    b.Disc(table, 0.60f, 0.71f, 0.75f, kOak, Surface::Grain);
    b.Disc(table, 0.055f, 0.03f, 0.71f, kBlack, Surface::Metal);
    b.Disc(table, 0.30f, 0.0f, 0.03f, kBlack, Surface::Metal);
    b.Drum(table, 0.60f, 0.0f, 0.75f);
    for (int i = 0; i < 4; ++i) {
        // On the floor under the seat's middle; the chair faces the table. Not climbed: nobody
        // vaults a dining chair.
        const float     yaw = Radians(45.0f + 90.0f * static_cast<float>(i));
        const glm::quat q   = glm::angleAxis(yaw, kUp);
        const glm::vec3 c   = table + q * glm::vec3(0.0f, 0.0f, -0.86f);
        b.Disc(c, 0.21f, 0.0f, 0.30f, kBlack, Surface::Metal);
        b.Disc(c, 0.27f, 0.30f, 0.46f, kOchre, Surface::Fabric);
        for (int k = -1; k <= 1; ++k) {
            const glm::quat r = q * glm::angleAxis(Radians(48.0f * static_cast<float>(k)), kUp);
            LevelBox&       p = b.Box(c + r * glm::vec3(0.0f, 0.63f, -0.25f), {0.115f, 0.18f, 0.025f}, kOchre, Surface::Fabric, r, false);
            p.shade           = true;
            p.bevel           = 0.02f;
        }
        LevelBox& seat = b.Box(c + glm::vec3(0.0f, 0.23f, 0.0f), {0.25f, 0.23f, 0.25f}, kOchre, Surface::Fabric, q);
        seat.visible   = false;
        seat.climbable = false;
        LevelBox& back = b.Box(c + q * glm::vec3(0.0f, 0.63f, -0.25f), {0.25f, 0.18f, 0.03f}, kOchre, Surface::Fabric, q);
        back.visible   = false;
        back.climbable = false;
    }
    trim(table + glm::vec3(-0.004f, 2.0f, -0.004f), table + glm::vec3(0.004f, H, 0.004f), kBlack);
    for (int i = 0; i < 3; ++i) {
        const float a = Radians(120.0f * static_cast<float>(i));
        b.Ball(table + glm::vec3(0.15f * std::cos(a), 1.80f + 0.07f * static_cast<float>(i), 0.15f * std::sin(a)), 0.095f, {1.0f, 0.95f, 0.85f}, {4.2f, 3.6f, 2.9f});
    }
    b.Lamp(table + glm::vec3(0.0f, 1.62f, 0.0f), kWarm, 3.2f, 5.5f);
    b.Span(P(W - 0.45f, 0.0f, 0.5f), P(W, 0.80f, 2.3f), kOak, Surface::Grain).bevel = 0.006f;   // the sideboard
    b.Span(P(W - 0.46f, 0.80f, 0.49f), P(W, 0.83f, 2.31f), kQuartz, Surface::Slab).bevel = 0.004f;
    for (float z : {1.1f, 1.7f}) trim(P(W - 0.453f, 0.04f, z - 0.003f), P(W - 0.45f, 0.78f, z + 0.003f), kBlack);
    b.Prop(PropLibrary::Bottle(), P(W - 0.22f, 0.83f + 0.14f, 0.8f));
    b.Prop(PropLibrary::SmallBox(), P(W - 0.22f, 0.83f + 0.10f, 1.95f));
    b.Prop(PropLibrary::Can(), P(W - 0.25f, 0.83f + 0.07f, 1.35f));
    for (int i = 0; i < 2; ++i) {
        const float y = 1.40f + 0.45f * static_cast<float>(i);
        b.Span(P(W - 0.25f, y, 0.5f), P(W, y + 0.04f, 2.3f), kOak, Surface::Grain).climbable = false;
        b.Glow(P(W - 0.22f, y - 0.006f, 0.55f), P(W - 0.02f, y, 2.25f), {0.9f, 0.85f, 0.7f}, kLed * 0.7f);
        for (int k = 0; k < 5; ++k) {
            const float     z = 0.62f + 0.33f * static_cast<float>(k) + 0.08f * static_cast<float>(i);
            const glm::vec3 spine[5] = {kNavy, kTerracotta, kCream, kOchre, {0.20f, 0.36f, 0.34f}};
            trim(P(W - 0.20f, y + 0.04f, z), P(W - 0.03f, y + 0.24f + 0.03f * static_cast<float>(k % 2), z + 0.045f + 0.02f * static_cast<float>(k % 3)), spine[(k + i) % 5]);
        }
    }
    b.Ball(P(W - 0.13f, 1.96f, 2.12f), 0.07f, {0.20f, 0.36f, 0.34f});   // a vase
    b.Lamp(P(W - 0.32f, 1.30f, 1.4f), kWarm, 0.8f, 2.6f);

    // --- Living: a sofa facing the TV wall, a low table, a rug, a picture, a plant -----------------
    b.Span(P(3.77f, 0.0f, 4.0f), P(4.50f, 0.44f, 6.3f), kSofa, Surface::Fabric).bevel = 0.04f;           // seat
    b.Span(P(4.50f, 0.0f, 5.45f), P(5.50f, 0.44f, 6.3f), kSofa, Surface::Fabric).bevel = 0.04f;          // chaise
    b.Span(P(3.55f, 0.0f, 3.82f), P(3.77f, 0.80f, 6.5f), kSofa * 0.93f, Surface::Fabric).bevel = 0.04f;  // back
    b.Span(P(3.77f, 0.0f, 6.3f), P(5.50f, 0.80f, 6.5f), kSofa * 0.93f, Surface::Fabric).bevel = 0.04f;   // back, by the glass
    b.Span(P(3.77f, 0.0f, 3.82f), P(4.50f, 0.62f, 4.0f), kSofa * 0.93f, Surface::Fabric).bevel = 0.04f;  // arm
    for (float z : {4.77f, 5.53f}) trim(P(3.79f, 0.43f, z - 0.006f), P(4.48f, 0.442f, z + 0.006f), kSofa * 0.55f);   // the seams between cushions
    for (float z : {4.03f, 4.80f, 5.56f}) trim(P(3.77f, 0.44f, z), P(3.93f, 0.78f, z + 0.70f), kSofa * 1.06f, Surface::Fabric).bevel = 0.05f;
    b.Box(P(3.99f, 0.60f, 4.22f), {0.07f, 0.17f, 0.19f}, kTerracotta, Surface::Fabric, glm::angleAxis(Radians(14.0f), kUp), false).bevel = 0.05f;
    b.Box(P(4.01f, 0.60f, 6.05f), {0.07f, 0.17f, 0.19f}, kNavy, Surface::Fabric, glm::angleAxis(Radians(-10.0f), kUp), false).bevel = 0.05f;
    const glm::vec3 coffee = P(5.75f, 0.0f, 4.75f);
    b.Disc(coffee, 0.45f, 0.36f, 0.40f, kWalnut, Surface::Grain);
    b.Disc(coffee, 0.36f, 0.0f, 0.36f, kBlack, Surface::Metal);
    b.Drum(coffee, 0.45f, 0.0f, 0.40f);
    b.Prop(PropLibrary::Can(), coffee + glm::vec3(-0.15f, 0.40f + 0.07f, -0.12f));
    b.Prop(PropLibrary::SmallBox(), coffee + glm::vec3(0.16f, 0.40f + 0.10f, 0.12f));
    trim(P(4.55f, 0.0f, 3.75f), P(6.90f, 0.012f, 5.35f), kCream, Surface::Fabric);            // the rug, a navy border
    trim(P(4.55f, 0.012f, 3.75f), P(6.90f, 0.014f, 3.83f), kNavy, Surface::Fabric);
    trim(P(4.55f, 0.012f, 5.27f), P(6.90f, 0.014f, 5.35f), kNavy, Surface::Fabric);
    b.Span(P(W - 0.42f, 0.0f, 3.9f), P(W, 0.45f, 5.9f), kOak, Surface::Grain).bevel = 0.006f;  // the TV's console
    trim(P(W - 0.43f, 0.45f, 3.89f), P(W, 0.47f, 5.91f), kQuartz, Surface::Slab);
    b.Glow(P(W - 0.04f, 0.95f, 4.2f), P(W - 0.012f, 1.75f, 5.6f), {0.01f, 0.01f, 0.012f}, {0.015f, 0.02f, 0.03f});
    trim(P(W - 0.14f, 0.47f, 4.5f), P(W - 0.04f, 0.54f, 5.3f), kBlack).bevel = 0.01f;
    b.Span(P(W - 0.32f, 0.0f, 6.0f), P(W - 0.04f, 0.95f, 6.25f), {0.84f, 0.84f, 0.83f}, Surface::Paint).bevel = 0.01f;  // a speaker
    b.Round(P(W - 0.33f, 0.0f, 6.50f), 0.19f, 0.0f, 0.45f, {0.86f, 0.85f, 0.82f}, Surface::Plaster, false);            // a plant in its pot
    for (int i = 0; i < 7; ++i) {
        const glm::quat q = glm::angleAxis(Radians(51.0f * static_cast<float>(i)), kUp) * glm::angleAxis(Radians(22.0f + 4.0f * static_cast<float>(i % 3)), glm::vec3(1, 0, 0));
        b.Box(P(W - 0.33f, 0.45f, 6.50f) + q * glm::vec3(0.0f, 0.42f, 0.0f), {0.07f, 0.42f, 0.006f}, kLeaf * (0.85f + 0.08f * static_cast<float>(i % 3)), Surface::Rubber, q, false).shade = true;
    }
    b.Span(P(0.0f, 0.0f, 4.9f), P(0.38f, 0.44f, 6.2f), kOak, Surface::Grain).bevel = 0.006f;   // a bench under the picture
    trim(P(0.0f, 0.95f, 4.85f), P(0.03f, 2.15f, 6.25f), kBlack);                               // the picture: fields of colour on cream
    trim(P(0.03f, 1.00f, 4.90f), P(0.035f, 2.10f, 6.20f), kCream);
    trim(P(0.035f, 1.25f, 5.00f), P(0.04f, 1.95f, 5.60f), kTerracotta);
    trim(P(0.035f, 1.10f, 5.50f), P(0.041f, 1.60f, 6.05f), kNavy);
    trim(P(0.035f, 1.70f, 5.75f), P(0.04f, 1.98f, 6.10f), kOchre);
    // Ceiling downlights: a lit disc in the ceiling and a cone of light under it.
    for (const glm::vec2& s : {glm::vec2(1.15f, 2.0f), glm::vec2(1.15f, 3.6f), glm::vec2(5.2f, 4.3f), glm::vec2(5.2f, 5.7f), glm::vec2(2.3f, 5.6f)}) {
        LevelBox& d = b.Box(P(s.x, H - 0.004f, s.y), {0.045f, 0.004f, 0.045f}, glm::vec3(1.0f), Surface::Paint, kQuatIdentity, false);
        d.shape     = BoxShape::Cylinder;
        d.glow      = kLed * 1.2f;
        b.Spot(P(s.x, H - 0.06f, s.y), kWarm, 3.2f, 5.0f, 55.0f);
    }

    // --- Things to work: the fridge's door, the coffee machine; a bag and what is worth taking -----
    {
        LevelFixture fridge;
        fridge.name = fridge.noun = "fridge";
        fridge.kind    = FixtureKind::Door;
        fridge.pose    = {O, kQuatIdentity};
        fridge.seconds = 0.8f;
        FixturePart door;  // hinged on the side by the wall, it swings out into the room
        door.center  = {0.61f, 1.48f, 0.375f};
        door.half    = {0.01f, 0.74f, 0.295f};
        door.color   = kCabinet * 1.35f;
        door.pivot   = {0.60f, 0.0f, 0.08f};
        door.angle   = Radians(100.0f);
        FixturePart bar = door;  // its handle, a brass bar down the free edge
        bar.center  = {0.635f, 1.45f, 0.60f};
        bar.half    = {0.012f, 0.45f, 0.012f};
        bar.color   = kBrass;
        bar.surface = Surface::Metal;
        bar.collide = false;
        fridge.parts  = {door, bar};
        fridge.handle = {0.65f, 1.20f, 0.60f};
        L.fixtures.push_back(fridge);

        LevelFixture coffee;
        coffee.name    = "coffee_machine";
        coffee.noun    = "coffee machine";
        coffee.kind    = FixtureKind::Dispenser;
        coffee.pose    = {O, kQuatIdentity};
        coffee.seconds = 4.0f;
        FixturePart lamp;  // the light on its front, lit while it stands there
        lamp.center  = {0.463f, 1.10f, 3.86f};
        lamp.half    = {0.004f, 0.012f, 0.03f};
        lamp.color   = {0.2f, 0.9f, 0.4f};
        lamp.glow    = {0.3f, 1.6f, 0.6f};
        lamp.collide = false;
        coffee.parts   = {lamp};
        coffee.handle  = {0.46f, 1.23f, 3.86f};
        coffee.gives   = PropLibrary::Mug();
        coffee.givesAt = {0.53f, 0.935f + 0.05f, 3.875f};
        L.fixtures.push_back(coffee);
    }
    b.Prop(PropLibrary::LootBag(), P(0.20f, 0.44f + 0.25f, 5.25f));                 // on the bench
    b.Prop(PropLibrary::GoldBar(), P(W - 0.24f, 0.83f + 0.03f, 1.12f));             // on the sideboard
    b.Prop(PropLibrary::CashStack(), coffee + glm::vec3(0.0f, 0.40f + 0.03f, 0.22f));  // on the low table
    b.Prop(PropLibrary::Watch(), P(2.25f, 0.92f + 0.012f, 3.45f));                  // on the island
    b.Prop(PropLibrary::CashStack(), P(W - 0.22f, 0.47f + 0.03f, 4.05f));           // on the TV's console
    b.Prop(PropLibrary::GoldBar(), P(0.30f, 1.112f + 0.025f, 0.52f));               // and in the fridge

    // Someone at home, on the balcony, looking at the sea.
    L.npcs.push_back({P(4.3f, by, 7.75f), 0.0f, NpcBehaviour::Idle, {}, {0.70f, 0.62f, 0.55f}});
}

// ---------------------------------------------------------------------------------------------
// A container yard by night, seen through night vision. One comes in through a drain: a concrete
// chamber (bars on one side, a lit cell behind them), then a pipe too low to stand in (1.5 m: a
// crouched walk), out into a walled yard of shipping containers (single, stacked, one open to walk
// into), pallets and crates, sodium lamps on poles, and a hangar at the far end. Two guards walk
// rounds and one stands at the hangar. In its own frame: x to the right, z from the chamber
// towards the hangar, the ground at 0.
// ---------------------------------------------------------------------------------------------
void AddNightYard(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    const glm::vec3 kWet{0.26f, 0.26f, 0.25f}, kAsphalt{0.11f, 0.11f, 0.12f}, kPipe{0.42f, 0.41f, 0.38f}, kSodium{1.0f, 0.60f, 0.28f};

    {
        LevelZone zone{"night_yard", O + glm::vec3(-45.0f, -10.0f, -20.0f), O + glm::vec3(45.0f, 40.0f, 70.0f)};
        zone.night        = true;
        zone.bands        = false;
        zone.probeMin     = O + glm::vec3(-38.0f, 0.0f, -12.0f);
        zone.probeMax     = O + glm::vec3(38.0f, 9.6f, 64.0f);
        zone.probeSpacing = {2.0f, 1.2f, 2.0f};
        zone.skyLight     = 0.02f;
        zone.haze         = 0.03f;
        L.zones.push_back(zone);
    }
    b.Label(P(-0.9f, 2.45f, -2.5f), "EXIT  back to the test level");
    b.Portal("night_yard_exit", P(-0.9f, 0.0f, -2.5f), "night_yard_door", "", {0.3f, 1.0f, 0.4f});
    b.Marker("night_yard", P(0.5f, 0.0f, -1.2f), 0.0f);
    b.Marker("night_pipe", P(0.0f, 0.0f, 1.2f), 0.0f);           // in the pipe's mouth, facing along it
    b.Marker("night_yard_out", P(0.0f, 0.0f, 14.5f), 0.0f);      // out of the pipe, facing the yard
    b.Marker("night_container", P(-4.0f, 0.0f, 18.6f), 0.0f);    // in front of the open container
    b.Marker("night_hangar", P(0.0f, 0.0f, 36.0f), 0.0f);        // before the hangar door

    // --- Ground and the yard's walls (3 m, not to be climbed) ----------------------------------
    b.Span(P(-36.0f, -0.5f, -10.0f), P(36.0f, 0.0f, 62.0f), kAsphalt, Surface::Asphalt);
    auto wall = [&](const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& col) { b.Span(lo, hi, col, Surface::Cast).climbable = false; };
    const glm::vec3 kYardWall{0.30f, 0.30f, 0.29f};
    wall(P(-30.3f, 0.0f, 12.3f), P(-30.0f, 3.0f, 56.3f), kYardWall);
    wall(P(30.0f, 0.0f, 12.3f), P(30.3f, 3.0f, 56.3f), kYardWall);
    wall(P(-30.3f, 0.0f, 56.0f), P(30.3f, 3.0f, 56.3f), kYardWall);
    wall(P(-30.3f, 0.0f, 12.3f), P(-4.0f, 3.0f, 12.6f), kYardWall);
    wall(P(4.0f, 0.0f, 12.3f), P(30.3f, 3.0f, 12.6f), kYardWall);

    // --- The chamber: concrete, 3.2 m square, the pipe in its front wall, bars in its back --------
    wall(P(-1.6f, 0.0f, -3.5f), P(-1.3f, 3.0f, 0.3f), kWet);  // sides
    wall(P(1.3f, 0.0f, -3.5f), P(1.6f, 3.0f, 0.3f), kWet);
    wall(P(-1.6f, 3.0f, -6.7f), P(1.6f, 3.3f, 0.3f), kWet);   // roof, over the cell too
    // Front wall round the pipe's square mouth (1.7 m wide, 1.6 m high).
    wall(P(-1.3f, 0.0f, 0.0f), P(-0.85f, 3.0f, 0.3f), kWet);
    wall(P(0.85f, 0.0f, 0.0f), P(1.3f, 3.0f, 0.3f), kWet);
    wall(P(-0.85f, 1.6f, 0.0f), P(0.85f, 3.0f, 0.3f), kWet);
    // Back wall with a barred opening: the bars are drawn, one pane behind them is what stops you.
    wall(P(-1.3f, 0.0f, -3.5f), P(-0.8f, 3.0f, -3.2f), kWet);
    wall(P(0.8f, 0.0f, -3.5f), P(1.3f, 3.0f, -3.2f), kWet);
    wall(P(-0.8f, 2.2f, -3.5f), P(0.8f, 3.0f, -3.2f), kWet);
    for (float x = -0.72f; x <= 0.73f; x += 0.12f) b.Span(P(x - 0.015f, 0.0f, -3.37f), P(x + 0.015f, 2.2f, -3.33f), {0.22f, 0.20f, 0.18f}, Surface::Metal, false);
    for (float y : {0.15f, 1.1f, 2.1f}) b.Span(P(-0.8f, y - 0.03f, -3.39f), P(0.8f, y + 0.03f, -3.31f), {0.22f, 0.20f, 0.18f}, Surface::Metal, false);
    b.Pane(P(-0.8f, 0.0f, -3.4f), P(0.8f, 2.2f, -3.3f));
    // The cell behind the bars: a dim lamp, junk.
    wall(P(-1.6f, 0.0f, -6.7f), P(-1.3f, 3.0f, -3.5f), kWet);
    wall(P(1.3f, 0.0f, -6.7f), P(1.6f, 3.0f, -3.5f), kWet);
    wall(P(-1.6f, 0.0f, -7.0f), P(1.6f, 3.0f, -6.7f), kWet);
    b.Span(P(-1.2f, 0.0f, -6.6f), P(-0.3f, 0.6f, -5.9f), {0.35f, 0.26f, 0.16f}, Surface::Wood);
    b.Span(P(0.4f, 0.0f, -6.6f), P(1.2f, 0.9f, -6.1f), {0.30f, 0.30f, 0.32f}, Surface::Metal);
    b.Glow(P(-0.12f, 2.85f, -5.2f), P(0.12f, 3.0f, -4.96f), {1.0f, 0.9f, 0.7f}, {2.0f, 1.6f, 1.0f});
    b.Lamp(P(0.0f, 2.7f, -5.1f), {1.0f, 0.78f, 0.52f}, 1.6f, 5.0f);
    b.Lamp(P(0.0f, 2.8f, -1.6f), {0.75f, 0.85f, 1.0f}, 0.25f, 4.0f);  // a faint light in the chamber
    // A puddle and a drain grate in the chamber floor.
    b.Span(P(-0.9f, 0.0f, -1.4f), P(0.5f, 0.004f, -0.3f), {0.05f, 0.06f, 0.07f}, Surface::Water, false);
    b.Span(P(0.6f, 0.0f, -2.9f), P(1.1f, 0.006f, -2.4f), {0.15f, 0.15f, 0.15f}, Surface::Metal, false);

    // --- The pipe: 1.7 m across inside, a flat bed of silt at the ground's height ---------------
    // Centre 0.65 m up: the bed leaves 1.5 m over it at the middle, so one only gets through crouched.
    b.Pipe(O.x, O.y + 0.65f, O.z + 0.3f, O.z + 12.3f, 0.85f, 0.15f, 18, kPipe);
    b.Span(P(-0.55f, -0.2f, 0.3f), P(0.55f, 0.0f, 12.3f), {0.20f, 0.19f, 0.16f}, Surface::Concrete).climbable = false;
    b.Span(P(-0.3f, 0.0f, 2.0f), P(0.25f, 0.004f, 9.0f), {0.04f, 0.05f, 0.06f}, Surface::Water, false);  // a trickle
    // The bank the pipe runs through, round it (not into it), and the headwall where it comes out.
    wall(P(-4.0f, 0.0f, 0.3f), P(-1.0f, 2.6f, 12.3f), {0.17f, 0.16f, 0.13f});
    wall(P(1.0f, 0.0f, 0.3f), P(4.0f, 2.6f, 12.3f), {0.17f, 0.16f, 0.13f});
    wall(P(-1.0f, 1.65f, 0.3f), P(1.0f, 2.6f, 12.3f), {0.17f, 0.16f, 0.13f});
    wall(P(-4.0f, 0.0f, 12.3f), P(-0.85f, 3.0f, 12.6f), kPipe * 0.9f);
    wall(P(0.85f, 0.0f, 12.3f), P(4.0f, 3.0f, 12.6f), kPipe * 0.9f);
    wall(P(-0.85f, 1.6f, 12.3f), P(0.85f, 3.0f, 12.6f), kPipe * 0.9f);

    // --- Containers: 2.44 m wide, 2.59 m high, 6.06 or 12.19 m long ------------------------------
    auto container = [&](const glm::vec3& base, float yaw, float length, const glm::vec3& col) {
        const glm::quat q = glm::angleAxis(yaw, kUp);
        // Painted steel: drawn as paint (the metal finish turns a coloured box into a dark mirror).
        b.Box(base + glm::vec3(0.0f, 1.295f, 0.0f), {1.22f, 1.295f, 0.5f * length}, col, Surface::Paint, q);
        // The door end: four locking bars and the frame round it; ribs along the sides.
        for (float x : {-0.75f, -0.3f, 0.3f, 0.75f}) b.Box(base + q * glm::vec3(x, 1.295f, 0.5f * length + 0.02f), {0.018f, 1.2f, 0.018f}, col * 0.6f, Surface::Metal, q, false);
        b.Box(base + q * glm::vec3(0.0f, 2.52f, 0.5f * length + 0.01f), {1.22f, 0.07f, 0.02f}, col * 0.7f, Surface::Paint, q, false);
        for (float s : {-1.0f, 1.0f}) {
            for (float z = -0.5f * length + 0.4f; z < 0.5f * length - 0.3f; z += 0.9f)
                b.Box(base + q * glm::vec3(s * 1.235f, 1.295f, z), {0.015f, 1.18f, 0.12f}, col * 0.85f, Surface::Paint, q, false);
        }
    };
    const glm::vec3 kRed{0.45f, 0.10f, 0.08f}, kBlueC{0.10f, 0.20f, 0.42f}, kGreenC{0.12f, 0.32f, 0.18f}, kGrey{0.48f, 0.48f, 0.46f}, kOrangeC{0.60f, 0.30f, 0.08f};
    container(P(-20.0f, 0.0f, 22.0f), 0.0f, 12.19f, kRed);         // a 40 ft, with another on it
    container(P(-20.0f, 2.59f, 22.0f), 0.0f, 12.19f, kBlueC);
    container(P(-14.5f, 0.0f, 19.0f), 0.0f, 6.06f, kGreenC);       // two 20 ft in a row
    container(P(-14.5f, 0.0f, 26.5f), 0.0f, 6.06f, kGrey);
    container(P(10.0f, 0.0f, 20.0f), kPi * 0.5f, 12.19f, kBlueC);  // a 40 ft across, a 20 ft on it
    container(P(11.0f, 2.59f, 20.0f), kPi * 0.5f, 6.06f, kOrangeC);
    container(P(20.0f, 0.0f, 30.0f), Radians(15.0f), 6.06f, kGrey);
    container(P(-22.0f, 0.0f, 40.0f), kPi * 0.5f, 6.06f, kGreenC);
    // An open 20 ft to walk into, doors swung back, facing the pipe.
    {
        const glm::vec3 c = P(-4.0f, 0.0f, 23.5f);
        const glm::vec3 col{0.52f, 0.14f, 0.10f};
        b.Span(c + glm::vec3(-1.22f, 0.0f, -3.03f), c + glm::vec3(1.22f, 0.12f, 3.03f), col * 0.6f, Surface::Wood);   // floor
        b.Span(c + glm::vec3(-1.22f, 0.0f, -3.03f), c + glm::vec3(-1.17f, 2.59f, 3.03f), col, Surface::Paint);        // sides
        b.Span(c + glm::vec3(1.17f, 0.0f, -3.03f), c + glm::vec3(1.22f, 2.59f, 3.03f), col, Surface::Paint);
        b.Span(c + glm::vec3(-1.22f, 2.54f, -3.03f), c + glm::vec3(1.22f, 2.59f, 3.03f), col, Surface::Paint);       // roof
        b.Span(c + glm::vec3(-1.22f, 0.0f, 3.03f), c + glm::vec3(1.22f, 2.59f, 3.08f), col, Surface::Paint);         // closed end
        for (float s : {-1.0f, 1.0f}) b.Span(c + glm::vec3(s * 1.22f - 0.03f, 0.0f, -3.03f - 1.2f), c + glm::vec3(s * 1.22f + 0.03f, 2.5f, -3.03f), col * 0.9f, Surface::Paint);  // doors, open
        b.Prop(PropLibrary::BigCrate(), c + glm::vec3(0.4f, 0.12f + 0.46f, 2.0f));
        b.Prop(PropLibrary::Crate(), c + glm::vec3(-0.6f, 0.12f + 0.19f, 2.3f));
    }
    // Pallets with crates on them, barrels.
    for (const glm::vec3& p : {glm::vec3(-9.0f, 0.0f, 30.0f), glm::vec3(4.0f, 0.0f, 28.0f), glm::vec3(14.0f, 0.0f, 38.0f)}) {
        b.Span(P(p.x - 0.6f, 0.0f, p.z - 0.5f), P(p.x + 0.6f, 0.15f, p.z + 0.5f), {0.40f, 0.31f, 0.20f}, Surface::Wood);
        b.Span(P(p.x - 0.55f, 0.15f, p.z - 0.45f), P(p.x + 0.55f, 1.15f, p.z + 0.45f), {0.36f, 0.27f, 0.17f}, Surface::Wood);
    }
    b.Prop(PropLibrary::Barrel(), P(-8.0f, 0.45f, 32.0f));
    b.Prop(PropLibrary::Barrel(), P(-8.6f, 0.45f, 32.5f));
    b.Prop(PropLibrary::Barrel(), P(5.5f, 0.45f, 27.5f));
    b.Prop(PropLibrary::Crate(), P(5.0f, 0.19f, 29.2f));

    // --- The hangar: 24 x 15 m, 8 m high, its door slid open ------------------------------------
    const glm::vec3 kShed{0.34f, 0.35f, 0.37f};
    wall(P(-12.0f, 0.0f, 40.0f), P(-6.0f, 8.0f, 40.3f), kShed);
    wall(P(6.0f, 0.0f, 40.0f), P(12.0f, 8.0f, 40.3f), kShed);
    wall(P(-6.0f, 6.0f, 40.0f), P(6.0f, 8.0f, 40.3f), kShed);
    wall(P(-12.3f, 0.0f, 40.0f), P(-12.0f, 8.0f, 55.0f), kShed);
    wall(P(12.0f, 0.0f, 40.0f), P(12.3f, 8.0f, 55.0f), kShed);
    wall(P(-12.3f, 0.0f, 55.0f), P(12.3f, 8.0f, 55.3f), kShed);
    wall(P(-12.3f, 8.0f, 40.0f), P(12.3f, 8.3f, 55.3f), kShed * 0.8f);
    b.Span(P(-11.9f, 0.0f, 39.6f), P(-6.1f, 6.0f, 39.9f), kShed * 1.1f, Surface::Paint);  // the door, slid aside
    b.Glow(P(-0.4f, 6.3f, 39.7f), P(0.4f, 6.5f, 40.0f), {1.0f, 0.7f, 0.4f}, kSodium * 6.0f);
    b.Spot(P(0.0f, 6.0f, 39.3f), kSodium, 14.0f, 14.0f, 72.0f);
    b.Spot(P(0.0f, 7.0f, 47.5f), kSodium, 10.0f, 13.0f, 76.0f);
    b.Glow(P(-0.5f, 7.9f, 47.0f), P(0.5f, 8.0f, 48.0f), {1.0f, 0.7f, 0.4f}, kSodium * 5.0f);
    for (const glm::vec3& p : {glm::vec3(-8.0f, 0.0f, 48.0f), glm::vec3(7.0f, 0.0f, 51.0f)}) {
        b.Span(P(p.x - 1.0f, 0.0f, p.z - 0.8f), P(p.x + 1.0f, 1.6f, p.z + 0.8f), {0.30f, 0.24f, 0.15f}, Surface::Wood);
    }
    b.Span(P(-3.0f, 0.0f, 50.0f), P(3.0f, 0.9f, 52.0f), {0.28f, 0.28f, 0.30f}, Surface::Metal);  // a workbench

    // --- Lamp posts: sodium yellow, each a lit head and a lamp ----------------------------------
    for (const glm::vec3& p : {glm::vec3(-25.0f, 0.0f, 15.5f), glm::vec3(-8.0f, 0.0f, 35.0f), glm::vec3(7.5f, 0.0f, 14.5f), glm::vec3(25.0f, 0.0f, 37.0f), glm::vec3(-26.0f, 0.0f, 50.0f)}) {
        b.Span(P(p.x - 0.08f, 0.0f, p.z - 0.08f), P(p.x + 0.08f, 7.0f, p.z + 0.08f), {0.25f, 0.25f, 0.26f}, Surface::Metal).climbable = false;
        b.Span(P(p.x - 0.05f, 6.9f, p.z - 0.05f), P(p.x + 0.9f, 7.0f, p.z + 0.05f), {0.25f, 0.25f, 0.26f}, Surface::Metal, false);
        b.Glow(P(p.x + 0.6f, 6.8f, p.z - 0.15f), P(p.x + 1.1f, 6.9f, p.z + 0.15f), {1.0f, 0.7f, 0.4f}, kSodium * 6.0f);
        b.Spot(P(p.x + 0.85f, 6.6f, p.z), kSodium, 22.0f, 15.0f, 68.0f);  // a street lamp: a cone of light, and of mist
    }

    // --- Guards: two walk rounds, one stands at the hangar door --------------------------------
    L.npcs.push_back({P(-10.5f, 0.0f, 16.0f), 0.0f, NpcBehaviour::Patrol, {P(-10.5f, 0.0f, 16.0f), P(-10.5f, 0.0f, 36.0f), P(1.0f, 0.0f, 36.0f), P(1.0f, 0.0f, 16.0f)}, {0.20f, 0.24f, 0.20f}});
    L.npcs.push_back({P(16.0f, 0.0f, 25.0f), 0.0f, NpcBehaviour::Patrol, {P(16.0f, 0.0f, 25.0f), P(24.0f, 0.0f, 25.0f), P(24.0f, 0.0f, 45.0f), P(16.0f, 0.0f, 45.0f)}, {0.22f, 0.20f, 0.18f}});
    L.npcs.push_back({P(2.5f, 0.0f, 38.8f), kPi, NpcBehaviour::Idle, {}, {0.25f, 0.25f, 0.28f}});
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

    // --- 13. Three who never die: shot, shoved, run over or dropped, they go down and get up ---
    // Standing side by side, facing the player's mark 6 m in front of them (marker "immortals").
    {
        const float x = -25.0f, z = -16.0f;
        b.Label({x, 2.6f, z}, "IMMORTALS  shoot / shove / throw: they never die");
        b.Line({x, 0.0f, z}, 2.6f, 0.9f, kYellow * 0.55f);
        b.Line({x, 0.0f, z + 6.0f}, 0.4f, 0.4f, kYellow);
        b.Marker("immortals", {x, 0.0f, z + 6.0f}, kPi);
        const glm::vec3 tints[3] = {{0.85f, 0.70f, 0.20f}, {0.80f, 0.55f, 0.15f}, {0.90f, 0.80f, 0.35f}};
        for (int i = 0; i < 3; ++i) {
            NpcSpawn s;
            s.pos       = {x + 1.4f * static_cast<float>(i - 1), 0.0f, z};
            s.yaw       = 0.0f;
            s.behaviour = NpcBehaviour::Idle;
            s.tint      = tints[i];
            s.immortal  = true;
            L.npcs.push_back(s);
        }
    }

    // --- 14. Cover: aim over walls from 0.5 to 2.2 m -----------------------------------------
    // A row of thin walls facing +Z, each with a board 12 m behind it at chest height and a mark
    // 0.55 m in front of it, facing it ("cover<height>", e.g. cover1_2), to stand or crouch on.
    // Up to about the eyes the weapon is aimed over the top (crouched behind one only standing
    // clears, the body stands to aim); above that it comes up to high ready.
    {
        const float zFace = -24.0f, pitch = 1.5f;
        b.Label({38.0f, 3.0f, zFace + 2.0f}, "COVER  aim over walls 0.5 - 2.2 m (stand or crouch)");
        b.Marker("cover", {38.0f, 0.0f, zFace + 4.0f}, kPi);
        struct Wall {
            const char* name;
            const char* label;
            float       height;
        };
        const Wall walls[] = {{"cover0_5", "0.5 m", 0.5f}, {"cover0_75", "0.75 m", 0.75f}, {"cover1", "1 m", 1.0f},     {"cover1_2", "1.2 m", 1.2f},
                              {"cover1_4", "1.4 m", 1.4f}, {"cover1_6", "1.6 m", 1.6f},    {"cover1_8", "1.8 m", 1.8f}, {"cover2_2", "2.2 m", 2.2f}};
        float x = 32.75f;
        for (const Wall& w : walls) {
            b.Box({x, w.height * 0.5f, zFace - 0.125f}, {0.6f, w.height * 0.5f, 0.125f}, w.height > 1.7f ? kDark : kConcrete * 0.9f);
            b.Label({x, w.height + 0.35f, zFace + 0.1f}, w.label);
            b.Line({x, 0.0f, zFace + 0.55f}, 0.25f, 0.04f, kYellow);
            b.Marker(w.name, {x, 0.0f, zFace + 0.55f}, kPi);
            b.Box({x, 1.3f, zFace - 12.0f}, {0.35f, 0.45f, 0.04f}, kWhite, Surface::Paint);  // board
            x += pitch;
        }
    }

    // --- 15. Climb edges: shapes to climb from any side ----------------------------------------
    // Every edge in the level that can be climbed has a band under it (yellow: mantle, orange:
    // climb, green: vault), found the way the character judges an edge when it jumps at it (see
    // sim/ClimbSurvey.h). Here, shapes made to be climbed from every side, and three that are not:
    // a step pyramid (0.9 m a step), a long 1.4 m wall, a 1 m beam to vault, a block turned 45
    // degrees, a 2.6 m container, a 3.4 m block (too high), a block under a low roof (no room on
    // top) and a 0.35 m ledge on a high wall (too narrow to stand on). Marker "edges".
    {
        b.Label({37.0f, 4.4f, 10.5f}, "CLIMB EDGES  yellow: mantle  orange: climb  green: vault  no band: not climbable");
        b.Marker("edges", {37.0f, 0.0f, 9.0f}, 0.0f);
        const glm::vec3 kStone = kConcrete * 0.95f;
        // Step pyramid.
        b.Box({33.0f, 0.45f, 14.0f}, {2.2f, 0.45f, 2.2f}, kStone);  // each step leaves 0.8 m to stand on
        b.Box({33.0f, 1.35f, 14.0f}, {1.4f, 0.45f, 1.4f}, kStone * 0.92f);
        b.Box({33.0f, 2.25f, 14.0f}, {0.6f, 0.45f, 0.6f}, kStone * 0.85f);
        b.Label({33.0f, 3.3f, 14.0f}, "steps 0.9 m");
        // A long wall, 1.4 m high and 1 m deep.
        b.Box({40.0f, 0.7f, 12.5f}, {3.0f, 0.7f, 0.5f}, kStone);
        b.Label({40.0f, 2.0f, 12.0f}, "wall 1.4 m");
        // A beam to vault, 1 m high and 0.3 m thick.
        b.Box({40.0f, 0.5f, 16.5f}, {2.0f, 0.5f, 0.15f}, kWood, Surface::Wood);
        b.Label({40.0f, 1.6f, 16.5f}, "beam 1 m");
        // A block turned 45 degrees, 1.2 m.
        b.Box({33.0f, 0.6f, 20.0f}, {0.9f, 0.6f, 0.9f}, kStone, Surface::Concrete, glm::angleAxis(Radians(45.0f), kUp));
        b.Label({33.0f, 1.9f, 20.0f}, "block 1.2 m, turned");
        // A container, 2.6 m.
        b.Box({40.0f, 1.3f, 20.5f}, {2.0f, 1.3f, 1.0f}, kBlue * 0.8f, Surface::Metal);
        b.Label({40.0f, 3.2f, 20.5f}, "container 2.6 m");
        // Not climbable: too high, no room on top, too narrow.
        b.Box({33.0f, 1.7f, 24.5f}, {0.8f, 1.7f, 0.8f}, kRed * 0.8f);
        b.Label({33.0f, 3.9f, 24.5f}, "3.4 m: too high");
        b.Box({37.5f, 0.6f, 24.5f}, {1.0f, 0.6f, 0.8f}, kStone);
        b.Box({37.5f, 1.95f, 24.5f}, {1.3f, 0.15f, 1.1f}, kDark);  // roof 0.6 m over the top
        b.Box({37.5f, 1.0f, 25.45f}, {0.1f, 1.0f, 0.1f}, kDark);   // its post
        b.Label({37.5f, 2.5f, 24.5f}, "1.2 m under a roof");
        b.Box({42.0f, 1.75f, 25.0f}, {1.2f, 1.75f, 0.2f}, kRed * 0.8f);        // a wall too high to climb
        b.Box({42.0f, 0.75f, 24.625f}, {1.2f, 0.75f, 0.175f}, kStone * 0.9f);  // a 0.35 m ledge on it at 1.5 m
        b.Label({42.0f, 3.9f, 24.5f}, "ledge 0.35 m: too narrow");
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

    // --- 16. Pads to the two places: a flat by the sea (day) and a container yard (night) --------
    // Step on a pad to go; each place has a pad by its way in that brings you back here.
    {
        b.Portal("to_apartment", {-2.5f, 0.0f, 6.5f}, "apartment", "APARTMENT  step on the pad", {0.3f, 0.8f, 1.0f});
        b.Portal("to_night_yard", {2.5f, 0.0f, 6.5f}, "night_yard", "NIGHT YARD  step on the pad", {0.3f, 1.0f, 0.4f});
        b.Marker("apartment_door", {-2.5f, 0.0f, 4.9f}, kPi);
        b.Marker("night_yard_door", {2.5f, 0.0f, 4.9f}, kPi);
        b.Marker("pads", {0.0f, 0.0f, 3.6f}, 0.0f);
        AddApartment(L, {kApartmentX, kApartmentFloor, 0.0f});
        AddNightYard(L, {kNightYardX, 0.0f, kNightYardZ});
    }

    AddProvingGround(L, kProvingGroundX);
    return L;
}

}  // namespace loco
