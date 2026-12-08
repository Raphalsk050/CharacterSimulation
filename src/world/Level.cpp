#include "world/Level.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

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
    // Solid and not drawn (the one collider behind a row of bars); never climbed.
    LevelBox& Pane(const glm::vec3& lo, const glm::vec3& hi) {
        LevelBox& b = Span(lo, hi, glm::vec3(0.5f), Surface::Paint, true);
        b.visible   = false;
        b.climbable = false;
        return b;
    }
    // A pane of clear glass: solid, drawn as glass (what it mirrors over what is seen through it).
    void Glass(const glm::vec3& lo, const glm::vec3& hi) { Pane(lo, hi).glass = true; }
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
        Marker(name + "_pad", pos, 0.0f);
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
    // The walls along z take the corners; those along x stop at their inner faces (two walls
    // through each other at a corner would draw their tops one through the other).
    wall(x0 + 0.4f, z0, x1 - 0.4f, z0);
    wall(x0 + 0.4f, z1, x1 - 0.4f, z1);
    wall(x1, z0 - 0.4f, x1, z1 + 0.4f);
    wall(x0, z0 - 0.4f, x0, -8.0f);  // a gate towards the gym at z = +-8
    wall(x0, 8.0f, x0, z1 + 0.4f);

    // --- A bank of cloud to walk and drive into (the sample of the volumetric clouds) --------
    {
        LevelClouds c;
        c.bank     = true;
        // (From under the ground up: it lies on the ground as a mist does. With its base a metre
        // up, the base showed from beside it as a line ruled across the cloud.)
        c.min      = {ox + 128.0f, -3.0f, 146.0f};
        c.max      = {ox + 198.0f, 40.0f, 216.0f};
        c.coverage = 0.95f;
        c.density  = 0.11f;
        c.billow   = 95.0f;
        c.wind     = {0.9f, 0.0f, 0.4f};
        L.clouds.push_back(c);
        b.Label({ox + 118.0f, 3.0f, 180.0f}, "CLOUD  walk or drive in");
        b.Marker("clouds", {ox + 112.0f, 0.0f, 181.0f}, Radians(90.0f));
        // A row of five banks of the same shape, each thicker than the one before: from a haze
        // one sees through to a cloud nothing shows through (extinction per metre on the label,
        // and how far one sees in it: where a tenth of the light is left).
        const float thick[5] = {0.006f, 0.02f, 0.06f, 0.15f, 0.40f};
        for (int i = 0; i < 5; ++i) {
            LevelClouds row;
            row.bank     = true;
            // (West of the big bank and level with it: nothing stands behind the row but the wall.)
            const float x = ox + 2.0f + 26.0f * static_cast<float>(i);
            row.min      = {x, -2.0f, 190.0f};
            row.max      = {x + 22.0f, 20.0f, 212.0f};
            row.coverage = 0.95f;
            row.density  = thick[i];
            row.billow   = 60.0f;
            row.wind     = {0.5f, 0.0f, 0.2f};
            row.seed     = 0.5f;  // the same cloud five times: only its thickness differs
            L.clouds.push_back(row);
            char text[64];
            std::snprintf(text, sizeof text, "%.3f /m  sees %.0f m", thick[i], 2.3f / thick[i]);
            b.Label({x + 11.0f, 2.2f, 188.0f}, text);
        }
        b.Label({ox + 65.0f, 4.0f, 182.0f}, "CLOUDS  thin to thick");
        b.Marker("cloud_row", {ox + 65.0f, 0.0f, 150.0f}, 0.0f);
    }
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
        // A second row behind it: the cars of the user's pack.
        const char* more[4] = {"sedan", "coupe", "suv_large", "pickup_large"};
        for (int i = 0; i < 4; ++i) {
            const float z = -9.0f + 6.0f * static_cast<float>(i);
            L.cars.push_back({more[i], {ox + 20.0f, 0.0f, z}, Radians(90.0f)});
            b.Marker(std::string("car_") + more[i], {ox + 20.0f, 0.0f, z}, Radians(90.0f));
        }
        for (int k = 0; k <= 4; ++k) b.Line({ox + 20.0f, 0.0f, -12.0f + 6.0f * static_cast<float>(k)}, 4.2f, 0.06f, kWhite);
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
        zone.lightTexel   = 0.1f;
        zone.haze         = 0.004f;
        zone.fogDensity   = 0.0025f;  // haze over the sea, thickest at the water
        zone.fogFalloff   = 0.03f;
        zone.fogBase      = 0.0f;
        zone.dust         = 1.0f;
        zone.exposure     = 1.0f;
        // What its floors, worktops and screens mirror: the room itself, and the hall.
        zone.reflections.push_back({O, O + glm::vec3(W, H, D), O + glm::vec3(3.4f, 1.55f, 3.6f)});
        zone.reflections.push_back({O + glm::vec3(hx0, 0.0f, hz), O + glm::vec3(hx1, H, 0.0f), O + glm::vec3(0.5f * (hx0 + hx1), 1.5f, 0.5f * hz)});
        zone.openings.push_back({O + glm::vec3(0.9f, 0.0f, D), O + glm::vec3(W, 2.29f, D + T)});  // the sea wall's glazing and open door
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
    // (Up to the one above and no further: two blocks one inside the other have faces in one
    // plane, drawn one through the other.)
    wall(P(-6.0f, -0.3f, -T), P(-T, H + 0.2f, D + T));                 // left of the room
    wall(P(W + T, -0.3f, -9.0f), P(W + 6.0f, H + 0.2f, D + T));        // right of the room and of the hall
    wall(P(-6.0f, -0.3f, -9.0f), P(hx0 - T, H + 0.2f, -T));            // behind the room, left of the hall
    wall(P(hx0 - T, -0.3f, -9.0f), P(W + T, H + 0.2f, hz - T));        // behind the hall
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
    b.Glass(P(3.3f, 0.0f, D + 0.05f), P(W, 2.29f, D + 0.10f));
    trim(P(0.06f, 0.05f, D - 0.22f), P(0.72f, 2.32f, D - 0.04f), kCream, Surface::Fabric).bevel = 0.05f;  // the curtain, drawn back
    // Balcony: decking, a glass railing 1.1 m high on steel posts, a small table and two chairs.
    const float by = -0.02f, bz0 = D + T, bz1 = D + T + 1.5f;
    b.Span(P(-T, -0.3f, bz0), P(W + T, by, bz1), {0.42f, 0.33f, 0.25f}, Surface::Grain);
    auto railing = [&](const glm::vec3& lo, const glm::vec3& hi) {
        b.Glass(lo, {hi.x, lo.y + 1.08f, hi.z});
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
    b.Span(P(0.0f, 0.10f, 1.35f), P(0.60f, 0.88f, 4.4f), kCabinet, Surface::Paint);  // (from the plinth up)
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
    trim(P(hx1 - 0.045f, 1.45f, -1.85f), P(hx1 - 0.04f, 1.85f, -1.40f), kOchre);  // (over the navy, not in its plane)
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
    b.Spot(table + glm::vec3(0.0f, 1.66f, 0.0f), kWarm, 3.4f, 5.5f, 74.0f);  // down on the table (its shadow, and the chairs', on the floor)
    b.Lamp(table + glm::vec3(0.0f, 2.05f, 0.0f), kWarm, 0.5f, 3.0f);         // and a little all round, up to the ceiling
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
    b.Prop(PropLibrary::LootBag(), P(0.20f, 0.44f + 0.21f, 5.25f), glm::angleAxis(Radians(90.0f), glm::vec3(0, 1, 0)));  // on the bench, along it
    b.Prop(PropLibrary::GoldBar(), P(W - 0.24f, 0.83f + 0.03f, 1.12f));             // on the sideboard
    b.Prop(PropLibrary::CashStack(), coffee + glm::vec3(0.0f, 0.40f + 0.03f, 0.22f));  // on the low table
    b.Prop(PropLibrary::Watch(), P(2.25f, 0.92f + 0.012f, 3.45f));                  // on the island
    b.Prop(PropLibrary::CashStack(), P(W - 0.22f, 0.47f + 0.03f, 4.05f));           // on the TV's console
    b.Prop(PropLibrary::GoldBar(), P(0.30f, 1.112f + 0.025f, 0.52f));               // and in the fridge

    // Someone at home, on the balcony, looking at the sea.
    L.npcs.push_back({P(4.3f, by, 7.75f), 0.0f, NpcBehaviour::Idle, {}, {0.70f, 0.62f, 0.55f}});
}

// ---------------------------------------------------------------------------------------------
// The validation lab: scenes that show what the renderer does with light and materials, each
// built so that what it should look like is known beforehand (as engines with a PBR renderer
// keep). In a row along x, each with a marker to stand at and a view in scripts\scene.ps1:
//   spheres    a stand of balls: roughness from 0 to 1 for a dielectric and for a metal, and a
//              row of named materials (chrome, copper, brushed steel, car paint, velvet ...);
//   cornell    the Cornell box: a closed white room, one wall red, one green, lit by nothing
//              but a glowing panel in its ceiling (so by the bake alone);
//   emissive   a dark room lit only by three tubes of colour and a screen;
//   materials  a panel of every finish, a lamp raking across them;
//   shadows    thin posts, an overhang and a ball in the sun.
// And beside it, a zone of its own, the white furnace: balls of albedo 1 in a sky of one even
// grey, with no sun. A renderer that keeps energy shows nothing there at all.
// ---------------------------------------------------------------------------------------------
void AddPbrLab(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    const glm::vec3 kWhite{0.75f, 0.75f, 0.75f}, kGrey{0.42f, 0.42f, 0.42f}, kDarkWall{0.30f, 0.30f, 0.31f};
    {
        LevelZone zone{"pbr_lab", O + glm::vec3(-12.0f, -5.0f, -20.0f), O + glm::vec3(70.0f, 30.0f, 20.0f)};
        zone.bands        = false;
        zone.openSky      = true;
        zone.probeMin     = O + glm::vec3(9.5f, 0.0f, -2.5f);   // the two closed rooms
        zone.probeMax     = O + glm::vec3(26.5f, 4.25f, 2.5f);
        zone.probeSpacing = {0.25f, 0.25f, 0.25f};
        zone.lightTexel   = 0.08f;
        zone.reflections.push_back({O + glm::vec3(10.0f, 0.0f, -2.0f), O + glm::vec3(14.0f, 4.0f, 2.0f), O + glm::vec3(12.0f, 2.2f, -0.7f)});  // the Cornell box
        zone.reflections.push_back({O + glm::vec3(20.0f, 0.0f, -2.0f), O + glm::vec3(26.0f, 3.0f, 2.0f), O + glm::vec3(23.0f, 1.7f, -0.9f)});  // the emissive room
        L.zones.push_back(zone);
    }
    // The ground, in pieces round the two closed rooms: each room has a floor of its own, and two
    // floors in one plane are drawn one through the other (the room's baked floor and, in specks,
    // the ground lit as if it stood outside).
    b.Span(P(-12.0f, -0.5f, -20.0f), P(70.0f, 0.0f, -2.3f), kGrey, Surface::Cast);
    b.Span(P(-12.0f, -0.5f, 2.3f), P(70.0f, 0.0f, 20.0f), kGrey, Surface::Cast);
    b.Span(P(-12.0f, -0.5f, -2.3f), P(9.7f, 0.0f, 2.3f), kGrey, Surface::Cast);
    b.Span(P(14.3f, -0.5f, -2.3f), P(19.7f, 0.0f, 2.3f), kGrey, Surface::Cast);
    b.Span(P(26.3f, -0.5f, -2.3f), P(70.0f, 0.0f, 2.3f), kGrey, Surface::Cast);

    // --- Spheres -----------------------------------------------------------------------------
    {
        b.Marker("pbr_spheres", P(2.7f, 0.0f, -3.4f), 0.0f);
        b.Label(P(2.7f, 2.2f, 0.6f), "PBR SPHERES  roughness 0 to 1: dielectric, metal; named materials");
        // A stand of three steps, the back one highest.
        for (int row = 0; row < 3; ++row) {
            const float y = 0.45f + 0.35f * static_cast<float>(2 - row), z = 0.55f * static_cast<float>(1 - row);
            b.Span(P(-0.1f, 0.0f, z - 0.275f), P(5.5f, y, z + 0.275f), kWhite, Surface::Plaster);
        }
        auto ball = [&](int row, int i) -> LevelBox& {
            const float y = 0.45f + 0.35f * static_cast<float>(2 - row) + 0.2f, z = 0.55f * static_cast<float>(1 - row);
            return b.Ball(P(0.3f + 0.6f * static_cast<float>(i), y, z), 0.2f, glm::vec3(0.5f));
        };
        for (int i = 0; i < 9; ++i) {
            const float rough = 0.04f + 0.96f * static_cast<float>(i) / 8.0f;
            LevelBox&   d     = ball(0, i);  // a dielectric, red
            d.color     = {0.70f, 0.07f, 0.06f};
            d.metallic  = 0.0f;
            d.roughness = rough;
            LevelBox& m = ball(1, i);        // a metal, gold
            m.color     = {1.00f, 0.77f, 0.34f};
            m.metallic  = 1.0f;
            m.roughness = rough;
        }
        struct Named {
            glm::vec3 color;
            float     metallic, roughness, clearCoat, anisotropy;
            glm::vec3 sheen;
        };
        const Named named[9] = {
            {{0.95f, 0.95f, 0.95f}, 1.0f, 0.03f, 0.0f, 0.0f, {0, 0, 0}},        // chrome
            {{0.95f, 0.64f, 0.54f}, 1.0f, 0.25f, 0.0f, 0.0f, {0, 0, 0}},        // copper
            {{0.91f, 0.92f, 0.92f}, 1.0f, 0.38f, 0.0f, 0.0f, {0, 0, 0}},        // aluminium
            {{0.56f, 0.57f, 0.58f}, 1.0f, 0.35f, 0.0f, 0.85f, {0, 0, 0}},       // brushed steel
            {{0.85f, 0.85f, 0.83f}, 0.0f, 0.35f, 0.0f, 0.0f, {0, 0, 0}},        // white plastic
            {{0.02f, 0.02f, 0.02f}, 0.0f, 0.90f, 0.0f, 0.0f, {0, 0, 0}},        // rubber
            {{0.02f, 0.10f, 0.45f}, 0.6f, 0.45f, 1.0f, 0.0f, {0, 0, 0}},        // car paint: a flake base under a clear coat
            {{0.86f, 0.85f, 0.80f}, 0.0f, 0.55f, 1.0f, 0.0f, {0, 0, 0}},        // glazed ceramic
            {{0.30f, 0.03f, 0.08f}, 0.0f, 0.95f, 0.0f, 0.0f, {0.9f, 0.5f, 0.6f}},  // velvet
        };
        for (int i = 0; i < 9; ++i) {
            LevelBox& s  = ball(2, i);
            s.color      = named[i].color;
            s.metallic   = named[i].metallic;
            s.roughness  = named[i].roughness;
            s.clearCoat  = named[i].clearCoat;
            s.anisotropy = named[i].anisotropy;
            s.sheen      = named[i].sheen;
        }
    }

    // --- The Cornell box: 4 m a side, closed, lit by the panel in its ceiling alone -------------
    {
        const float x0 = 10.0f, x1 = 14.0f, z0 = -2.0f, z1 = 2.0f, h = 4.0f, t = 0.3f;
        b.Marker("pbr_cornell", P(13.6f, 0.0f, -1.6f), 0.0f);
        auto wall = [&](const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& c) { b.Span(lo, hi, c, Surface::Plaster).climbable = false; };
        wall(P(x0 - t, -0.3f, z0 - t), P(x1 + t, 0.0f, z1 + t), kWhite);                 // floor
        wall(P(x0 - t, h, z0 - t), P(x1 + t, h + t, z1 + t), kWhite);                    // ceiling
        wall(P(x0 - t, 0.0f, z1), P(x1 + t, h, z1 + t), kWhite);                         // back
        wall(P(x0 - t, 0.0f, z0 - t), P(x1 + t, h, z0), kWhite);                         // front (behind the eye)
        wall(P(x0 - t, 0.0f, z0), P(x0, h, z1), {0.63f, 0.065f, 0.05f});                 // left, red
        wall(P(x1, 0.0f, z0), P(x1 + t, h, z1), {0.14f, 0.45f, 0.091f});                 // right, green
        b.Glow(P(11.4f, h - 0.02f, -0.6f), P(12.6f, h, 0.6f), {1.0f, 0.95f, 0.85f}, {11.0f, 9.5f, 7.0f});  // the light
        b.Box(P(11.1f, 1.2f, 0.7f), {0.6f, 1.2f, 0.6f}, kWhite, Surface::Plaster, glm::angleAxis(Radians(17.0f), kUp));    // the tall block
        b.Box(P(13.0f, 0.6f, -0.3f), {0.6f, 0.6f, 0.6f}, kWhite, Surface::Plaster, glm::angleAxis(Radians(-17.0f), kUp));  // the short one
        LevelBox& mirror = b.Ball(P(13.0f, 1.2f + 0.35f, -0.3f), 0.35f, {0.95f, 0.95f, 0.95f});                            // a chrome ball on it
        mirror.metallic  = 1.0f;
        mirror.roughness = 0.03f;
    }

    // --- The emissive room: dark walls, three tubes of colour, a screen; no lamp -----------------
    {
        const float x0 = 20.0f, x1 = 26.0f, z0 = -2.0f, z1 = 2.0f, h = 3.0f, t = 0.3f;
        b.Marker("pbr_emissive", P(25.5f, 0.0f, -1.6f), 0.0f);
        auto wall = [&](const glm::vec3& lo, const glm::vec3& hi) { b.Span(lo, hi, kDarkWall, Surface::Plaster).climbable = false; };
        LevelBox& polished = b.Span(P(x0 - t, -0.3f, z0 - t), P(x1 + t, 0.0f, z1 + t), {0.50f, 0.50f, 0.50f}, Surface::Paint);  // a polished floor, plain: what is seen on it is the light
        polished.roughness = 0.25f;
        wall(P(x0 - t, h, z0 - t), P(x1 + t, h + t, z1 + t));
        wall(P(x0 - t, 0.0f, z1), P(x1 + t, h, z1 + t));
        wall(P(x0 - t, 0.0f, z0 - t), P(x1 + t, h, z0));
        wall(P(x0 - t, 0.0f, z0), P(x0, h, z1));
        wall(P(x1, 0.0f, z0), P(x1 + t, h, z1));
        const glm::vec3 tube[3] = {{12.0f, 0.5f, 0.4f}, {0.5f, 11.0f, 0.8f}, {0.5f, 1.0f, 14.0f}};
        for (int i = 0; i < 3; ++i) {
            const float x = 21.5f + 1.5f * static_cast<float>(i);
            b.Glow(P(x - 0.03f, 0.5f, z1 - 0.08f), P(x + 0.03f, 2.3f, z1 - 0.02f), glm::normalize(tube[i]), tube[i]);
        }
        b.Glow(P(x0 + 0.01f, 1.0f, -0.7f), P(x0 + 0.03f, 1.8f, 0.7f), {0.6f, 0.65f, 0.75f}, {1.6f, 1.75f, 2.0f});  // a screen on the left wall
        b.Ball(P(23.0f, 0.5f, 0.3f), 0.5f, {0.85f, 0.85f, 0.85f}).roughness = 0.6f;                              // a white ball to take the colours
        b.Span(P(24.2f, 0.0f, -0.6f), P(25.0f, 1.0f, 0.2f), {0.85f, 0.85f, 0.85f}, Surface::Plaster);
    }

    // --- A panel of every finish, a lamp raking across them ---------------------------------------
    {
        b.Marker("pbr_materials", P(36.5f, 0.0f, -3.6f), 0.0f);
        b.Label(P(36.5f, 2.6f, 1.0f), "FINISHES  stone, slab, grain, fabric, plaster, asphalt, cast, metal, paint");
        b.Span(P(31.6f, 0.0f, 1.0f), P(41.4f, 2.4f, 1.3f), kDarkWall, Surface::Plaster).climbable = false;
        const Surface   finish[9] = {Surface::Stone, Surface::Slab, Surface::Grain, Surface::Fabric, Surface::Plaster, Surface::Asphalt, Surface::Cast, Surface::Metal, Surface::Paint};
        const glm::vec3 tint[9]   = {{0.74f, 0.69f, 0.60f}, {0.88f, 0.88f, 0.86f}, {0.50f, 0.34f, 0.19f}, {0.50f, 0.48f, 0.45f}, {0.84f, 0.82f, 0.78f},
                                     {0.20f, 0.20f, 0.21f}, {0.55f, 0.55f, 0.53f}, {0.72f, 0.72f, 0.75f}, {0.05f, 0.075f, 0.125f}};
        for (int i = 0; i < 9; ++i) {
            const float x = 32.0f + 1.05f * static_cast<float>(i);
            b.Span(P(x, 0.9f, 0.92f), P(x + 0.9f, 1.8f, 1.0f), tint[i], finish[i], false).bevel = 0.01f;
        }
        b.Spot(P(31.4f, 1.35f, 0.55f), {1.0f, 0.96f, 0.9f}, 9.0f, 14.0f, 40.0f, glm::vec3(1.0f, 0.0f, 0.045f));
    }

    // --- Shadows: thin posts, an overhang, a ball -------------------------------------------------
    {
        b.Marker("pbr_shadows", P(50.0f, 0.0f, -4.5f), 0.0f);
        // Marks on the ground in front (include/decals.glsl): two bullet holes, an oil stain, a skid.
        {
            LevelDecal hole;
            hole.kind = 0, hole.radius = 0.045f, hole.color = {0.012f, 0.011f, 0.010f}, hole.strength = 1.0f, hole.roughness = 0.95f;
            hole.pos = P(49.6f, 0.0f, -2.3f);
            L.decals.push_back(hole);
            hole.pos = P(49.8f, 0.0f, -2.15f);
            L.decals.push_back(hole);
            LevelDecal stain;
            stain.pos = P(50.3f, 0.0f, -2.1f), stain.radius = 0.35f;
            L.decals.push_back(stain);
            LevelDecal skid;
            skid.kind = 2, skid.pos = P(51.0f, 0.0f, -2.0f), skid.radius = 0.6f, skid.along = {0.25f, 0.0f, 1.0f}, skid.color = {0.010f, 0.010f, 0.011f}, skid.roughness = 0.75f;
            L.decals.push_back(skid);
        }
        for (int i = 0; i < 5; ++i) {
            const float w = 0.01f * static_cast<float>(1 << i);  // 1 cm to 16 cm thick
            b.Span(P(46.5f + 0.9f * static_cast<float>(i) - w, 0.0f, -w), P(46.5f + 0.9f * static_cast<float>(i) + w, 2.0f, w), kWhite, Surface::Paint).climbable = false;
        }
        b.Span(P(51.5f, 0.0f, -0.1f), P(51.7f, 2.0f, 0.1f), kWhite, Surface::Paint).climbable = false;   // a post and
        b.Span(P(51.5f, 2.0f, -1.5f), P(54.0f, 2.2f, 1.5f), kWhite, Surface::Paint).climbable = false;   // a slab held out from it
        b.Ball(P(52.8f, 0.4f, 0.0f), 0.4f, {0.8f, 0.8f, 0.8f}).roughness = 0.5f;
    }
}

// ---------------------------------------------------------------------------------------------
// The bake's test rooms: closed rooms in plain paint, each built so that what its baked light
// must look like is known beforehand (tests/ScenariosLight.cpp reads the same rooms by numbers,
// scripts\scene.ps1 has a view of each, loco_tests light prints their light as a grid). In a row
// along x, 7 m apart, each 4 x 3 x 4 m inside:
//   noise      white, lit by one small bright panel in the ceiling, a pillar: the light must be
//              even from texel to texel (the bounce is gathered with a few rays each);
//   dark       no light at all, walls 5 cm thin, standing in the sun: it must be black inside;
//   window     a hole in the wall the sun comes through, one wall orange: a patch of sun on the
//              floor, its bounce on the ceiling, the orange wall's colour on what faces it;
//   partition  cut in two by a wall 4 cm thin, a lamp on one side: the other side stays dark;
//   lamps      a spot on a red wall: the bake holds the light the wall sends back, not the spot's;
//   ladder     four glowing squares, each four times the one before: the light beside each
//              rises by as much;
//   mirror     a mirror for a floor, a strip of light, coloured things: what a reflection shows.
// ---------------------------------------------------------------------------------------------
void AddBakeLab(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    const glm::vec3 kWhite{0.75f, 0.75f, 0.75f}, kGround{0.40f, 0.40f, 0.40f};
    const float     z0 = -2.0f, z1 = 2.0f, h = 3.0f, pitch = 7.0f;
    LevelZone       zone{"bake_lab", O + glm::vec3(-6.0f, -5.0f, -12.0f), O + glm::vec3(52.0f, 20.0f, 12.0f)};
    zone.bands        = false;
    zone.openSky      = true;
    zone.probeMin     = O + glm::vec3(-0.6f, 0.0f, -2.6f);
    zone.probeMax     = O + glm::vec3(46.6f, 3.3f, 2.6f);
    zone.probeSpacing = {0.3f, 0.3f, 0.3f};
    zone.lightTexel   = 0.08f;
    b.Span(P(-6.0f, -0.5f, -12.0f), P(52.0f, -0.25f, 12.0f), kGround, Surface::Cast);

    // A closed room from x0 to x0 + 4, its walls `t` thick; `whole`: whether the wall at x1 (the
    // one the sun falls on) is whole.
    auto room = [&](int index, const char* name, float t, bool whole, const glm::vec3& left, Surface floor = Surface::Paint) {
        const float x0 = pitch * static_cast<float>(index), x1 = x0 + 4.0f;
        auto wall = [&](const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& c, Surface s = Surface::Paint) -> LevelBox& {
            LevelBox& w = b.Span(lo, hi, c, s);
            w.climbable = false;
            return w;
        };
        wall(P(x0 - t, -0.25f, z0 - t), P(x1 + t, 0.0f, z1 + t), kWhite, floor);
        wall(P(x0 - t, h, z0 - t), P(x1 + t, h + t, z1 + t), kWhite);
        wall(P(x0 - t, 0.0f, z1), P(x1 + t, h, z1 + t), kWhite);
        wall(P(x0 - t, 0.0f, z0 - t), P(x1 + t, h, z0), kWhite);
        wall(P(x0 - t, 0.0f, z0), P(x0, h, z1), left);
        if (whole) wall(P(x1, 0.0f, z0), P(x1 + t, h, z1), kWhite);
        b.Marker(name, P(x0 + 0.25f, 0.0f, -1.75f), 0.0f);
        zone.reflections.push_back({P(x0, 0.0f, z0), P(x1, h, z1), P(x0 + 2.0f, 1.6f, -0.6f)});
        return x0;
    };

    {   // noise
        const float x0 = room(0, "bake_noise", 0.2f, true, kWhite);
        b.Glow(P(x0 + 1.8f, h - 0.02f, -0.2f), P(x0 + 2.2f, h, 0.2f), {1.0f, 0.96f, 0.88f}, {40.0f, 38.0f, 34.0f});
        b.Span(P(x0 + 2.9f, 0.0f, 0.6f), P(x0 + 3.3f, 2.2f, 1.0f), kWhite, Surface::Paint).climbable = false;
    }
    {   // dark
        const float x0 = room(1, "bake_dark", 0.05f, true, kWhite);
        b.Ball(P(x0 + 2.0f, 0.5f, 0.5f), 0.5f, {0.85f, 0.85f, 0.85f}).roughness = 0.6f;
        b.Span(P(x0 + 0.8f, 0.0f, -0.5f), P(x0 + 1.4f, 1.2f, 0.1f), kWhite, Surface::Paint).climbable = false;
    }
    {   // window: the wall the sun falls on in four pieces round a hole 1.6 m wide, from 0.9 to 2.1 m up
        const float t = 0.2f, x0 = room(2, "bake_window", t, false, {0.80f, 0.35f, 0.08f}), x1 = x0 + 4.0f;
        auto piece = [&](const glm::vec3& lo, const glm::vec3& hi) { b.Span(lo, hi, kWhite, Surface::Paint).climbable = false; };
        piece(P(x1, 0.0f, z0), P(x1 + t, h, -0.8f));
        piece(P(x1, 0.0f, 0.8f), P(x1 + t, h, z1));
        piece(P(x1, 0.0f, -0.8f), P(x1 + t, 0.9f, 0.8f));
        piece(P(x1, 2.1f, -0.8f), P(x1 + t, h, 0.8f));
        zone.openings.push_back({P(x1, 0.9f, -0.8f), P(x1 + t, 2.1f, 0.8f)});
    }
    {   // partition: the lamp on the low-x side; the marker (and the view) on the other
        const float x0 = room(3, "bake_partition_lit", 0.2f, true, kWhite);
        b.Span(P(x0 + 1.98f, 0.0f, z0), P(x0 + 2.02f, h, z1), kWhite, Surface::Paint).climbable = false;
        b.Lamp(P(x0 + 1.0f, 2.4f, 0.0f), {1.0f, 0.93f, 0.82f}, 14.0f, 8.0f);
        b.Ball(P(x0 + 1.0f, 2.5f, 0.0f), 0.06f, {1.0f, 0.95f, 0.85f}, {9.0f, 8.4f, 7.4f});
        b.Marker("bake_partition", P(x0 + 2.25f, 0.0f, -1.75f), 0.0f);
    }
    {   // lamps: a spot on the red wall
        const float x0 = room(4, "bake_lamps", 0.2f, true, {0.70f, 0.08f, 0.06f});
        b.Spot(P(x0 + 2.2f, 2.8f, 0.0f), {1.0f, 0.96f, 0.9f}, 30.0f, 8.0f, 35.0f, glm::vec3(-1.0f, -0.55f, 0.0f));
    }
    {   // ladder: 1, 4, 16, 64
        const float x0 = room(5, "bake_ladder", 0.2f, true, kWhite);
        for (int i = 0; i < 4; ++i) {
            const float x = x0 + 0.6f + 0.9f * static_cast<float>(i), glow = std::pow(4.0f, static_cast<float>(i));
            b.Glow(P(x - 0.15f, 1.35f, z1 - 0.02f), P(x + 0.15f, 1.65f, z1), glm::vec3(1.0f), glm::vec3(glow));
        }
    }
    {   // mirror
        const float x0 = room(6, "bake_mirror", 0.2f, true, kWhite);
        LevelBox&   floor = b.Span(P(x0, 0.0f, z0), P(x0 + 4.0f, 0.004f, z1), {0.92f, 0.92f, 0.92f}, Surface::Paint, false);
        floor.metallic  = 1.0f;
        floor.roughness = 0.06f;
        b.Glow(P(x0 + 0.5f, 2.6f, z1 - 0.04f), P(x0 + 3.5f, 2.7f, z1), {1.0f, 0.95f, 0.85f}, {8.0f, 7.2f, 6.0f});
        b.Span(P(x0 + 0.6f, 0.004f, 0.6f), P(x0 + 1.2f, 0.604f, 1.2f), {0.70f, 0.07f, 0.06f}, Surface::Paint).climbable = false;
        LevelBox& blue = b.Ball(P(x0 + 2.0f, 0.404f, 0.9f), 0.4f, {0.05f, 0.15f, 0.65f});
        blue.roughness = 0.2f;
        LevelBox& chrome = b.Ball(P(x0 + 3.1f, 0.354f, 0.3f), 0.35f, {0.95f, 0.95f, 0.95f});
        chrome.metallic  = 1.0f;
        chrome.roughness = 0.04f;
    }
    L.zones.push_back(zone);
}

void AddPbrFurnace(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    LevelZone  zone{"pbr_furnace", O + glm::vec3(-12.0f, -8.0f, -12.0f), O + glm::vec3(12.0f, 20.0f, 12.0f)};
    zone.bands   = false;
    zone.openSky = true;
    zone.sun     = 0.0f;
    zone.skyZenith = zone.skyHorizon = zone.skyBelow = glm::vec3(0.5f);  // one even grey, above and below
    zone.skyPhysical = false;
    L.zones.push_back(zone);
    // A slab to stand on, out of the picture; the balls hang in the open.
    b.Span(P(-0.8f, -0.3f, -7.8f), P(0.8f, 0.0f, -6.2f), {0.5f, 0.5f, 0.5f}, Surface::Paint);
    b.Marker("pbr_furnace", P(0.0f, 0.0f, -7.0f), 0.0f);
    for (int i = 0; i < 3; ++i) {
        const float rough = i == 0 ? 0.1f : i == 1 ? 0.5f : 1.0f;
        LevelBox&   d     = b.Ball(P(-1.6f + 1.6f * static_cast<float>(i), 5.6f, 0.0f), 0.5f, glm::vec3(1.0f));  // dielectric, albedo 1
        d.metallic  = 0.0f;
        d.roughness = rough;
        d.shade     = false;
        LevelBox& m = b.Ball(P(-1.6f + 1.6f * static_cast<float>(i), 4.2f, 0.0f), 0.5f, glm::vec3(1.0f));        // metal, reflectance 1
        m.metallic  = 1.0f;
        m.roughness = rough;
        m.shade     = false;
    }
}

// ---------------------------------------------------------------------------------------------
// The occlusion room (docs/lab_pbr.md): grey everywhere under an even grey sky, no sun, so the
// only thing that changes the light from one point of the floor to the next is how much of the
// sky it sees. Readings where that has a closed form (cosine-weighted, the share of the sky a
// point on the floor sees):
//   a ball of radius r resting on the floor, at s from where it touches: 1 - (r / sqrt(s² + r²))³
//   a wall, at a from its foot, only what is nearer than R counting: 1 - (acos t - t sqrt(1 - t²)) / pi,
//     t = a / R (0.5 at the foot, 1 from R on); an inside corner: 0.25 at its foot
//   a far wall seen past a box and a 2 cm pole standing 2 m in front of it: the same beside their
//     outlines as away from them (no ring)
// The views (scene.ps1, ao_*) are part of the room: the halo readings sit where the box's and the
// pole's edges fall on the far wall from that eye.
// ---------------------------------------------------------------------------------------------
void AddLabAo(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    const glm::vec3 kGrey{0.5f, 0.5f, 0.5f};
    LevelZone  zone{"lab_ao", O + glm::vec3(-8.0f, -8.0f, -8.0f), O + glm::vec3(28.0f, 20.0f, 8.0f)};
    zone.bands   = false;
    zone.openSky = true;
    zone.sun     = 0.0f;
    zone.skyZenith = zone.skyHorizon = zone.skyBelow = glm::vec3(0.5f);
    zone.skyPhysical = false;
    L.zones.push_back(zone);
    const auto grey = [&](const glm::vec3& lo, const glm::vec3& hi) { b.Span(lo, hi, kGrey, Surface::Paint).roughness = 1.0f; };
    const auto read = [&](const std::string& name, const glm::vec3& at) { L.readings.push_back({name, at}); };
    grey(P(-6.0f, -0.5f, -6.0f), P(26.0f, 0.0f, 6.0f));
    b.Marker("lab_ao", P(0.0f, 0.0f, 4.0f), 0.0f);
    read("ao_open", P(-1.5f, 0.0f, 1.0f));  // nothing within 1.5 m

    // The ball: r 0.1, readings beside it (across the view) and in front (towards the eye).
    {
        const float r = 0.1f;
        LevelBox&   ball = b.Ball(P(0.0f, r, 0.0f), r, kGrey);
        ball.roughness = 1.0f;
        for (const float s : {0.1f, 0.15f, 0.2f, 0.4f}) read("ao_ball_x" + std::to_string(std::lround(s * 100.0f)), P(s, 0.0f, 0.0f));
        read("ao_ball_z10", P(0.0f, 0.0f, r));  // (nearer than 0.1 the floor is under the ball from any eye above)
    }
    // The wall: 3 m wide, 1.5 m high, its face at z 0; readings on the floor in front of its middle,
    // and up its face (the same numbers, the floor in place of the wall).
    {
        grey(P(4.5f, 0.0f, -0.3f), P(7.5f, 1.5f, 0.0f));
        for (const float a : {0.03f, 0.1f, 0.2f, 0.3f, 0.45f, 0.8f}) read("ao_wall_" + std::to_string(std::lround(a * 100.0f)), P(6.0f, 0.0f, a));
        read("ao_wallup_10", P(6.0f, 0.1f, 0.0f));
        read("ao_wallup_30", P(6.0f, 0.3f, 0.0f));
        read("ao_wallup_100", P(6.0f, 1.0f, 0.0f));
        L.readings.push_back({"ao_noise_wall", P(6.0f, 0.0f, 0.12f), 6});  // the grain: 13 x 13 pixels where it is darkened
    }
    // The inside corner at (12, 0, 0): a wall behind (z < 0) and one to the right (x > 12).
    {
        grey(P(9.5f, 0.0f, -0.3f), P(12.3f, 1.5f, 0.0f));
        grey(P(12.0f, 0.0f, 0.0f), P(12.3f, 1.5f, 1.5f));
        read("ao_corner_foot", P(11.97f, 0.0f, 0.03f));  // 0.25
        read("ao_corner_edge", P(11.97f, 1.0f, 0.0f));   // on the back wall, 1 m up, by the other: 0.5
    }
    // The halo: a far wall (face at z -2), a box 0.4 x 1.2 x 0.4 and a pole 2 cm square standing at
    // z 0 in front of it. From the eye at (18, 1, 3), the readings sit on the far wall 4 cm outside
    // where each edge falls: 1 m up nothing is within reach (1), 0.4 m up the floor's share, alike
    // at each. (Not against a point further along: the pass reads a surface a little darker the
    // more slantwise it is seen, 0.017 at 35 degrees.)
    {
        const glm::vec2 eye{18.0f, 3.0f};  // x, z (1 m up)
        const float     wallZ = -2.0f;
        grey(P(14.0f, 0.0f, wallZ - 0.3f), P(22.0f, 3.0f, wallZ));
        grey(P(17.4f, 0.0f, -0.2f), P(17.8f, 1.2f, 0.2f));
        grey(P(18.59f, 0.0f, -0.01f), P(18.61f, 2.0f, 0.01f));
        // Where an upright edge at (x, z) falls on the far wall, seen from the eye (x on the wall).
        const auto onWall = [&](float x, float z) { return eye.x + (x - eye.x) * (eye.y - wallZ) / (eye.y - z); };
        const float boxLeft = onWall(17.4f, 0.2f), boxRight = onWall(17.8f, -0.2f);
        const float poleLeft = onWall(18.59f, 0.01f), poleRight = onWall(18.61f, -0.01f);
        for (const float y : {0.4f, 1.0f}) {
            const std::string cm = std::to_string(std::lround(y * 100.0f));
            read("ao_halo_box_l" + cm, P(boxLeft - 0.04f, y, wallZ));
            read("ao_halo_box_r" + cm, P(boxRight + 0.04f, y, wallZ));
            read("ao_halo_pole_l" + cm, P(poleLeft - 0.04f, y, wallZ));
            read("ao_halo_pole_r" + cm, P(poleRight + 0.04f, y, wallZ));
        }
        // A shelf floating 0.8 m up with a board along its back: the dark crease between them ends
        // at the shelf's right end, and past it, on the screen, lies the open far wall. Averaged
        // across that edge, the crease would darken the wall beside it. Readings 1.5 cm past where
        // the crease's end falls on the wall (3 x 3 pixels: within the blur's reach), and further on.
        grey(P(19.3f, 0.80f, -0.2f), P(19.9f, 0.82f, 0.2f));
        grey(P(19.3f, 0.82f, -0.2f), P(19.9f, 1.2f, -0.18f));
        const float t = (eye.y - wallZ) / (eye.y + 0.18f), endX = eye.x + (19.9f - eye.x) * t, endY = 1.0f + (0.82f - 1.0f) * t;  // (the crease at z -0.18)
        L.readings.push_back({"ao_ring_shelf", P(endX + 0.015f, endY, wallZ), 1});
        L.readings.push_back({"ao_ring_away", P(21.5f, endY, wallZ), 1});
    }
}

// ---------------------------------------------------------------------------------------------
// The calibration boards (docs/lab_pbr.md): the 24 patches of a ColorChecker (linear values from
// X-Rite's 2012 sRGB, docs/lab_pbr_pesquisa.md), matt (roughness 1), lying flat 0.8 m up in the
// dark. One board under the sun alone, no sky: a patch's radiance is albedo / pi x the sun's light
// x the cosine of its height ("## sun" at each capture says both). The other under an even sky of
// radiance 1 alone, no sun: albedo x 1. The same light in two units: if the sun and the sky agree,
// both boards read their albedos.
// ---------------------------------------------------------------------------------------------
void AddLabCalib(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    static const glm::vec3 kChecker[24] = {
        {0.171f, 0.084f, 0.058f}, {0.539f, 0.305f, 0.223f}, {0.122f, 0.195f, 0.337f}, {0.095f, 0.150f, 0.056f}, {0.235f, 0.216f, 0.440f}, {0.136f, 0.509f, 0.402f},
        {0.672f, 0.209f, 0.025f}, {0.080f, 0.105f, 0.381f}, {0.533f, 0.102f, 0.125f}, {0.112f, 0.045f, 0.150f}, {0.337f, 0.503f, 0.051f}, {0.745f, 0.366f, 0.027f},
        {0.040f, 0.047f, 0.305f}, {0.061f, 0.296f, 0.067f}, {0.429f, 0.037f, 0.045f}, {0.799f, 0.571f, 0.014f}, {0.497f, 0.093f, 0.301f}, {0.002f, 0.235f, 0.356f},
        {0.896f, 0.896f, 0.896f}, {0.578f, 0.578f, 0.578f}, {0.352f, 0.352f, 0.352f}, {0.195f, 0.195f, 0.195f}, {0.091f, 0.091f, 0.091f}, {0.034f, 0.034f, 0.034f},
    };
    for (int board = 0; board < 2; ++board) {
        const bool        sun  = board == 0;
        const std::string tag  = sun ? "sun" : "sky";
        const glm::vec3   C    = P(0.0f, 0.0f, sun ? 0.0f : 20.0f);
        LevelZone         zone{"lab_calib_" + tag, C + glm::vec3(-9.0f, -8.0f, -9.0f), C + glm::vec3(9.0f, 20.0f, 9.0f)};
        zone.bands       = false;
        zone.openSky     = true;
        zone.sun         = sun ? 1.0f : 0.0f;
        zone.skyZenith   = zone.skyHorizon = zone.skyBelow = glm::vec3(sun ? 0.0f : 1.0f);
        zone.skyPhysical = false;
        L.zones.push_back(zone);
        // Somewhere to stand, well away (its shadow and the player's off the board).
        b.Span(C + glm::vec3(5.5f, -0.2f, 5.5f), C + glm::vec3(7.5f, 0.0f, 7.5f), glm::vec3(0.03f), Surface::Paint);
        b.Marker("lab_calib_" + tag, C + glm::vec3(6.5f, 0.0f, 6.5f), 0.0f);
        // A black backing, the patches 1 cm proud of it: rows of six, the first row furthest back.
        b.Span(C + glm::vec3(-0.38f, 0.78f, -0.26f), C + glm::vec3(0.38f, 0.80f, 0.26f), glm::vec3(0.03f), Surface::Paint).roughness = 1.0f;
        for (int i = 0; i < 24; ++i) {
            const float x = -0.30f + 0.12f * static_cast<float>(i % 6), z = -0.18f + 0.12f * static_cast<float>(i / 6);
            b.Span(C + glm::vec3(x - 0.05f, 0.80f, z - 0.05f), C + glm::vec3(x + 0.05f, 0.81f, z + 0.05f), kChecker[i], Surface::Paint).roughness = 1.0f;
            char name[24];
            std::snprintf(name, sizeof(name), "cc_%s_%02d", tag.c_str(), i + 1);
            L.readings.push_back({name, C + glm::vec3(x, 0.81f, z), 6});
        }
    }
}

// ---------------------------------------------------------------------------------------------
// The lamp ruler (docs/lab_pbr.md): one lamp of intensity 1 ("as the sun's at 1 m": 1 / d² at d)
// 1 m over the end of a matt grey strip (albedo 0.5) 8.5 m long, in the dark. On the strip at x
// from below the lamp: 0.5 / pi x (1 + x²)^-1.5; on three cards facing it, 0.5 / pi / d². Its
// reach is 40 m: the window that ends it takes 0.3% at 8 m.
// ---------------------------------------------------------------------------------------------
void AddLabLamp(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    LevelZone  zone{"lab_lamp", O + glm::vec3(-9.0f, -8.0f, -9.0f), O + glm::vec3(12.0f, 20.0f, 9.0f)};
    zone.bands       = false;
    zone.openSky     = true;
    zone.sun         = 0.0f;
    zone.skyZenith   = zone.skyHorizon = zone.skyBelow = glm::vec3(0.0f);
    zone.skyPhysical = false;
    L.zones.push_back(zone);
    b.Span(P(1.0f, -0.2f, -5.0f), P(3.0f, 0.0f, -3.0f), glm::vec3(0.03f), Surface::Paint);  // to stand on, out of the light's way
    b.Marker("lab_lamp", P(2.0f, 0.0f, -4.0f), 0.0f);
    b.Span(P(-0.25f, -0.1f, -0.25f), P(8.5f, 0.0f, 0.25f), glm::vec3(0.5f), Surface::Paint).roughness = 1.0f;
    L.lights.push_back({P(0.0f, 1.0f, 0.0f), glm::vec3(1.0f), 1.0f, 40.0f});
    for (const float x : {0.0f, 0.5f, 1.0f, 2.0f, 4.0f, 8.0f}) {
        L.readings.push_back({"lamp_floor_" + std::to_string(std::lround(x * 10.0f)), P(x, 0.0f, 0.0f), 3});
    }
    // A half-rough metal plate (f0 0.9, roughness 0.5) beside the strip: a highlight alone, no
    // diffuse, so the specular lobe's size is read without the paint's light over it.
    LevelBox& metal = b.Span(P(0.3f, -0.1f, 0.45f), P(0.7f, 0.0f, 0.75f), glm::vec3(0.9f), Surface::Paint);
    metal.metallic  = 1.0f;
    metal.roughness = 0.5f;
    L.readings.push_back({"lamp_metal", P(0.5f, 0.0f, 0.6f), 3});
    // Cards 0.2 m square at the lamp's height, behind it, each turned to face it (out of each
    // other's light: off the line from the lamp to the next).
    const glm::vec2 cards[3] = {{-1.0f, -0.5f}, {-2.0f, 0.0f}, {-4.0f, 0.5f}};
    for (int i = 0; i < 3; ++i) {
        const glm::vec3 c{cards[i].x, 1.0f, cards[i].y};
        const glm::vec3 toLamp = glm::normalize(glm::vec3(0.0f, 1.0f, 0.0f) - c);
        const glm::quat turn   = glm::angleAxis(std::atan2(c.z, -c.x), glm::vec3(0.0f, 1.0f, 0.0f));
        b.Box(O + c, {0.005f, 0.1f, 0.1f}, glm::vec3(0.5f), Surface::Paint, turn).roughness = 1.0f;
        L.readings.push_back({"lamp_card_" + std::to_string(i + 1), O + c + toLamp * 0.005f, 3});
    }
}

// ---------------------------------------------------------------------------------------------
// The torch room (docs/lab_pbr.md): a closed room 4 x 3 x 4 m in the dark, matt, its far wall
// blue, its right wall red and 4 cm thin, the rest pale grey; behind the red wall a closed
// chamber no light can reach. A torch held at one point (LOCO_TORCH_FIX) is the only light, so
// all that lies outside its beam is light the walls sent on: off the blue wall it must be blue,
// off the red one red, falling away evenly along the floor, darker behind the crate, and nothing
// at all in the chamber. Each reading says how its surface faces: the game then sums the torch's
// patches there itself ("## torch"), for the probes' light to be held against.
// ---------------------------------------------------------------------------------------------
void AddLabGi(Level& L, const glm::vec3& O) {
    Builder    b{L};
    const auto P = [&](float x, float y, float z) { return O + glm::vec3(x, y, z); };
    const glm::vec3 kPale{0.7f, 0.7f, 0.7f}, kBlue{0.08f, 0.16f, 0.80f}, kRed{0.80f, 0.08f, 0.06f};
    LevelZone  zone{"lab_gi", O + glm::vec3(-9.0f, -8.0f, -9.0f), O + glm::vec3(9.0f, 20.0f, 9.0f)};
    zone.bands       = false;
    zone.openSky     = true;
    zone.sun         = 0.0f;
    zone.skyZenith   = zone.skyHorizon = zone.skyBelow = glm::vec3(0.0f);
    zone.skyPhysical = false;
    L.zones.push_back(zone);
    const auto wall = [&](const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& color) { b.Span(lo, hi, color, Surface::Paint).roughness = 1.0f; };
    const auto read = [&](const std::string& name, const glm::vec3& at, const glm::vec3& n) { L.readings.push_back({name, at, 3, n}); };
    b.Span(P(-1.0f, -0.2f, -6.0f), P(1.0f, 0.0f, -4.0f), glm::vec3(0.03f), Surface::Paint);  // to stand on, outside
    b.Marker("lab_gi", P(0.0f, 0.0f, -5.0f), 0.0f);
    b.Marker("lab_gi_in", P(-1.3f, 0.0f, -1.0f), 0.0f);
    wall(P(-2.2f, -0.2f, -2.2f), P(5.2f, 0.0f, 2.2f), kPale);   // the floor, room and chamber
    wall(P(-2.2f, 3.0f, -2.2f), P(5.2f, 3.2f, 2.2f), kPale);    // the ceiling
    wall(P(-2.2f, 0.0f, -2.2f), P(-2.0f, 3.0f, 2.2f), kPale);   // left
    wall(P(-2.0f, 0.0f, 2.0f), P(2.0f, 3.0f, 2.2f), kBlue);     // far
    wall(P(-2.0f, 0.0f, -2.2f), P(2.0f, 3.0f, -2.0f), kPale);   // near
    wall(P(2.0f, 0.0f, -2.0f), P(2.04f, 3.0f, 2.0f), kRed);     // right: thin
    wall(P(2.0f, 0.0f, 2.0f), P(5.2f, 3.0f, 2.2f), kPale);      // the chamber's far, near and right walls
    wall(P(2.0f, 0.0f, -2.2f), P(5.2f, 3.0f, -2.0f), kPale);
    wall(P(5.0f, 0.0f, -2.0f), P(5.2f, 3.0f, 2.0f), kPale);
    wall(P(1.0f, 0.0f, 0.2f), P(1.5f, 0.5f, 0.7f), kPale);      // a crate
    // Along the floor from the far wall towards the near one, outside the beam.
    read("gi_floor_a", P(0.0f, 0.0f, 0.3f), {0.0f, 1.0f, 0.0f});
    read("gi_floor_b", P(0.0f, 0.0f, -0.4f), {0.0f, 1.0f, 0.0f});
    read("gi_floor_c", P(0.0f, 0.0f, -1.1f), {0.0f, 1.0f, 0.0f});
    read("gi_floor_d", P(0.0f, 0.0f, -1.7f), {0.0f, 1.0f, 0.0f});
    // Behind the crate from the far wall, and the same place on the other side of the room.
    read("gi_crate_shade", P(1.25f, 0.0f, -0.05f), {0.0f, 1.0f, 0.0f});
    read("gi_crate_open", P(-1.25f, 0.0f, -0.05f), {0.0f, 1.0f, 0.0f});
    read("gi_left", P(-2.0f, 1.4f, -0.6f), {1.0f, 0.0f, 0.0f});
    read("gi_right", P(2.0f, 1.4f, -0.6f), {-1.0f, 0.0f, 0.0f});
    read("gi_near", P(-0.9f, 1.4f, -2.0f), {0.0f, 0.0f, 1.0f});
    read("gi_ceiling", P(0.0f, 3.0f, -0.6f), {0.0f, -1.0f, 0.0f});
    // The chamber: its floor, and the back of the thin wall.
    read("gi_leak_floor", P(3.0f, 0.0f, 0.0f), {0.0f, 1.0f, 0.0f});
    read("gi_leak_foot", P(2.12f, 0.0f, 0.0f), {0.0f, 1.0f, 0.0f});
    read("gi_leak_wall", P(2.04f, 1.4f, 0.0f), {1.0f, 0.0f, 0.0f});
    read("gi_leak_far", P(3.5f, 1.4f, 2.0f), {0.0f, 0.0f, -1.0f});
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
        zone.haze         = 0.012f;
        zone.fogDensity   = 0.05f;   // a mist lying on the yard
        zone.fogFalloff   = 0.6f;
        zone.fogBase      = O.y;
        zone.dust         = 0.6f;
        L.zones.push_back(zone);
    }
    b.Label(P(-0.9f, 2.45f, -2.5f), "EXIT  back to the test level");
    b.Portal("night_yard_exit", P(-0.9f, 0.0f, -2.5f), "night_yard_door", "", {0.3f, 1.0f, 0.4f});
    b.Marker("night_yard", P(0.5f, 0.0f, -1.2f), 0.0f);
    b.Marker("night_pipe", P(0.0f, 0.0f, 1.2f), 0.0f);           // in the pipe's mouth, facing along it
    b.Marker("night_yard_out", P(0.0f, 0.0f, 14.5f), 0.0f);      // out of the pipe, facing the yard
    b.Marker("night_container", P(-4.0f, 0.0f, 18.6f), 0.0f);    // in front of the open container
    b.Marker("night_hangar", P(0.0f, 0.0f, 36.0f), 0.0f);        // before the hangar door
    // Oil on the concrete where the lorries stand.
    L.decals.push_back({P(1.6f, 0.0f, 19.0f), {0.0f, 1.0f, 0.0f}, 0.55f});
    L.decals.push_back({P(-3.2f, 0.0f, 23.5f), {0.0f, 1.0f, 0.0f}, 0.38f});
    L.decals.push_back({P(0.4f, 0.0f, 33.0f), {0.0f, 1.0f, 0.0f}, 0.7f});

    // --- Ground and the yard's walls (3 m, not to be climbed) ----------------------------------
    b.Span(P(-36.0f, -0.5f, -10.0f), P(36.0f, 0.0f, 62.0f), kAsphalt, Surface::Asphalt);
    auto wall = [&](const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& col) { b.Span(lo, hi, col, Surface::Cast).climbable = false; };
    const glm::vec3 kYardWall{0.30f, 0.30f, 0.29f};
    wall(P(-30.3f, 0.0f, 12.6f), P(-30.0f, 3.0f, 56.0f), kYardWall);  // (between the end walls, not through them)
    wall(P(30.0f, 0.0f, 12.6f), P(30.3f, 3.0f, 56.0f), kYardWall);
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
    b.Span(P(-0.55f, -0.2f, 0.3f), P(0.55f, 0.006f, 12.3f), {0.20f, 0.19f, 0.16f}, Surface::Concrete).climbable = false;  // (a hair over the yard's ground, not in its plane)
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
        b.Span(c + glm::vec3(-1.17f, 0.0f, -3.03f), c + glm::vec3(1.17f, 0.12f, 3.03f), col * 0.6f, Surface::Wood);   // floor, between the sides
        b.Span(c + glm::vec3(-1.22f, 0.0f, -3.03f), c + glm::vec3(-1.17f, 2.54f, 3.03f), col, Surface::Paint);        // sides, up to the roof
        b.Span(c + glm::vec3(1.17f, 0.0f, -3.03f), c + glm::vec3(1.22f, 2.54f, 3.03f), col, Surface::Paint);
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
    // Every bag of the bag pack on the workbench, two rows of six, each one to pick up and wear.
    const std::vector<std::string>& bags = PropLibrary::BagModels();
    for (size_t i = 0; i < bags.size(); ++i) {
        const PropDef bag = PropLibrary::LootBag(bags[i]);
        b.Prop(bag, P(-2.5f + static_cast<float>(i % 6), 0.9f + bag.shape.half.y + 0.01f, 50.5f + static_cast<float>(i / 6)));
    }

    // --- Lamp posts: sodium yellow, each a lit head and a lamp ----------------------------------
    for (const glm::vec3& p : {glm::vec3(-25.0f, 0.0f, 15.5f), glm::vec3(-8.0f, 0.0f, 35.0f), glm::vec3(7.5f, 0.0f, 14.5f), glm::vec3(25.0f, 0.0f, 37.0f), glm::vec3(-26.0f, 0.0f, 50.0f)}) {
        b.Span(P(p.x - 0.08f, 0.0f, p.z - 0.08f), P(p.x + 0.08f, 7.0f, p.z + 0.08f), {0.25f, 0.25f, 0.26f}, Surface::Metal).climbable = false;
        b.Span(P(p.x - 0.05f, 6.9f, p.z - 0.05f), P(p.x + 0.9f, 7.0f, p.z + 0.05f), {0.25f, 0.25f, 0.26f}, Surface::Metal, false);
        b.Glow(P(p.x + 0.6f, 6.8f, p.z - 0.15f), P(p.x + 1.1f, 6.9f, p.z + 0.15f), {1.0f, 0.7f, 0.4f}, kSodium * 6.0f);
        b.Spot(P(p.x + 0.85f, 6.6f, p.z), kSodium, 46.0f, 18.0f, 66.0f);  // a street lamp: a cone of light, and of mist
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
            for (float side : {-1.0f, 1.0f}) b.Box({46.0f, 1.2f, side * 26.8f}, {0.4f, 1.2f, 18.8f}, kDark).climbable = false;
            continue;
        }
        // The walls along x take the corners; those along z stop at their inner faces (two walls
        // through each other at a corner would draw their tops one through the other).
        b.Box(alongX ? glm::vec3(0.0f, 1.2f, sign * 46.0f) : glm::vec3(sign * 46.0f, 1.2f, 0.0f),
              alongX ? glm::vec3(46.4f, 1.2f, 0.4f) : glm::vec3(0.4f, 1.2f, 45.6f), kDark)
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
        b.Line({x, 0.004f, -30.0f}, 0.4f, 0.4f, kYellow);  // (over the pad, not in its plane)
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
        // (The police yard is a level of its own: this pad starts the game again there.)
        b.Portal("to_police", {0.0f, 0.0f, 6.5f}, "level:police", "POLICE YARD  step on the pad", {1.0f, 0.25f, 0.15f});
        b.Marker("apartment_door", {-2.5f, 0.0f, 4.9f}, kPi);
        b.Marker("night_yard_door", {2.5f, 0.0f, 4.9f}, kPi);
        b.Marker("pads", {0.0f, 0.0f, 3.6f}, 0.0f);
        AddApartment(L, {kApartmentX, kApartmentFloor, 0.0f});
        AddPbrLab(L, {kPbrLabX, 0.0f, kPbrLabZ});
        AddPbrFurnace(L, {kPbrLabX, 0.0f, kPbrLabZ + 60.0f});
        AddBakeLab(L, {kBakeLabX, 0.0f, kBakeLabZ});
        AddLabAo(L, {kLabRowX, 0.0f, kLabRowZ});
        AddLabCalib(L, {kLabRowX + 40.0f, 0.0f, kLabRowZ});
        AddLabLamp(L, {kLabRowX + 80.0f, 0.0f, kLabRowZ});
        AddLabGi(L, {kLabRowX + 120.0f, 0.0f, kLabRowZ});
        AddNightYard(L, {kNightYardX, 0.0f, kNightYardZ});
    }

    AddProvingGround(L, kProvingGroundX);
    return L;
}

// ---------------------------------------------------------------------------------------------
// The city: a level of its own (SimOptions::level = "city"), built to look like a place and not
// like a test: four blocks between asphalt streets (flats in brick, shops with glass fronts, a
// small park, a car park), a ring of taller buildings round them that closes the map, pavements
// with kerbs, road markings, lamp posts, traffic lights, benches, parked cars, people walking.
// Every finish here has maps of its own (Level::finished).
// Streets run along x and z at -60, 0 and 60, 12 m wide. Markers: city_cross (the middle),
// city_drive (a lap of the south-west block starts here), city_crash, city_shoot, city_park.
// ---------------------------------------------------------------------------------------------
Level BuildCityLevel() {
    Level   L;
    Builder b{L};
    L.finished = true;
    const glm::vec3 kAsphalt{0.105f, 0.105f, 0.11f}, kWalk{0.38f, 0.375f, 0.36f}, kKerb{0.46f, 0.455f, 0.44f}, kLine{0.62f, 0.62f, 0.59f}, kYellowLine{0.74f, 0.56f, 0.08f};
    const glm::vec3 kTrim{0.52f, 0.50f, 0.47f}, kFrame{0.14f, 0.14f, 0.15f}, kSteel{0.10f, 0.11f, 0.12f};
    const float     kRoad = 6.0f, kWalkW = 3.0f, kWalkH = 0.15f;
    const float     kStreets[3] = {-60.0f, 0.0f, 60.0f};
    {
        LevelZone zone{"city", {-110.0f, -10.0f, -110.0f}, {110.0f, 90.0f, 110.0f}};
        zone.bands      = false;
        zone.openSky    = true;
        // A clear day's air: about 6 km seen (extinction 3.9 / visibility). 0.0018 (2 km, a hazy
        // day) laid a grey veil over the street once the screen was sRGB-encoded.
        zone.fogDensity = 0.0006f;
        zone.fogFalloff = 0.04f;
        L.zones.push_back(zone);
        LevelClouds c;  // fair-weather cumulus, a kilometre up
        c.min.y    = 950.0f;
        c.max.y    = 2100.0f;
        c.coverage = 0.46f;
        L.clouds.push_back(c);
    }
    uint32_t seed = 977u;
    auto     rnd  = [&]() {
        seed = Hash(seed + 0x9e3779b9U);
        return static_cast<float>(seed & 0xffffff) / 16777216.0f;
    };

    // ---- The ground: asphalt everywhere, the pavements laid on it ---------------------------
    // (In pieces of 36 m at most: ray casts lose their precision on very large boxes, and wheels
    // are rays; someone running along one box hundreds of metres long sank into it.)
    auto pieces = [&](float x0, float z0, float x1, float z1, float y0, float y1, const glm::vec3& col, Surface surface) {
        const int nx = std::max(1, static_cast<int>(std::ceil((x1 - x0) / 36.0f - 1e-3f))), nz = std::max(1, static_cast<int>(std::ceil((z1 - z0) / 36.0f - 1e-3f)));
        for (int ix = 0; ix < nx; ++ix) {
            for (int iz = 0; iz < nz; ++iz) {
                const float ax = x0 + (x1 - x0) * static_cast<float>(ix) / static_cast<float>(nx), bx = x0 + (x1 - x0) * static_cast<float>(ix + 1) / static_cast<float>(nx);
                const float az = z0 + (z1 - z0) * static_cast<float>(iz) / static_cast<float>(nz), bz = z0 + (z1 - z0) * static_cast<float>(iz + 1) / static_cast<float>(nz);
                b.Span({ax, y0, az}, {bx, y1, bz}, col, surface);
            }
        }
    };
    pieces(-90.0f, -90.0f, 90.0f, 90.0f, -0.5f, 0.0f, kAsphalt, Surface::Asphalt);
    auto pavement = [&](float x0, float z0, float x1, float z1) { pieces(x0, z0, x1, z1, -0.2f, kWalkH, kWalk, Surface::Floor); };
    auto kerb = [&](float x0, float z0, float x1, float z1) {  // a strip of lighter stone along a pavement's edge
        b.Span({x0, -0.2f, z0}, {x1, kWalkH + 0.004f, z1}, kKerb, Surface::Cast, false);
    };
    // ---- Road markings ------------------------------------------------------------------------
    // (x, z) of a point `along` a street that runs along z at x = c (or along x at z = c), `across` from its middle.
    auto place = [&](bool alongZ, float c, float along, float across) { return alongZ ? glm::vec3(c + across, 0.0f, along) : glm::vec3(along, 0.0f, c + across); };
    auto mark  = [&](bool alongZ, float c, float along, float across, float halfAlong, float halfAcross, const glm::vec3& col) {
        const glm::vec3 p = place(alongZ, c, along, across);
        b.Line(p, alongZ ? halfAcross : halfAlong, alongZ ? halfAlong : halfAcross, col * (0.85f + 0.3f * rnd()));
    };
    for (int dir = 0; dir < 2; ++dir) {
        const bool alongZ = dir == 0;
        for (float c : kStreets) {
            const float segs[2][2] = {{-60.0f + kRoad + 3.6f, -kRoad - 3.6f}, {kRoad + 3.6f, 60.0f - kRoad - 3.6f}};
            for (const auto& s : segs) {
                const float mid = 0.5f * (s[0] + s[1]), half = 0.5f * (s[1] - s[0]);
                // The double line down the middle, the lines that edge the parking lanes (dashed).
                mark(alongZ, c, mid, -0.12f, half, 0.06f, kYellowLine);
                mark(alongZ, c, mid, 0.12f, half, 0.06f, kYellowLine);
                for (float a = s[0] + 1.5f; a < s[1] - 1.0f; a += 6.0f) {
                    mark(alongZ, c, a + 1.5f, -3.9f, 1.5f, 0.05f, kLine);
                    mark(alongZ, c, a + 1.5f, 3.9f, 1.5f, 0.05f, kLine);
                }
                // At each end: the stop line across the lane that arrives, and the crossing's stripes.
                for (int e = 0; e < 2; ++e) {
                    const float end = s[e], out = e == 0 ? -1.0f : 1.0f;  // towards the junction
                    mark(alongZ, c, end + out * 0.2f, (alongZ ? -out : out) * 0.5f * kRoad, 0.2f, 0.5f * kRoad - 0.3f, kLine);
                    for (float x = -kRoad + 0.75f; x < kRoad - 0.3f; x += 1.1f) mark(alongZ, c, end + out * 2.1f, x, 1.2f, 0.28f, kLine);
                }
            }
        }
    }

    // ---- What stands in the street ------------------------------------------------------------
    auto lampPost = [&](const glm::vec3& at, const glm::vec3& toRoad) {
        b.Round(at, 0.11f, 0.0f, 0.5f, kSteel, Surface::Metal, false);
        b.Round(at, 0.065f, 0.5f, 6.4f, kSteel, Surface::Metal, false);
        const glm::vec3 arm = at + glm::vec3(0.0f, 6.4f, 0.0f) + toRoad * 0.85f;
        const bool      xn  = std::abs(toRoad.x) > 0.5f;
        b.Box(arm, xn ? glm::vec3(0.9f, 0.04f, 0.04f) : glm::vec3(0.04f, 0.04f, 0.9f), kSteel, Surface::Metal, kQuatIdentity, false).shade = true;
        b.Box(arm + toRoad * 0.75f - kUp * 0.02f, xn ? glm::vec3(0.32f, 0.06f, 0.13f) : glm::vec3(0.13f, 0.06f, 0.32f), kSteel * 1.6f, Surface::Metal, kQuatIdentity, false).shade = true;
        b.Box(arm + toRoad * 0.75f - kUp * 0.085f, xn ? glm::vec3(0.26f, 0.008f, 0.09f) : glm::vec3(0.09f, 0.008f, 0.26f), {0.85f, 0.86f, 0.84f}, Surface::Paint, kQuatIdentity, false);
    };
    auto bench = [&](const glm::vec3& at, bool alongX, float facing) {  // facing: +1 or -1 along the other axis
        const glm::vec3 a = alongX ? glm::vec3(1, 0, 0) : glm::vec3(0, 0, 1), o = (alongX ? glm::vec3(0, 0, 1) : glm::vec3(1, 0, 0)) * facing;
        auto            box = [&](const glm::vec3& c, float along, float h, float depth, const glm::vec3& col, Surface s, bool solid) -> LevelBox& {
            return b.Box(c, alongX ? glm::vec3(along, h, depth) : glm::vec3(depth, h, along), col, s, kQuatIdentity, solid);
        };
        for (int i = 0; i < 3; ++i) box(at + kUp * 0.45f + o * (-0.15f + 0.15f * static_cast<float>(i)), 0.8f, 0.02f, 0.065f, {0.42f, 0.27f, 0.14f}, Surface::Wood, false).shade = true;
        for (int i = 0; i < 2; ++i) box(at + kUp * (0.62f + 0.17f * static_cast<float>(i)) - o * 0.25f, 0.8f, 0.065f, 0.02f, {0.42f, 0.27f, 0.14f}, Surface::Wood, false).shade = true;
        for (int s = -1; s <= 1; s += 2) {
            box(at + a * (0.68f * static_cast<float>(s)) + kUp * 0.22f, 0.025f, 0.22f, 0.22f, kSteel, Surface::Metal, false).shade = true;
            box(at + a * (0.68f * static_cast<float>(s)) + kUp * 0.65f - o * 0.25f, 0.025f, 0.22f, 0.025f, kSteel, Surface::Metal, false).shade = true;
        }
        LevelBox& solid = box(at + kUp * 0.24f, 0.8f, 0.24f, 0.24f, kSteel, Surface::Metal, true);
        solid.visible   = false;
    };
    auto bin = [&](const glm::vec3& at) {
        b.Round(at, 0.24f, 0.0f, 0.82f, {0.07f, 0.16f, 0.10f}, Surface::Metal);
        b.Disc(at, 0.26f, 0.82f, 0.86f, kSteel, Surface::Metal);
    };
    auto hydrant = [&](const glm::vec3& at) {
        b.Round(at, 0.10f, 0.0f, 0.55f, {0.55f, 0.07f, 0.05f}, Surface::Paint);
        b.Disc(at, 0.13f, 0.55f, 0.60f, {0.55f, 0.07f, 0.05f}, Surface::Paint);
        b.Ball(at + kUp * 0.62f, 0.09f, {0.55f, 0.07f, 0.05f});
    };
    auto bollard = [&](const glm::vec3& at) { b.Round(at, 0.075f, 0.0f, 0.85f, {0.50f, 0.49f, 0.47f}, Surface::Cast); };
    auto planter = [&](const glm::vec3& lo, const glm::vec3& hi) {
        b.Span(lo, hi, {0.52f, 0.50f, 0.47f}, Surface::Cast);
        b.Span({lo.x + 0.08f, hi.y, lo.z + 0.08f}, {hi.x - 0.08f, hi.y + 0.45f, hi.z - 0.08f}, {0.045f, 0.08f, 0.035f}, Surface::Grass, false).shade = true;
    };
    auto trafficLight = [&](const glm::vec3& at, const glm::vec3& over, int lit) {  // `over`: the way its arm reaches over the road
        b.Round(at, 0.09f, 0.0f, 5.4f, kSteel, Surface::Metal, false);
        const bool xn = std::abs(over.x) > 0.5f;
        b.Box(at + kUp * 5.3f + over * 2.0f, xn ? glm::vec3(2.0f, 0.05f, 0.05f) : glm::vec3(0.05f, 0.05f, 2.0f), kSteel, Surface::Metal, kQuatIdentity, false).shade = true;
        const glm::vec3 head = at + kUp * 4.75f + over * 3.7f;
        b.Box(head, xn ? glm::vec3(0.16f, 0.50f, 0.12f) : glm::vec3(0.12f, 0.50f, 0.16f), {0.03f, 0.03f, 0.03f}, Surface::Paint, kQuatIdentity, false).shade = true;
        const glm::vec3 face = glm::cross(kUp, over);  // it shows its lamps to the street it stands on
        const glm::vec3 cols[3] = {{0.9f, 0.05f, 0.03f}, {0.9f, 0.55f, 0.03f}, {0.05f, 0.8f, 0.25f}};
        for (int i = 0; i < 3; ++i) {
            for (float s = -1.0f; s <= 1.0f; s += 2.0f)
                b.Ball(head + kUp * (0.32f - 0.32f * static_cast<float>(i)) + face * (0.125f * s), 0.085f, cols[i] * (i == lit ? 1.0f : 0.12f), i == lit ? cols[i] * 6.0f : glm::vec3(0.0f));
        }
    };

    // ---- Buildings ----------------------------------------------------------------------------
    // A box of a building with what shows a building: windows in frames with sills, a door, a
    // band at each floor, a parapet, shop fronts under an awning. `faces`: bit 0 the side at x0,
    // 1 at x1, 2 at z0, 3 at z1.
    auto building = [&](float x0, float z0, float x1, float z1, Surface wall, const glm::vec3& col, int storeys, bool shop, int faces) {
        const float base = kWalkH, ground = shop ? 4.0f : 3.3f, storey = 3.1f;
        const float top  = base + ground + storey * static_cast<float>(storeys - 1) + 0.9f;
        const bool  office = wall == Surface::Concrete || wall == Surface::Cast;
        b.Span({x0, 0.0f, z0}, {x1, top, z1}, col, wall).climbable = false;
        b.Span({x0 - 0.08f, top - 0.14f, z0 - 0.08f}, {x1 + 0.08f, top + 0.05f, z1 + 0.08f}, kTrim, Surface::Cast, false).shade = true;
        b.Span({x0 + 0.3f, top - 0.9f, z0 + 0.3f}, {x1 - 0.3f, top + 0.07f, z1 - 0.3f}, {0.13f, 0.13f, 0.14f}, Surface::Asphalt, false);
        for (int s = 0; s < storeys - 1 || s == 0; ++s) {
            const float y = base + ground + storey * static_cast<float>(s) - 0.05f;
            if (y > top - 1.0f) break;
            b.Span({x0 - 0.04f, y - 0.09f, z0 - 0.04f}, {x1 + 0.04f, y + 0.09f, z1 + 0.04f}, kTrim, Surface::Cast, false);
        }
        b.Span({x0 - 0.03f, 0.0f, z0 - 0.03f}, {x1 + 0.03f, base + 0.45f, z1 + 0.03f}, col * 0.55f, Surface::Cast, false);  // the plinth
        // On the roof: what roofs have.
        for (int i = 0; i < 2; ++i) {
            const float ux = glm::mix(x0 + 2.0f, x1 - 3.0f, rnd()), uz = glm::mix(z0 + 2.0f, z1 - 3.0f, rnd());
            b.Span({ux, top, uz}, {ux + 1.4f, top + 0.95f, uz + 1.0f}, {0.62f, 0.63f, 0.64f}, Surface::Metal, false).shade = true;
        }
        const glm::vec3 awning = glm::vec3(0.12f + 0.5f * rnd(), 0.10f + 0.25f * rnd(), 0.08f + 0.3f * rnd());
        for (int f = 0; f < 4; ++f) {
            if (!(faces & (1 << f))) continue;
            const bool      xn = f < 2;
            const glm::vec3 o  = xn ? glm::vec3(f == 0 ? -1.0f : 1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, f == 2 ? -1.0f : 1.0f);
            const glm::vec3 t  = xn ? glm::vec3(0.0f, 0.0f, 1.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
            const glm::vec3 start = xn ? glm::vec3(f == 0 ? x0 : x1, 0.0f, z0) : glm::vec3(x0, 0.0f, f == 2 ? z0 : z1);
            const float     W     = xn ? z1 - z0 : x1 - x0;
            auto fbox = [&](const glm::vec3& c, float along, float h, float depth, const glm::vec3& colour, Surface s) -> LevelBox& {
                return b.Box(c, xn ? glm::vec3(depth, h, along) : glm::vec3(along, h, depth), colour, s, kQuatIdentity, false);
            };
            auto window = [&](const glm::vec3& p, float w, float h, bool sill) {
                // The pane: dark, smooth; what it shows is the sky and the street mirrored in it.
                const float r = rnd();
                LevelBox&   g = fbox(p + o * 0.02f, 0.5f * w, 0.5f * h, 0.02f, r > 0.82f ? glm::vec3(0.30f, 0.27f, 0.21f) : glm::vec3(0.035f, 0.045f, 0.055f) * (0.6f + 0.9f * r), Surface::Paint);
                g.roughness   = r > 0.82f ? 0.35f : 0.04f;
                g.metallic    = 0.0f;
                fbox(p + kUp * (0.5f * h + 0.04f) + o * 0.04f, 0.5f * w + 0.08f, 0.04f, 0.04f, kFrame, Surface::Paint);
                fbox(p + t * (0.5f * w + 0.04f) + o * 0.04f, 0.04f, 0.5f * h, 0.04f, kFrame, Surface::Paint);
                fbox(p - t * (0.5f * w + 0.04f) + o * 0.04f, 0.04f, 0.5f * h, 0.04f, kFrame, Surface::Paint);
                if (w > 1.0f) fbox(p + o * 0.03f, 0.02f, 0.5f * h, 0.03f, kFrame, Surface::Paint);
                if (sill) fbox(p - kUp * (0.5f * h + 0.04f) + o * 0.07f, 0.5f * w + 0.14f, 0.04f, 0.07f, kTrim, Surface::Cast).shade = true;
                else fbox(p - kUp * (0.5f * h + 0.04f) + o * 0.04f, 0.5f * w + 0.08f, 0.04f, 0.04f, kFrame, Surface::Paint);
            };
            const int   bays    = std::max(1, static_cast<int>((W - 1.2f) / (office ? 3.4f : 2.7f)));
            const float bw      = (W - 1.2f) / static_cast<float>(bays);
            const int   doorBay = static_cast<int>(rnd() * static_cast<float>(bays)) % bays;
            for (int s = 0; s < storeys; ++s) {
                for (int i = 0; i < bays; ++i) {
                    const glm::vec3 p = start + t * (0.6f + (static_cast<float>(i) + 0.5f) * bw);
                    if (s == 0) {
                        if (i == doorBay) {
                            fbox(p + kUp * (base + 1.1f) + o * 0.03f, 0.55f, 1.1f, 0.03f, shop ? glm::vec3(0.05f, 0.06f, 0.07f) : glm::vec3(0.22f, 0.12f, 0.07f), shop ? Surface::Metal : Surface::Wood);
                            fbox(p + kUp * (base + 2.26f) + o * 0.05f, 0.67f, 0.06f, 0.05f, kFrame, Surface::Paint);
                            fbox(p + t * 0.61f + kUp * (base + 1.1f) + o * 0.05f, 0.06f, 1.1f, 0.05f, kFrame, Surface::Paint);
                            fbox(p - t * 0.61f + kUp * (base + 1.1f) + o * 0.05f, 0.06f, 1.1f, 0.05f, kFrame, Surface::Paint);
                            fbox(p + kUp * (base + 0.04f) + o * 0.25f, 0.75f, 0.04f, 0.25f, kTrim, Surface::Cast);  // the step
                        } else if (shop) {
                            window(p + kUp * (base + 0.55f + 1.3f), bw - 0.5f, 2.6f, false);
                        } else {
                            window(p + kUp * (base + 1.85f), 1.2f, 1.4f, true);
                        }
                    } else {
                        const float y = base + ground + storey * static_cast<float>(s - 1);
                        if (office) window(p + kUp * (y + 1.65f), bw - 0.7f, 1.9f, false);
                        else window(p + kUp * (y + 1.65f), 1.25f, 1.5f, true);
                    }
                }
            }
            if (shop) {
                // The awning over the shop fronts, and the board above it.
                LevelBox& a = b.Box(start + t * (0.5f * W) + kUp * (base + 3.3f) + o * 0.75f, xn ? glm::vec3(0.78f, 0.025f, 0.5f * W - 0.5f) : glm::vec3(0.5f * W - 0.5f, 0.025f, 0.78f), awning,
                                    Surface::Fabric, glm::angleAxis(-Radians(16.0f), glm::cross(o, kUp)), false);
                a.shade     = true;
                fbox(start + t * (0.5f * W) + kUp * (base + 3.75f) + o * 0.05f, 0.5f * W - 0.5f, 0.22f, 0.05f, awning * 0.45f, Surface::Paint);
            }
        }
    };
    const glm::vec3 kBrickRed{0.36f, 0.14f, 0.10f}, kBrickBrown{0.33f, 0.21f, 0.14f}, kBrickDark{0.24f, 0.12f, 0.10f}, kBrickBuff{0.52f, 0.40f, 0.26f};
    const glm::vec3 kCream{0.52f, 0.47f, 0.37f}, kPlasterGrey{0.44f, 0.45f, 0.44f}, kPlasterBlue{0.30f, 0.37f, 0.42f}, kOffice{0.36f, 0.36f, 0.35f};

    // ---- The four blocks ----------------------------------------------------------------------
    const float in0 = kRoad, in1 = 60.0f - kRoad;  // a block: from 6 to 54 on each axis, mirrored by its signs
    auto X = [&](float sx, float a, float c) { return sx > 0.0f ? glm::vec2(a, c) : glm::vec2(-c, -a); };  // an interval, mirrored
    for (float sx = -1.0f; sx <= 1.0f; sx += 2.0f) {
        for (float sz = -1.0f; sz <= 1.0f; sz += 2.0f) {
            const glm::vec2 bx = X(sx, in0, in1), bz = X(sz, in0, in1);
            const bool      lot = sx > 0.0f && sz < 0.0f;
            if (!lot) {
                pavement(bx.x, bz.x, bx.y, bz.y);
            } else {  // the car park: a pavement round it only, the asphalt inside
                pavement(bx.x, bz.x, bx.y, bz.x + kWalkW), pavement(bx.x, bz.y - kWalkW, bx.y, bz.y);
                pavement(bx.x, bz.x + kWalkW, bx.x + kWalkW, bz.y - kWalkW), pavement(bx.y - kWalkW, bz.x + kWalkW, bx.y, bz.y - kWalkW);
            }
            kerb(bx.x, bz.x, bx.y, bz.x + 0.16f), kerb(bx.x, bz.y - 0.16f, bx.y, bz.y), kerb(bx.x, bz.x, bx.x + 0.16f, bz.y), kerb(bx.y - 0.16f, bz.x, bx.y, bz.y);
            // Lamp posts along the kerbs, a bin and a hydrant by them, bollards at the corners.
            for (int side = 0; side < 4; ++side) {
                const bool      alongX = side < 2;
                const float     edge   = alongX ? (side == 0 ? bz.x : bz.y) : (side == 2 ? bx.x : bx.y);
                const float     inward = (side % 2 == 0) ? 1.0f : -1.0f;
                const glm::vec3 toRoad = alongX ? glm::vec3(0.0f, 0.0f, -inward) : glm::vec3(-inward, 0.0f, 0.0f);
                for (float a = 12.0f; a < 54.0f - 6.0f; a += 18.0f) {
                    const float     along = (alongX ? sx : sz) * a;
                    const glm::vec3 at    = alongX ? glm::vec3(along, kWalkH, edge + inward * 0.55f) : glm::vec3(edge + inward * 0.55f, kWalkH, along);
                    lampPost(at, toRoad);
                    const glm::vec3 step = alongX ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f);
                    if (rnd() < 0.6f) bin(at + step * 1.6f);
                    if (rnd() < 0.3f) hydrant(at - step * 2.2f);
                }
            }
            for (float cx : {bx.x, bx.y}) {
                for (float cz : {bz.x, bz.y}) {
                    const float ix = cx == bx.x ? 0.6f : -0.6f, iz = cz == bz.x ? 0.6f : -0.6f;
                    bollard({cx + ix, kWalkH, cz + iz});
                }
            }
        }
    }
    const float b0 = in0 + kWalkW, b1 = in1 - kWalkW;  // where a block's buildings stand: 9 to 51
    // North-west: flats in brick, an alley between them.
    building(-b1, b0, -b1 + 20.0f, b0 + 20.0f, Surface::Brick, kBrickRed, 5, false, 15);
    building(-b0 - 20.0f, b0, -b0, b0 + 20.0f, Surface::Brick, kBrickBrown, 4, true, 15);
    building(-b1, b1 - 19.0f, -b1 + 20.0f, b1, Surface::Brick, kBrickBuff, 6, false, 15);
    building(-b0 - 20.0f, b1 - 19.0f, -b0, b1, Surface::Plaster, kCream, 4, false, 15);
    // North-east: shops along the street, offices behind.
    building(b0, b0, b1, b0 + 16.0f, Surface::Plaster, kPlasterGrey, 2, true, 15);
    building(b0, b0 + 20.0f, b0 + 18.0f, b1, Surface::Brick, kBrickDark, 3, true, 15);
    building(b0 + 22.0f, b0 + 20.0f, b1, b1, Surface::Concrete, kOffice, 7, false, 15);
    // South-east: the car park and the shop at its far corner.
    building(b1 - 14.0f, -b1, b1, -b1 + 12.0f, Surface::Plaster, kPlasterBlue, 1, true, 15);
    for (int row = 0; row < 2; ++row) {
        const float z = -b0 - 6.0f - 13.0f * static_cast<float>(row);
        for (int i = 0; i <= 9; ++i) b.Line({b0 + 3.0f + 2.7f * static_cast<float>(i), 0.0f, z - 2.4f}, 0.05f, 2.4f, kLine);
        b.Line({b0 + 3.0f + 2.7f * 4.5f, 0.0f, z}, 2.7f * 4.5f, 0.05f, kLine);
    }
    L.decals.push_back({{b0 + 9.5f, 0.0f, -b0 - 8.5f}, {0.0f, 1.0f, 0.0f}, 0.5f});
    L.decals.push_back({{b0 + 20.5f, 0.0f, -b0 - 21.0f}, {0.0f, 1.0f, 0.0f}, 0.4f});
    L.decals.push_back({{b0 + 15.0f, 0.0f, -b0 - 9.0f}, {0.0f, 1.0f, 0.0f}, 0.3f});
    // South-west: the park. A lawn, two paths that cross at a fountain, hedges, benches.
    {
        const float     p0 = -b1, p1 = -b0;
        const glm::vec3 kGrassCol{0.07f, 0.105f, 0.04f}, kPath{0.42f, 0.39f, 0.33f}, kHedge{0.04f, 0.07f, 0.03f};
        pieces(p0, p0, p1, p1, kWalkH - 0.05f, kWalkH + 0.03f, kGrassCol, Surface::Grass);
        b.Span({-31.5f, kWalkH, p0}, {-28.5f, kWalkH + 0.045f, p1}, kPath, Surface::Floor, false);
        b.Span({p0, kWalkH, -31.5f}, {p1, kWalkH + 0.045f, -28.5f}, kPath, Surface::Floor, false);
        const glm::vec3 mid{-30.0f, kWalkH, -30.0f};
        b.Disc(mid, 6.0f, 0.0f, 0.05f, kPath, Surface::Floor);
        b.Round(mid, 2.6f, 0.0f, 0.55f, {0.58f, 0.57f, 0.54f}, Surface::Cast);
        b.Disc(mid, 2.35f, 0.55f, 0.56f, {0.05f, 0.10f, 0.11f}, Surface::Water);
        b.Round(mid, 0.35f, 0.0f, 1.5f, {0.58f, 0.57f, 0.54f}, Surface::Cast);
        b.Disc(mid, 0.9f, 1.5f, 1.62f, {0.58f, 0.57f, 0.54f}, Surface::Cast);
        for (float s = -1.0f; s <= 1.0f; s += 2.0f) {
            bench({-30.0f + 4.6f * s, kWalkH, -30.0f + 3.2f}, false, -s);
            bench({-30.0f + 3.2f, kWalkH, -30.0f + 4.6f * s}, true, -s);
            bench({-30.0f + 12.0f * s, kWalkH, -27.6f}, true, -1.0f);
            bench({-27.6f, kWalkH, -30.0f + 12.0f * s}, false, -1.0f);
        }
        // Hedges along the park's edge, open where the paths come in.
        for (float s = -1.0f; s <= 1.0f; s += 2.0f) {
            for (float e : {p0, p1}) {
                const float a0 = s < 0.0f ? p0 + 0.2f : -28.0f, a1 = s < 0.0f ? -32.0f : p1 - 0.2f;
                const float in = e == p0 ? 0.2f : -0.9f;
                b.Span({a0, kWalkH, e + in}, {a1, kWalkH + 0.95f, e + in + 0.7f}, kHedge, Surface::Grass).climbable = true;
                b.Span({e + in, kWalkH, a0}, {e + in + 0.7f, kWalkH + 0.95f, a1}, kHedge, Surface::Grass).climbable = true;
            }
        }
        for (float sx = -1.0f; sx <= 1.0f; sx += 2.0f) {
            for (float sz = -1.0f; sz <= 1.0f; sz += 2.0f) lampPost({-30.0f + 7.5f * sx, kWalkH, -30.0f + 7.5f * sz}, glm::vec3(-sx, 0.0f, 0.0f));
        }
    }
    // Planters before the shops, a bus shelter on the main street.
    for (float x = b0 + 3.0f; x < b1 - 3.0f; x += 9.0f) planter({x, kWalkH, in0 + 1.1f}, {x + 1.8f, kWalkH + 0.5f, in0 + 1.7f});
    {
        const glm::vec3 s{-in0 - 1.6f, kWalkH, 30.0f};
        for (float e = -1.0f; e <= 1.0f; e += 2.0f) b.Round(s + glm::vec3(0.0f, 0.0f, 1.9f * e), 0.04f, 0.0f, 2.4f, kSteel, Surface::Metal, false);
        b.Glass(s + glm::vec3(-0.02f, 0.3f, -1.85f), s + glm::vec3(0.02f, 2.2f, 1.85f));
        b.Span(s + glm::vec3(-0.2f, 2.4f, -2.1f), s + glm::vec3(1.3f, 2.46f, 2.1f), kSteel, Surface::Metal, false).shade = true;
        bench(s + glm::vec3(0.45f, 0.0f, 0.0f), false, 1.0f);
    }

    // ---- The ring of buildings that closes the map --------------------------------------------
    {
        const float o0 = 60.0f + kRoad, o1 = o0 + kWalkW, o2 = o1 + 14.0f;  // pavement from 66 to 69, buildings to 83
        pavement(-o1, o0, o1, o1), pavement(-o1, -o1, o1, -o0), pavement(o0, -o0, o1, o0), pavement(-o1, -o0, -o0, o0);
        kerb(-o0, o0, o0, o0 + 0.16f), kerb(-o0, -o0 - 0.16f, o0, -o0), kerb(o0, -o0, o0 + 0.16f, o0), kerb(-o0 - 0.16f, -o0, -o0, o0);
        const Surface   walls[5] = {Surface::Brick, Surface::Plaster, Surface::Concrete, Surface::Brick, Surface::Plaster};
        const glm::vec3 cols[8]  = {kBrickRed, kCream, kOffice, kBrickBrown, kPlasterGrey, kBrickDark, kPlasterBlue, kBrickBuff};
        int             n        = 0;
        for (int side = 0; side < 4; ++side) {
            float a = -o2;
            while (a < o2 - 0.01f) {
                float w = 12.0f + 8.0f * rnd();
                if (a + w > o2 - 8.0f) w = o2 - a;
                const Surface   wall = walls[n % 5];
                const glm::vec3 col  = cols[n % 8] * (0.9f + 0.2f * rnd());
                const int       st   = (wall == Surface::Concrete ? 7 : 4) + static_cast<int>(rnd() * 4.0f);
                const bool      shop = rnd() < 0.4f;
                switch (side) {
                    case 0: building(a, o1, a + w, o2, wall, col, st, shop, 4); break;
                    case 1: building(a, -o2, a + w, -o1, wall, col, st, shop, 8); break;
                    case 2: building(o1, a, o2, a + w, wall, col, st, shop, 1); break;
                    default: building(-o2, a, -o1, a + w, wall, col, st, shop, 2); break;
                }
                a += w;
                ++n;
            }
        }
        for (float e : {-1.0f, 1.0f}) {
            for (float a = -48.0f; a <= 48.0f; a += 24.0f) {
                lampPost({a, kWalkH, e * (o0 + 0.55f)}, glm::vec3(0.0f, 0.0f, -e));
                lampPost({e * (o0 + 0.55f), kWalkH, a}, glm::vec3(-e, 0.0f, 0.0f));
            }
        }
    }
    // Traffic lights at the middle crossing.
    trafficLight({-kRoad - 0.6f, kWalkH, -kRoad - 0.6f}, {1.0f, 0.0f, 0.0f}, 0);
    trafficLight({kRoad + 0.6f, kWalkH, kRoad + 0.6f}, {-1.0f, 0.0f, 0.0f}, 0);
    trafficLight({kRoad + 0.6f, kWalkH, -kRoad - 0.6f}, {0.0f, 0.0f, 1.0f}, 2);
    trafficLight({-kRoad - 0.6f, kWalkH, kRoad + 0.6f}, {0.0f, 0.0f, -1.0f}, 2);

    // ---- Cars and people ----------------------------------------------------------------------
    struct Parked {
        const char* car;
        float       x, z, yaw;
        glm::vec3   paint;
    };
    const float  kPark = kRoad - 1.1f;  // a parked car's middle, from the street's
    const Parked parked[] = {
        {"hatchback", -kPark, 22.0f, 0.0f, {0.50f, 0.04f, 0.04f}},      {"suv", -kPark, 36.0f, 0.0f, {0.05f, 0.06f, 0.08f}},
        {"sports", kPark, 28.0f, 180.0f, {0.75f, 0.50f, 0.03f}},        {"pickup", kPark, 42.0f, 180.0f, {0.55f, 0.57f, 0.58f}},
        {"hatchback", 24.0f, kPark, 270.0f, {0.10f, 0.22f, 0.42f}},     {"suv", 40.0f, -kPark, 90.0f, {0.62f, 0.63f, 0.62f}},
        {"truck", -34.0f, kPark, 270.0f, {0.70f, 0.70f, 0.68f}},        {"hatchback", -kPark, -30.0f, 0.0f, {0.06f, 0.20f, 0.12f}},
        {"sports", 60.0f - kPark, 20.0f, 0.0f, {0.42f, 0.03f, 0.03f}},  {"pickup", -60.0f + kPark, -22.0f, 180.0f, {0.16f, 0.17f, 0.18f}},
        {"suv", b0 + 4.35f, -b0 - 8.4f, 0.0f, {0.36f, 0.05f, 0.05f}},   {"hatchback", b0 + 9.75f, -b0 - 8.4f, 0.0f, {0.66f, 0.66f, 0.64f}},
        {"sports", b0 + 20.55f, -b0 - 21.4f, 180.0f, {0.04f, 0.10f, 0.30f}}, {"pickup", b0 + 12.45f, -b0 - 21.4f, 0.0f, {0.50f, 0.42f, 0.30f}},
    };
    for (const Parked& p : parked) L.cars.push_back({p.car, {p.x, 0.0f, p.z}, Radians(p.yaw), false, p.paint});
    auto walker = [&](float sx, float sz, bool clockwise, float along, const glm::vec3& tint) {
        // Round a block's pavement, half way between the kerb and the walls.
        const float     m  = in0 + 0.5f * kWalkW, n = in1 - 0.5f * kWalkW;
        const glm::vec2 xs = X(sx, m, n), zs = X(sz, m, n);
        std::vector<glm::vec3> loop = {{xs.x, kWalkH, zs.x}, {xs.y, kWalkH, zs.x}, {xs.y, kWalkH, zs.y}, {xs.x, kWalkH, zs.y}};
        if (!clockwise) std::reverse(loop.begin(), loop.end());
        NpcSpawn npc;
        npc.pos       = glm::mix(loop[0], loop[1], along);
        npc.behaviour = NpcBehaviour::Patrol;
        npc.waypoints = {loop[1], loop[2], loop[3], loop[0]};
        npc.tint      = tint;
        L.npcs.push_back(npc);
    };
    walker(-1.0f, 1.0f, true, 0.3f, {0.55f, 0.20f, 0.18f});
    walker(-1.0f, 1.0f, false, 0.7f, {0.20f, 0.30f, 0.55f});
    walker(1.0f, 1.0f, true, 0.5f, {0.25f, 0.45f, 0.28f});
    walker(1.0f, 1.0f, false, 0.2f, {0.60f, 0.55f, 0.25f});
    walker(-1.0f, -1.0f, true, 0.6f, {0.45f, 0.25f, 0.50f});
    walker(1.0f, -1.0f, false, 0.4f, {0.30f, 0.30f, 0.32f});
    {
        NpcSpawn a, c;
        a.pos = {-27.0f, kWalkH + 0.05f, -24.0f}, a.yaw = Radians(90.0f), a.behaviour = NpcBehaviour::Talk, a.tint = {0.65f, 0.40f, 0.22f};
        c.pos = {-25.8f, kWalkH + 0.05f, -24.0f}, c.yaw = Radians(-90.0f), c.behaviour = NpcBehaviour::Talk, c.tint = {0.22f, 0.40f, 0.60f};
        L.npcs.push_back(a), L.npcs.push_back(c);
    }

    L.playerSpawn = {-in0 - 1.5f, kWalkH, 14.0f};
    L.playerYaw   = Radians(180.0f);
    b.Marker("spawn", L.playerSpawn, L.playerYaw);
    b.Marker("city_cross", {0.0f, 0.0f, 0.0f}, 0.0f);
    b.Marker("city_drive", {-2.4f, 0.0f, -50.0f}, 0.0f);
    b.Marker("city_crash", {8.0f, 0.0f, 2.4f}, Radians(90.0f));
    b.Marker("city_shoot", {-in0 - 1.5f, kWalkH, 8.0f}, Radians(180.0f));
    b.Marker("city_park", {-24.0f, kWalkH + 0.05f, -30.0f}, Radians(-90.0f));
    b.Marker("city_lot", {b0 + 14.0f, 0.0f, -b0 - 14.0f}, Radians(90.0f));
    return L;
}

// ---------------------------------------------------------------------------------------------
// The police yard (SimOptions::level = "police"): a walled yard a hundred metres square where a
// squad of officers on foot hunts the player. It is made of what such a fight turns on: things to
// get behind, of every height.
//   0.5 m   kerb blocks        in the way, and no cover at all
//   0.9 m   road barriers      cover only for someone lying down: nobody should trust them
//   1.1 m   low walls, crates  crouch behind, stand to shoot over
//   1.4 m   walls              the same, the weapon held high
//   1.8 m   walls              stand behind, step out past the end
//   2.6 m   containers, a hut  the same, and a long way round
// and parked cars, pillars, and one corner (the east) left bare, with nothing to hide behind.
// The player starts at the south end, the squad at the north. Markers: police_field (the south
// end), police_open (the bare corner), police_house (in the hut), police_backroom (the hut's
// back room, seen from neither door), police_north, police_mid.
// ---------------------------------------------------------------------------------------------
Level BuildPoliceLevel() {
    Level   L;
    Builder b{L};
    L.finished = true;
    const glm::vec3 kGround{0.20f, 0.20f, 0.21f}, kWallCol{0.42f, 0.41f, 0.39f}, kBarrier{0.50f, 0.49f, 0.46f}, kCrate{0.46f, 0.33f, 0.19f};
    const glm::vec3 kSteelBlue{0.10f, 0.20f, 0.34f}, kRust{0.36f, 0.14f, 0.07f}, kPillar{0.48f, 0.47f, 0.45f};
    const float     kHalf = 50.0f;
    {
        LevelZone zone{"police_yard", {-kHalf - 10.0f, -10.0f, -kHalf - 10.0f}, {kHalf + 10.0f, 80.0f, kHalf + 10.0f}};
        zone.bands   = false;
        zone.openSky = true;
        L.zones.push_back(zone);
        LevelClouds c;
        c.min.y    = 950.0f;
        c.max.y    = 2100.0f;
        c.coverage = 0.38f;
        L.clouds.push_back(c);
    }
    // The ground, in tiles (rays and bodies lose their footing on very large boxes), and the wall round it.
    for (int ix = -2; ix <= 2; ++ix) {
        for (int iz = -2; iz <= 2; ++iz) b.Box({static_cast<float>(ix) * 25.0f, -0.5f, static_cast<float>(iz) * 25.0f}, {12.5f, 0.5f, 12.5f}, kGround * ((ix + iz) % 2 ? 1.0f : 1.06f), Surface::Asphalt);
    }
    for (int i = 0; i < 4; ++i) {
        for (int k = -1; k <= 1; ++k) {
            const float along = static_cast<float>(k) * (2.0f * kHalf / 3.0f), edge = (i % 2 ? 1.0f : -1.0f) * (kHalf + 0.3f);
            const bool  alongX = i < 2;
            LevelBox&   w = b.Box(alongX ? glm::vec3(along, 1.6f, edge) : glm::vec3(edge, 1.6f, along), alongX ? glm::vec3(kHalf / 3.0f + 0.3f, 1.6f, 0.3f) : glm::vec3(0.3f, 1.6f, kHalf / 3.0f + 0.3f),
                                  kWallCol * 0.8f, Surface::Cast);
            w.climbable = false;
        }
    }
    // One thing to get behind: its middle on the ground, its size, how it is turned.
    auto thing = [&](float x, float z, float width, float height, float depth, float yawDeg, const glm::vec3& col, Surface surface) -> LevelBox& {
        return b.Box({x, 0.5f * height, z}, {0.5f * width, 0.5f * height, 0.5f * depth}, col, surface, glm::angleAxis(Radians(yawDeg), kUp));
    };
    auto lowWall = [&](float x, float z, float len, float yaw) { thing(x, z, len, 1.1f, 0.35f, yaw, kWallCol, Surface::Cast); };
    auto midWall = [&](float x, float z, float len, float yaw) { thing(x, z, len, 1.4f, 0.35f, yaw, kWallCol * 0.92f, Surface::Concrete); };
    auto highWall = [&](float x, float z, float len, float yaw) { thing(x, z, len, 1.8f, 0.35f, yaw, kWallCol * 0.85f, Surface::Brick).color = {0.36f, 0.16f, 0.11f}; };
    auto barrier = [&](float x, float z, float yaw) { thing(x, z, 2.0f, 0.9f, 0.5f, yaw, kBarrier, Surface::Cast); };
    auto kerb = [&](float x, float z, float yaw) { thing(x, z, 2.4f, 0.5f, 0.6f, yaw, kBarrier * 0.9f, Surface::Cast); };
    auto crate = [&](float x, float z, float yaw) { thing(x, z, 1.2f, 1.2f, 1.2f, yaw, kCrate, Surface::Wood); };
    auto container = [&](float x, float z, float yaw, const glm::vec3& col) { thing(x, z, 2.44f, 2.6f, 6.06f, yaw, col, Surface::Metal).climbable = true; };
    auto pillar = [&](float x, float z) { thing(x, z, 0.7f, 3.2f, 0.7f, 0.0f, kPillar, Surface::Cast); };

    // ---- The south end: where the player starts, with something near to get behind ------------
    lowWall(-6.0f, -30.0f, 5.0f, 0.0f);
    lowWall(7.0f, -31.0f, 4.0f, 12.0f);
    crate(-13.0f, -33.0f, 20.0f);
    crate(-13.9f, -31.6f, -8.0f);
    highWall(15.0f, -27.0f, 6.0f, 90.0f);
    barrier(0.0f, -24.0f, 0.0f);
    barrier(2.6f, -24.0f, 0.0f);
    kerb(-3.5f, -21.0f, 30.0f);
    // ---- The middle: a field of cover of every height, none of it in rows ---------------------
    midWall(-18.0f, -16.0f, 5.0f, 25.0f);
    lowWall(-8.0f, -12.0f, 4.0f, -15.0f);
    crate(2.0f, -14.0f, 10.0f);
    crate(3.3f, -13.6f, 35.0f);
    highWall(11.0f, -13.0f, 5.0f, 0.0f);
    container(-26.0f, -22.0f, 0.0f, kSteelBlue);
    container(-4.0f, -2.0f, 62.0f, kRust);
    lowWall(9.0f, -3.0f, 5.0f, 90.0f);
    midWall(17.0f, -6.0f, 4.0f, -30.0f);
    barrier(-15.0f, -4.0f, 80.0f);
    barrier(-15.4f, -1.2f, 80.0f);
    kerb(4.0f, 4.0f, -20.0f);
    pillar(-12.0f, 6.0f), pillar(-8.0f, 6.0f), pillar(-12.0f, 10.0f), pillar(-8.0f, 10.0f);
    lowWall(0.0f, 9.0f, 6.0f, 0.0f);
    highWall(-20.0f, 12.0f, 6.0f, 20.0f);
    crate(12.0f, 8.0f, 0.0f);
    crate(13.3f, 8.2f, 15.0f);
    crate(12.6f, 8.1f + 1.25f, 5.0f);
    midWall(8.0f, 16.0f, 5.0f, 10.0f);
    lowWall(-4.0f, 20.0f, 4.0f, 30.0f);
    container(19.0f, 20.0f, 90.0f, kSteelBlue * 0.8f);
    // ---- The hut (west): walls three metres high, a door in two of them ------------------------
    {
        const float     x0 = -38.0f, x1 = -28.0f, z0 = -6.0f, z1 = 3.0f, t = 0.25f, h = 3.0f;
        const glm::vec3 col{0.55f, 0.50f, 0.42f};
        auto            wall = [&](float ax, float az, float bx, float bz) {
            b.Span({std::min(ax, bx) - t, 0.0f, std::min(az, bz) - t}, {std::max(ax, bx) + t, h, std::max(az, bz) + t}, col, Surface::Plaster).climbable = false;
        };
        wall(x0, z0, x1, z0);
        wall(x0, z1, x1 - 4.4f, z1), wall(x1 - 2.0f, z1, x1, z1);  // a door in the north wall (1.9 m clear)
        wall(x0, z0, x0, z1);
        wall(x1, z0, x1, z0 + 2.6f), wall(x1, z0 + 5.0f, x1, z1);  // and one in the east wall
        // A back room, out of sight of both doors: somewhere to hide that has to be gone into.
        wall(x0 + 3.6f, z0, x0 + 3.6f, z1 - 2.4f);
        b.Span({x0 - 0.4f, h, z0 - 0.4f}, {x1 + 0.4f, h + 0.2f, z1 + 0.4f}, col * 0.6f, Surface::Cast, false).shade = true;
        b.Marker("police_house", {-31.5f, 0.0f, -1.5f}, 0.0f);
        b.Marker("police_backroom", {-36.4f, 0.0f, -4.2f}, 0.0f);
    }
    // ---- The north end: where the squad comes from ---------------------------------------------
    lowWall(-14.0f, 30.0f, 5.0f, 0.0f);
    lowWall(10.0f, 31.0f, 5.0f, -8.0f);
    highWall(-2.0f, 34.0f, 4.0f, 0.0f);
    midWall(-26.0f, 27.0f, 4.0f, 60.0f);
    crate(22.0f, 33.0f, 30.0f);
    // ---- The east corner is bare: a fight with nothing to get behind ---------------------------
    kerb(33.0f, -20.0f, 0.0f);
    barrier(38.0f, -8.0f, 45.0f);
    // ---- Parked cars ---------------------------------------------------------------------------
    L.cars.push_back({"suv", {-22.0f, 0.0f, 2.0f}, Radians(15.0f), false, {0.06f, 0.07f, 0.09f}});
    L.cars.push_back({"hatchback", {20.0f, 0.0f, -20.0f}, Radians(100.0f), false, {0.45f, 0.05f, 0.05f}});
    L.cars.push_back({"pickup", {2.0f, 0.0f, 26.0f}, Radians(-70.0f), false, {0.55f, 0.56f, 0.56f}});

    // ---- The squad ------------------------------------------------------------------------------
    const WeaponModel arms[6] = {WeaponModel::Pistol, WeaponModel::Rifle, WeaponModel::Pistol, WeaponModel::Smg, WeaponModel::Shotgun, WeaponModel::Pistol};
    for (int i = 0; i < 6; ++i) {
        NpcSpawn cop;
        cop.pos       = {-25.0f + 10.0f * static_cast<float>(i), 0.0f, 40.0f + (i % 2 ? 2.5f : 0.0f)};
        cop.yaw       = Radians(180.0f);
        cop.behaviour = NpcBehaviour::Police;
        cop.weapon    = arms[i];
        cop.tint      = {0.07f, 0.11f, 0.30f};
        L.npcs.push_back(cop);
    }
    // The ways the squad's reinforcements come in (SimOptions::policeKeep): along the wall, a few
    // metres in, all round the yard (the one used is out of the player's sight).
    {
        const glm::vec2 ways[] = {{-30.0f, 46.0f}, {0.0f, 46.5f}, {30.0f, 46.0f}, {-46.0f, 22.0f}, {46.0f, 22.0f},
                                  {-46.0f, -30.0f}, {46.0f, -12.0f}, {-38.0f, -46.0f}, {38.0f, -46.0f}};
        for (size_t i = 0; i < std::size(ways); ++i) b.Marker("police_in_" + std::to_string(i + 1), {ways[i].x, 0.0f, ways[i].y}, 0.0f);
    }
    L.playerSpawn = {0.0f, 0.0f, -38.0f};
    L.playerYaw   = 0.0f;
    b.Marker("spawn", L.playerSpawn, L.playerYaw);
    // Behind where the player comes in: the pad back to the test level.
    b.Portal("to_test_level", {0.0f, 0.0f, -44.5f}, "level:", "TEST LEVEL  step on the pad", {0.3f, 0.8f, 1.0f});
    b.Marker("police_field", {0.0f, 0.0f, -38.0f}, 0.0f);
    b.Marker("police_open", {38.0f, 0.0f, -32.0f}, 0.0f);
    b.Marker("police_north", {30.0f, 0.0f, 38.0f}, Radians(180.0f));
    b.Marker("police_mid", {-1.0f, 0.0f, 13.0f}, 0.0f);
    return L;
}

}  // namespace loco
