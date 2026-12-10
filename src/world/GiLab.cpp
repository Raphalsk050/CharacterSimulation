// The torch's lab (LOCO_LEVEL=gi, docs/lab_pbr.md): scenes for the light the torch sends on off
// what it falls on, each 30 m from the next along x, in a black place: no sky, no sun, no lamps,
// nothing baked. The torch (held at a point, LOCO_TORCH_FIX) is the only light, so what is read
// outside its beam is the bounce alone, with nothing of a map's own light under it.
//   gi_color     a closed room: far wall blue, right wall red and 4 cm thin, a dark chamber behind
//                it, a crate (x 0)
//   gi_wall      one pale wall alone over a black strip, cards facing it: one bounce (x 30)
//   gi_tunnel    a closed grey corridor with a branch that turns a corner (x 60)
//   gi_textured  the colour room again in rough concrete, its normal map's bumps (x 90)
//   gi_cubes     a closed room of coloured walls and cubes on a white floor, to walk round in (x 120)
//   gi_shadow    a closed white room, one wall red, a pillar and the player's spot behind the torch:
//                the shade of what stands in the bounced light alone (x 150, loco_tests reference)
// Each reading says how its surface faces: the game sums the torch's patches there ("## torch").
#include "world/Level.h"

namespace loco {

namespace {

const glm::vec3 kPale{0.7f, 0.7f, 0.7f}, kBlue{0.08f, 0.16f, 0.80f}, kRed{0.80f, 0.08f, 0.06f}, kGrey{0.5f, 0.5f, 0.5f};

struct Lab {
    Level&    L;
    glm::vec3 O{0.0f};
    Surface   surface = Surface::Paint;

    glm::vec3 P(float x, float y, float z) const { return O + glm::vec3(x, y, z); }
    // A box from one corner to the other, matt paint (or the lab's surface, at its own roughness).
    LevelBox& Span(const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& color) {
        LevelBox b;
        b.center  = O + 0.5f * (lo + hi);
        b.half    = 0.5f * (hi - lo);
        b.color   = color;
        b.surface = surface;
        if (surface == Surface::Paint) b.roughness = 1.0f;
        L.boxes.push_back(b);
        return L.boxes.back();
    }
    void Read(const std::string& name, const glm::vec3& at, const glm::vec3& n) { L.readings.push_back({name, O + at, 3, n}); }
    void Marker(const std::string& name, const glm::vec3& at, float yaw = 0.0f) { L.markers.push_back({name, O + at, yaw}); }
    // A black pad outside the scene to stand on (the player kept out of the light).
    void Pad(const std::string& name, const glm::vec3& at) {
        Span(at + glm::vec3(-1.0f, -0.2f, -1.0f), at + glm::vec3(1.0f, 0.0f, 1.0f), glm::vec3(0.03f));
        Marker(name, at);
    }
};

// The room: 4 x 3 x 4 m round x = 0, z = 0, its far wall (z 2) blue, its right one (x 2) red and
// 4 cm thin, the rest pale; behind the red wall a closed chamber no light can reach; a crate.
// Readings named `pre` + floor_a..d, crate_shade, crate_open, left, right, near, ceiling, leak_*.
void Room(Lab& b, const std::string& pre) {
    b.Span({-2.2f, -0.2f, -2.2f}, {5.2f, 0.0f, 2.2f}, kPale);  // the floor, room and chamber
    b.Span({-2.2f, 3.0f, -2.2f}, {5.2f, 3.2f, 2.2f}, kPale);   // the ceiling
    b.Span({-2.2f, 0.0f, -2.2f}, {-2.0f, 3.0f, 2.2f}, kPale);  // left
    b.Span({-2.0f, 0.0f, 2.0f}, {2.0f, 3.0f, 2.2f}, kBlue);    // far
    b.Span({-2.0f, 0.0f, -2.2f}, {2.0f, 3.0f, -2.0f}, kPale);  // near
    b.Span({2.0f, 0.0f, -2.0f}, {2.04f, 3.0f, 2.0f}, kRed);    // right: thin
    b.Span({2.0f, 0.0f, 2.0f}, {5.2f, 3.0f, 2.2f}, kPale);     // the chamber's far, near and right walls
    b.Span({2.0f, 0.0f, -2.2f}, {5.2f, 3.0f, -2.0f}, kPale);
    b.Span({5.0f, 0.0f, -2.0f}, {5.2f, 3.0f, 2.0f}, kPale);
    b.Span({1.0f, 0.0f, 0.2f}, {1.5f, 0.5f, 0.7f}, kPale);     // a crate
    const glm::vec3 up(0.0f, 1.0f, 0.0f);
    // Along the floor from the far wall towards the near one, outside the beam (the torch at
    // x 0, 1.4 m up, 1.2 m from the near wall, at the blue one).
    b.Read(pre + "floor_a", {0.0f, 0.0f, 0.3f}, up);
    b.Read(pre + "floor_b", {0.0f, 0.0f, -0.4f}, up);
    b.Read(pre + "floor_c", {0.0f, 0.0f, -1.1f}, up);
    b.Read(pre + "floor_d", {0.0f, 0.0f, -1.7f}, up);
    // Behind the crate from the far wall, and the same place on the other side of the room.
    b.Read(pre + "crate_shade", {1.25f, 0.0f, -0.05f}, up);
    b.Read(pre + "crate_open", {-1.25f, 0.0f, -0.05f}, up);
    b.Read(pre + "left", {-2.0f, 1.4f, -0.6f}, {1.0f, 0.0f, 0.0f});
    b.Read(pre + "right", {2.0f, 1.4f, -0.6f}, {-1.0f, 0.0f, 0.0f});
    b.Read(pre + "near", {-0.9f, 1.4f, -2.0f}, {0.0f, 0.0f, 1.0f});
    b.Read(pre + "ceiling", {0.0f, 3.0f, -0.6f}, -up);
    // The chamber: its floor, the foot and the back of the thin wall, its far corner.
    b.Read(pre + "leak_floor", {3.0f, 0.0f, 0.0f}, up);
    b.Read(pre + "leak_foot", {2.12f, 0.0f, 0.0f}, up);
    b.Read(pre + "leak_wall", {2.04f, 1.4f, 0.0f}, {1.0f, 0.0f, 0.0f});
    b.Read(pre + "leak_far", {3.5f, 1.4f, 2.0f}, {0.0f, 0.0f, -1.0f});
}

}  // namespace

Level BuildGiLabLevel() {
    Level L;
    // One zone over all of it: no sky, no sun, no probes, no lightmap. The camera's exposure
    // raised to where a wall lit by the bounce alone reads mid grey (the radiance there is near
    // 0.01): at the settings' a room lit by its walls came out at 1 of 255, too coarse to see
    // specks, steps or flicker in.
    LevelZone zone{"gi", {-20.0f, -10.0f, -30.0f}, {180.0f, 30.0f, 30.0f}};
    zone.bands       = false;
    zone.openSky     = true;
    zone.sun         = 0.0f;
    zone.ambient     = 0.0f;
    zone.skyLight    = 0.0f;
    zone.skyZenith   = zone.skyHorizon = zone.skyBelow = glm::vec3(0.0f);
    zone.airLight    = glm::vec3(0.0f);
    zone.skyPhysical = false;
    zone.exposure    = 20.0f;
    L.zones.push_back(zone);

    // Where one starts: a pad between the colour room and the wall, a pane of clear glass ahead
    // (the torch passes through glass: loco_tests torch_level).
    {
        Lab b{L, {15.0f, 0.0f, -8.0f}};
        b.Span({-3.0f, -0.2f, -2.0f}, {3.0f, 0.0f, 6.0f}, glm::vec3(0.03f));
        b.Marker("spawn", {0.0f, 0.0f, 0.0f});
        LevelBox& pane = b.Span({-1.0f, 0.0f, 4.0f}, {1.0f, 2.0f, 4.01f}, glm::vec3(0.5f));
        pane.visible   = false;
        pane.glass     = true;
        pane.climbable = false;
        L.playerSpawn = b.P(0.0f, 0.0f, 0.0f);
        L.playerYaw   = 0.0f;
    }

    // gi_color (x 0). The torch: 0, 1.4, -1.2 along +z. Inside: gi_color_in, by the near left corner.
    {
        Lab b{L, {0.0f, 0.0f, 0.0f}};
        Room(b, "gi_");
        b.Pad("gi_color", {0.0f, 0.0f, -5.0f});
        b.Marker("gi_color_in", {-1.3f, 0.0f, -1.0f});
    }

    // gi_wall (x 30): a pale wall 4 x 3 m, its face at z 0 looking at -z, over a black strip; the
    // torch 3 m in front of it (0, 1.5, -3 along +z). Cards 0.3 m square facing the wall, out of
    // the beam (37 to 47 degrees off its axis, the spill ends at 30), and two points of the strip.
    {
        Lab b{L, {30.0f, 0.0f, 0.0f}};
        b.Span({-2.5f, -0.2f, -4.5f}, {2.5f, 0.0f, 0.5f}, glm::vec3(0.03f));
        b.Span({-2.0f, 0.0f, 0.0f}, {2.0f, 3.0f, 0.2f}, kPale);
        const struct {
            const char* name;
            glm::vec3   at;
        } cards[] = {{"wall_card_l", {-1.6f, 1.5f, -1.5f}}, {"wall_card_r", {1.6f, 1.5f, -1.5f}}, {"wall_card_low", {-1.2f, 0.6f, -1.0f}}, {"wall_card_high", {1.0f, 2.6f, -1.2f}}};
        for (const auto& c : cards) {
            b.Span(c.at + glm::vec3(-0.15f, -0.15f, -0.02f), c.at + glm::vec3(0.15f, 0.15f, 0.0f), kPale);
            b.Read(c.name, c.at, {0.0f, 0.0f, 1.0f});
        }
        b.Read("wall_floor_l", {-1.0f, 0.0f, -0.5f}, {0.0f, 1.0f, 0.0f});
        b.Read("wall_floor_r", {1.0f, 0.0f, -0.5f}, {0.0f, 1.0f, 0.0f});
        b.Pad("gi_wall", {7.0f, 0.0f, -8.0f});
    }

    // gi_tunnel (x 60): a closed corridor 2.4 m wide and high, 14 m long (z 0 to 14), mid grey;
    // halfway along its right side a branch 2 m wide goes 3 m out and turns along +z for 4 m, so
    // that its far leg sees nothing of the corridor: lit only by light already bounced twice. The
    // torch at -0.3, 1.4, 2 along +z turned 8 degrees to the left wall.
    {
        Lab b{L, {60.0f, 0.0f, 0.0f}};
        b.Span({-1.4f, -0.2f, -0.2f}, {1.4f, 0.0f, 14.2f}, kGrey);   // floor
        b.Span({-1.4f, 2.4f, -0.2f}, {1.4f, 2.6f, 14.2f}, kGrey);    // ceiling
        b.Span({-1.4f, 0.0f, 0.0f}, {-1.2f, 2.4f, 14.0f}, kGrey);    // left
        b.Span({1.2f, 0.0f, 0.0f}, {1.4f, 2.4f, 6.0f}, kGrey);       // right, to the branch
        b.Span({1.2f, 0.0f, 8.0f}, {1.4f, 2.4f, 14.0f}, kGrey);      // ... and after it
        b.Span({-1.4f, 0.0f, -0.2f}, {1.4f, 2.4f, 0.0f}, kGrey);     // the two ends
        b.Span({-1.4f, 0.0f, 14.0f}, {1.4f, 2.4f, 14.2f}, kGrey);
        b.Span({1.2f, -0.2f, 5.8f}, {4.4f, 0.0f, 12.2f}, kGrey);     // the branch's floor and ceiling
        b.Span({1.2f, 2.4f, 5.8f}, {4.4f, 2.6f, 12.2f}, kGrey);
        b.Span({1.4f, 0.0f, 5.8f}, {4.4f, 2.4f, 6.0f}, kGrey);       // its side towards the start
        b.Span({1.4f, 0.0f, 8.0f}, {2.2f, 2.4f, 8.2f}, kGrey);       // the corner's short side
        b.Span({2.0f, 0.0f, 8.0f}, {2.2f, 2.4f, 12.2f}, kGrey);      // the leg's inner wall
        b.Span({4.2f, 0.0f, 5.8f}, {4.4f, 2.4f, 12.2f}, kGrey);      // the outer wall
        b.Span({2.0f, 0.0f, 12.0f}, {4.4f, 2.4f, 12.2f}, kGrey);     // the leg's end
        const glm::vec3 up(0.0f, 1.0f, 0.0f), toRight(1.0f, 0.0f, 0.0f);
        const float     along[4] = {1.0f, 3.5f, 5.5f, 10.0f};  // behind the torch, then ahead
        const char*     tag[4]   = {"behind", "a", "b", "c"};
        for (int i = 0; i < 4; ++i) {
            const std::string t = tag[i];
            b.Read("tunnel_left_" + t, {-1.2f, 1.2f, along[i]}, toRight);
            b.Read("tunnel_right_" + t, {1.2f, 1.2f, i == 2 ? 5.0f : along[i]}, -toRight);
            b.Read("tunnel_floor_" + t, {0.0f, 0.0f, along[i]}, up);
            b.Read("tunnel_ceiling_" + t, {0.0f, 2.4f, along[i]}, -up);
        }
        // The branch before its corner (seen from the corridor), and round it.
        b.Read("tunnel_branch_floor", {1.8f, 0.0f, 7.0f}, up);
        b.Read("tunnel_branch_wall", {3.2f, 1.2f, 6.0f}, {0.0f, 0.0f, 1.0f});
        b.Read("tunnel_branch_side", {4.2f, 1.2f, 7.2f}, {-1.0f, 0.0f, 0.0f});  // the outer wall, seen from the corridor
        b.Read("tunnel_leg_floor", {3.2f, 0.0f, 10.5f}, up);
        b.Read("tunnel_leg_end", {3.2f, 1.2f, 12.0f}, {0.0f, 0.0f, -1.0f});
        b.Pad("gi_tunnel", {-4.0f, 0.0f, -3.0f});
        b.Marker("gi_tunnel_in", {0.6f, 0.0f, 0.8f});
    }

    // gi_textured (x 90): the colour room in rough concrete (the level's normal-mapped material).
    // The torch: 90, 1.4, -1.2 along +z.
    {
        Lab b{L, {90.0f, 0.0f, 0.0f}, Surface::Concrete};
        Room(b, "tex_");
        b.surface = Surface::Paint;
        b.Pad("gi_textured", {0.0f, 0.0f, -5.0f});
    }

    // gi_cubes (x 120): a closed room 6 x 3 x 6 m to walk the torch round in: white floor, pale
    // ceiling, each wall its own colour, cubes of other colours on the floor. One stands in its
    // middle (gi_cubes). To be looked at, not read: its light has no single known answer.
    {
        Lab b{L, {120.0f, 0.0f, 0.0f}};
        const glm::vec3 white{0.85f, 0.85f, 0.85f}, green{0.10f, 0.62f, 0.14f}, yellow{0.85f, 0.68f, 0.06f}, orange{0.88f, 0.36f, 0.05f};
        const glm::vec3 magenta{0.75f, 0.08f, 0.55f}, cyan{0.06f, 0.62f, 0.70f};
        b.Span({-3.2f, -0.2f, -3.2f}, {3.2f, 0.0f, 3.2f}, white);
        b.Span({-3.2f, 3.0f, -3.2f}, {3.2f, 3.2f, 3.2f}, kPale);
        b.Span({-3.0f, 0.0f, 3.0f}, {3.0f, 3.0f, 3.2f}, green);     // far
        b.Span({-3.0f, 0.0f, -3.2f}, {3.0f, 3.0f, -3.0f}, yellow);  // near
        b.Span({-3.2f, 0.0f, -3.2f}, {-3.0f, 3.0f, 3.2f}, kBlue);   // left
        b.Span({3.0f, 0.0f, -3.2f}, {3.2f, 3.0f, 3.2f}, kRed);      // right
        const struct {
            glm::vec3 at;  // the middle of its foot
            float     side;
            glm::vec3 color;
        } cubes[] = {{{-1.9f, 0.0f, 2.0f}, 0.8f, kRed},     {{0.2f, 0.0f, 2.3f}, 0.5f, yellow},  {{1.9f, 0.0f, 1.6f}, 0.7f, kBlue},
                     {{2.2f, 0.0f, -0.6f}, 0.5f, green},    {{1.6f, 0.0f, -2.1f}, 0.8f, magenta}, {{-0.4f, 0.0f, -2.3f}, 0.6f, cyan},
                     {{-2.2f, 0.0f, -1.5f}, 0.7f, orange},  {{-2.3f, 0.0f, 0.4f}, 0.4f, white},   {{-1.9f, 0.8f, 2.0f}, 0.4f, cyan}};
        for (const auto& c : cubes) b.Span(c.at + glm::vec3(-0.5f * c.side, 0.0f, -0.5f * c.side), c.at + glm::vec3(0.5f * c.side, c.side, 0.5f * c.side), c.color);
        b.Marker("gi_cubes", {0.0f, 0.0f, 0.0f});
    }

    // gi_shadow (x 150): a closed room 6 x 3 x 7 m (x -3 to 3, z -3.5 to 3.5), white floor, pale
    // walls and ceiling, the wall at x -3 red. Two torches, both along -x at the red wall: A at
    // 0, 1.4, -2 with a pillar behind it (0.4 x 1.8 x 0.3 m round x 1.2, z -2), B at 0, 1.4, 2 with
    // the player behind it (gi_shadow_in, facing -x). Each stands out of its beam, lit only by
    // what the red wall sends back, and shades the floor and the wall at x 3 behind it.
    // Readings: shadow_a_* (the pillar) and shadow_b_* (the player), on the floor straight behind
    // at 15, 40, 80 and 140 cm past the back (behind_15 ...) and 1.2 m aside towards the room's
    // middle (open_15 ...), and on the wall at x 3, 0.9 m up, behind and aside (wall_behind,
    // wall_open). The player's back is taken as 0.15 m behind the marker (its ragdoll, idle: the
    // trunk's back 0.12 m behind it, the heels 0.19).
    {
        Lab b{L, {150.0f, 0.0f, 0.0f}};
        const glm::vec3 white{0.85f, 0.85f, 0.85f};
        b.Span({-3.2f, -0.2f, -3.7f}, {3.2f, 0.0f, 3.7f}, white);  // floor
        b.Span({-3.2f, 3.0f, -3.7f}, {3.2f, 3.2f, 3.7f}, kPale);   // ceiling
        b.Span({-3.2f, 0.0f, -3.7f}, {-3.0f, 3.0f, 3.7f}, kRed);   // x -3: red
        b.Span({3.0f, 0.0f, -3.7f}, {3.2f, 3.0f, 3.7f}, kPale);    // x 3
        b.Span({-3.0f, 0.0f, -3.7f}, {3.0f, 3.0f, -3.5f}, kPale);  // z -3.5
        b.Span({-3.0f, 0.0f, 3.5f}, {3.0f, 3.0f, 3.7f}, kPale);    // z 3.5
        b.Span({1.0f, 0.0f, -2.15f}, {1.4f, 1.8f, -1.85f}, kPale); // the pillar
        const glm::vec3 up(0.0f, 1.0f, 0.0f), toRoom(-1.0f, 0.0f, 0.0f);
        const struct {
            const char* tag;
            float       back, z, aside;  // x of its back, its z, which way the room's middle is
        } who[2] = {{"a", 1.4f, -2.0f, 1.0f}, {"b", 1.35f, 2.0f, -1.0f}};
        const struct {
            const char* tag;
            float       past;
        } steps[4] = {{"15", 0.15f}, {"40", 0.4f}, {"80", 0.8f}, {"140", 1.4f}};
        for (const auto& o : who) {
            const std::string pre = std::string("shadow_") + o.tag + "_";
            for (const auto& s : steps) {
                b.Read(pre + "behind_" + s.tag, {o.back + s.past, 0.0f, o.z}, up);
                b.Read(pre + "open_" + s.tag, {o.back + s.past, 0.0f, o.z + 1.2f * o.aside}, up);
            }
            b.Read(pre + "wall_behind", {3.0f, 0.9f, o.z}, toRoom);
            b.Read(pre + "wall_open", {3.0f, 0.9f, o.z + 1.2f * o.aside}, toRoom);
        }
        b.Marker("gi_shadow_in", {1.2f, 0.0f, 2.0f}, -0.5f * kPi);
        b.Pad("gi_shadow", {0.0f, 0.0f, -6.0f});
    }
    return L;
}

}  // namespace loco
