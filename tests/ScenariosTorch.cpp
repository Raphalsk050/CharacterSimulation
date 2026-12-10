// ScenariosTorch.cpp - the torch and the light it sends on off what it falls on (world/Flashlight.h).
//   torch_beam     the beam's profile as the shaders draw it; its cells hold all of its light
//   torch_bounce   on walls of planes: a white wall sends on all that lands (times the light's
//                  colour), a grey one half, a blue one blue; every patch facing out of its wall
//                  and in front of it; the patches' light at a point against the lit wall summed
//                  finely; the second bounce carrying the first wall's colour; each bounce in a
//                  closed grey room half the one before
//   torch_room     a closed room, far wall blue and right wall red: the patches' light at points
//                  outside the beam against the light followed ray by ray from each point (three
//                  bounces), in brightness and in colour; nothing on a wall's far side
//   torch_off_paths  the sky (nothing), off, something that moves in the way (nothing sent, the
//                  wall behind it dark), no bounce asked for, held still (the same patches every
//                  frame, and from another torch held the same), swept across a door frame (the
//                  light on the floor changes by small steps)
//   torch_turn     the torch up, standing: the body comes round after the view; a small look or
//                  no torch leaves it
//   torch_level    in the torch's lab (LOCO_LEVEL=gi), through the physics: a wall's face by its colour as the
//                  bake takes it, glass let through, the player's own body passed through, a prop
//                  stopping it and sending nothing
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "TestKit.h"
#include "physics/PhysicsWorld.h"
#include "world/Flashlight.h"
#include "world/Level.h"
#include "world/Props.h"

using namespace kit;
using namespace loco;

namespace {


// A wall of the test's own: a plane through `point` facing `normal`, as far as `half` each way
// along `u` and `v` (0: no edge).
struct Plane {
    glm::vec3 point{0.0f}, normal{0.0f, 0.0f, -1.0f};
    glm::vec3 albedo{0.5f};
    int       surface = 0;
    bool      sends   = true;
    glm::vec3 u{1.0f, 0.0f, 0.0f}, v{0.0f, 1.0f, 0.0f};
    float     half = 0.0f;
};

FlashlightCast Planes(const std::vector<Plane>& planes) {
    return [planes](const glm::vec3& from, const glm::vec3& to, FlashlightHit& hit) {
        const glm::vec3 d    = to - from;
        float           best = 1.0f;
        bool            got  = false;
        for (const Plane& p : planes) {
            const float den = glm::dot(p.normal, d);
            if (std::abs(den) < 1e-8f) continue;
            const float t = glm::dot(p.normal, p.point - from) / den;
            if (t <= 1e-5f || t >= best) continue;
            const glm::vec3 at = from + d * t;
            if (p.half > 0.0f && (std::abs(glm::dot(at - p.point, p.u)) > p.half || std::abs(glm::dot(at - p.point, p.v)) > p.half)) continue;
            best         = t;
            got          = true;
            hit          = FlashlightHit{};
            hit.point    = at;
            hit.normal   = den < 0.0f ? p.normal : -p.normal;
            hit.albedo   = p.albedo;
            hit.surface  = p.surface;
            hit.sends    = p.sends;
        }
        return got;
    };
}

float Mean(const glm::vec3& c) { return (c.x + c.y + c.z) / 3.0f; }

// The room of AddLabGi, as planes: 4 x 3 x 4 m round the origin's column, the far wall (z 2)
// blue, the right one (x 2) red, the rest pale.
std::vector<Plane> Room() {
    const glm::vec3 pale(0.7f), blue(0.08f, 0.16f, 0.80f), red(0.80f, 0.08f, 0.06f);
    std::vector<Plane> room(6);
    room[0].point = {0.0f, 0.0f, 0.0f}, room[0].normal = {0.0f, 1.0f, 0.0f}, room[0].albedo = pale;
    room[1].point = {0.0f, 3.0f, 0.0f}, room[1].normal = {0.0f, -1.0f, 0.0f}, room[1].albedo = pale;
    room[2].point = {-2.0f, 0.0f, 0.0f}, room[2].normal = {1.0f, 0.0f, 0.0f}, room[2].albedo = pale;
    room[3].point = {2.0f, 0.0f, 0.0f}, room[3].normal = {-1.0f, 0.0f, 0.0f}, room[3].albedo = red;
    room[4].point = {0.0f, 0.0f, 2.0f}, room[4].normal = {0.0f, 0.0f, -1.0f}, room[4].albedo = blue;
    room[5].point = {0.0f, 0.0f, -2.0f}, room[5].normal = {0.0f, 0.0f, 1.0f}, room[5].albedo = pale;
    for (int i = 0; i < 6; ++i) room[static_cast<size_t>(i)].surface = i;
    return room;
}

// The beam's own light falling on a face at x looking along n (each colour), nothing in the way.
glm::vec3 BeamLight(const Flashlight& f, const glm::vec3& eye, const glm::vec3& ahead, const glm::vec3& x, const glm::vec3& n) {
    const glm::vec3 to = x - eye;
    const float     d2 = glm::dot(to, to);
    const glm::vec3 w  = to / std::sqrt(d2);
    const float     fr = d2 / (f.Settings().range * f.Settings().range), win = std::clamp(1.0f - fr * fr, 0.0f, 1.0f);
    return f.Settings().color * (f.Settings().intensity * f.Profile(glm::dot(w, ahead)) * std::max(glm::dot(n, -w), 0.0f) * win * win / d2);
}

// The light a face at p looking along n gets from what the beam lights, followed ray by ray:
// `rays` of them spread by the cosine, each on for three bounces of the beam's light.
glm::vec3 Followed(const Flashlight& f, const glm::vec3& eye, const glm::vec3& ahead, const FlashlightCast& cast, const glm::vec3& p, const glm::vec3& n, int rays) {
    uint32_t   seed = 12345u;
    const auto rnd  = [&seed] {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>(seed >> 8) / 16777216.0f;
    };
    const auto spread = [&](const glm::vec3& up) {
        const glm::vec3 t = glm::normalize(glm::cross(up, std::abs(up.y) < 0.95f ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f)));
        const glm::vec3 b = glm::cross(up, t);
        const float     u = rnd(), phi = 2.0f * kPi * rnd(), r = std::sqrt(u);
        return t * (r * std::cos(phi)) + b * (r * std::sin(phi)) + up * std::sqrt(1.0f - u);
    };
    glm::dvec3 sum(0.0);
    for (int i = 0; i < rays; ++i) {
        glm::vec3 at = p + n * 0.01f, up = n, carried(1.0f);
        for (int bounce = 1; bounce <= 3; ++bounce) {
            FlashlightHit hit;
            if (!cast(at, at + spread(up) * 60.0f, hit) || !hit.sends) break;
            carried *= hit.albedo;
            sum += glm::dvec3(carried * BeamLight(f, eye, ahead, hit.point, hit.normal));
            at = hit.point + hit.normal * 0.01f, up = hit.normal;
        }
    }
    return glm::vec3(sum / static_cast<double>(rays));
}

void TorchBeam(Simulation&, Report& r) {
    Flashlight                f;
    const FlashlightSettings& s = f.Settings();
    r.Near("the profile on the axis", f.Profile(1.0f), 1.0f, 1e-4f);
    r.Near("the profile at the core's edge (the spill's share)", f.Profile(std::cos(glm::radians(s.coreAngle))), s.spill, 1e-4f);
    r.Max("the profile past the spill's edge", f.Profile(std::cos(glm::radians(s.spillAngle + 0.5f))), 0.0f);
    // Falling all the way: never brighter further out.
    float last = 2.0f, rise = 0.0f;
    for (int i = 0; i <= 400; ++i) {
        const float p = f.Profile(std::cos(glm::radians(s.spillAngle * 1.05f * i / 400.0f)));
        rise          = std::max(rise, p - last);
        last          = p;
    }
    r.Max("the profile rising anywhere going out", rise, 0.0f);
    // All of the beam's light, summed finely here, against what the cells hold.
    double whole = 0.0;
    constexpr int kSteps = 200000;
    for (int i = 0; i < kSteps; ++i) {
        const double t = (i + 0.5) * (kPi / kSteps);
        whole += f.Profile(static_cast<float>(std::cos(t))) * std::sin(t) * (kPi / kSteps);
    }
    whole *= 2.0 * kPi * s.intensity;
    r.Info("the beam's light (intensity x sr)", static_cast<float>(whole));
    r.Near("the cells' light over the beam's", f.BeamFlux() / static_cast<float>(whole), 1.0f, 0.003f);
    r.Near("cells", static_cast<float>(f.Cells()), 59.0f, 0.0f);
}

void TorchBounce(Simulation&, Report& r) {
    const glm::vec3 eye(0.0f, 1.5f, 0.0f), ahead(0.0f, 0.0f, 1.0f);
    Flashlight      f;
    const glm::vec3 tint = f.Settings().color;
    // A white wall 3 m off: all of the beam lands (the window to 28 m takes next to nothing).
    {
        Plane w;
        w.point = {0.0f, 0.0f, 3.0f}, w.normal = {0.0f, 0.0f, -1.0f}, w.albedo = glm::vec3(1.0f);
        f.Update(eye, ahead, true, Planes({w}));
        r.Near("white wall 3 m: the beam's light landed over all of it", f.FluxLanded() / f.BeamFlux(), 1.0f, 0.01f);
        r.Near("white wall 3 m: sent over landed, over the light's colour", f.FluxSent(1) / f.FluxLanded() / Mean(tint), 1.0f, 0.005f);
        bool facing = true, before = true;
        for (const BouncePatch& l : f.Patches()) {
            facing = facing && glm::dot(l.face, glm::vec3(0.0f, 0.0f, -1.0f)) > 0.999f;
            before = before && l.pos.z < 3.0f - 0.04f;
        }
        r.True("white wall 3 m: every patch faces out of the wall", facing);
        r.True("white wall 3 m: every patch in front of it", before);
        r.Near("white wall 3 m: patches (a wall alone: one bounce)", static_cast<float>(f.Patches().size()), static_cast<float>(f.Cells()), 0.0f);
        // The patches' light at a point, against the lit wall summed finely (each 1 cm of it
        // sending what the beam gives it). The patches end at their range: a little less.
        const auto fine = [&](const glm::vec3& p, const glm::vec3& n) {
            double sum = 0.0;
            constexpr int   kSide = 500;
            constexpr float kHalf = 2.5f;
            const float     cell  = 2.0f * kHalf / kSide;
            for (int i = 0; i < kSide; ++i)
                for (int j = 0; j < kSide; ++j) {
                    const glm::vec3 x(-kHalf + (i + 0.5f) * cell, 1.5f - kHalf + (j + 0.5f) * cell, 3.0f);
                    const glm::vec3 to = x - p;
                    const float     d2 = glm::dot(to, to);
                    const glm::vec3 w  = to / std::sqrt(d2);
                    const float     in = glm::dot(n, w), out = glm::dot(glm::vec3(0.0f, 0.0f, -1.0f), -w);
                    if (in <= 0.0f || out <= 0.0f) continue;
                    sum += Mean(BeamLight(f, eye, ahead, x, {0.0f, 0.0f, -1.0f})) / kPi * in * out / d2 * cell * cell;
                }
            return static_cast<float>(sum);
        };
        const struct {
            const char* name;
            glm::vec3   p, n;
            float       within;
        } points[] = {
            {"facing the wall 1.5 m from it, on the beam's axis", {0.0f, 1.5f, 1.5f}, {0.0f, 0.0f, 1.0f}, 0.10f},
            {"facing the wall 2.5 m from it, 1.5 m aside", {1.5f, 1.5f, 0.5f}, {0.0f, 0.0f, 1.0f}, 0.10f},
            {"a floor 1.5 m under the axis, 1 m from the wall", {0.0f, 0.0f, 2.0f}, {0.0f, 1.0f, 0.0f}, 0.12f},
            {"a floor 1.5 m under the axis, 0.4 m from the wall", {0.0f, 0.0f, 2.6f}, {0.0f, 1.0f, 0.0f}, 0.15f},
            {"a side wall 2 m aside, 1 m from the wall", {-2.0f, 1.5f, 2.0f}, {1.0f, 0.0f, 0.0f}, 0.12f},
        };
        for (const auto& q : points) r.Near((std::string("white wall 3 m: patches over the wall summed finely, ") + q.name).c_str(), Mean(PatchLight(f.Patches(), q.p, q.n)) / fine(q.p, q.n), 1.0f, q.within);
        r.Near("white wall 3 m: no light for a face turned away from it", Mean(PatchLight(f.Patches(), {0.0f, 1.5f, 1.5f}, {0.0f, 0.0f, -1.0f})), 0.0f, 0.0f);
        r.Near("white wall 3 m: none behind the wall", Mean(PatchLight(f.Patches(), {0.0f, 1.5f, 4.0f}, {0.0f, 0.0f, -1.0f})), 0.0f, 0.0f);
    }
    // Grey: half.
    {
        Plane w;
        w.point = {0.0f, 0.0f, 3.0f}, w.albedo = glm::vec3(0.5f);
        f.Update(eye, ahead, true, Planes({w}));
        r.Near("grey wall: sent over landed, over the light's colour", f.FluxSent(1) / f.FluxLanded() / Mean(tint), 0.5f, 0.003f);
    }
    // Blue: blue light, by the wall's colour times the torch's.
    {
        Plane w;
        w.point = {0.0f, 0.0f, 3.0f}, w.albedo = {0.08f, 0.16f, 0.80f};
        f.Update(eye, ahead, true, Planes({w}));
        float worst = 1e9f;
        for (const BouncePatch& l : f.Patches()) worst = std::min(worst, l.intensity.z / std::max(l.intensity.x, 1e-9f));
        r.Near("blue wall: each patch's blue over its red, over the wall's times the light's", worst / (0.80f * tint.z / (0.08f * tint.x)), 1.0f, 1e-3f);
    }
    // A blue wall ahead and a white floor: what the floor sends on (the second bounce) is blue.
    {
        Plane w, floor;
        w.point = {0.0f, 0.0f, 3.0f}, w.albedo = {0.08f, 0.16f, 0.80f}, w.surface = 1;
        floor.normal = {0.0f, 1.0f, 0.0f}, floor.albedo = glm::vec3(1.0f), floor.surface = 2;
        f.Update(eye, ahead, true, Planes({w, floor}));
        int   second = 0;
        float worst  = 1e9f;
        for (const BouncePatch& l : f.Patches()) {
            if (l.bounce != 2 || l.surface != 2) continue;
            ++second;
            worst = std::min(worst, l.intensity.z / std::max(l.intensity.x, 1e-9f));
        }
        r.Min("blue wall, white floor: patches of the second bounce on the floor", static_cast<float>(second), 8.0f);
        r.Near("... their blue over their red, over the wall's times the light's", worst / (0.80f * tint.z / (0.08f * tint.x)), 1.0f, 1e-3f);
    }
    // A closed grey room: nothing gets out, so each bounce sends half of the one before.
    {
        std::vector<Plane> room = Room();
        for (Plane& p : room) p.albedo = glm::vec3(0.5f);
        f.Update({0.0f, 1.4f, -1.2f}, ahead, true, Planes(room));
        r.Near("closed grey room: the beam's light landed over all of it", f.FluxLanded() / f.BeamFlux(), 1.0f, 0.01f);
        r.Near("closed grey room: the second bounce over the first", f.FluxSent(2) / f.FluxSent(1), 0.5f, 1e-4f);
        r.Near("closed grey room: the third over the second", f.FluxSent(3) / f.FluxSent(2), 0.5f, 1e-4f);
        r.Near("closed grey room: patches", static_cast<float>(f.Patches().size()), 3.0f * static_cast<float>(f.Cells()), 0.0f);
    }
}

void TorchRoom(Simulation&, Report& r) {
    const glm::vec3      eye(0.0f, 1.4f, -1.2f), ahead(0.0f, 0.0f, 1.0f);
    const FlashlightCast cast = Planes(Room());
    Flashlight           f;
    f.Update(eye, ahead, true, cast);
    r.Info("patches", static_cast<float>(f.Patches().size()));
    r.Info("sent, the first bounce", f.FluxSent(1));
    r.Info("sent, the second", f.FluxSent(2));
    r.Info("sent, the third", f.FluxSent(3));
    // The readings of AddLabGi that lie in the room.
    const struct {
        const char* name;
        glm::vec3   p, n;
    } points[] = {
        {"floor a", {0.0f, 0.0f, 0.3f}, {0.0f, 1.0f, 0.0f}},     {"floor b", {0.0f, 0.0f, -0.4f}, {0.0f, 1.0f, 0.0f}},  {"floor c", {0.0f, 0.0f, -1.1f}, {0.0f, 1.0f, 0.0f}},
        {"floor d", {0.0f, 0.0f, -1.7f}, {0.0f, 1.0f, 0.0f}},    {"left", {-2.0f, 1.4f, -0.6f}, {1.0f, 0.0f, 0.0f}},    {"right", {2.0f, 1.4f, -0.6f}, {-1.0f, 0.0f, 0.0f}},
        {"near", {-0.9f, 1.4f, -2.0f}, {0.0f, 0.0f, 1.0f}},      {"ceiling", {0.0f, 3.0f, -0.6f}, {0.0f, -1.0f, 0.0f}},
    };
    float worst = 0.0f, hue = 0.0f, total = 0.0f, want = 0.0f;
    float along[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int   k = 0;
    for (const auto& q : points) {
        // (Read 8 cm off the surface, as the renderer reads its probes.)
        const glm::vec3 at   = q.p + q.n * 0.08f;
        const glm::vec3 got  = PatchLight(f.Patches(), at, q.n);
        const glm::vec3 true3 = Followed(f, eye, ahead, cast, at, q.n, 400000);
        const float     ratio = Mean(got) / Mean(true3);
        r.Info((std::string(q.name) + ": followed ray by ray").c_str(), Mean(true3));
        r.Info((std::string(q.name) + ": the patches' over it").c_str(), ratio);
        r.Info((std::string(q.name) + ": blue over red, patches").c_str(), got.z / got.x);
        r.Info((std::string(q.name) + ": blue over red, followed").c_str(), true3.z / true3.x);
        worst = std::max(worst, std::abs(ratio - 1.0f));
        hue   = std::max(hue, std::abs(got.z / got.x / (true3.z / true3.x) - 1.0f));
        total += Mean(got), want += Mean(true3);
        if (k < 4) along[k] = Mean(got);
        ++k;
    }
    r.Max("the patches' light off what is followed ray by ray, the worst point", worst, 0.30f);
    r.Near("... all the points together", total / want, 1.0f, 0.12f);
    r.Max("blue over red off what is followed, the worst point", hue, 0.30f);
    // Off the blue wall: bluer than the torch's own light by far, on a pale floor.
    const glm::vec3 floor = PatchLight(f.Patches(), {0.0f, 0.08f, 0.3f}, {0.0f, 1.0f, 0.0f});
    r.Min("the floor by the blue wall: blue over red", floor.z / floor.x, 2.0f);
    // Along the floor away from the lit wall: falling, by no more than half a step.
    r.True("along the floor from the lit wall: dimmer each step", along[0] > along[1] && along[1] > along[2] && along[2] > along[3]);
    r.Min("... and never by more than half at once", std::min(along[1] / along[0], std::min(along[2] / along[1], along[3] / along[2])), 0.5f);
    // The red wall's far side: nothing (a face there looking back at the wall, and one looking away).
    const auto hidden = [&cast](const glm::vec3& a, const glm::vec3& b) {
        FlashlightHit hit;
        return cast(a, b, hit);
    };
    r.Near("behind the red wall, a floor: light", Mean(PatchLight(f.Patches(), {3.0f, 0.08f, 0.0f}, {0.0f, 1.0f, 0.0f}, hidden)), 0.0f, 0.0f);
    r.Near("behind the red wall, a face looking at it: light", Mean(PatchLight(f.Patches(), {2.5f, 1.4f, 0.0f}, {-1.0f, 0.0f, 0.0f}, hidden)), 0.0f, 0.0f);
}

void TorchOffPaths(Simulation&, Report& r) {
    const glm::vec3 eye(0.0f, 1.5f, 0.0f), ahead(0.0f, 0.0f, 1.0f);
    Plane           w;
    w.point = {0.0f, 0.0f, 3.0f};
    // The sky: nothing.
    {
        Flashlight f;
        f.Update(eye, ahead, true, Planes({}));
        r.Near("the sky: patches", static_cast<float>(f.Patches().size()), 0.0f, 0.0f);
        r.Near("the sky: light landed", f.FluxLanded(), 0.0f, 0.0f);
    }
    // Off: nothing (the renderer's probes fade what they held).
    {
        Flashlight f;
        f.Update(eye, ahead, true, Planes({w}));
        r.Min("on: patches", static_cast<float>(f.Patches().size()), 1.0f);
        f.Update(eye, ahead, false, Planes({w}));
        r.Near("off: patches", static_cast<float>(f.Patches().size()), 0.0f, 0.0f);
        r.Near("off: light landed", f.FluxLanded(), 0.0f, 0.0f);
    }
    // Something that moves in the way: it takes the beam and sends nothing; the wall gets none.
    {
        Flashlight f;
        Plane      crate;
        crate.point = {0.0f, 1.5f, 1.0f}, crate.sends = false, crate.surface = 7;
        crate.u = {1.0f, 0.0f, 0.0f}, crate.v = {0.0f, 1.0f, 0.0f}, crate.half = 2.0f;
        f.Update(eye, ahead, true, Planes({w, crate}));
        r.Near("a crate in the way: patches", static_cast<float>(f.Patches().size()), 0.0f, 0.0f);
        r.Near("a crate in the way: light landed on what sends", f.FluxLanded(), 0.0f, 0.0f);
    }
    // No bounce asked for; one alone.
    {
        FlashlightSettings s;
        s.bounces = 0;
        Flashlight f(s);
        f.Update(eye, ahead, true, Planes(Room()));
        r.Near("no bounce asked for: patches", static_cast<float>(f.Patches().size()), 0.0f, 0.0f);
        s.bounces = 1;
        f.Configure(s);
        f.Update({0.0f, 1.4f, -1.2f}, ahead, true, Planes(Room()));
        r.Near("one bounce asked for: patches", static_cast<float>(f.Patches().size()), static_cast<float>(f.Cells()), 0.0f);
        r.Near("one bounce asked for: sent by a second", f.FluxSent(2), 0.0f, 0.0f);
    }
    // A black wall: it takes the light, and sends nothing.
    {
        Flashlight f;
        Plane      black = w;
        black.albedo     = glm::vec3(0.0f);
        f.Update(eye, ahead, true, Planes({black}));
        r.Near("a black wall: patches", static_cast<float>(f.Patches().size()), 0.0f, 0.0f);
        r.Min("a black wall: light landed", f.FluxLanded(), 1.0f);
    }
    // Held still: the same patches frame after frame, and from another torch held the same.
    {
        Flashlight f, g;
        const FlashlightCast cast = Planes(Room());
        const glm::vec3      at(0.0f, 1.4f, -1.2f);
        f.Update(at, ahead, true, cast);
        const std::vector<BouncePatch> first = f.Patches();
        bool same = true;
        for (int i = 0; i < 20 && same; ++i) {
            f.Update(at, ahead, true, cast);
            same = f.Patches().size() == first.size();
            for (size_t k = 0; k < first.size() && same; ++k) same = f.Patches()[k].pos == first[k].pos && f.Patches()[k].intensity == first[k].intensity && f.Patches()[k].range == first[k].range;
        }
        r.True("held still: the same patches every frame", same);
        g.Update(at, ahead, true, cast);
        bool twin = g.Patches().size() == first.size();
        for (size_t k = 0; k < first.size() && twin; ++k) twin = g.Patches()[k].pos == first[k].pos && g.Patches()[k].intensity == first[k].intensity;
        r.True("another torch held the same: the same patches", twin);
    }
    // Swept across a door frame: a wall 2 m off to the left of x = 0.6, the room 6 m off past it.
    // The light the patches give a spot of floor between changes by small steps: a cell of the
    // beam crossing the edge moves one patch of many (and the probes blend over 60 ms on top).
    {
        Flashlight f;
        Plane      frame, room, ground;  // (not near, far: Windows' macros)
        frame.point = {-4.4f, 0.0f, 2.0f}, frame.half = 5.0f, frame.surface = 1;  // x from -9.4 to 0.6
        room.point = {0.0f, 0.0f, 6.0f}, room.surface = 2, room.albedo = glm::vec3(0.7f);
        ground.normal = {0.0f, 1.0f, 0.0f}, ground.surface = 3, ground.sends = false;
        const FlashlightCast cast = Planes({frame, room, ground});
        std::vector<float>   seen;
        // From the whole beam on the frame (its edge is 16.7 degrees off, the spill 30 wide) to
        // the whole beam past it, 0.1 degree a frame: the whole change, not part of it, is what a
        // step is measured against.
        for (int i = 0; i <= 720; ++i) {
            const float yaw = -0.3f + 1.2f * static_cast<float>(i) / 720.0f;
            f.Update(eye, {std::sin(yaw), 0.0f, std::cos(yaw)}, true, cast);
            seen.push_back(Mean(PatchLight(f.Patches(), {0.8f, 0.08f, 1.0f}, {0.0f, 1.0f, 0.0f})));
        }
        float step = 0.0f, lo = 1e9f, hi = 0.0f;
        for (size_t i = 0; i < seen.size(); ++i) {
            lo = std::min(lo, seen[i]), hi = std::max(hi, seen[i]);
            if (i) step = std::max(step, std::abs(seen[i] - seen[i - 1]));
        }
        r.Min("across a door frame: the floor's light changes (the check sees it)", hi - lo, 1e-4f);
        r.Max("... most it changes in a frame, of its whole change", hi > lo ? step / (hi - lo) : 0.0f, 0.25f);
    }
}

void TorchLevel(Simulation&, Report& r) {
    // In the torch's own lab, not in a map: its walls, its pane of glass, nothing else.
    Simulation  sim;
    SimOptions  opt;
    std::string err;
    opt.level = "gi";
    if (!sim.Init(opt, &err)) {
        r.True(("the torch's lab loads: " + err).c_str(), false);
        return;
    }
    Run(sim, 0.3f, nullptr);
    const Level&           level = sim.GetLevel();
    const std::vector<int> boxes = BoxesByBody(level);
    const Character&       me    = sim.Player();
    const FlashlightCast   cast  = LevelFlashlightCast(sim.Physics(), level, boxes, me.Id());

    // A wall's face: the first box with a broad face that a short ray at it finds.
    int walls = 0;
    bool colour = true;
    for (size_t i = 0; i < level.boxes.size() && walls < 20; ++i) {
        const LevelBox& b = level.boxes[i];
        if (b.body < 0 || b.glass || !b.visible || !b.collide || b.walkway) continue;
        int thin = 0;
        for (int a = 1; a < 3; ++a)
            if (b.half[a] < b.half[thin]) thin = a;
        const int u = (thin + 1) % 3, v = (thin + 2) % 3;
        if (b.half[u] < 0.8f || b.half[v] < 0.8f) continue;
        glm::vec3 axis(0.0f);
        axis[thin]            = 1.0f;
        const glm::vec3 n     = b.rot * axis;
        const glm::vec3 face  = b.center + n * b.half[thin];
        FlashlightHit   hit;
        if (!cast(face + n * 0.3f, face - n * 0.1f, hit) || hit.surface != static_cast<int>(i)) continue;
        ++walls;
        const glm::vec3 want = glm::min(b.color, glm::vec3(0.92f)) * (b.surface == Surface::Metal ? 0.6f : 1.0f);
        colour = colour && hit.sends && glm::length(hit.albedo - want) < 1e-5f && glm::dot(hit.normal, n) > 0.999f && hit.through == 1.0f;
    }
    r.Min("level: wall faces found by a ray at them", static_cast<float>(walls), 5.0f);
    r.True("level: each one sends, by its colour as the bake takes it, facing out", colour);

    // Glass: solid to the physics, let through by the torch.
    int panes = 0;
    bool through = true, solid = true;
    for (size_t i = 0; i < level.boxes.size(); ++i) {
        const LevelBox& b = level.boxes[i];
        if (b.body < 0 || !b.glass) continue;
        int thin = 0;
        for (int a = 1; a < 3; ++a)
            if (b.half[a] < b.half[thin]) thin = a;
        glm::vec3 axis(0.0f);
        axis[thin]           = 1.0f;
        const glm::vec3 n    = b.rot * axis;
        const glm::vec3 from = b.center + n * (b.half[thin] + 0.3f), to = b.center - n * 4.0f;
        RayHit          raw;
        solid = solid && sim.Physics().Raycast(from, to, raw, Layer::Static) && raw.body == b.body;
        FlashlightHit hit;
        const bool    got = cast(from, to, hit);
        // (85% a pane: a ray across a corner goes through two, 72%.)
        const float crossed = got ? std::log(hit.through) / std::log(0.85f) : 1.0f;
        through = through && (!got || (hit.surface != static_cast<int>(i) && crossed > 0.999f && std::abs(crossed - std::round(crossed)) < 1e-3f));
        ++panes;
    }
    r.Min("level: panes of glass", static_cast<float>(panes), 1.0f);
    r.True("level: each pane stops a ray of the physics", solid);
    r.True("level: the torch's ray goes through each, 85% of it a pane", through);

    // The player's own body: in the way of a ray through the chest, passed through.
    {
        const glm::vec3 fwd  = DirFromYaw(me.Yaw());
        const glm::vec3 from = me.ChestWorld() - fwd * 0.6f, to = me.ChestWorld() + fwd * 0.6f;
        RayHit          raw;
        const bool      body = sim.Physics().Raycast(from, to, raw, Layer::Ragdoll) && raw.tag.owner == me.Id();
        r.True("level: a ray through the chest meets the player's body", body);
        FlashlightHit hit;
        const bool    got = cast(from, to, hit);
        r.True("level: the torch's ray passes through it", body && (!got || glm::distance(from, hit.point) > glm::distance(from, raw.point) + 0.05f));
    }

    // A prop hung in the beam: it stops the ray and sends nothing.
    {
        PropDef def;
        def.name       = "torch_test_board";
        def.shape.type = ShapeDesc::Box;
        def.shape.half = {1.0f, 1.0f, 0.05f};  // wider than the spill, 1 m off
        def.mass       = 4.0f;
        const glm::vec3 fwd = DirFromYaw(me.Yaw());
        const glm::vec3 at  = me.ChestWorld() + fwd * 1.5f;
        const int       prop = sim.AddProp(def, {at, YawQuat(me.Yaw())});
        sim.Physics().SetKinematic(sim.Props()[prop].body, true);
        FlashlightHit hit;
        const bool    got = cast(me.ChestWorld() + fwd * 0.5f, me.ChestWorld() + fwd * 6.0f, hit);
        r.True("level: a board in the beam stops it", got && glm::distance(hit.point, at) < 0.2f);
        r.True("level: ... and sends nothing on", got && !hit.sends);
        // With the board there the torch lights nothing that sends its light on.
        Flashlight f;
        f.Update(me.ChestWorld() + fwd * 0.5f, fwd, true, cast);
        float ahead = 0.0f;
        for (const BouncePatch& l : f.Patches())
            if (glm::dot(l.pos - at, fwd) > 0.0f) ahead += l.intensity.x + l.intensity.y + l.intensity.z;
        r.Max("level: light sent from behind the board, in its shadow", ahead, 0.0f);
    }
}

// The torch up, standing: the body comes round after the view (the beam is held within 75 degrees
// of the facing, so a body that stood still left the beam stuck at its side).
void TorchTurn(Simulation&, Report& r) {
    const auto away = [](Simulation& sim) {
        return std::abs(AngleDiff(YawOf(Flatten(sim.Camera().Forward())), sim.Player().Yaw())) * 57.29578f;
    };
    const auto run = [&](bool torch, float turnFor, float rest, float& most, float& moved) {
        Simulation  sim;
        SimOptions  opt;
        std::string err;
        opt.level = "gi";
        if (!sim.Init(opt, &err)) return -1.0f;
        Run(sim, 0.5f, [&](float) { return PlayerControls{}; });
        const glm::vec3 from = sim.Player().Position();
        most = 0.0f;
        // The view turned at 60 degrees a second, then held.
        Run(sim, turnFor + rest, [&](float t) {
            PlayerControls c;
            c.faceView = torch;
            if (t < turnFor) c.lookYaw = 60.0f / 57.29578f / 60.0f;
            most = std::max(most, away(sim));
            return c;
        });
        moved = glm::length(Flatten(sim.Player().Position() - from));
        return away(sim);
    };
    float most = 0.0f, moved = 0.0f;
    // All the way round and half again: 540 degrees.
    const float end = run(true, 9.0f, 1.5f, most, moved);
    r.True("turn: the torch's lab loads", end >= 0.0f);
    r.Max("turn: the view taken all the way round, the most the body is ever off it (deg)", most, 70.0f);
    r.Max("turn: ... and once it stops, the body facing it (deg)", end, 10.0f);
    r.Max("turn: ... without leaving its place (m)", moved, 0.25f);
    // A small look to the side: the body stays.
    const float side = run(true, 0.5f, 1.0f, most, moved);
    r.Min("turn: the view 30 degrees to the side, the body left where it was (deg off)", side, 25.0f);
    // No torch: the view goes round alone, as before.
    const float free = run(false, 2.0f, 0.5f, most, moved);
    r.Min("turn: no torch, the view 120 degrees round, the body left where it was (deg off)", free, 100.0f);
}

}  // namespace

std::vector<kit::Scenario> TorchScenarios() {
    return {
        {"torch_beam", TorchBeam},
        {"torch_bounce", TorchBounce},
        {"torch_room", TorchRoom},
        {"torch_off_paths", TorchOffPaths},
        {"torch_level", TorchLevel},
        {"torch_turn", TorchTurn},
    };
}
