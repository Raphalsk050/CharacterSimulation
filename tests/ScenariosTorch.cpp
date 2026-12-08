// ScenariosTorch.cpp - the torch and the light it sends on off what it falls on (world/Flashlight.h).
//   torch_beam     the beam's profile as the shaders draw it; its cells hold all of its light
//   torch_bounce   on walls of planes: a white wall sends on all that lands (times the light's
//                  colour), a grey one half, a red one red; close up one or two lamps, further off
//                  more, all facing out of the wall and in front of it; a corner lit on both sides
//   torch_off_paths  the sky (nothing), off (fades, no pop), something that moves in the way
//                  (nothing sent, the wall behind it dark), no lamps allowed, held still (steady),
//                  swept across a door frame (the light on the floor changes over frames, not in
//                  one: and without the fade it does jump, so the check can see a jump)
//   torch_level    in the test level, through the physics: a wall's face by its colour as the
//                  bake takes it, glass let through, the player's own body passed through, a prop
//                  stopping it and sending nothing
#include <algorithm>
#include <cmath>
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

// The light the lamps give a point facing `n` (the colours' mean), as the shaders give it
// (point_lights.glsl, the bounce: by the cosine off the lamp's face, the patch's softening, the
// window to the range).
float LightAt(const Flashlight& f, const glm::vec3& x, const glm::vec3& n) {
    float sum = 0.0f;
    for (const BounceLamp& l : f.Lamps()) {
        const glm::vec3 to = l.pos - x;
        const float     d2 = glm::dot(to, to);
        if (d2 >= l.range * l.range) continue;
        const glm::vec3 dir  = to / std::sqrt(d2);
        const float     fr   = d2 / (l.range * l.range);
        const float     win  = std::clamp(1.0f - fr * fr, 0.0f, 1.0f);
        const float     emit = std::max(glm::dot(l.face, -dir), 0.0f);
        sum += Mean(l.color) * l.intensity * emit * win * win / (d2 + 0.04f) * std::max(glm::dot(n, dir), 0.0f);
    }
    return sum;
}

// Steady: the same beam long enough for every patch to have faded in.
void Settle(Flashlight& f, const glm::vec3& pos, const glm::vec3& dir, const FlashlightCast& cast) {
    for (int i = 0; i < 60; ++i) f.Update(pos, dir, true, 1.0f / 60.0f, cast);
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
    r.Near("cells", static_cast<float>(f.Cells()), 15.0f, 0.0f);
}

void TorchBounce(Simulation&, Report& r) {
    const glm::vec3 eye(0.0f, 1.5f, 0.0f), ahead(0.0f, 0.0f, 1.0f);
    Flashlight      f;
    const glm::vec3 tint = f.Settings().color;
    // A white wall 3 m off: all of the beam lands (the window to 28 m takes next to nothing).
    {
        Plane w;
        w.point = {0.0f, 0.0f, 3.0f}, w.normal = {0.0f, 0.0f, -1.0f}, w.albedo = glm::vec3(1.0f);
        Settle(f, eye, ahead, Planes({w}));
        r.Near("white wall 3 m: the beam's light landed over all of it", f.FluxLanded() / f.BeamFlux(), 1.0f, 0.01f);
        r.Near("white wall 3 m: sent over landed, over the light's colour", f.FluxSent() / f.FluxLanded() / Mean(tint), 1.0f, 0.005f);
        bool facing = true, before = true;
        for (const BounceLamp& l : f.Lamps()) {
            facing = facing && glm::dot(l.face, glm::vec3(0.0f, 0.0f, -1.0f)) > 0.999f;
            before = before && l.pos.z < 3.0f - 0.04f;
        }
        r.True("white wall 3 m: every lamp faces out of the wall", facing);
        r.True("white wall 3 m: every lamp in front of it", before);
        r.Info("white wall 3 m: lamps", static_cast<float>(f.Lamps().size()));
    }
    // Grey: half.
    {
        Plane w;
        w.point = {0.0f, 0.0f, 3.0f}, w.albedo = glm::vec3(0.5f);
        f.Clear();
        Settle(f, eye, ahead, Planes({w}));
        r.Near("grey wall: sent over landed, over the light's colour", f.FluxSent() / f.FluxLanded() / Mean(tint), 0.5f, 0.003f);
    }
    // Red: red light.
    {
        Plane w;
        w.point = {0.0f, 0.0f, 3.0f}, w.albedo = {0.7f, 0.08f, 0.06f};
        f.Clear();
        Settle(f, eye, ahead, Planes({w}));
        float worst = 1e9f;
        for (const BounceLamp& l : f.Lamps()) worst = std::min(worst, l.color.x / std::max(l.color.y, 1e-6f));
        r.Min("red wall: each lamp's red over its green", worst, 7.0f);
    }
    // Close up: one or two lamps; further off more, never past the cap.
    {
        Plane w;
        w.point = {0.0f, 0.0f, 0.5f};
        f.Clear();
        Settle(f, eye, ahead, Planes({w}));
        r.Max("wall 0.5 m off: lamps", static_cast<float>(f.Lamps().size()), 2.0f);
        w.point.z = 7.0f;
        f.Clear();
        Settle(f, eye, ahead, Planes({w}));
        r.Min("wall 7 m off: lamps", static_cast<float>(f.Lamps().size()), 4.0f);
        r.Max("wall 7 m off: lamps (the cap)", static_cast<float>(f.Lamps().size()), static_cast<float>(f.Settings().maxLamps));
        r.Near("wall 7 m off: sent over landed, over the light's colour", f.FluxSent() / f.FluxLanded() / Mean(tint), 0.5f, 0.003f);
    }
    // A corner: the floor and a wall 2 m ahead, the beam down into where they meet.
    {
        Plane floor, wall;
        floor.normal = {0.0f, 1.0f, 0.0f}, floor.surface = 1, floor.albedo = glm::vec3(0.4f);
        wall.point = {0.0f, 0.0f, 2.0f}, wall.surface = 2, wall.albedo = glm::vec3(0.6f);
        f.Clear();
        Settle(f, eye, glm::normalize(glm::vec3(0.0f, -1.5f, 2.0f)), Planes({floor, wall}));
        int up = 0, back = 0;
        for (const BounceLamp& l : f.Lamps()) {
            up += glm::dot(l.face, glm::vec3(0.0f, 1.0f, 0.0f)) > 0.999f;
            back += glm::dot(l.face, glm::vec3(0.0f, 0.0f, -1.0f)) > 0.999f;
        }
        r.Min("corner: lamps facing up off the floor", static_cast<float>(up), 1.0f);
        r.Min("corner: lamps facing back off the wall", static_cast<float>(back), 1.0f);
        r.Near("corner: lamps all on one side or the other", static_cast<float>(up + back), static_cast<float>(f.Lamps().size()), 0.0f);
        // The floor in front of the wall is lit by the wall's lamps, the wall by the floor's.
        r.Min("corner: light the wall sends the floor 0.5 m out", LightAt(f, {0.0f, 0.0f, 1.5f}, {0.0f, 1.0f, 0.0f}), 0.01f);
    }
}

void TorchOffPaths(Simulation&, Report& r) {
    const glm::vec3 eye(0.0f, 1.5f, 0.0f), ahead(0.0f, 0.0f, 1.0f);
    Plane           w;
    w.point = {0.0f, 0.0f, 3.0f};
    // The sky: nothing.
    {
        Flashlight f;
        Settle(f, eye, ahead, Planes({}));
        r.Near("the sky: lamps", static_cast<float>(f.Lamps().size()), 0.0f, 0.0f);
        r.Near("the sky: light landed", f.FluxLanded(), 0.0f, 0.0f);
    }
    // Off: the lamps fade, over a few frames, and are gone.
    {
        Flashlight f;
        Settle(f, eye, ahead, Planes({w}));
        const float lit = f.FluxSent();
        f.Update(eye, ahead, false, 1.0f / 60.0f, Planes({w}));
        r.Min("off, one frame on: what is still sent, of what was", f.FluxSent() / lit, 0.5f);
        r.Max("off, one frame on: what is still sent, of what was (less)", f.FluxSent() / lit, 0.85f);
        for (int i = 0; i < 30; ++i) f.Update(eye, ahead, false, 1.0f / 60.0f, Planes({w}));
        r.Near("off, half a second on: lamps", static_cast<float>(f.Lamps().size()), 0.0f, 0.0f);
        // Turned on with no time passed (the first frame): nothing yet, then it comes in.
        f.Clear();
        f.Update(eye, ahead, true, 0.0f, Planes({w}));
        r.Near("on, the first frame (no time): lamps", static_cast<float>(f.Lamps().size()), 0.0f, 0.0f);
    }
    // Something that moves in the way: it takes the beam and sends nothing; the wall gets none.
    {
        Flashlight f;
        Plane      crate;
        crate.point = {0.0f, 1.5f, 1.0f}, crate.sends = false, crate.surface = 7;
        crate.u = {1.0f, 0.0f, 0.0f}, crate.v = {0.0f, 1.0f, 0.0f}, crate.half = 2.0f;
        Settle(f, eye, ahead, Planes({w, crate}));
        r.Near("a crate in the way: lamps", static_cast<float>(f.Lamps().size()), 0.0f, 0.0f);
        r.Near("a crate in the way: light landed on what sends", f.FluxLanded(), 0.0f, 0.0f);
    }
    // No lamps allowed.
    {
        FlashlightSettings s;
        s.maxLamps = 0;
        Flashlight f(s);
        Settle(f, eye, ahead, Planes({w}));
        r.Near("no lamps allowed: lamps", static_cast<float>(f.Lamps().size()), 0.0f, 0.0f);
    }
    // Held still: the same lamps, frame after frame.
    {
        Flashlight f;
        Settle(f, eye, ahead, Planes({w}));
        const size_t n    = f.Lamps().size();
        float        last = f.FluxSent(), worst = 0.0f;
        bool         same = true;
        for (int i = 0; i < 120; ++i) {
            f.Update(eye, ahead, true, 1.0f / 60.0f, Planes({w}));
            worst = std::max(worst, std::abs(f.FluxSent() - last) / last);
            last  = f.FluxSent();
            same  = same && f.Lamps().size() == n;
        }
        r.True("held still: as many lamps every frame", same);
        r.Max("held still: most the light sent changes in a frame", worst, 1e-4f);
    }
    // Swept across a door frame: a wall 2 m off to the left of x = 0.6, the room 6 m off past it.
    // The light the lamps give a spot of floor between: it changes over frames, not in one.
    auto sweep = [&](float fade) {
        FlashlightSettings s;
        s.fade = fade;
        Flashlight f(s);
        Plane      frame, room, ground;  // (not near, far: Windows' macros)
        frame.point = {-4.4f, 0.0f, 2.0f}, frame.half = 5.0f, frame.surface = 1;  // x from -9.4 to 0.6
        room.point = {0.0f, 0.0f, 6.0f}, room.surface = 2, room.albedo = glm::vec3(0.7f);
        ground.normal = {0.0f, 1.0f, 0.0f}, ground.surface = 3, ground.sends = false;
        const FlashlightCast cast = Planes({frame, room, ground});
        std::vector<float>   seen;
        // 0.6 rad in 6 s: slow enough that the cells cross the frame's edge some frames apart (swung
        // faster, several cross within one fade and their fades add up).
        for (int i = 0; i <= 360; ++i) {
            const float yaw = -0.3f + 0.6f * static_cast<float>(i) / 360.0f;
            f.Update(eye, {std::sin(yaw), 0.0f, std::cos(yaw)}, true, 1.0f / 60.0f, cast);
            if (i >= 30) seen.push_back(LightAt(f, {0.8f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f}));
        }
        float step = 0.0f, lo = 1e9f, hi = 0.0f;
        for (size_t i = 0; i < seen.size(); ++i) {
            lo = std::min(lo, seen[i]), hi = std::max(hi, seen[i]);
            if (i) step = std::max(step, std::abs(seen[i] - seen[i - 1]));
        }
        return hi > lo ? step / (hi - lo) : 0.0f;
    };
    const float faded = sweep(0.05f), sharp = sweep(1e-4f);
    // (How much of the whole change one frame holds depends on how the beam's light is shared
    // among its cells: told, not checked. Checked: the fade against no fade.)
    r.Info("across a door frame: most the floor's light changes in a frame, of its whole change", faded);
    r.Min("... without the fade (a jump: the check can see one)", sharp, 0.5f);
    // (A frame of the fade takes 28% of a jump; the beam swinging moves the light by itself too.
    // Without merging the patches it is the same.)
    r.Max("... with the fade, of that without", faded / std::max(sharp, 1e-6f), 0.45f);
}

void TorchLevel(Simulation& sim, Report& r) {
    sim.Reset();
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
        // Through a lamp's eyes: with the board there the torch makes no lamps.
        Flashlight f;
        Settle(f, me.ChestWorld() + fwd * 0.5f, fwd, cast);
        float ahead = 0.0f;
        for (const BounceLamp& l : f.Lamps())
            if (glm::dot(l.pos - at, fwd) > 0.0f) ahead += l.flux;
        r.Max("level: light sent from behind the board, in its shadow", ahead, 0.0f);
    }
}

}  // namespace

std::vector<kit::Scenario> TorchScenarios() {
    return {
        {"torch_beam", TorchBeam},
        {"torch_bounce", TorchBounce},
        {"torch_off_paths", TorchOffPaths},
        {"torch_level", TorchLevel},
    };
}
