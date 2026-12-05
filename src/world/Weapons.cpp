#include "world/Weapons.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <mutex>

#include "world/WeaponBake.h"

namespace loco {

namespace {

struct ModelData {
    PropDef                 def;
    WeaponLook              look;
    std::vector<WeaponPart> parts;
    ReloadTimeline          reload;
};

// --------------------------------------------------------------------------------------------
// What the bake makes of each model: the file, the bones that move a piece beyond the bake's own
// list (bolt_slide and breech: slide, trigger: trigger, socket_magazine: magazine), and the colours
// its light maps are tinted (sRGB multipliers; furniture: where the map's alpha marks it).
struct Spec {
    const char*                                      source = "";
    std::vector<std::pair<const char*, const char*>> pieces;
    glm::vec3                                        metal{0.30f, 0.30f, 0.31f}, furniture{0.27f, 0.27f, 0.27f};
};

Spec SpecOf(WeaponModel model) {
    const glm::vec3 steel{0.30f, 0.30f, 0.31f}, stainless{0.78f, 0.78f, 0.80f};
    const glm::vec3 wood{0.42f, 0.27f, 0.16f}, tan{0.64f, 0.55f, 0.41f}, olive{0.31f, 0.34f, 0.25f};
    switch (model) {
        case WeaponModel::Pistol: return {"pistolas/pistol_standard.fbx", {}};
        case WeaponModel::HeavyPistol: return {"pistolas/pistol_heavy.fbx", {}, stainless, wood};
        case WeaponModel::MachinePistol: return {"pistolas/pistol_auto.fbx", {{"bolt_slide_02", "slide"}}, steel, tan};
        case WeaponModel::Smg: return {"submetralhadoras/smg_standard.fbx", {{"bolt_slide", "charger"}, {"bolt_slide_02", "slide"}}};
        case WeaponModel::Rifle: return {"rifles/rifle_carbine.fbx", {{"bolt_slide", "charger"}, {"breech", "slide"}}};
        case WeaponModel::Shotgun: return {"escopetas/shotgun_heavy.fbx", {}, steel, wood};
        case WeaponModel::Marksman: return {"snipers/sniper_marksman.fbx", {}, steel, tan};
        // (Its breech carries the whole barrel: it stays put. The round in the cylinder comes out and goes in.)
        case WeaponModel::GrenadeLauncher: return {"pesadas/launcher_grenade.fbx", {{"breech", "body"}, {"shell", "magazine"}, {"socket_magazine", "body"}}, steel, olive};
        // The test gun: the launcher in sand-coloured furniture.
        case WeaponModel::PropGun: return {"pesadas/launcher_grenade.fbx", {{"breech", "body"}, {"shell", "magazine"}, {"socket_magazine", "body"}}, steel, tan};
        default: return {};
    }
}

// --------------------------------------------------------------------------------------------
// Reading the places off the model. Everything in the weapon's frame.

// Where the triangles (three corners each) cross the plane through `o` across `n`.
std::vector<glm::vec3> Slice(const std::vector<glm::vec3>& c, const glm::vec3& o, const glm::vec3& n) {
    std::vector<glm::vec3> out;
    for (size_t t = 0; t + 2 < c.size(); t += 3) {
        for (int e = 0; e < 3; ++e) {
            const glm::vec3 a = c[t + static_cast<size_t>(e)], b = c[t + static_cast<size_t>((e + 1) % 3)];
            const float     sa = glm::dot(a - o, n), sb = glm::dot(b - o, n);
            if (sa * sb < 0.0f) out.push_back(a + (b - a) * (sa / (sa - sb)));
        }
    }
    return out;
}

struct Bounds {
    glm::vec3 lo{1e9f}, hi{-1e9f};
    void      Add(const glm::vec3& p) { lo = glm::min(lo, p), hi = glm::max(hi, p); }
    bool      Empty() const { return lo.x > hi.x; }
    glm::vec3 Centre() const { return 0.5f * (lo + hi); }
    glm::vec3 Half() const { return 0.5f * (hi - lo); }
};

template <class Keep>
Bounds BoundsOf(const std::vector<glm::vec3>& pts, Keep keep) {
    Bounds b;
    for (const glm::vec3& p : pts)
        if (keep(p)) b.Add(p);
    return b;
}

// A box round points, turned about +x to lie along them (the main axis of their side view).
WeaponPart TiltedBox(const std::vector<glm::vec3>& pts, float pad) {
    glm::vec2 mean(0.0f);
    for (const glm::vec3& p : pts) mean += glm::vec2(p.z, p.y);
    mean /= static_cast<float>(std::max<size_t>(pts.size(), 1));
    float szz = 0.0f, syy = 0.0f, szy = 0.0f;
    for (const glm::vec3& p : pts) {
        const glm::vec2 d = glm::vec2(p.z, p.y) - mean;
        szz += d.x * d.x, syy += d.y * d.y, szy += d.x * d.y;
    }
    // The long axis, as a lean of +y towards +z.
    float lean = 0.5f * std::atan2(2.0f * szy, syy - szz);
    lean       = std::clamp(lean, -glm::radians(35.0f), glm::radians(35.0f));
    const glm::quat turn = glm::angleAxis(lean, glm::vec3(1, 0, 0)), back = glm::conjugate(turn);
    Bounds b;
    for (const glm::vec3& p : pts) b.Add(back * p);
    WeaponPart part;
    part.centre  = turn * b.Centre();
    part.half    = b.Half() + glm::vec3(pad);
    part.tiltDeg = glm::degrees(lean);
    return part;
}

WeaponPart BoxPart(const Bounds& b, float pad = 0.0f) { return {b.Centre(), b.Half() + glm::vec3(pad), 0.0f}; }

// The handle cut across at height y: the cut nearest the main hand's bone (the triangles of the
// trigger guard and the magazine well lie ahead of it), its back and its front along its middle.
struct HandleCut {
    glm::vec3              centre{0.0f};
    glm::vec2              size{0.0f};             // across (x) and along (z)
    float                  rear = 0.0f, front = 0.0f;  // z of its back and its front, on its middle line
    std::vector<glm::vec3> ring;
};

bool HandleAt(const std::vector<glm::vec3>& body, const glm::vec3& gripBone, float y, HandleCut& out) {
    Bounds ring;
    float  rear = 1e9f;
    const std::vector<glm::vec3> cut = Slice(body, {0.0f, y, 0.0f}, {0.0f, 1.0f, 0.0f});
    for (const glm::vec3& p : cut)
        if (p.z > gripBone.z - 0.03f && p.z < gripBone.z + 0.09f && std::abs(p.x) < 0.05f) rear = std::min(rear, p.z);
    out.ring.clear();
    for (const glm::vec3& p : cut)
        if (p.z >= rear && p.z < rear + 0.075f && std::abs(p.x) < 0.05f) ring.Add(p), out.ring.push_back(p);
    if (ring.Empty()) return false;
    out.centre = {ring.Centre().x, y, ring.Centre().z};
    out.size   = {ring.hi.x - ring.lo.x, ring.hi.z - ring.lo.z};
    out.rear   = ring.lo.z;
    out.front  = -1e9f;
    for (const glm::vec3& p : out.ring)
        if (std::abs(p.x - out.centre.x) < 0.006f) out.front = std::max(out.front, p.z);
    if (out.front < out.rear) out.front = ring.hi.z;
    return true;
}

// How round the corners of a cut are: the radius whose rounded rectangle (half sizes hx, hz about
// the middle) its outline lies on best. (Points well inside, of a magazine well, do not count.)
float CornerRadius(const std::vector<glm::vec3>& ring, float cx, float cz, float hx, float hz) {
    float best = 0.0f, bestErr = 1e9f;
    for (float r = 0.0f; r <= std::min(hx, hz) - 0.001f; r += 0.0005f) {
        float err = 0.0f;
        int   n   = 0;
        for (const glm::vec3& p : ring) {
            const glm::vec2 q0 = glm::abs(glm::vec2(p.x - cx, p.z - cz)) - glm::vec2(hx, hz);
            if (std::max(q0.x, q0.y) < -0.004f) continue;
            const glm::vec2 q = q0 + glm::vec2(r);
            const float     d = glm::length(glm::max(q, glm::vec2(0.0f))) + std::min(std::max(q.x, q.y), 0.0f) - r;
            err += std::abs(d), ++n;
        }
        if (n > 0 && err / static_cast<float>(n) < bestErr) bestErr = err / static_cast<float>(n), best = r;
    }
    return best;
}

// Everything the game reads off a model. False when the model lacks what it cannot do without.
bool Fit(ModelData& m, const WeaponBake& bake) {
    const WeaponBone* R      = bake.Bone("grip_r");
    const WeaponBone* muzzle = bake.Bone("muzzle");
    if (!R || !muzzle) return false;
    const WeaponBone* L       = bake.Bone("grip_l");
    const WeaponBone* trig    = bake.Bone("trigger_alt") ? bake.Bone("trigger_alt") : bake.Bone("trigger");
    const WeaponBone* eject   = bake.Bone("vfx_eject");
    const WeaponBone* rear    = bake.Bone("sight_rear");
    const WeaponBone* magBone = bake.Bone("socket_magazine");
    const bool        rifle   = m.def.weapon.kind == WeaponKind::Rifle;

    const std::vector<glm::vec3> body = bake.Corners({WeaponPiece::Body}), moving = bake.Corners({WeaponPiece::Slide, WeaponPiece::Charger});
    const std::vector<glm::vec3> mag = bake.Corners({WeaponPiece::Magazine}), trigger = bake.Corners({WeaponPiece::Trigger});
    const std::vector<glm::vec3> all = bake.Corners({WeaponPiece::Body, WeaponPiece::Slide, WeaponPiece::Charger, WeaponPiece::Magazine, WeaponPiece::Trigger});
    if (body.empty()) return false;
    std::vector<glm::vec3> upper = body;
    upper.insert(upper.end(), moving.begin(), moving.end());
    WeaponDef& w = m.def.weapon;

    // --- The main hand: its fist closes round the middle of the handle at the height of grip_r.
    // (grip_r lies on the back of the grip, on its right, where the palm goes; the handle's middle
    // is 3 to 4.5 cm ahead of it and 1 to 2 cm in from it on every model.)
    m.look.gripBone        = R->pos;
    m.look.gripBoneFingers = R->x;
    m.look.gripBoneUp      = R->y;
    HandleCut at;
    if (!HandleAt(body, R->pos, R->pos.y, at)) {
        at.centre = R->pos + R->x * 0.037f - R->z * 0.015f;
        at.size   = {0.03f, 0.055f};
        at.rear = at.centre.z - 0.0275f, at.front = at.centre.z + 0.0275f;
    }
    const float mid = 0.5f * (at.rear + at.front);
    m.def.grip      = {at.centre.x, R->pos.y, mid};
    // The handle's lean: its back and its front at the grip and 1 and 2 cm under it (higher up, the
    // trigger guard joins its front), a line through each, the lean between the two.
    float lean = glm::radians(18.0f);
    {
        float sy = 0.0f, sr = 0.0f, sf = 0.0f, syy = 0.0f, syr = 0.0f, syf = 0.0f;
        int   n  = 0;
        for (float dy : {-0.02f, -0.01f, 0.0f}) {
            HandleCut c;
            if (!HandleAt(body, R->pos, R->pos.y + dy, c) || c.front - c.rear < 0.6f * (at.front - at.rear)) continue;  // (the cap at the bottom)
            sy += dy, sr += c.rear, sf += c.front, syy += dy * dy, syr += dy * c.rear, syf += dy * c.front, ++n;
        }
        const float var = syy - sy * sy / static_cast<float>(std::max(n, 1));
        if (n >= 2 && var > 1e-8f) {
            const float slopeRear = (syr - sy * sr / static_cast<float>(n)) / var, slopeFront = (syf - sy * sf / static_cast<float>(n)) / var;
            lean = std::clamp(std::atan(0.5f * (slopeRear + slopeFront)), 0.0f, glm::radians(45.0f));
        }
    }
    // Where the handle meets the frame: the trigger's pivot (the trigger hangs from the frame).
    const float frameBottom = trig ? trig->pos.y : m.def.grip.y + 0.035f;
    float       handleLow   = m.def.grip.y;
    for (const glm::vec3& p : body) {
        const float along = m.def.grip.z + (p.y - m.def.grip.y) * std::tan(lean);
        if (p.y < handleLow && std::abs(p.z - along) < 0.045f && std::abs(p.x) < 0.03f) handleLow = p.y;
    }
    // The frame (a pistol's) or the receiver (a long gun's) the handle hangs from: the handle goes
    // 6 mm up into it at its lowest top corner (the front one: the handle leans back).
    const float  front = L ? L->pos.z - 0.07f : m.def.grip.z + 0.25f;
    const Bounds frame = rifle ? BoundsOf(upper, [&](const glm::vec3& p) { return p.z > m.def.grip.z - 0.06f && p.z < front && p.y >= frameBottom; })
                               : BoundsOf(body, [&](const glm::vec3& p) { return p.y >= frameBottom; });
    const float  joint = frame.Empty() ? frameBottom : frame.lo.y;
    // The handle: a box along its lean, its back and front on the handle's at the grip, its corners
    // rounded as the handle's section is (the fingers close on it: on a sharp corner they stood off
    // the real handle by 5 mm).
    WeaponPart handle;
    {
        const float hz = 0.5f * (at.front - at.rear), hx = 0.5f * at.size.x;
        const float depth = hz * std::cos(lean);
        const float top = joint + 0.006f + depth * std::sin(lean), midY = 0.5f * (top + handleLow);
        handle.centre   = {0.0f, midY, m.def.grip.z + (midY - m.def.grip.y) * std::tan(lean)};
        handle.half     = {hx, 0.5f * (top - handleLow) / std::cos(lean), depth};
        handle.tiltDeg  = glm::degrees(lean);
        handle.round    = std::min(CornerRadius(at.ring, at.centre.x, mid, hx, hz), std::min(hx, depth) - 0.001f);
    }

    // --- The trigger: the face the finger presses, half way down the blade.
    if (!trigger.empty()) {
        const Bounds tb = BoundsOf(trigger, [](const glm::vec3&) { return true; });
        const float  y  = tb.lo.y + 0.5f * (tb.hi.y - tb.lo.y);
        float        z  = -1e9f;
        for (const glm::vec3& p : Slice(trigger, {0.0f, y, 0.0f}, {0.0f, 1.0f, 0.0f})) z = std::max(z, p.z);
        w.trigger = {0.0f, y, z > -1e8f ? z : tb.hi.z};
    } else if (trig) {
        w.trigger = trig->pos + glm::vec3(0.0f, -0.012f, 0.0f);
    }

    // --- Shots leave from the muzzle bone.
    w.muzzle = muzzle->pos;

    // --- The sight line: the top of the rear sight (or of whatever stands highest over the grip).
    {
        const float  z0 = rear ? rear->pos.z - 0.02f : m.def.grip.z - 0.05f, z1 = rear ? rear->pos.z + 0.02f : m.def.grip.z + 0.08f;
        const Bounds sb = BoundsOf(upper, [&](const glm::vec3& p) { return p.z > z0 && p.z < z1 && std::abs(p.x) < 0.02f; });
        w.sight         = sb.Empty() ? muzzle->pos.y + 0.03f : sb.hi.y - 0.003f;
    }

    // --- The support hand: under the handguard at grip_l, palm up against it.
    if (L) {
        m.look.hasSupportBone = true;
        m.look.supportBone    = L->pos;
        float under           = 1e9f;
        for (const glm::vec3& p : Slice(body, {0.0f, 0.0f, L->pos.z}, {0.0f, 0.0f, 1.0f}))
            if (std::abs(p.x) < 0.008f && p.y > L->pos.y - 0.02f) under = std::min(under, p.y);
        w.foregrip = {0.0f, under < 1e8f ? under : L->pos.y, L->pos.z};
    }

    // --- The butt plate (long guns): the back face of the stock.
    if (rifle) {
        const Bounds whole = BoundsOf(body, [](const glm::vec3&) { return true; });
        const float  back  = whole.lo.z;
        const Bounds plate = BoundsOf(body, [&](const glm::vec3& p) { return p.z < back + 0.012f; });
        m.look.plateZ      = back;
        m.look.plateY0     = plate.lo.y;
        m.look.plateY1     = plate.hi.y;
        m.look.plateHalfX  = std::max(0.008f, 0.9f * std::max(std::abs(plate.lo.x), std::abs(plate.hi.x)));
        // (the middle of the plate: the model's stock_butt_marker is near its top on every model)
        w.butt = {0.0f, 0.5f * (plate.lo.y + plate.hi.y), back + 0.004f};
    }

    // --- Where the cases come out: the port's bone, on the right face beside it.
    if (eject) {
        float face = eject->pos.x;
        for (const glm::vec3& p : upper)
            if (std::abs(p.y - eject->pos.y) < 0.015f && std::abs(p.z - eject->pos.z) < 0.025f) face = std::min(face, p.x);
        m.look.ejectPort = {std::min(eject->pos.x, face - 0.003f), eject->pos.y, eject->pos.z};
    }

    // --- The magazine, for the one that falls.
    if (!mag.empty()) {
        const WeaponPart box = TiltedBox(mag, 0.001f);
        m.look.magCentre     = box.centre;
        m.look.magHalf       = glm::max(box.half, glm::vec3(0.004f));
        m.look.magTilt       = box.tiltDeg;
    } else if (magBone) {
        m.look.magCentre = magBone->pos;
        m.look.magHalf   = {0.01f, 0.03f, 0.015f};
    }

    // --- The solid parts the fingers rest on (Props.h): the grip first; a long gun's handguard third.
    const Bounds slideBox = BoundsOf(moving, [](const glm::vec3&) { return true; });
    if (!rifle) {
        m.parts = {handle, slideBox.Empty() ? BoxPart(frame) : BoxPart(slideBox), BoxPart(frame)};
    } else {
        WeaponPart guard = BoxPart(frame);
        if (L) {
            const Bounds g = BoundsOf(body, [&](const glm::vec3& p) {
                return std::abs(p.z - L->pos.z) < 0.07f && p.y >= w.foregrip.y - 0.001f && p.y <= muzzle->pos.y + 0.03f && std::abs(p.x) < 0.045f;
            });
            if (!g.Empty()) guard = BoxPart(g);
        }
        const Bounds stock = BoundsOf(body, [&](const glm::vec3& p) { return p.z < m.def.grip.z - 0.07f; });
        WeaponPart   magPart{m.look.magCentre, m.look.magHalf, m.look.magTilt};
        // (what hangs under the gun reaches up into it)
        magPart.half.y += 0.004f;
        m.parts = {handle, BoxPart(frame), guard, magPart, stock.Empty() ? WeaponPart{w.butt, glm::vec3(0.01f), 0.0f} : BoxPart(stock)};
    }

    // --- What it collides as when it lies free: the box round the model (its origin is not always
    // in the middle of it), as a hull of the box's corners. `half` reaches the furthest of them.
    const Bounds    whole = BoundsOf(all, [](const glm::vec3&) { return true; });
    const glm::vec3 lo = glm::min(whole.lo, glm::vec3(-0.006f)), hi = glm::max(whole.hi, glm::vec3(0.006f));
    m.def.shape.type   = ShapeDesc::Hull;
    m.def.shape.points.clear();
    for (int c = 0; c < 8; ++c) m.def.shape.points.push_back({c & 1 ? hi.x : lo.x, c & 2 ? hi.y : lo.y, c & 4 ? hi.z : lo.z});
    m.def.shape.half = glm::max(glm::abs(lo), glm::abs(hi));
    m.look.fitted    = true;
    return true;
}

// Rough numbers for a model whose bake is not there: the game still runs, the weapon_bakes test fails.
void Unfitted(ModelData& m) {
    const bool rifle   = m.def.weapon.kind == WeaponKind::Rifle;
    m.def.grip         = rifle ? glm::vec3(0.0f, -0.085f, -0.09f) : glm::vec3(0.0f, -0.048f, -0.078f);
    m.def.weapon.muzzle  = rifle ? glm::vec3(0.0f, 0.02f, 0.40f) : glm::vec3(0.0f, 0.042f, 0.12f);
    m.def.weapon.trigger = rifle ? glm::vec3(0.0f, -0.045f, -0.02f) : glm::vec3(0.0f, 0.0f, -0.015f);
    m.def.weapon.sight   = rifle ? 0.07f : 0.06f;
    if (rifle) {
        m.def.weapon.foregrip = {0.0f, -0.015f, 0.17f};
        m.def.weapon.butt     = {0.0f, 0.02f, -0.33f};
        m.look.plateZ = -0.34f, m.look.plateY0 = -0.04f, m.look.plateY1 = 0.06f, m.look.plateHalfX = 0.018f;
    }
    m.look.gripBone   = m.def.grip + glm::vec3(-0.02f, 0.0f, -0.035f);
    m.look.magCentre  = rifle ? glm::vec3(0.0f, -0.07f, 0.05f) : glm::vec3(0.0f, -0.05f, -0.07f);
    m.look.magHalf    = {0.01f, 0.04f, 0.015f};
    m.def.shape.type  = ShapeDesc::Box;
    m.def.shape.half  = rifle ? glm::vec3(0.03f, 0.10f, 0.40f) : glm::vec3(0.016f, 0.07f, 0.12f);
    m.parts           = {{m.def.grip, {0.015f, 0.04f, 0.025f}, 15.0f}, {{0.0f, 0.03f, 0.0f}, m.def.shape.half * glm::vec3(1.0f, 0.3f, 1.0f), 0.0f}, {{0.0f, 0.0f, 0.15f}, {0.02f, 0.025f, 0.08f}, 0.0f}};
}

// --------------------------------------------------------------------------------------------
// Timelines of the three reload clips (see Weapons.h).
ReloadTimeline PistolReload() {
    ReloadTimeline r;
    r.slot    = "pistol_reload";
    r.magOut  = 0.22f;
    r.magDrop = 0.22f;
    r.magGrab = 0.62f;
    r.magIn   = 1.05f;
    r.rackFrom = 1.22f, r.rackTo = 1.45f;
    return r;
}
ReloadTimeline RifleReload() {
    ReloadTimeline r;
    r.slot    = "rifle_reload";
    r.magOut  = 0.40f;
    r.magDrop = 0.52f;
    r.magGrab = 0.78f;
    r.magIn   = 1.28f;
    r.rackFrom = 1.42f, r.rackTo = 1.62f;
    return r;
}
ReloadTimeline ShotgunReload() {
    ReloadTimeline r;
    r.slot    = "shotgun_reload";
    r.magOut  = 0.45f;
    r.magDrop = 0.66f;
    r.magGrab = 0.98f;
    r.magIn   = 1.45f;
    r.rackFrom = 1.80f, r.rackTo = 2.05f;
    return r;
}

PropDef BaseDef(const char* id, WeaponKind kind, WeaponModel model) {
    PropDef d;
    d.name         = id;
    d.carry        = CarryKind::Weapon;
    d.weapon.kind  = kind;
    d.weapon.model = model;
    d.color        = {0.08f, 0.08f, 0.09f};
    d.metallic     = 0.8f;
    d.roughness    = 0.4f;
    return d;
}

ModelData MakePistol() {
    ModelData m;
    m.def                     = BaseDef("pistol", WeaponKind::Pistol, WeaponModel::Pistol);
    m.def.mass                = 0.9f;
    m.def.weapon.automatic    = false;
    m.def.weapon.fireInterval = 0.17f;
    m.def.weapon.damage       = 24.0f;
    m.def.weapon.impulse      = 16.0f;
    m.def.weapon.spreadDeg    = 0.5f;
    m.def.weapon.recoilKick   = 0.07f;
    m.def.weapon.recoilBack   = 0.025f;
    m.def.weapon.magazine     = 15;
    m.def.weapon.reserve      = 60;
    m.look.slideTravel        = 0.030f;
    m.reload                  = PistolReload();
    return m;
}

ModelData MakeHeavyPistol() {
    ModelData m;
    m.def                     = BaseDef("heavy_pistol", WeaponKind::Pistol, WeaponModel::HeavyPistol);
    m.def.mass                = 1.3f;
    m.def.color               = {0.55f, 0.56f, 0.58f};
    m.def.weapon.fireInterval = 0.32f;
    m.def.weapon.damage       = 48.0f;
    m.def.weapon.impulse      = 24.0f;
    m.def.weapon.spreadDeg    = 0.45f;
    m.def.weapon.recoilKick   = 0.13f;
    m.def.weapon.recoilBack   = 0.04f;
    m.def.weapon.magazine     = 8;
    m.def.weapon.reserve      = 40;
    m.def.weapon.reloadRate   = 0.95f;
    m.look.slideTravel        = 0.034f;
    m.reload                  = PistolReload();
    return m;
}

ModelData MakeMachinePistol() {
    ModelData m;
    m.def                     = BaseDef("machine_pistol", WeaponKind::Pistol, WeaponModel::MachinePistol);
    m.def.mass                = 1.1f;
    m.def.color               = {0.55f, 0.45f, 0.30f};
    m.def.weapon.automatic    = true;
    m.def.weapon.fireInterval = 0.055f;
    m.def.weapon.damage       = 14.0f;
    m.def.weapon.impulse      = 12.0f;
    m.def.weapon.spreadDeg    = 1.6f;
    m.def.weapon.recoilKick   = 0.05f;
    m.def.weapon.recoilBack   = 0.02f;
    m.def.weapon.magazine     = 30;
    m.def.weapon.reserve      = 150;
    m.def.weapon.reloadRate   = 1.05f;
    m.look.slideTravel        = 0.026f;
    m.reload                  = PistolReload();
    return m;
}

ModelData MakeRifle() {
    ModelData m;
    m.def                     = BaseDef("rifle", WeaponKind::Rifle, WeaponModel::Rifle);
    m.def.mass                = 3.4f;
    m.def.weapon.automatic    = true;
    m.def.weapon.fireInterval = 0.095f;
    m.def.weapon.damage       = 30.0f;
    m.def.weapon.impulse      = 26.0f;
    m.def.weapon.spreadDeg    = 0.8f;
    m.def.weapon.recoilKick   = 0.03f;
    m.def.weapon.recoilBack   = 0.018f;
    m.def.weapon.magazine     = 30;
    m.def.weapon.reserve      = 120;
    m.look.slideTravel        = 0.018f;
    m.look.chargerTravel      = 0.065f;
    m.reload                  = RifleReload();
    return m;
}

ModelData MakeSmg() {
    ModelData m;
    m.def                     = BaseDef("smg", WeaponKind::Rifle, WeaponModel::Smg);
    m.def.mass                = 2.6f;
    m.def.weapon.automatic    = true;
    m.def.weapon.fireInterval = 0.07f;
    m.def.weapon.damage       = 19.0f;
    m.def.weapon.impulse      = 15.0f;
    m.def.weapon.range        = 90.0f;
    m.def.weapon.spreadDeg    = 1.2f;
    m.def.weapon.recoilKick   = 0.022f;
    m.def.weapon.recoilBack   = 0.012f;
    m.def.weapon.magazine     = 30;
    m.def.weapon.reserve      = 150;
    m.def.weapon.reloadRate   = 1.1f;
    m.look.slideTravel        = 0.015f;
    m.look.chargerTravel      = 0.070f;
    m.reload                  = RifleReload();
    return m;
}

ModelData MakeShotgun() {
    ModelData m;
    m.def                        = BaseDef("shotgun", WeaponKind::Rifle, WeaponModel::Shotgun);
    m.def.mass                   = 3.6f;
    m.def.color                  = {0.32f, 0.17f, 0.08f};
    m.def.weapon.automatic       = false;
    m.def.weapon.fireInterval    = 0.33f;
    m.def.weapon.damage          = 12.0f;
    m.def.weapon.impulse         = 7.0f;
    m.def.weapon.range           = 45.0f;
    m.def.weapon.spreadDeg       = 0.3f;
    m.def.weapon.pellets         = 8;
    m.def.weapon.pelletSpreadDeg = 2.6f;
    m.def.weapon.recoilKick      = 0.12f;
    m.def.weapon.recoilBack      = 0.045f;
    m.def.weapon.magazine        = 8;
    m.def.weapon.reserve         = 40;
    m.look.slideTravel           = 0.045f;
    m.look.shell                 = true;
    m.reload                     = ShotgunReload();
    return m;
}

// A 40 mm launcher: a short fat barrel, a stock and a pistol grip.
ModelData MakeGrenadeLauncher() {
    ModelData m;
    m.def                     = BaseDef("grenade_launcher", WeaponKind::Rifle, WeaponModel::GrenadeLauncher);
    m.def.mass                = 5.3f;
    m.def.color               = {0.16f, 0.19f, 0.12f};
    m.def.weapon.automatic    = false;
    m.def.weapon.fireInterval = 0.75f;
    m.def.weapon.damage       = 260.0f;  // at the middle of the burst
    m.def.weapon.impulse      = 620.0f;  // N s on a person standing at the middle of it
    m.def.weapon.range        = 100.0f;
    m.def.weapon.spreadDeg    = 0.5f;
    m.def.weapon.recoilKick   = 0.16f;
    m.def.weapon.recoilBack   = 0.06f;
    m.def.weapon.magazine     = 6;
    m.def.weapon.reserve      = 18;
    m.def.weapon.launchSpeed  = 30.0f;
    m.def.weapon.blastRadius  = 6.5f;
    m.def.weapon.fuse         = 2.5f;
    m.look.slideTravel        = 0.0f;  // nothing slides: the round goes into the cylinder
    m.reload                  = ShotgunReload();
    return m;
}

// The test gun: the launcher's body in sand-coloured furniture, throwing whatever prop is loaded
// (PropLibrary::GunLoads) instead of a grenade. Fed from a long box: a level's worth of tries.
ModelData MakePropGun() {
    ModelData m               = MakeGrenadeLauncher();
    m.def.name                = "prop_gun";
    m.def.weapon.model        = WeaponModel::PropGun;
    m.def.color               = {0.50f, 0.41f, 0.27f};
    m.def.weapon.firesProps   = true;
    m.def.weapon.fireInterval = 0.35f;
    m.def.weapon.damage       = 0.0f;  // what it hurts, the prop hurts as it lands
    m.def.weapon.impulse      = 0.0f;
    m.def.weapon.blastRadius  = 0.0f;
    m.def.weapon.launchSpeed  = 16.0f;
    m.def.weapon.recoilKick   = 0.10f;
    m.def.weapon.magazine     = 12;
    m.def.weapon.reserve      = 240;
    return m;
}

ModelData MakeMarksman() {
    ModelData m;
    m.def                     = BaseDef("marksman", WeaponKind::Rifle, WeaponModel::Marksman);
    m.def.mass                = 4.6f;
    m.def.color               = {0.55f, 0.45f, 0.30f};
    m.def.weapon.automatic    = false;
    m.def.weapon.fireInterval = 0.45f;
    m.def.weapon.damage       = 85.0f;
    m.def.weapon.impulse      = 34.0f;
    m.def.weapon.range        = 250.0f;
    m.def.weapon.spreadDeg    = 0.05f;
    m.def.weapon.recoilKick   = 0.08f;
    m.def.weapon.recoilBack   = 0.03f;
    m.def.weapon.magazine     = 10;
    m.def.weapon.reserve      = 40;
    m.def.weapon.reloadRate   = 0.9f;
    m.look.slideTravel        = 0.05f;  // the operating rod's handle, on the right
    m.reload                  = RifleReload();
    return m;
}

const std::vector<ModelData>& Data() {
    static const std::vector<ModelData> all = [] {
        std::vector<ModelData> v(static_cast<size_t>(WeaponModel::Count));
        v[static_cast<size_t>(WeaponModel::Pistol)]          = MakePistol();
        v[static_cast<size_t>(WeaponModel::HeavyPistol)]     = MakeHeavyPistol();
        v[static_cast<size_t>(WeaponModel::MachinePistol)]   = MakeMachinePistol();
        v[static_cast<size_t>(WeaponModel::Smg)]             = MakeSmg();
        v[static_cast<size_t>(WeaponModel::Rifle)]           = MakeRifle();
        v[static_cast<size_t>(WeaponModel::Shotgun)]         = MakeShotgun();
        v[static_cast<size_t>(WeaponModel::Marksman)]        = MakeMarksman();
        v[static_cast<size_t>(WeaponModel::GrenadeLauncher)] = MakeGrenadeLauncher();
        v[static_cast<size_t>(WeaponModel::PropGun)]         = MakePropGun();
        for (auto& m : v) {
            const WeaponModel model = m.def.weapon.model;
            if (model == WeaponModel::None) continue;
            const WeaponBake& bake = WeaponBakes::Get(model);
            const bool        ok   = (bake.status == WeaponBake::Fresh || bake.status == WeaponBake::Stale) && Fit(m, bake);
            if (!ok) {
                std::fprintf(stderr, "[weapons] %s: no usable model (%s %s): rough numbers; run scripts/bake-weapons.ps1\n", Weapons::Id(model), WeaponBakes::StatusName(bake.status), WeaponBakes::Path(model).c_str());
                Unfitted(m);
            }
        }
        return v;
    }();
    return all;
}

const ModelData& Of(WeaponModel model) {
    const auto&  all = Data();
    const size_t i   = static_cast<size_t>(model);
    return i < all.size() && all[i].def.weapon.model != WeaponModel::None ? all[i] : all[static_cast<size_t>(WeaponModel::Pistol)];
}

glm::vec3 ClosestOnTriangle(const glm::vec3& p, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
    const glm::vec3 ab = b - a, ac = c - a, ap = p - a;
    const float     d1 = glm::dot(ab, ap), d2 = glm::dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;
    const glm::vec3 bp = p - b;
    const float     d3 = glm::dot(ab, bp), d4 = glm::dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return b;
    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) return a + ab * (d1 / (d1 - d3));
    const glm::vec3 cp = p - c;
    const float     d5 = glm::dot(ab, cp), d6 = glm::dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return c;
    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) return a + ac * (d2 / (d2 - d6));
    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    const float den = 1.0f / (va + vb + vc);
    return a + ab * (vb * den) + ac * (vc * den);
}

// The field 12 cm across round `centre`: each triangle near it written into the cells within
// `band` of it, the nearest one kept, its sign by the side of that triangle the cell is on.
HandField MakeHandField(const WeaponBake& bake, const glm::vec3& centre) {
    HandField       f;
    const glm::vec3 half(0.06f);
    f.count            = glm::ivec3(glm::ceil(half * 2.0f / f.cell)) + 1;
    f.origin           = centre - half;
    const size_t cells = static_cast<size_t>(f.count.x) * static_cast<size_t>(f.count.y) * static_cast<size_t>(f.count.z);
    f.d.assign(cells, f.band);
    std::vector<float>           lean(cells, 0.0f);  // how clearly the cell is on its triangle's side (an edge two share)
    const glm::vec3              last = f.origin + glm::vec3(f.count - 1) * f.cell;
    const std::vector<glm::vec3> all  = bake.Corners({WeaponPiece::Body, WeaponPiece::Slide, WeaponPiece::Charger, WeaponPiece::Magazine, WeaponPiece::Trigger});
    for (size_t t = 0; t + 2 < all.size(); t += 3) {
        const glm::vec3 a = all[t], b = all[t + 1], c = all[t + 2];
        const glm::vec3 lo = glm::min(a, glm::min(b, c)) - f.band, hi = glm::max(a, glm::max(b, c)) + f.band;
        if (glm::any(glm::lessThan(hi, f.origin)) || glm::any(glm::greaterThan(lo, last))) continue;
        const glm::vec3 n = glm::cross(b - a, c - a);
        const float     l = glm::length(n);
        if (l < 1e-12f) continue;
        const glm::vec3  nn = n / l;
        const glm::ivec3 i0 = glm::max(glm::ivec3(glm::ceil((lo - f.origin) / f.cell)), glm::ivec3(0));
        const glm::ivec3 i1 = glm::min(glm::ivec3(glm::floor((hi - f.origin) / f.cell)), f.count - 1);
        for (int z = i0.z; z <= i1.z; ++z)
            for (int y = i0.y; y <= i1.y; ++y)
                for (int x = i0.x; x <= i1.x; ++x) {
                    const glm::vec3 p    = f.origin + glm::vec3(x, y, z) * f.cell;
                    const size_t    k    = (static_cast<size_t>(z) * static_cast<size_t>(f.count.y) + static_cast<size_t>(y)) * static_cast<size_t>(f.count.x) + static_cast<size_t>(x);
                    const float     best = std::abs(f.d[k]);
                    if (std::abs(glm::dot(p - a, nn)) > best + 1e-7f) continue;  // its plane is further than what the cell has
                    const glm::vec3 q    = ClosestOnTriangle(p, a, b, c);
                    const float     dist = glm::distance(p, q);
                    if (dist > f.band) continue;
                    const float side = glm::dot(p - q, nn);
                    if (dist < best - 1e-7f || (dist <= best + 1e-7f && std::abs(side) > lean[k])) {
                        f.d[k]  = side < 0.0f ? -dist : dist;
                        lean[k] = std::abs(side);
                    }
                }
    }
    // The cells further than `band` from every triangle: inside the model or out of it, as the
    // written cells next to them are (deep in a handguard it read as outside, and a point there
    // half way between such a cell and one in the band as on the surface).
    std::vector<size_t> next;
    for (size_t k = 0; k < cells; ++k)
        if (std::abs(f.d[k]) < f.band) next.push_back(k);
    std::vector<uint8_t> known(cells, 0);
    for (size_t k : next) known[k] = 1;
    const size_t nx = static_cast<size_t>(f.count.x), ny = static_cast<size_t>(f.count.y), nz = static_cast<size_t>(f.count.z);
    for (size_t i = 0; i < next.size(); ++i) {
        const size_t k = next[i], x = k % nx, y = (k / nx) % ny, z = k / (nx * ny);
        auto         spread = [&](size_t n) {
            if (known[n]) return;
            known[n] = 1;
            f.d[n]   = f.d[k] < 0.0f ? -f.band : f.band;
            next.push_back(n);
        };
        if (x > 0) spread(k - 1);
        if (x + 1 < nx) spread(k + 1);
        if (y > 0) spread(k - nx);
        if (y + 1 < ny) spread(k + nx);
        if (z > 0) spread(k - nx * ny);
        if (z + 1 < nz) spread(k + nx * ny);
    }
    return f;
}

}  // namespace

bool HandField::Covers(const glm::vec3& p) const {
    if (d.empty()) return false;
    const glm::vec3 g = (p - origin) / cell;
    return glm::all(glm::greaterThanEqual(g, glm::vec3(0.0f))) && glm::all(glm::lessThanEqual(g, glm::vec3(count - 1)));
}

float HandField::Distance(const glm::vec3& p) const {
    const glm::vec3  g = glm::clamp((p - origin) / cell, glm::vec3(0.0f), glm::vec3(count - 1) - 1e-3f);
    const glm::ivec3 i = glm::ivec3(g);
    const glm::vec3  t = g - glm::vec3(i);
    auto             at = [&](int x, int y, int z) {
        return d[(static_cast<size_t>(i.z + z) * static_cast<size_t>(count.y) + static_cast<size_t>(i.y + y)) * static_cast<size_t>(count.x) + static_cast<size_t>(i.x + x)];
    };
    const float x00 = glm::mix(at(0, 0, 0), at(1, 0, 0), t.x), x10 = glm::mix(at(0, 1, 0), at(1, 1, 0), t.x);
    const float x01 = glm::mix(at(0, 0, 1), at(1, 0, 1), t.x), x11 = glm::mix(at(0, 1, 1), at(1, 1, 1), t.x);
    return glm::mix(glm::mix(x00, x10, t.y), glm::mix(x01, x11, t.y), t.z);
}

namespace Weapons {
const WeaponLook&     Look(WeaponModel model) { return Of(model).look; }
const ReloadTimeline& Reload(WeaponModel model) { return Of(model).reload; }
const HandField&      Hand(WeaponModel model, bool support) {
    constexpr size_t                                kModels = static_cast<size_t>(WeaponModel::Count);
    static std::array<std::once_flag, kModels * 2> once;
    static std::array<HandField, kModels * 2>      fields;
    static const HandField                         none;
    const size_t                                    i = static_cast<size_t>(model);
    if (model == WeaponModel::None || i >= kModels) return none;
    const size_t k = i * 2 + (support ? 1 : 0);
    std::call_once(once[k], [&] {
        const ModelData& m = Of(model);
        if (!m.look.fitted || (support && !m.look.hasSupportBone)) return;
        fields[k] = MakeHandField(WeaponBakes::Get(model), support ? m.def.weapon.foregrip : m.def.grip);
    });
    return fields[k];
}
const char*           Name(WeaponModel model) {
    switch (model) {
        case WeaponModel::Pistol: return "Pistola";
        case WeaponModel::HeavyPistol: return "Pistola pesada";
        case WeaponModel::MachinePistol: return "Pistola automática";
        case WeaponModel::Smg: return "Submetralhadora";
        case WeaponModel::Rifle: return "Fuzil";
        case WeaponModel::Shotgun: return "Escopeta";
        case WeaponModel::Marksman: return "Fuzil de precisão";
        case WeaponModel::GrenadeLauncher: return "Lança-granadas";
        case WeaponModel::PropGun: return "Lança-objetos";
        default: return "Nenhuma";
    }
}
const char* Id(WeaponModel model) {
    switch (model) {
        case WeaponModel::Pistol: return "pistol";
        case WeaponModel::HeavyPistol: return "heavy_pistol";
        case WeaponModel::MachinePistol: return "machine_pistol";
        case WeaponModel::Smg: return "smg";
        case WeaponModel::Rifle: return "rifle";
        case WeaponModel::Shotgun: return "shotgun";
        case WeaponModel::Marksman: return "marksman";
        case WeaponModel::GrenadeLauncher: return "grenade_launcher";
        case WeaponModel::PropGun: return "prop_gun";
        default: return "none";
    }
}
const char* Source(WeaponModel model) { return SpecOf(model).source; }
WeaponModel FromId(const std::string& id) {
    for (WeaponModel m : All()) {
        if (id == Id(m)) return m;
    }
    return WeaponModel::None;
}
std::vector<WeaponModel> All() {
    return {WeaponModel::Pistol, WeaponModel::HeavyPistol, WeaponModel::MachinePistol, WeaponModel::Smg, WeaponModel::Rifle, WeaponModel::Shotgun, WeaponModel::Marksman, WeaponModel::GrenadeLauncher, WeaponModel::PropGun};
}

namespace {
// The recipe without its hash, numbers printed the same way on every machine.
std::string RecipeBody(WeaponModel model) {
    const Spec s = SpecOf(model);
    char       num[32];
    auto       f = [&](float v) {
        std::snprintf(num, sizeof num, "%.4g", static_cast<double>(v));
        return std::string(num);
    };
    std::string out = std::string("\"id\": \"") + Id(model) + "\", \"bake\": 2, \"source\": \"" + s.source + "\", \"pieces\": {";
    for (size_t i = 0; i < s.pieces.size(); ++i) out += (i ? ", \"" : "\"") + std::string(s.pieces[i].first) + "\": \"" + s.pieces[i].second + "\"";
    out += "}, \"metal\": [" + f(s.metal.x) + ", " + f(s.metal.y) + ", " + f(s.metal.z) + "], \"furniture\": [" + f(s.furniture.x) + ", " + f(s.furniture.y) + ", " + f(s.furniture.z) + "]";
    return out;
}
}  // namespace

uint32_t RecipeHash(WeaponModel model) {
    uint32_t h = 2166136261u;  // FNV-1a
    for (unsigned char c : RecipeBody(model)) h = (h ^ c) * 16777619u;
    return h;
}

std::string Recipe(WeaponModel model) { return "{" + RecipeBody(model) + ", \"hash\": " + std::to_string(RecipeHash(model)) + "}\n"; }
}  // namespace Weapons

namespace PropLibrary {
PropDef Weapon(WeaponModel model) { return Of(model).def; }
const std::vector<WeaponPart>& Parts(WeaponModel model) { return Of(model).parts; }
const std::vector<WeaponPart>& Parts(WeaponKind kind) {
    static const std::vector<WeaponPart> none;
    return kind == WeaponKind::Rifle ? Parts(WeaponModel::Rifle) : kind == WeaponKind::Pistol ? Parts(WeaponModel::Pistol) : none;
}
}  // namespace PropLibrary

}  // namespace loco
