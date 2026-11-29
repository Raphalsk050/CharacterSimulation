#pragma once
/**
 * Props - Things in the level the character can pick up, carry, throw, shoot or shoot with.
 */

#include <string>
#include <vector>

#include "physics/PhysicsWorld.h"

namespace loco {

enum class CarryKind {
    None,     // too big or fixed: can only be pushed or shot
    OneHand,  // ball, can, bottle, brick
    TwoHand,  // crate: carried in front of the chest with both hands
    Weapon    // pistol, rifle
};

enum class WeaponKind { None, Pistol, Rifle };

struct WeaponDef {
    WeaponKind kind         = WeaponKind::None;
    bool       automatic    = false;
    float      fireInterval = 0.2f;    // seconds between shots
    float      damage       = 20.0f;
    float      impulse      = 14.0f;   // N*s delivered to what the bullet hits
    float      range        = 120.0f;
    float      spreadDeg    = 0.35f;
    float      recoilKick   = 0.035f;  // radians of muzzle climb per shot
    float      recoilBack   = 0.02f;   // metres the weapon is pushed back per shot
    int        magazine     = 15;
    // Body-local points (origin = centre of the prop). +Z is the muzzle direction, +Y is up.
    glm::vec3 muzzle{0.0f, 0.05f, 0.10f};
    glm::vec3 foregrip{0.0f, 0.0f, 0.0f};  // support-hand position (rifles)
    glm::vec3 trigger{0.0f, 0.0f, 0.0f};   // the face of the trigger the finger presses
    float     sight = 0.072f;              // how high above the origin the sight line runs
    glm::vec3 butt{0.0f, 0.0f, 0.0f};      // the middle of the butt plate (rifles): it goes into the shoulder
};

// A solid part of a weapon: a box in the body's frame, turned about +X (degrees, + leans its top
// towards the muzzle). The drawn mesh and the tests are made of these.
struct WeaponPart {
    glm::vec3 centre, half;
    float     tiltDeg = 0.0f;
};

// Distance from a point (in the weapon's frame) to one part: negative inside.
inline float PartDistance(const WeaponPart& part, const glm::vec3& p) {
    const glm::vec3 q   = glm::conjugate(glm::angleAxis(glm::radians(part.tiltDeg), glm::vec3(1, 0, 0))) * (p - part.centre);
    const glm::vec3 d   = glm::abs(q) - part.half;
    const float     out = glm::length(glm::max(d, glm::vec3(0.0f)));
    return out > 0.0f ? out : std::max(d.x, std::max(d.y, d.z));
}

struct PropDef {
    std::string name;
    ShapeDesc   shape;
    float       mass  = 1.0f;
    CarryKind   carry = CarryKind::None;
    WeaponDef   weapon;
    glm::vec3   grip{0.0f};  // body-local point the (main) hand holds
    glm::vec3   color{0.7f};
    float       metallic = 0.0f, roughness = 0.6f;
    float       friction = 0.8f, restitution = 0.15f;
    float       harm = 1.0f;  // how much of its blow injures (a padded thing: 0)
};

struct Prop {
    PropDef   def;
    int       body   = -1;
    int       heldBy = -1;  // character id, -1 when free
    Xform     spawn;        // for level reset
    float     noCollideTimer = 0.0f;  // after a throw: ignore the thrower briefly
    int       ignoreBody     = -1;    // the thrower's capsule while the timer runs
    std::vector<int> ignoreMore;      // and the thrower's own hit volumes (an arm or the head is in the way of a throw)
    Xform     attachFrom;             // where it was when a hand closed on it
    float     attachT        = 1.0f;  // seconds since then (it eases into the hand, never pops)
    int       ammo = 0;
};

// What a free prop collides with.
constexpr int kPropCollisionMask = Layer::Static | Layer::Prop | Layer::Character | Layer::Ragdoll | Layer::Vehicle;

namespace PropLibrary {
PropDef Ball();
PropDef Can();
PropDef Bottle();
PropDef Brick();
PropDef SmallBox();
PropDef Crate();
PropDef BigCrate();
PropDef Barrel();
PropDef Cone();
PropDef Pistol();
PropDef Rifle();
const std::vector<WeaponPart>& Parts(WeaponKind kind);  // the first is the grip the hand closes on
}  // namespace PropLibrary

}  // namespace loco
