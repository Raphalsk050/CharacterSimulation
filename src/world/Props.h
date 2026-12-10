#pragma once
/**
 * Props - Things in the level the character can pick up, carry, throw, shoot or shoot with.
 */

#include <memory>
#include <string>
#include <vector>

#include "physics/PhysicsWorld.h"
#include "physics/SoftBag.h"

namespace loco {

enum class CarryKind {
    None,     // too big or fixed: can only be pushed or shot
    OneHand,  // ball, can, bottle, brick
    TwoHand,  // crate: carried in front of the chest with both hands
    Weapon    // pistol, rifle
};

// How a weapon is held (the hold clips, the holster): one hand and a two-hand grip, or a long gun
// at the shoulder.
enum class WeaponKind { None, Pistol, Rifle };

// Which weapon it is (its model, its numbers). Each is held as one WeaponKind; all of a kind share
// the grip and the trigger, so the hand fits every one of them alike.
enum class WeaponModel { None, Pistol, HeavyPistol, MachinePistol, Smg, Rifle, Shotgun, Marksman, GrenadeLauncher, PropGun, Count };

struct WeaponDef {
    WeaponKind  kind         = WeaponKind::None;
    WeaponModel model        = WeaponModel::None;
    bool        automatic    = false;
    float       fireInterval = 0.2f;    // seconds between shots
    float       damage       = 20.0f;   // per pellet
    float       impulse      = 14.0f;   // N*s delivered to what the bullet hits (per pellet)
    float       range        = 120.0f;
    float       spreadDeg    = 0.35f;
    float       recoilKick   = 0.035f;  // radians of muzzle climb per shot
    float       recoilBack   = 0.02f;   // metres the weapon is pushed back per shot
    int         magazine     = 15;
    int         pellets      = 1;       // a shotgun's load: each pellet its own line
    float       pelletSpreadDeg = 0.0f; // how wide the pellets scatter about the aim
    int         reserve      = 60;      // spare rounds that come with the weapon
    float       reloadRate   = 1.0f;    // how fast its reload plays (1 = the clip's own pace)
    // A launcher: over 0, each round is a grenade thrown at this speed (m/s) that flies in an arc and
    // bursts where it lands, hurting and throwing what is within blastRadius (damage and impulse:
    // at the middle of it, falling to nothing at the edge). Not armed for its first armDistance
    // metres: nearer than that it bounces off and bursts when the fuse runs out.
    float       launchSpeed  = 0.0f;
    float       blastRadius  = 0.0f;
    float       fuse         = 2.5f;    // s
    float       armDistance  = 3.5f;    // m
    // The test gun: each round is a loose prop (PropLibrary::GunLoads, the one Simulation::PropGunLoad
    // picks), thrown at launchSpeed along the same arc a grenade takes, that stays in the level.
    bool        firesProps   = false;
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
    float     round   = 0.0f;  // m: its edges rounded off by this (a handle's section is rounded)
};

// Distance from a point (in the weapon's frame) to one part: negative inside.
inline float PartDistance(const WeaponPart& part, const glm::vec3& p) {
    const glm::vec3 q   = glm::conjugate(glm::angleAxis(glm::radians(part.tiltDeg), glm::vec3(1, 0, 0))) * (p - part.centre);
    const glm::vec3 d   = glm::abs(q) - part.half + glm::vec3(part.round);
    const float     out = glm::length(glm::max(d, glm::vec3(0.0f)));
    return (out > 0.0f ? out : std::max(d.x, std::max(d.y, d.z))) - part.round;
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
    // Things to do with it beyond carrying it (all 0: nothing).
    int         sips  = 0;    // a drink: this many sips in it (the interact key, with it in the hand)
    int         value = 0;    // loot: what it is worth; taken with a bag on, it goes into the bag
    int         bag   = 0;    // a bag: worn on the back, not held; holds this many pieces of loot
    bool        soft  = false;  // a bag that gives (physics/SoftBag.h): its body sags and swings, its strap hangs
    // Drawn from a baked model (assets/props/<model>.wmesh, world/WeaponBake.h) instead of its shape.
    std::string model;
};

// The moving parts of a weapon as they are now: written by whoever holds it, read by the renderer.
struct WeaponAnim {
    float slide   = 0.0f;  // slide or bolt: 0 home .. 1 all the way back (each shot; held back on an empty magazine)
    float charger = 0.0f;  // a long gun's charging handle, pulled in the reload
    float trigger = 0.0f;  // 0 forward .. 1 pulled
    bool  magInWeapon = true;   // the magazine sits in the well
    bool  magInHand   = false;  // the support hand has a magazine (old or new): it is drawn at magWorld
    Xform magWorld;             // where the weapon's frame would be for the magazine to sit as it does in the hand
};

struct Prop {
    PropDef   def;
    int       body   = -1;
    int       heldBy = -1;  // character id, -1 when free
    Xform     spawn;        // for level reset
    float     noCollideTimer = 0.0f;  // after a throw: ignore the thrower briefly
    int       ignoreBody     = -1;    // the thrower's capsule while the timer runs
    std::vector<int> ignoreMore;      // and the thrower's own hit volumes (an arm or the head is in the way of a throw)
    // A bag taken off falls against its wearer's legs: until it is clear of that character's
    // capsule and hit volumes it is on Layer::Debris (the level only), out of the way of the
    // body's sweeps and foot probes, which stood the wearer on it.
    int       asideOf = -1;           // that character's id
    Xform     attachFrom;             // where it was when a hand closed on it
    float     attachT        = 1.0f;  // seconds since then (it eases into the hand, never pops)
    Xform     attachRel;              // ... and where that was, seen from where it is going (worked out as the easing starts)
    int       ammo    = 0;            // rounds in the weapon
    int       reserve = 0;            // spare rounds carried with it
    int       sips    = 0;            // a drink: sips left
    int       inTrunk = -1;           // the car whose boot it lies in (out of the world, as inBag), -1 none
    int       stowed  = 0, stowedValue = 0;  // a bag: pieces of loot in it and what they are worth together
    bool      inBag   = false;        // loot that went into a bag: out of the world
    WeaponAnim anim;
    std::shared_ptr<SoftBag> soft;    // a soft bag's body and strap (PropDef::soft)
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
PropDef Mug();        // a mug of coffee: three sips
PropDef LootBag();    // a duffel bag worn on the back: eight pieces of loot
// The same bag drawn from another baked model of the bag pack (assets/props/recipes.json), with
// that model's box and colour; an unknown model gives the heavy black duffel.
PropDef LootBag(const std::string& model);
const std::vector<std::string>& BagModels();  // every bag model, the heavy black duffel first
PropDef GoldBar();    // loot
PropDef CashStack();
PropDef Watch();
PropDef Pistol();  // Weapon(WeaponModel::Pistol)
PropDef Rifle();   // Weapon(WeaponModel::Rifle)
PropDef Weapon(WeaponModel model);  // (world/Weapons.cpp)
// What the test gun fires, in the order its load key steps through them; label as the HUD shows it.
struct GunLoad {
    const char* label;
    PropDef     def;
};
const std::vector<GunLoad>& GunLoads();
// The solid parts the fingers rest on: the first is the grip the hand closes on; of a long gun the
// third is the handguard the support hand holds.
const std::vector<WeaponPart>& Parts(WeaponModel model);
const std::vector<WeaponPart>& Parts(WeaponKind kind);  // of the first model of that kind
}  // namespace PropLibrary

}  // namespace loco
