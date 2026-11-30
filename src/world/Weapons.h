#pragma once
/**
 * Weapons - The weapon roster: what each one is made of (for the renderer and the tests), its
 * numbers, and how its reload goes.
 *
 * Frame of every weapon: origin at the centre of its body, +Z out of the muzzle, +Y up, +X its left.
 * The models of one WeaponKind share the grip and the trigger exactly (the hand was fitted to
 * them); everything else is free.
 */

#include <string>
#include <vector>

#include "world/Props.h"

namespace loco {

// What a shape is drawn in.
enum class WeaponMat : uint8_t { Steel, Polymer, Wood, Bright, Tan, Glass, Brass, Rubber, Bore, ShellRed, Count };

// Which part of the weapon a shape moves with.
enum class WeaponPiece : uint8_t {
    Body,      // the frame, the receiver, the barrel: fixed
    Slide,     // pistol slide, rifle bolt: back with each shot, held back when empty, racked in a reload
    Charger,   // a long gun's charging handle: pulled in the reload
    Magazine,  // out in a reload
    Trigger,   // back with the finger
    Count
};

struct WeaponShape {
    enum Kind : uint8_t { Block, Tube } kind = Block;
    // Block: a side outline in (z, y), extruded across x by 2 * halfWidth about x, its edges
    // bevelled by `chamfer`.
    std::vector<glm::vec2> outline;
    float                  x = 0.0f, halfWidth = 0.01f;
    // Tube: along z from z0 to z1 about the line (x, y) = axis, radius r0 at z0 and r1 at z1.
    glm::vec2   axis{0.0f};
    float       z0 = 0.0f, z1 = 0.0f, r0 = 0.0f, r1 = 0.0f;
    int         segments = 16;
    float       chamfer  = 0.0f;
    WeaponMat   mat      = WeaponMat::Steel;
    WeaponPiece piece    = WeaponPiece::Body;
    // Taken out of the shapes of its piece that come before it (a port, a slot, a bore, a groove);
    // its material is what the walls of the hole show. Only the baked mesh has the holes: the mesh
    // built in code leaves cuts out.
    bool cut = false;
};

struct WeaponLook {
    std::vector<WeaponShape> shapes;
    float     slideTravel   = 0.03f;  // m the slide or bolt goes back
    float     chargerTravel = 0.0f;   // m the charging handle comes back
    bool      lockBack      = true;   // the slide (bolt) stays back on the last round
    bool      dropFree      = true;   // the empty magazine falls out by itself (a pistol); else the hand pulls it
    glm::vec3 ejectPort{0.0f};        // where the empty cases come out (on the right, -x)
    glm::vec3 magHalf{0.01f};         // a box round the magazine, for the one that falls
    glm::vec3 magCentre{0.0f};        // ... and its middle, in the weapon's frame
    float     magTilt = 0.0f;         // ... turned about +x like a WeaponPart
    bool      shell = false;          // the cases are shotgun shells
    // The butt plate's back face (long guns): where it is along z, how high it goes and its half
    // width. It is what is put against the shoulder.
    float plateZ = 0.0f, plateY0 = 0.0f, plateY1 = 0.0f, plateHalfX = 0.0f;
};

// When things happen in a reload clip (seconds of the clip, at its own pace). Measured off the
// clips with `loco_tests probe handtrack <slot>` and checked by the weapon_reload scenarios.
struct ReloadTimeline {
    std::string slot;
    float magOut  = 0.3f;   // the magazine leaves the well (falls, or comes out in the hand)
    float magDrop = 0.3f;   // the hand lets the old one go (= magOut when it falls free)
    float magGrab = 0.7f;   // the hand has the new one (at the belt)
    float magIn   = 1.1f;   // it is seated: the rounds are in
    float rackFrom = 1.3f, rackTo = 1.5f;  // the slide or the charging handle is worked
};

namespace Weapons {
const WeaponLook&     Look(WeaponModel model);
const ReloadTimeline& Reload(WeaponModel model);
const char*           Name(WeaponModel model);  // for the menu and the HUD
const char*           Id(WeaponModel model);    // short ascii name (logs, tests)
WeaponModel           FromId(const std::string& id);
std::vector<WeaponModel> All();
// The shapes as JSON for tools/blender/bake_weapons.py, and a hash of them: a baked mesh made
// from other shapes than these is stale.
std::string Recipe(WeaponModel model);
uint32_t    RecipeHash(WeaponModel model);
}  // namespace Weapons

}  // namespace loco
