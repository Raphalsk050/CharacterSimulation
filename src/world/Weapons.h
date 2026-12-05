#pragma once
/**
 * Weapons - The weapon roster: which model each one is drawn from, its numbers, and how its reload
 * goes.
 *
 * Frame of every weapon: origin where its model has it, +Z out of the muzzle, +Y up, +X its left.
 * Each is drawn from a rigged model (world/WeaponBake.h), and the places the game uses are read off
 * that model: the grip the hand closes on (its bone grip_r), the support hand's place (grip_l), the
 * muzzle, the trigger's face, the sights, the butt plate, the magazine.
 */

#include <string>
#include <vector>

#include "world/Props.h"

namespace loco {

// What the cases and shells that fly out are drawn in.
enum class WeaponMat : uint8_t { Steel, Polymer, Wood, Bright, Tan, Glass, Brass, Rubber, Bore, ShellRed, Count };

// Which part of the weapon a triangle moves with.
enum class WeaponPiece : uint8_t {
    Body,      // the frame, the receiver, the barrel: fixed
    Slide,     // pistol slide, rifle bolt: back with each shot, held back when empty, racked in a reload
    Charger,   // a long gun's charging handle: pulled in the reload
    Magazine,  // out in a reload
    Trigger,   // back with the finger
    Count
};

struct WeaponLook {
    bool      fitted        = false;  // read off its model (false: the model was not there, rough numbers)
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
    // The model's own grip bones: the main hand's (grip_r, on the back of the grip where the palm
    // lies) and the support hand's (grip_l, under the handguard; none on a one-hand weapon).
    glm::vec3 gripBone{0.0f}, gripBoneFingers{0.0f, 0.0f, 1.0f}, gripBoneUp{0.0f, 1.0f, 0.0f};
    bool      hasSupportBone = false;
    glm::vec3 supportBone{0.0f};
};

// The model's own surface where a hand closes on it, as distances (m, negative inside) sampled on a
// grid in the weapon's frame: round the grip for the main hand, round grip_l for the support hand.
// What the fingers are wrapped onto. Made from the drawn triangles the first time it is asked for;
// empty when the model is not there (the parts stand in).
struct HandField {
    glm::vec3          origin{0.0f};  // corner of the grid
    float              cell = 0.003f;
    glm::ivec3         count{0};
    float              band = 0.015f;  // further than this from the surface it reads `band`
    std::vector<float> d;

    bool  Covers(const glm::vec3& p) const;
    float Distance(const glm::vec3& p) const;  // where it covers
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
const HandField&      Hand(WeaponModel model, bool support);  // the main hand's (false) or the support hand's
const char*           Name(WeaponModel model);    // for the menu and the HUD
const char*           Id(WeaponModel model);      // short ascii name (logs, tests)
const char*           Source(WeaponModel model);  // its model file, under the weapon models folder
WeaponModel           FromId(const std::string& id);
std::vector<WeaponModel> All();
// What tools/blender/bake_weapons.py is to make of the model (its file, the bones that move
// pieces, the colours its maps are tinted), as JSON, and a hash of it: a bake made for another
// recipe is stale.
std::string Recipe(WeaponModel model);
uint32_t    RecipeHash(WeaponModel model);
}  // namespace Weapons

}  // namespace loco
