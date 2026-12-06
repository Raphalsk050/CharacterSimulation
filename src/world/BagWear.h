#pragma once
/**
 * BagWear - how a bag is worn, set by hand: where it sits on the back and where its strap runs
 * over the body. Edited live in the Bag fit editor (F8) and kept in
 * assets/props/<model>.wear.json; with no file, the wearer lays one out from the model's own
 * strap (Character::DefaultWear).
 *
 * Every place is in the character's bind pose (m; x to its left, y up, z forward) and carried by
 * a bone of the trunk: posed, a point goes where that bone takes the bind pose round it. The
 * strap is fixed where it lies on the body and runs straight (pulled taut by the bag) from the
 * bag to the first of those points and from the last back to the bag.
 */

#include <string>
#include <vector>

#include "core/Math.h"

namespace loco {

// The bones a worn thing can ride, by what they are (any skeleton has them).
enum class WearBone { Hips, Spine, Chest, Neck, ClavicleL, ClavicleR, UpperArmL, UpperArmR, Count };
const char* WearBoneName(WearBone b);
WearBone    WearBoneFrom(const std::string& name, WearBone fallback);

struct WearPoint {
    WearBone  bone = WearBone::Chest;
    glm::vec3 pos{0.0f};
    float     twist = 0.0f;  // degrees the strap is turned about its own run here
};

struct BagWear {
    WearBone               bone = WearBone::Chest;  // carries the bag
    glm::vec3              pos{0.0f};               // the bag's middle (its frame's origin)
    glm::vec3              turn{0.0f};              // degrees about x, then y, then z (BagWear::Turn)
    glm::vec3              ends[2]{};               // where the strap is sewn on (the bag's frame)
    std::vector<WearPoint> strap;                   // where it lies on the body, from end 0 to end 1
    float                  endTwist[2]{};           // the strap turned about its run at each end (degrees)
    float                  width = 0.04f, thickness = 0.004f;
    // The bag's swing: how much it is stuck to the back (1: it feels none of the body's speeding up
    // and slowing down; 0: all of it), how fast it swings back (Hz) and how soon the swing dies
    // (of critical damping); kept off the back.
    float follow = 0.5f, spring = 1.6f, damping = 0.35f;
    bool  collide = true;

    glm::quat Turn() const;
    void      SetTurn(const glm::quat& q);
};

namespace BagWears {
std::string Path(const std::string& model);
bool        Read(const std::string& path, BagWear& out, std::string* error);
bool        Write(const std::string& path, const BagWear& wear, std::string* error);

// The one in use, edited live: `has` stays false until it is read from its file or laid out by a
// wearer. `version` goes up with every change made to it.
struct Entry {
    BagWear     wear;
    bool        has = false, fromFile = false;
    std::string error;
    int         version = 0;
    bool        still   = false;  // the editor's "no swing": held right at its place
};
Entry& Get(const std::string& model);  // its file read on the first call
void   Reload(const std::string& model);
}  // namespace BagWears

}  // namespace loco
