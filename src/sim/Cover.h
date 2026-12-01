#pragma once
/**
 * Cover - The places in a level where someone under fire can put something between themselves
 * and whoever shoots: behind a wall, a crate, a parked car.
 *
 * A place is a spot on the ground against an obstacle, and a way of using it:
 *   - low cover (under a metre and a half): crouched behind it one is hidden, standing up one
 *     shoots over it (the character's own rise from behind cover does the standing);
 *   - high cover: standing behind it one is hidden; one steps out past its end to shoot, so only
 *     the spots by its ends are places.
 * The places are found once, from the level's boxes and its parked cars. Whether a place is any
 * good depends on where the danger is: that is asked with rays, each time (Hides, SeesFrom).
 */

#include <vector>

#include "world/Level.h"

namespace loco {

class NavGrid;
class PhysicsWorld;

struct CoverPoint {
    glm::vec3 pos{0.0f};    // where to stand, on the ground
    glm::vec3 wall{0.0f};   // unit, level: from the spot towards what it leans on
    glm::vec3 side{0.0f};   // high cover: the way to step out to see past its end (unit, level)
    float     height = 0.0f;  // of the obstacle over the ground, m
    bool      low    = true;  // crouch behind and shoot over; false: stand behind and step out
};

class CoverMap {
   public:
    static constexpr float kLeast     = 1.0f;   // m: lower than this hides nobody who is not lying down
    static constexpr float kLowBelow  = 1.5f;   // m: under this it is shot over, from this up it is stepped out from
    static constexpr float kStepOut   = 0.85f;  // m to the side, past a high cover's end, to shoot
    static constexpr float kCrouchEye = 0.95f, kStandEye = 1.55f;  // m over the ground

    void Build(const Level& level, const NavGrid& nav, float ground = 0.0f);
    const std::vector<CoverPoint>& Points() const { return points_; }

    // Whether someone using the place as it is meant (crouched behind low cover, standing behind
    // high) is hidden from an eye at `eye`: head and trunk both.
    static bool Hides(const CoverPoint& c, const glm::vec3& eye, const PhysicsWorld& world);
    // Where the one in that place shoots from: the eye, risen over low cover or stepped out from high.
    static glm::vec3 FiringEye(const CoverPoint& c);
    // Where they stand to shoot (on the ground): the place itself, or a step out from it.
    static glm::vec3 FiringSpot(const CoverPoint& c);
    // Whether from where they shoot they see `target` (nothing solid in the line).
    static bool SeesFrom(const CoverPoint& c, const glm::vec3& target, const PhysicsWorld& world);
    // A clear line between two points, as far as the scenery goes.
    static bool Clear(const glm::vec3& from, const glm::vec3& to, const PhysicsWorld& world);

   private:
    std::vector<CoverPoint> points_;
};

}  // namespace loco
