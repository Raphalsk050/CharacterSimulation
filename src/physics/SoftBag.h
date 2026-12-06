#pragma once
/**
 * SoftBag - a bag full of things that gives: its body squashes and swings, and its strap lies on
 * what is under it.
 *
 * The body is a lattice of points over its box (the prop's frame) held to its shape softly
 * (shape matching: each step every point is pulled a share of the way to where the best rigid
 * fit of the lattice puts it, so a bag dragged, dropped or pressed on goes out of shape and comes
 * back slowly). Drawn, every point of its mesh is carried by the lattice cell it is in.
 *
 * Worn, it is held to its place on the back (world/BagWear.h): it rides a share of the wearer's
 * move, lags the rest, and a spring draws each point back to where that place puts it; it is kept
 * out of the body's capsules, with friction. Its strap is not simulated then: the wearer gives
 * its line (fixed on the body, taut to the bag). Lying, the body is the physics body's (laid rigid
 * where that is) and the strap is a rope (se::Rope) laid from that line, falling onto the bag
 * and the floor.
 */

#include <vector>

#include "core/Math.h"
#include "engine/physics/Rope.h"

namespace loco {

struct SoftBagDesc {
    glm::vec3 half{0.3f, 0.2f, 0.15f};  // the body's box, the prop's frame
    int       nx = 4, ny = 3, nz = 3;     // lattice points along each side
    float     shape    = 0.12f;           // of the way to its shape each pass (0: no shape, 1: rigid)
    float     radius   = 0.02f;           // its points are kept this far out of the capsules
    glm::vec3 sewn[2]  = {{0.22f, 0.17f, 0.10f}, {-0.22f, 0.17f, 0.10f}};  // the strap's ends on it (its frame)
    float     strapLength = 1.3f;         // end to end
};

// What it is held by this step (the world).
struct SoftBagHold {
    std::vector<se::RopeCapsule> body;            // kept out of
    float                        floorY   = -1e9f;
    glm::mat4                    moved{1.0f};     // the wearer's frame, from where it was to where it is
    // It rides the wearer's frame and feels (1 - follow) of the frame's speeding up and slowing
    // down (0: all of it, as a loose bag; 1: none, stuck to the back); a spring of `spring` Hz draws
    // it back to its place, its swing damped at `damping` of critical.
    float follow   = 0.5f;
    float spring   = 1.6f;
    float damping  = 0.35f;
    bool  friction = true;
    bool  still    = false;  // held right at its place (no swing)
};

class SoftBag {
   public:
    void Setup(const SoftBagDesc& desc);
    const SoftBagDesc& Desc() const { return d_; }
    // Where the strap is sewn on and how long it is (as worn).
    void SetStrap(const glm::vec3 sewn[2], float length);

    // Laid rigid at `pose` (the prop's frame in the world), still; the strap laid along `strapPath`
    // (world; empty: over the top of the bag).
    void Lay(const Xform& pose, const std::vector<glm::vec3>& strapPath = {});
    // Worn: one step of the body towards `goal`. `ease` (0..1): the share of the way each point is
    // put straight to it (the bag going onto the back: led there, then let go).
    void Follow(float dt, const SoftBagHold& hold, const Xform& goal, float ease);
    // Worn: the strap's line this step (world), as the wearer has it.
    // `twist`: degrees it is turned about its run at each point (empty: none).
    void SetWornStrap(const std::vector<glm::vec3>& line, const std::vector<float>& twist = {}) {
        worn_      = line;
        wornTwist_ = twist;
    }
    const std::vector<float>& StrapTwist() const { return wornTwist_; }
    // Lying: the body laid rigid where the physics body is; the strap falls onto it and the floor
    // (laid first from the line it had worn, when it was just taken off).
    void Lie(float dt, const Xform& pose, float floorY);

    // The best rigid fit of the lattice now (what the physics body follows while worn).
    Xform Pose() const;
    // Where a point of its rest shape (its frame) is now (the world).
    glm::vec3 Deformed(const glm::vec3& local) const;
    // The turn of the best fit (normals are turned by it).
    glm::quat Turn() const { return rot_; }
    glm::vec3 SewnPoint(int i) const { return Deformed(d_.sewn[i]); }

    const std::vector<glm::vec3>& Points() const { return x_; }
    const se::Rope&               Strap() const { return strap_; }
    // The strap as it is drawn: the worn line while worn, else the rope.
    const std::vector<glm::vec3>& StrapLine() const { return worn_.empty() ? strap_.Points() : worn_; }
    bool                          Worn() const { return !worn_.empty(); }
    bool                          Ready() const { return !x_.empty(); }
    // Last step: how far a point was left in a capsule (m), how far the lattice was out of its
    // shape at the most (m), states laid back.
    float Deepest() const { return deepest_; }
    float OutOfShape() const { return outOfShape_; }
    int   Resets() const { return resets_; }

   private:
    int  Index(int x, int y, int z) const { return x + d_.nx * (y + d_.ny * z); }
    void Fit();  // com_, rot_ from the points
    void Collide(glm::vec3& p, const glm::vec3& was, const std::vector<se::RopeCapsule>& body, float floorY, bool friction);
    void PushOut(glm::vec3& p, const std::vector<se::RopeCapsule>& body, float floorY);
    void StepStrap(float dt, const std::vector<se::RopeCapsule>& body, float floorY);

    SoftBagDesc            d_;
    glm::mat4              lastMoved_{1.0f};  // the wearer's frame's move the step before
    bool                   haveMoved_ = false;
    std::vector<glm::vec3> rest_;  // its frame, from the centre of the lattice
    std::vector<glm::vec3> x_, prev_;
    std::vector<glm::vec3> worn_;  // the strap's line while worn
    std::vector<float>     wornTwist_;
    glm::vec3              com_{0.0f};
    glm::quat              rot_{1.0f, 0.0f, 0.0f, 0.0f};
    se::Rope               strap_;
    float                  deepest_ = 0.0f, outOfShape_ = 0.0f;
    int                    resets_  = 0;
};

}  // namespace loco
