#pragma once
/**
 * Nav - Where someone on foot can go, and the way from one place to another.
 *
 * The level's floor as a grid of cells, each open or shut: shut where something a person does
 * not step over stands (a wall, a crate, a parked car), grown by the person's own half width,
 * so that the middle of a body may be anywhere in an open cell. A way is found over the open
 * cells (A*, eight ways out of a cell) and then pulled straight wherever the straight line is
 * open: what comes out is a few corners to walk to, not a staircase of cells.
 *
 * It is made for ground that is level (every place here is). Nothing in it draws; the tests ask
 * it for ways and check that nobody is ever in a shut cell.
 */

#include <cstdint>
#include <vector>

#include "world/Level.h"

namespace loco {

// What makes some floor dearer to cross than its length says. A way found with it goes round what
// costs, as far as going round is worth it; it is never shut by it.
struct PathCost {
    // The line of fire: every step taken within `radius` of the segment from `a` to `b` (on the
    // floor) costs up to `weight` times its length more, the nearer the line the more. (Someone
    // going at a gunman by the way the gunman looks along goes round by the side instead.)
    glm::vec2 a{0.0f}, b{0.0f};
    float     radius = 0.0f, weight = 0.0f;
    // Places that went wrong for someone before: x, z, radius, weight; the same, about a point.
    std::vector<glm::vec4> spots;
    // How much more than its length a step there costs (0: nothing more).
    float At(const glm::vec2& p) const;
    bool  Any() const { return (radius > 0.0f && weight > 0.0f) || !spots.empty(); }
};

class NavGrid {
   public:
    struct Options {
        float cell        = 0.5f;   // m a side
        float agentRadius = 0.36f;  // m: half a person's width, with a little to spare
        float stepHeight  = 0.38f;  // m: what is stepped over without a thought
        float headroom    = 1.9f;   // m: what hangs higher than this is walked under
        float margin      = 1.0f;   // m of grid beyond the level's own bounds
    };
    // From the level's boxes and its parked cars. `ground`: the height people walk at.
    void Build(const Level& level, float ground = 0.0f) { Build(level, ground, Options{}); }
    void Build(const Level& level, float ground, const Options& options);

    bool  Empty() const { return open_.empty(); }
    float Cell() const { return cell_; }
    int   Width() const { return nx_; }
    int   Depth() const { return nz_; }
    float Ground() const { return ground_; }
    // The corners of the grid on the floor (x, z).
    glm::vec2 Lo() const { return lo_; }
    glm::vec2 Hi() const { return lo_ + glm::vec2(static_cast<float>(nx_), static_cast<float>(nz_)) * cell_; }
    // Whether the middle of a body may be here.
    bool Walkable(const glm::vec3& p) const;
    // The open cell nearest to p (p itself where it is open), no further than `reach`; false: none.
    bool Nearest(const glm::vec3& p, glm::vec3& out, float reach = 4.0f) const;
    // Whether the straight line between two places lies over open cells all the way.
    bool LineClear(const glm::vec3& a, const glm::vec3& b) const;
    // The way from one place to another: the corners to walk to, the last of them the goal (or the
    // open cell nearest to it). False: there is none. `expanded`, where asked: cells looked at.
    bool FindPath(const glm::vec3& from, const glm::vec3& to, std::vector<glm::vec3>& out, int* expanded = nullptr) const { return FindPath(from, to, out, expanded, nullptr); }
    // ... with some floor dearer than its length (`cost`; none: as above). The way is pulled straight
    // only where the straight line costs no more than the way it replaces.
    bool FindPath(const glm::vec3& from, const glm::vec3& to, std::vector<glm::vec3>& out, int* expanded, const PathCost* cost) const;
    // What a straight line costs to walk, its length and what PathCost adds to it.
    float CostAlong(const glm::vec3& a, const glm::vec3& b, const PathCost* cost) const;
    // The length of a way, m.
    static float Length(const std::vector<glm::vec3>& path, const glm::vec3& from);
    // The share of the grid that is open (the tests: a level is neither all wall nor all floor).
    float OpenShare() const;
    // Which piece of floor p is on: two places on the same piece have a way between them, on two
    // pieces none. 0: p is not on open floor. (A search for a way off its piece would look at every
    // cell of the piece before giving up: 40000 of them, 3 ms, in the yard.)
    int Region(const glm::vec3& p) const;
    int Regions() const { return regions_; }

   private:
    int       Index(int x, int z) const { return z * nx_ + x; }
    bool      Open(int x, int z) const { return x >= 0 && z >= 0 && x < nx_ && z < nz_ && open_[static_cast<size_t>(Index(x, z))] != 0; }
    void      ToCell(const glm::vec3& p, int& x, int& z) const;
    glm::vec3 Middle(int x, int z) const { return {lo_.x + (static_cast<float>(x) + 0.5f) * cell_, ground_, lo_.y + (static_cast<float>(z) + 0.5f) * cell_}; }
    void      Shut(const glm::vec2& centre, const glm::vec2& half, float yaw, float grow);
    // A way with a cost, looked for over blocks of two cells a side (a quarter of the cells: the
    // fine grid has too many for a cost the heuristic knows nothing of), then pulled straight over
    // the fine one. False: none found so (the fine grid is asked then).
    bool      BlockPath(const glm::vec3& start, const glm::vec3& goal, std::vector<glm::vec3>& out, int* expanded, const PathCost& cost) const;
    int       BlockOf(const glm::vec3& p) const;
    glm::vec3 BlockMiddle(int b) const { const int i = rep_[static_cast<size_t>(b)]; return Middle(i % nx_, i / nx_); }

    std::vector<uint8_t> open_;
    std::vector<int32_t> region_;  // per cell: its piece of floor, 1.. (0 shut)
    int                  regions_ = 0;
    glm::vec2            lo_{0.0f};
    float                cell_ = 0.5f, ground_ = 0.0f;
    int                  nx_ = 0, nz_ = 0;
    // The blocks: per block, the open cell that stands for it (-1: none open), which of the eight
    // round it are reached from it by a straight line over open cells, and its piece of floor so.
    int                  bx_ = 0, bz_ = 0;
    std::vector<int32_t> rep_, blockRegion_;
    std::vector<uint8_t> links_;
    // (Kept between searches: asked for many times a second.)
    mutable std::vector<float>    cost_;
    mutable std::vector<int32_t>  from_;
    mutable std::vector<uint32_t> seen_;
    mutable std::vector<uint32_t> shut_;  // (looked at, in the search of this stamp)
    mutable std::vector<float>    extra_;    // (what PathCost adds in a cell, worked out ...
    mutable std::vector<uint32_t> extraAt_;  // ... in the search of this stamp)
    mutable std::vector<float>    bCost_, bExtra_;  // (the same, for the blocks)
    mutable std::vector<int32_t>  bFrom_;
    mutable std::vector<uint32_t> bSeen_, bShut_, bExtraAt_;
    mutable uint32_t              stamp_ = 0;
};

}  // namespace loco
