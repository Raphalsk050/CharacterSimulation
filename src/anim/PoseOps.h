#pragma once
/**
 * PoseOps - Building blocks for combining poses: masks, layered and additive blending, a 2D
 * blend space for locomotion, and inertialization for transitions.
 */

#include <vector>

#include "anim/Clip.h"
#include "anim/Skeleton.h"

namespace loco {

// Per-bone weight in [0, 1].
using BoneMask = std::vector<float>;

// 1 on `from` and everything below it; bones in `rampChain` (parent side) fade in so that an
// upper-body layer does not hinge at a single joint.
BoneMask MaskBelow(const Skeleton& sk, int from, const std::vector<int>& rampChain = {});
BoneMask MaskUpperBody(const Skeleton& sk);              // spine up, ramped across the spine
BoneMask MaskArm(const Skeleton& sk, Side side);         // clavicle down to the fingers
BoneMask MaskCombine(const BoneMask& a, const BoneMask& b);  // max

// out = lerp(base, over, mask * weight) per bone.
void BlendMasked(Pose& base, const Pose& over, const BoneMask& mask, float weight);
// base += (src - ref) * weight * mask. Rotations compose in the parent frame.
void AddDelta(Pose& base, const Pose& ref, const Pose& src, float weight, const BoneMask* mask = nullptr);
// Rotates `bone` about a character-space axis without touching its children's local data.
void RotateGlobal(const Skeleton& sk, Pose& pose, std::vector<Xform>& globals, int bone, const glm::quat& delta);
// Moves the ankles to `goal` (character space) with the legs' own bend direction, keeping the
// feet's orientation. Blending joint rotations does not blend where the feet are: half of an
// idle and half of a stride does not put the foot half-way, and a planted foot that is not where
// the mix says it should be skates. So mixes of leg poses blend the foot positions as positions
// and then put the feet there.
void PlaceFeet(const Skeleton& sk, Pose& pose, const glm::vec3 goal[2]);
// Recomputes globals for `bone` and everything below it.
void UpdateSubtree(const Skeleton& sk, const Pose& pose, std::vector<Xform>& globals, int bone);

// ------------------------------------------------------------------------------------------
// BlendSpace2D: locomotion clips placed at their own ground velocity and grouped into lanes, one
// per direction of travel (forward, back, left and right for a four-way set).
//
//  - Along a lane, speed picks the two neighbouring clips and blends them (the idle below the
//    slowest). Clips of one direction step the same way, so this blend keeps the feet honest.
//  - Across lanes nothing is blended: mixing a forward and a sideways cycle shortens the stride
//    by a third and crosses the legs. The lane nearest to the direction of travel plays; the
//    caller turns the lower body by the angle that is left (orientation warp).
//  - Two neighbours of a lane that step in different ways (a cross-over strafe walk against a
//    shuffling strafe run) are not mixed either: Analyze measures how much a half-and-half mix
//    skates and, when it is too much, the lane changes gear at a speed between the two instead.
//  - Whenever the clips change at once (lane or gear), Switched() says so: inertialize.
// ------------------------------------------------------------------------------------------
struct BlendSample {
    const Clip* clip = nullptr;
    glm::vec2   vel{0.0f};  // (x, z) local velocity in m/s
    float       rate = 1.0f;
    float       weight = 0.0f;  // output of the last Evaluate
    float       before = 0.0f;  // weight of the Evaluate before that
    int         lane = -1;      // -1: the idle
    // Where the steps fall inside one gait cycle, as fractions of the cycle: when the left foot
    // plants (counted from the clip's own phase origin), then, counted from that plant, how long
    // each foot stays down and when the right foot plants.
    bool  marks = false;
    float leftPlant = 0.0f, duty[2] = {0.5f, 0.5f}, rightPlant = 0.5f;
};

class BlendSpace2D {
   public:
    void Clear();
    void Add(const Clip* clip, float rate = 1.0f);  // position taken from the clip's own velocity
    void AddAt(const Clip* clip, const glm::vec2& vel, float rate = 1.0f);
    bool Empty() const { return samples_.empty(); }

    // Computes weights for `vel`. Returns the velocity the weighted clips actually produce: same
    // speed inside the covered range, direction of the lane.
    glm::vec2 Evaluate(const glm::vec2& vel);
    // Call every tick after Evaluate when the blend is played over time. The step pattern the clips
    // are warped to then follows the weights with a short lag instead of at once: under a hard
    // acceleration the weights go from walk to run in a few ticks, and a stance that suddenly
    // ends a fifth of a cycle earlier would throw the foot forward. `snap`: take it over at once
    // (after standing still, or when the pose is being inertialized anyway).
    void Advance(float dt, bool snap = false);
    // Call once after the last Add: decides, pair by pair, which neighbours can be mixed.
    void Analyze(const Skeleton& sk);
    // True when the last Evaluate replaced the playing clips at once (another lane or another gear).
    bool Switched() const { return switched_; }
    int  Lane() const { return lane_; }
    int  LaneCount() const { return static_cast<int>(lanes_.size()); }
    // Samples the blend at a shared gait phase in [0, 1) and accumulates contact weights. Phase 0
    // is the left foot's plant. Clips without a stride (idles) play on `freeTime` (seconds).
    // Two gaits rarely keep their feet down for the same share of the cycle (a jog's foot is on
    // the ground longer than a sprint's). Lining the clips up on one instant only would blend a
    // planted foot with one already swinging, which shows as skating. So every clip is time-warped
    // piecewise so that plants and lift-offs coincide, at the blend's own (weighted) timing; a
    // clip played alone is not warped at all.
    // The feet of a mix are placed at the weighted average of the clips' own foot positions (see
    // PlaceFeet); `feet`, when given, receives those positions (character space, ankles).
    // `stride`: how many gait cycles have gone by. A clip that holds several strides (a recorded
    // walk of 4 s holds three or four, each a little different) plays through all of them; with
    // the phase alone it played its first stride over and over, and jumped from that stride's
    // end back to its start once a cycle (fingers, toes and arm swing flicked every step).
    void Sample(float phase, float freeTime, const Skeleton& sk, Pose& out, float contact[2], glm::vec3* feet = nullptr, int stride = 0) const;
    // The phase to set off from after standing still: the point of the cycle whose feet are nearest
    // to where the feet are now (`feet`, character space), so the gait fades in around the stance
    // the character already has. A standing pose is rarely symmetric; starting from a fixed phase
    // would ask a planted foot to be somewhere else, and it would skate there.
    float StartPhase(const Skeleton& sk, const glm::vec3 feet[2]) const;
    // The phase to carry on from out of a move that was not this gait (a climb, a vault): the
    // point of the cycle whose feet are where the feet are and going the way they are going
    // (`feet` and `velocity`, character space, ankles, m and m/s). Positions alone would as soon
    // pick the half of the cycle where the leading foot is on its way back.
    float MatchPhase(const Skeleton& sk, const glm::vec3 feet[2], const glm::vec3 velocity[2], int stride) const;
    // Seconds per gait cycle of the current blend (weighted), 0 when standing still.
    float                           StrideTime() const;
    const std::vector<BlendSample>& Samples() const { return samples_; }

   private:
    struct LaneInfo {
        float            angle = 0.0f;  // direction of travel, radians from +Z towards +X
        std::vector<int> members;       // sample indices, slowest first
        std::vector<char> mixes;        // per neighbouring pair: blend (1) or change gear (0)
    };
    void BuildLanes();
    bool PairMixes(const Skeleton& sk, int a, int b);
    // The step pattern of the current blend: the weighted average of the clips taking part.
    bool StepPattern(float duty[2], float& rightPlant) const;

    std::vector<BlendSample> samples_;
    std::vector<LaneInfo>    lanes_;
    // Step pattern in use when Advance drives it (patternOn_), else the weights' own.
    float                    pattern_[3] = {0.5f, 0.5f, 0.5f};  // duty left, duty right, right plant
    bool                     patternOn_ = false;
    int                      idle_ = -1, lane_ = -1, gear_ = -1;
    bool                     dirty_ = true, switched_ = false;
};

// ------------------------------------------------------------------------------------------
// Inertializer: instead of cross-fading two animations (which needs both to keep playing and
// blends feet through each other), switch instantly and decay the difference. The offset
// between the old and new pose, and its velocity, are faded out with a critically damped
// spring, so momentum is kept and the result is continuous in position and velocity.
// ------------------------------------------------------------------------------------------
class Inertializer {
   public:
    void Reset(int boneCount);
    // Call when the source of the pose changes. `prev`/`prevPrev` are the last two output poses
    // (dt apart); `next` is the first pose of the new source.
    void Transition(const Pose& prev, const Pose& prevPrev, const Pose& next, float dt, float halflife);
    // Adds the decaying offsets to `pose`.
    void Apply(Pose& pose, float dt);
    bool  Active() const { return energy_ > 1e-4f; }
    float Energy() const { return energy_; }  // sum of offset angles, radians (debug)

   private:
    std::vector<glm::vec3> rotOff_, rotVel_;
    std::vector<glm::vec3> posOff_, posVel_;
    // The new source's first pose, and how many times Apply has run since the switch: its own
    // velocity is known only once its second pose is in (see Apply).
    std::vector<glm::quat> nextRot_;
    std::vector<glm::vec3> nextPos_;
    int                    since_   = 2;
    float                  halflife_ = 0.1f, energy_ = 0.0f;
};

}  // namespace loco
