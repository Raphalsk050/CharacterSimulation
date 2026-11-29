#pragma once
/**
 * PoseAudit - Judges a pose (and a clip) by what a body can do, with no rendering and no eyes.
 *
 * The quality metrics a character collects say how well the procedural layers did their job
 * (feet on the ground, hands on targets). This says whether the result is a pose a person can
 * be in:
 *   - joints: a knee or an elbow folding the wrong way, a wrist or an ankle turned past what
 *     the joint allows, a spine or a neck bent too far
 *   - volumes: the body as capsules (head, trunk, arms, legs); a hand inside the chest or a
 *     shin through the other leg is a depth in metres
 *   - clips: the same checks over every frame, plus the pops inside the clip and the jump at
 *     the loop seam
 * and draws a pose as text (two stick figures, side and front), which is the cheapest way to
 * look at one.
 */

#include <string>
#include <vector>

#include "anim/Clip.h"
#include "anim/Skeleton.h"

namespace loco {

enum class FaultKind : int {
    // Pose
    KneeBack,    // degrees a knee is folded the wrong way
    KneeSide,    // degrees the fold of a knee is off its hinge (the shin swings sideways)
    ElbowBack,   // degrees an elbow is folded the wrong way
    ElbowFold,   // degrees of elbow flexion (past what an arm does)
    WristBend,   // degrees the hand is bent off the forearm
    WristTwist,  // degrees the hand is turned about the forearm
    AnkleBend,   // degrees the foot is bent off its standing angle to the shin
    SpineBend,   // degrees between the pelvis and the chest
    SpineTwist,
    NeckBend,    // degrees between the chest and the head
    NeckTwist,
    SelfHit,     // metres one part of the body is inside another
    // Motion (MotionAudit)
    Pop,         // rad/s^2: a bone's angular velocity jumped
    HipsJerk,    // m/s^2: the pelvis jumped inside the character
    RootJerk,    // m/s^2: the whole character jumped in the world
    FootSlide,   // m/s of a planted foot over the ground
    FootSink,    // metres a foot is under the ground
    FootFloat,   // metres a planted foot is above the ground
    Skate,       // m/s between what the legs do and what the body does
    WorldHit,    // metres of a limb on the far side of level geometry
    CarHit,      // metres of a limb on the far side of a car's sheet metal, glass or trim
    Balance,     // metres the centre of mass is outside the feet while standing still
    HandMiss,    // metres between a hand and what it is meant to hold
    SeatMiss,    // metres between the hips and the seat
    BadNumber,   // NaN or infinity in the pose
    Count
};
const char* ToString(FaultKind k);
const char* UnitOf(FaultKind k);
float       LimitOf(FaultKind k);  // above this it is a fault

struct BodyCapsule {
    std::string name;
    int         a = -1, b = -1;        // bones at the two ends
    glm::vec3   offA{0.0f}, offB{0.0f};  // end offsets in each bone's own frame
    float       radius = 0.05f;
};

struct BodyPair {
    int   a = 0, b = 0;      // capsule indices
    float allowance = 0.0f;  // overlap this pair already has standing at rest (model proportions)
};

struct PoseFault {
    FaultKind kind    = FaultKind::KneeBack;
    int       subject = -1;   // bone index, or pair index for SelfHit
    float     value   = 0.0f;
    glm::vec3 at{0.0f};       // character space
};

// The body's volumes and the pairs worth testing against each other.
class BodyModel {
   public:
    void Build(const Skeleton& sk);
    // Raises each pair's allowance to the overlap it has in this pose (call with rest poses).
    void Calibrate(const Skeleton& sk, const std::vector<Xform>& globals);
    void Ends(int capsule, const std::vector<Xform>& globals, glm::vec3& p0, glm::vec3& p1) const;
    float PairDepth(int pair, const std::vector<Xform>& globals, glm::vec3* at = nullptr) const;  // > 0 overlapping, allowance not taken off
    std::string SubjectName(const Skeleton& sk, FaultKind kind, int subject) const;

    std::vector<BodyCapsule> capsules;
    std::vector<BodyPair>    pairs;
    // Capsule indices by role, for callers that walk the limbs.
    int head = -1, trunk[2] = {-1, -1}, upperArm[2] = {-1, -1}, foreArm[2] = {-1, -1}, hand[2] = {-1, -1};
    int thigh[2] = {-1, -1}, shin[2] = {-1, -1}, foot[2] = {-1, -1};
};

// Appends what is wrong with this pose (values above the limits only).
void CheckPose(const Skeleton& sk, const BodyModel& body, const std::vector<Xform>& globals, std::vector<PoseFault>& out);

// Centre of mass from the usual segment mass shares, character space.
glm::vec3 CentreOfMass(const Skeleton& sk, const std::vector<Xform>& globals);

// Shortest distance between two segments, with the closest points.
float SegmentDistance(const glm::vec3& p1, const glm::vec3& q1, const glm::vec3& p2, const glm::vec3& q2, glm::vec3* c1 = nullptr,
                      glm::vec3* c2 = nullptr);

struct AsciiMark {
    glm::vec3 pos{0.0f};  // character space
    char      symbol = '*';
};
// Two stick figures, side (facing right) and front, about 2 m tall. Left limbs 'l'/'L', right
// 'r'/'R', trunk '#', head 'O', ground '='.
std::string AsciiPose(const Skeleton& sk, const std::vector<Xform>& globals, const std::vector<AsciiMark>& marks = {}, float groundY = 0.0f);

// --- Clips ---------------------------------------------------------------------------------
struct ClipAudit {
    float       seamRatio = 0.0f;   // looping: the step across the seam / the median step (1 = seamless)
    float       seamDeg   = 0.0f;   // the step across the seam, degrees
    float       popMax    = 0.0f;   // rad/s^2
    float       popTime   = 0.0f;
    std::string popBone;
    float       sinkMax   = 0.0f;   // metres a foot goes under its standing height
    float       selfMax   = 0.0f;   // metres
    float       selfShare = 0.0f;   // share of the clip with a self hit above the limit
    std::string selfPair;
    float       jointMax[static_cast<int>(FaultKind::SelfHit)] = {};  // worst value per joint check
    float       jointShare = 0.0f;  // share of the clip with any joint fault
    FaultKind   jointWorst = FaultKind::KneeBack;
    float       jointWorstRatio = 0.0f;  // value / limit of the worst joint fault (0: none)
    float       jointTime = 0.0f;
    std::string jointBone;
    float       still = 0.0f;       // share of the major bones that never move (retarget holes)
};
ClipAudit AuditClip(const Skeleton& sk, const BodyModel& body, const Clip& clip);

}  // namespace loco
