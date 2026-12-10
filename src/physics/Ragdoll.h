#pragma once
/**
 * Ragdoll - The physical body of a character: 16 rigid parts joined by muscles.
 *
 * Two jobs:
 *   1. While the character is animated the bodies are kinematic and follow the pose. They are
 *      the hit volumes: a bullet ray or a thrown crate hits "left forearm", not a capsule.
 *   2. When physics takes over, the same bodies are simulated and the pose is read back from
 *      them. Each joint has anatomical limits (swing-twist cones, hinges for elbows and knees)
 *      and a muscle (MuscleJoint.h) that pulls the child towards a target rotation with a given
 *      frequency, damping and strength. What the muscles aim for is decided by the controller
 *      (character/ActiveBody.h): balance, stepping, bracing, a limp fall.
 *
 * Masses follow de Leva's segment table for a 78 kg adult; the light end parts get some extra
 * rotational inertia so the solver stays stable (the shape is unchanged).
 */

#include <vector>

#include "anim/Skeleton.h"
#include "physics/PhysicsWorld.h"

namespace loco {

struct RagdollPart {
    const char* name   = "";
    int         bone   = -1;
    int         parent = -1;  // part index
    int         body   = -1;
    Xform       boneToBody;   // body pose = bone world pose * boneToBody
    Xform       bodyBind;     // body pose at the bind pose (character space)
    float       mass   = 1.0f;
    ShapeDesc   shape;
    float       friction = 0.7f;
    // The share of the speed it lands at that comes back (PhysicsWorld's BodyRestitution): by what
    // the part is made of. Bone under little flesh comes back most (a head dropped on a hard floor
    // at about 0.3, a forearm, a shin, a hand much the same); a thigh or an upper arm less; the
    // trunk, soft and heavy, hardly; a foot none (it is what the body stands and steps on).
    float       restitution = 0.05f;
    int         constraint = -1;  // joint to the parent
    JointDesc   joint;
    JointDesc   builtJoint;       // the joint as Build worked it out, before any RagdollEdits
    ShapeDesc   deadShape;        // the shape once dead: fitted to the skin (FitToSkin, UseDeadShapes)
    Xform       frameA, frameB;   // joint frames in the parent's and this body's space
    glm::vec3   hingeAxis{0.0f};  // hinge joints: axis in the parent body's frame (zero otherwise)
    // Muscle state
    glm::quat   lastTarget{1.0f, 0.0f, 0.0f, 0.0f};
    glm::quat   lastParentTarget{1.0f, 0.0f, 0.0f, 0.0f};
    bool        hasLastTarget = false;
};

// Limits and joint solving set by hand (the Physics panel's Ragdoll debug): bodies built after
// take them, and Ragdoll::ApplyEdits gives them to a body there now. A joint not `on` keeps what
// Build works out for it; the solving, while `solverOn` is false, too.
struct RagdollJointEdit {
    bool  on = false;
    float swingY = 0.0f, swingZ = 0.0f, twistLo = 0.0f, twistHi = 0.0f;  // rad, as in JointDesc
};
struct RagdollEdits {
    RagdollJointEdit joint[16];
    bool             solverOn = false;
    float            limitErp = 0.3f, limitMargin = 0.3f, limitRecover = 8.0f;
    int              iterations = 24;
    // The joint as Build worked it out, with these edits.
    JointDesc Apply(int part, const JointDesc& built) const;
};
RagdollEdits& RagdollEditsNow();

// How a joint's muscle aims (Ragdoll::Drive).
enum DriveMode : unsigned char {
    DriveLocal      = 0,  // the relative rotation between the parent's target and the part's (a pose held by the body)
    DriveKeepChild  = 1,  // the part keeps its target world orientation, whatever its parent does (a head kept level)
    DriveKeepParent = 2,  // the parent keeps its target world orientation, pushing off the part as it is (a stance
                          // hip holding the pelvis upright over the leg on the ground)
};

// What one muscle should do this tick.
struct Muscle {
    float hertz     = 0.0f;  // how fast it pulls (natural frequency of the spring)
    float ratio     = 1.0f;  // damping ratio (1 = critical)
    float maxTorque = 0.0f;  // strength, N m
    float damping   = 0.0f;  // extra damping, 1/s (a dead body: hertz 0, a little damping)
    // Share of the strength about each axis of the joint frame: X (twist about the bone: an ankle
    // rolling the foot, a hip turning the leg), Y and Z (the two swing axes; for an ankle Y folds
    // the foot up and down and Z turns it on the spot).
    glm::vec3 axisShare{1.0f};
    // The aim is where the body already is (lying still): the muscle only resists movement. Without
    // this the aim's own speed is the joint's speed, the damping has nothing to act against, and a
    // limb that was moving goes on moving (a forearm swung between its stops for seconds).
    bool      still = false;
    // With `still`: the aim is kept this far inside the joint's limits (rad), so the spring acts only
    // near them, harder the nearer. The tissue of a joint stiffens towards the end of its range (the
    // passive moment rises steeply there: Davy and Audu 1987, Silder et al. 2007); without it a body
    // lying dead rests on its hard stops, back arched and knees and elbows locked straight.
    float     endZone = 0.0f;
};

// Measured from the animation before the body is built: the axes elbows and knees really fold
// about in this rig's clips (character space at the bind pose; zero = use the bind geometry).
struct RagdollCalibration {
    glm::vec3 elbowAxis[2]{}, kneeAxis[2]{};
    int       frames = 0;
    // The clips fold elbows and knees on one axis (AnimSet "hinges": "clean"): those joints get a
    // hinge's limits instead of the loose cone that hand-keyed clips need.
    bool      hinges = false;
};

class Ragdoll {
   public:
    // The first 13 keep their old numbers (saved tests and hit code use them).
    enum Part {
        Pelvis, Torso, Head, UpperArmL, UpperArmR, ForeArmL, ForeArmR, ThighL, ThighR, CalfL, CalfR, FootL, FootR,
        Spine, HandL, HandR, PartCount
    };
    static bool IsLeg(int p) { return p == ThighL || p == ThighR || p == CalfL || p == CalfR || p == FootL || p == FootR; }
    static bool IsArm(int p) { return p == UpperArmL || p == UpperArmR || p == ForeArmL || p == ForeArmR || p == HandL || p == HandR; }
    static bool IsTrunk(int p) { return p == Pelvis || p == Spine || p == Torso; }
    // kLeft / kRight for a limb part, -1 for the trunk and the head.
    static int  SideOf(int p);

    void Build(PhysicsWorld* world, const Skeleton& sk, int ownerId, float totalMass = 78.0f, const RagdollCalibration* cal = nullptr);
    // Every joint's limits and solving again from RagdollEditsNow() (and Build's own where none).
    void ApplyEdits();
    // Fold axes from sample poses (character-space globals): the turn from the straight limb to
    // the bent one, averaged over the poses bent more than 0.5 rad.
    static RagdollCalibration Calibrate(const Skeleton& sk, const std::vector<std::vector<Xform>>& poses);
    void Destroy();
    bool Built() const { return world_ != nullptr && !parts_.empty(); }
    // Which pairs of parts collide with each other once simulated: all but neighbours and the
    // pairs that already touch in `rest` (character-space globals of a standing pose).
    void SetupSelfCollision(const Skeleton& sk, const std::vector<Xform>& rest);

    // Animated mode: bodies track the pose (character-space globals placed by charWorld).
    void DriveKinematic(const Xform& charWorld, const std::vector<Xform>& globals, float dt);
    // Starts simulating. Bodies keep the velocity they had while following the animation.
    void Activate();
    void AddVelocity(const glm::vec3& dv);  // every part (the whole body's motion changes)
    // Every part moving alike and none turning: whatever the pose was doing is dropped, the body
    // has no turn of its own.
    void SetVelocity(const glm::vec3& v);
    // The next aims are new ones, not the old ones moved: no muscle takes the jump to them for a
    // speed to match.
    void ForgetTargets();
    // Back to animated mode.
    void Deactivate();
    bool Simulated() const { return simulated_; }
    // A body lying still for good (the dead): every part sleeps until something touches it.
    void Sleep();
    bool Asleep() const;  // every part is asleep
    // The dead's shapes (RagdollPart::deadShape, fitted to the skin) or the living's (as built).
    void UseDeadShapes(bool on);
    bool DeadShapes() const { return deadShapes_; }
    void KeepAwake();     // woken: the parts stay awake again while the body moves

    // --- Muscles ---------------------------------------------------------------------------
    // targetRot: the world rotation wanted for every part's body; mode (per part, may be null =
    // all DriveLocal) says what the joint to the parent aims at.
    void Drive(const glm::quat* targetRot, const unsigned char* mode, const Muscle* muscles, float dt);
    // Arm and neck muscles set for the load they turn (Drive). Off: every joint as one of 2 kg m^2.
    bool inertiaDrives = true;
    // Every muscle the same, aiming at a pose (character-space globals placed by charWorld).
    void HoldPose(const Xform& charWorld, const std::vector<Xform>& globals, const Muscle& m, float dt);
    void Relax(float damping = 6.0f, float maxTorque = 8.0f);  // no aim, also ends the support
    // Postural support: a bounded torque from the world that turns the pelvis and the chest towards
    // their aims (world rotations of their bodies), with no hold on where they are. It stands in
    // for the reflexes a body of 16 rigid parts lacks (a real trunk is held by dozens of muscles
    // reacting to the inner ear). Strengths 0 end it; it is meant only while the body balances.
    void Support(const glm::quat& pelvisRot, const glm::quat& chestRot, float pelvisTorque, float chestTorque, float hertz, float dt);
    // A muscle torque from the controller on top of what the joint's drive does, over the next
    // physics step: +torque on the part, -torque on its parent (gravity compensation).
    void      AddJointTorque(int part, const glm::vec3& torque);
    // N m the postural support put on the pelvis (0) or the chest (1) in the last substep.
    float     SupportTorque(int which) const { return support_[which] >= 0 && supportOn_ ? glm::length(world_->GetJointState(support_[which]).driveTorque) : 0.0f; }
    glm::vec3 JointPivot(int part) const;  // world position of the joint to the parent
    // Body rotation a part has when its bone is at boneWorld.
    glm::quat BodyRotFromBone(int part, const glm::quat& boneWorld) const { return glm::normalize(boneWorld * parts_[part].boneToBody.rot); }

    // Overwrites the simulated bones of `pose` (character space relative to charWorld).
    void ReadPose(const Skeleton& sk, const Xform& charWorld, Pose& pose) const;

    void      ApplyImpulse(int part, const glm::vec3& impulse, const glm::vec3& worldPoint);
    // A hit on one part: that part takes what a limb can take, the rest goes into the whole body
    // (a crate on the forearm pushes the person over, it does not fire the arm off like a bullet).
    void      ApplyHit(int part, const glm::vec3& impulse, const glm::vec3& worldPoint, float maxPartSpeed = 7.0f);
    void      ApplyImpulseAll(const glm::vec3& velocityChange);
    // Keeps a hard hit from whipping a light limb: each part's speed against the whole body's is
    // limited to maxLinear (the whole body only to a terminal speed).
    void      ClampSpeeds(float maxLinear, float maxAngular);
    int       PartOfBody(int bodyId) const;
    Xform     PartPose(int part) const;
    glm::vec3 PartVelocity(int part) const;
    glm::vec3 PartAngularVelocity(int part) const;
    Xform     BoneWorld(int part) const;  // world transform of the part's bone
    float     MaxSpeed() const;           // fastest body, m/s (to detect that the fall has ended)
    // Hinge joints (knees, elbows): > 0 when folded the anatomical way, < 0 when bent backwards.
    float     HingeFlex(int part) const;
    JointState Joint(int part) const;    // the joint between this part and its parent
    // The same joint in an animation pose (character-space globals): where it is in its limits.
    JointMeasure PoseJoint(int part, const std::vector<Xform>& globals) const;
    float      TotalMass() const { return totalMass_; }
    glm::vec3  CentreOfMass() const;
    glm::vec3  ComVelocity() const;
    glm::vec3  LinearMomentum() const;
    glm::vec3  AngularMomentum(const glm::vec3& about) const;  // kg m^2/s
    int        SelfCollidingPairs() const { return selfPairs_; }
    int        PressedPairs() const { return static_cast<int>(pressed_.size()); }  // still passing through each other since Activate
    const std::vector<RagdollPart>& Parts() const { return parts_; }
    PhysicsWorld*                   World() const { return world_; }

   private:
    void                     FitToSkin(const Skeleton& sk, float share, float growth);
    bool                     deadShapes_ = false;
    PhysicsWorld*            world_ = nullptr;
    std::vector<RagdollPart> parts_;
    bool                     simulated_ = false;
    // The animated pose's last placement of every part and the velocity it moved at (Activate
    // starts the bodies with it: Bullet's own guess for a kinematic body goes wrong when the
    // number of substeps per tick varies).
    std::vector<Xform>       kinPrev_;
    std::vector<glm::vec3>   kinLin_, kinAng_;
    bool                     kinValid_ = false;
    float                    totalMass_ = 0.0f;
    int                      selfMask_  = 0;  // Layer::Ragdoll once SetupSelfCollision ran
    int                      selfPairs_ = 0;
    std::vector<std::pair<int, int>> ignored_;  // part pairs told not to collide
    // Pairs the pose had pressed into each other when the body was let go: not colliding until they
    // come apart (Activate, FreePressedPairs).
    std::vector<std::pair<int, int>> pressed_;
    void                             FreePressedPairs();
    void                             PressOverlapping();  // every pair overlapping now into pressed_
    // Support joints (world to pelvis, world to chest) and the last aims they were given.
    int       support_[2] = {-1, -1};
    glm::quat supportLast_[2]{glm::quat(1.0f, 0.0f, 0.0f, 0.0f), glm::quat(1.0f, 0.0f, 0.0f, 0.0f)};
    bool      supportOn_ = false;
};

const char* RagdollPartName(int part);
// The joint between a part and its parent, by its anatomical name ("elbow_l"); "" for the pelvis.
const char* RagdollJointName(int part);

}  // namespace loco
