#pragma once
/**
 * PhysicsWorld - Thin, deterministic wrapper around a Bullet dynamics world.
 *
 * The simulation owns one of these (the engine's own PhysicsSystem is not used: it is tied to
 * the ECS and runs threaded, and the e2e tests need a world that steps headless and repeatably).
 * Bodies are addressed by small integer ids; every body carries a tag so that a ray hit can be
 * traced back to "prop 12" or "character 3, bone 7".
 */

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include "core/Math.h"

class btCollisionShape;
class btRigidBody;
class btDiscreteDynamicsWorld;
class btTypedConstraint;

namespace loco {

class Water;  // physics/Water.h

namespace Layer {
enum : int {
    Static    = 1 << 0,  // level geometry
    Prop      = 1 << 1,  // dynamic rigid bodies
    Character = 1 << 2,  // character capsules (kinematic)
    Ragdoll   = 1 << 3,  // per-bone bodies (kinematic hit volumes or simulated ragdoll)
    Held      = 1 << 4,  // objects in a hand: collide with nothing
    Walkway   = 1 << 5,  // invisible ramps over stairs: only character capsules collide with them
    Vehicle   = 1 << 6,  // car bodies and the parts that came off them
    Debris    = 1 << 7,  // spent cases and dropped magazines: they fall on the level and nothing else
    All       = 0xFFFF
};
}

enum class BodyKind : uint8_t { World, Prop, Character, RagdollBone, Vehicle, VehiclePart, Debris };

struct BodyTag {
    BodyKind kind  = BodyKind::World;
    int      owner = -1;  // prop index or character id
    int      part  = -1;  // ragdoll body index
    bool     noClimb = false;  // world: not to be climbed or vaulted (the edge of the map)
};

struct RayHit {
    bool      hit = false;
    glm::vec3 point{0.0f}, normal{0.0f, 1.0f, 0.0f};
    float     fraction = 1.0f;
    int       body     = -1;
    BodyTag   tag;
};

struct ShapeDesc {
    enum Type { Box, Sphere, Capsule, Cylinder, Hull, Heightfield, TriangleMesh, Compound } type = Box;
    glm::vec3 half{0.5f};   // box half extents; cylinder: (radius, halfHeight, radius)
    float     radius = 0.5f;
    float     height = 1.0f;  // capsule: distance between the two sphere centres (along Y)
    std::vector<glm::vec3> points;  // hull: the convex hull of these body-local points
    float     margin = 0.02f;       // hull: m Bullet keeps round it (a thin slab, a pane's piece, needs a thinner one)
    // Heightfield (static ground): columns x rows heights, x fastest, `spacing` m apart, the first
    // at the body's pose. Each square is split from (x, z+1) to (x+1, z), as Bullet splits it.
    // Shared, not copied: Bullet reads the heights where they are for as long as the body lives.
    std::shared_ptr<const std::vector<float>> heights;
    int       columns = 0, rows = 0;
    float     spacing = 1.0f;
    // Static triangle mesh (btBvhTriangleMeshShape): shared buffers stay alive for the body's lifetime.
    std::shared_ptr<const std::vector<glm::vec3>> meshVertices;
    std::shared_ptr<const std::vector<uint32_t>>  meshIndices;
    glm::vec3                                     meshScale{1.0f};
    // Compound collider (btCompoundShape): multiple primitive or hull parts in body-local space.
    struct CompoundChild {
        enum Kind { Box, Sphere, Capsule, Cylinder, Hull } kind = Box;
        Xform                  local;
        glm::vec3              half{0.5f};
        float                  radius = 0.5f;
        float                  height = 1.0f;
        float                  margin = 0.02f;
        std::vector<glm::vec3> points;
    };
    std::vector<CompoundChild> children;
};

struct ContactEvent {
    int       bodyA = -1, bodyB = -1;
    glm::vec3 point{0.0f}, normal{0.0f};  // normal points from B to A
    float     impulse = 0.0f;
};

// A collision summed over every substep of one Step (ContactEvent only sees the last substep,
// which misses the peak of a crash). `velocity` is how fast the two were closing at the point
// when they first touched in this Step.
struct ImpactEvent {
    int       bodyA = -1, bodyB = -1;
    glm::vec3 point{0.0f}, normal{0.0f};  // normal points from B to A
    float     impulse  = 0.0f;
    float     velocity = 0.0f;
    // Where the two touched, with each place's share of the impulse (a flat wall touches a car's
    // nose in several places at once; `point` is only the strongest of them).
    glm::vec3 points[4];
    float     share[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int       count    = 0;
};

// A body joint (see MuscleJoint.h). Frames are given in each body's local space; at the limits'
// centre the two frames coincide.
struct JointDesc {
    bool  hinge = false;
    // Ball joint: the child's X axis stays inside an elliptical cone (half angles about the
    // frame's Y and Z axes) and its twist about X inside [twistLo, twistHi].
    float swingY = 0.8f, swingZ = 0.8f, twistLo = -0.5f, twistHi = 0.5f;
    // The two swing angles bounded each on its own (about Y within +-swingY, about Z within
    // +-swingZ) instead of together as an ellipse: a hinge with a little play (an elbow, a knee).
    // A narrow ellipse leaves no play sideways at the ends of the bend, and its row pushes along the
    // swing as a whole, so a sideways load on a near-straight knee was taken back as a bend.
    bool  boxSwing = false;
    // Hinge: rotation about the frame's Z axis inside [lo, hi].
    float lo = 0.0f, hi = 0.0f;
    float limitErp = 0.3f, lockErp = 0.4f, linearErp = 0.4f, limitMargin = 0.3f;
    float limitRecover = 8.0f;  // rad/s at most a joint past its limit is brought back at
    // Only the muscle: no limits and nothing holding the two frames together (a body held upright
    // against the world, free to move).
    bool  angularOnly = false;
    int   iterations = 24;  // solver iterations for this joint (the world default is 12)
};
// The muscle of a joint: an implicit spring towards `target`, as strong as maxTorque.
struct JointDrive {
    glm::quat target{1.0f, 0.0f, 0.0f, 0.0f};  // child frame in the parent frame
    glm::vec3 targetVel{0.0f};                 // how fast the target turns, parent-frame axes, rad/s
    float     stiffness = 0.0f;                // omega^2, 1/s^2 (omega = 2 pi Hz)
    float     damping   = 0.0f;                // 1/s (2 zeta omega, plus any extra damping)
    float     maxTorque = 0.0f;                // N m per axis; 0 = no muscle
    glm::vec3 axisShare{1.0f};                 // ball joints: share of maxTorque about the frame's X (twist), Y, Z
};
struct JointState {
    glm::quat relative{1.0f, 0.0f, 0.0f, 0.0f};  // child frame in the parent frame
    float     angle      = 0.0f;  // hinge angle about Z, or twist about X
    float     swingLeft  = 0.0f;  // rad to the cone's edge (negative: past it)
    float     twistLeft  = 0.0f;  // rad to the nearer twist / hinge bound
    float     overLimit  = 0.0f;  // rad past the limits (0 inside)
    float     separation = 0.0f;  // m between the two pivots (the bones coming apart)
    // What the last substep applied, N m: the muscle about the joint frame's X, Y, Z (a hinge: Z
    // only), and the limits (swing cone, twist or hinge stop).
    glm::vec3 driveTorque{0.0f};
    float     limitTorque[2] = {0.0f, 0.0f};
};

// Where a joint is relative to its limits, from the world rotations of its two frames.
struct JointMeasure {
    float     angle     = 0.0f;  // hinge angle about Z, or twist about X
    float     swing     = 0.0f;  // angle between the two X axes (ball joints)
    float     offAxis   = 0.0f;  // hinge: angle between the two hinge axes (0 when it bends as a hinge)
    glm::vec2 swingDir{0.0f};    // which way: the swing axis in the parent frame (Y, Z parts)
    float     swingDist = 1e9f;  // rad to the cone's edge (negative: past it)
    float     twistDist = 1e9f;  // rad to the nearer twist or hinge bound
    float     twistSign = 1.0f;  // +1: the lower bound is the nearer one
    glm::vec3 swingAxis{0.0f}, twistAxis{0.0f};  // world axes the limit rows push about
    // boxSwing: rad to the bound of the bend (about Y) and of the sideways play (about Z), and the
    // world axes that open each further (swingDist is then the smaller of the two).
    float     flexDist = 1e9f, sideDist = 1e9f;
    glm::vec3 flexAxis{0.0f}, sideAxis{0.0f};
};
JointMeasure MeasureJoint(const JointDesc& desc, const glm::quat& frameAWorld, const glm::quat& frameBWorld);
// The nearest relative rotation (child frame in the parent frame) inside the joint's limits, `margin`
// rad in from them.
glm::quat ClampToLimits(const JointDesc& desc, const glm::quat& relative, float margin);

class PhysicsWorld {
   public:
    PhysicsWorld();
    ~PhysicsWorld();
    PhysicsWorld(const PhysicsWorld&)            = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    // Advances by dt using fixed substeps (240 Hz). Contact events of the step are collected.
    void Step(float dt);
    // The time the last Step moved things by: whole steps of 1/240 s (what is left over waits for
    // the next), so one frame of 17 ms moves them by 4 steps and another by 5.
    float Stepped() const { return stepped_; }

    int  AddBody(const ShapeDesc& shape, const Xform& pose, float mass, int layer, int mask, const BodyTag& tag = {}, float friction = 0.8f,
                 float restitution = 0.1f);
    void RemoveBody(int id);
    bool Valid(int id) const;

    Xform     GetPose(int id) const;
    void      SetPose(int id, const Xform& pose);          // teleport (also for kinematic targets)
    void      SetScale(int id, const glm::vec3& scale);    // local scaling (for live-edited static meshes/compounds)
    void      MoveKinematic(int id, const Xform& pose);    // kinematic body: velocity is inferred by Bullet
    glm::vec3 LinearVelocity(int id) const;
    glm::vec3 AngularVelocity(int id) const;
    void      SetVelocity(int id, const glm::vec3& linear, const glm::vec3& angular);
    void      ApplyImpulse(int id, const glm::vec3& impulse, const glm::vec3& worldPoint);
    // A torque (N m) held over the whole next Step (all its substeps), then cleared.
    void      ApplyTorque(int id, const glm::vec3& torque);
    void      ApplyCentralImpulse(int id, const glm::vec3& impulse);
    void      SetKinematic(int id, bool kinematic, float massWhenDynamic = 1.0f);
    void      SetLayer(int id, int layer, int mask);
    void      IgnorePair(int a, int b, bool ignore);  // the two bodies stop / resume colliding with each other
    void      SetDamping(int id, float linear, float angular);
    void      SetGravityScale(int id, float scale);
    float     Mass(int id) const;
    BodyTag   Tag(int id) const;
    void      SetTag(int id, const BodyTag& tag);
    void      Activate(int id);
    bool      IsKinematic(int id) const;
    const ShapeDesc& Shape(int id) const;

    // Vehicles. A hull body's shape can change while it lives (a crushed car is smaller).
    void      SetHullPoints(int id, const std::vector<glm::vec3>& points);
    // A body's collision shape made anew (any but a heightfield). Its mass, inertia and pose stay:
    // what it touches changes, not how it turns.
    bool      SetShape(int id, const ShapeDesc& shape);
    void      SetInertia(int id, const glm::vec3& diagonal);  // body-local principal moments, kg m^2
    glm::vec3 LocalInertia(int id) const;
    glm::vec3 PointVelocity(int id, const glm::vec3& worldPoint) const;
    float     Friction(int id) const;
    void      SetFriction(int id, float friction);
    // Friction against turning about the contact normal: the torque each contact point resists
    // is up to radius * friction * its push (radius: how far the contact patch spreads). A box
    // standing on a few points otherwise turns slowly in place under a twisting load.
    void      SetTorsionFriction(int id, float radius);
    void      SetRestitution(int id, float restitution);
    void      KeepAwake(int id, bool awake);
    // Puts a body to sleep now, at rest: no solving and no moving until something awake touches
    // it or a velocity, impulse or pose is given to it. Bodies joined to it should sleep together.
    void      Sleep(int id);
    bool      Asleep(int id) const;
    // Called at the start of every 240 Hz substep: the place to apply suspension and tyre forces
    // (as impulses: force * dt).
    void SetPreTick(std::function<void(float dt)> fn);
    const std::vector<ImpactEvent>& Impacts() const { return impacts_; }
    void                            CollectImpacts();  // internal: runs after each substep
    void                            RunPreTick(float dt);  // internal: the water, then the pre-tick
    // Water (physics/Water.h): what is in it is held up and slowed at every substep. Not owned.
    void   SetWater(Water* water) { water_ = water; }
    Water* GetWater() const { return water_; }
    // For the water: the bodies that move under forces (made with a mass, or made dynamic since),
    // a number that is new for each body made and each time its shape changes (an id is used
    // again once its body is gone), its box in the world, and a push and a turn given as impulses
    // about its centre of mass (waking it only if `wake`).
    const std::vector<int>& Movers() const { return movers_; }
    uint32_t                Serial(int id) const;
    bool                    Aabb(int id, glm::vec3& lo, glm::vec3& hi) const;
    void                    ApplyImpulses(int id, const glm::vec3& linear, const glm::vec3& angular, bool wake);

    // Constraints for ragdolls. Frames are given in each body's local space.
    int  AddConeTwist(int a, int b, const Xform& frameA, const Xform& frameB, float swing1, float swing2, float twist);
    int  AddHinge(int a, int b, const Xform& frameA, const Xform& frameB, float low, float high);
    void RemoveConstraint(int id);
    // Body joints with muscles. The id is a constraint id (RemoveConstraint works on it).
    // a = -1: joined to the world (frameA is then a world frame).
    int        AddJoint(int a, int b, const Xform& frameA, const Xform& frameB, const JointDesc& desc);
    void       SetJointDrive(int joint, const JointDrive& drive);
    void       SetJointEnabled(int joint, bool enabled);
    // New limits and solving for a joint, at once (the Physics panel's Ragdoll debug).
    void       SetJointLimits(int joint, const JointDesc& desc);
    JointState GetJointState(int joint) const;
    // How far into each other two bodies are where they stand now (m, > 0 when overlapping,
    // < 0 is the gap when they are within `margin`; -margin when farther apart).
    float      Overlap(int a, int b, float margin = 0.02f) const;

    bool Raycast(const glm::vec3& from, const glm::vec3& to, RayHit& out, int mask = Layer::All, int ignoreBody = -1) const;
    bool SweepSphere(const glm::vec3& from, const glm::vec3& to, float radius, RayHit& out, int mask, int ignoreBody = -1) const;
    // Every body the sphere meets on the way, each once (where it meets it first), nearest first.
    std::vector<RayHit> SweepSphereAll(const glm::vec3& from, const glm::vec3& to, float radius, int mask, int ignoreBody = -1) const;
    // Capsule with its axis on Y; `from`/`to` are the capsule centre.
    bool SweepCapsule(const glm::vec3& from, const glm::vec3& to, float radius, float height, RayHit& out, int mask, int ignoreBody = -1) const;
    // How deep the deepest thing in `mask` is inside a capsule (axis on Y, `height` between the
    // sphere centres) standing at `centre`: m, 0 when it is free.
    float CapsulePenetration(const glm::vec3& centre, float radius, float height, int mask, int ignoreBody = -1) const;

    // A wheel: a cylinder with its axle along the local X of `rot`, moved without turning.
    bool SweepCylinder(const glm::vec3& from, const glm::vec3& to, const glm::quat& rot, float radius, float halfWidth, RayHit& out, int mask,
                       int ignoreBody = -1) const;

    const std::vector<ContactEvent>& Contacts() const { return contacts_; }
    int                              BodyCount() const;
    void                             ForEachBody(const std::function<void(int id)>& fn) const;
    float                            Gravity() const { return gravity_; }

   private:
    float stepped_ = 0.0f;
    struct Impl;
    std::unique_ptr<Impl>     impl_;
    std::vector<ContactEvent> contacts_;
    std::vector<ImpactEvent>  impacts_;
    std::function<void(float)> preTick_;
    Water*                    water_ = nullptr;
    std::vector<int>          movers_;
    void                      Mover(int id, bool on);
    float                     gravity_ = -9.81f;
    float                     accumulator_ = 0.0f;
};

}  // namespace loco
