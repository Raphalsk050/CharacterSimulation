#pragma once
/**
 * MuscleJoint - A Bullet constraint for one joint of a body: the bones stay together, the joint
 * stays inside anatomical limits, and a muscle pulls the child towards a target rotation.
 *
 * The muscle is an implicit (backward Euler) spring written at the velocity level, one solver row
 * per rotation axis:
 *
 *     v1 = vt + ((v0 - vt) + h k theta) / (1 + h c + h^2 k)
 *
 * theta is the rotation still needed about the axis, v0 the current relative angular velocity,
 * vt the target's own velocity, k = omega^2 and c = 2 zeta omega. The row asks the solver for the
 * relative velocity v1 at the end of the step, with the impulse clamped to maxTorque * h. So:
 *   - the response is the same for a hand and for a thigh (it is set in Hz, not in N m / rad);
 *   - it is stable for any stiffness and any time step;
 *   - the two bodies get equal and opposite torques: the body cannot push itself around without
 *     touching something (no hidden force on the root);
 *   - maxTorque is the strength of the muscle: a push stronger than that bends the joint.
 *
 * That is the rigid form. The rows are written soft instead (kDriveSoft > 0): a soft constraint
 * (constraint force mixing) whose spring and damper are k and c scaled by kDriveSoft into a torque
 * per radian and per radian per second. A muscle then pulls with a torque, as a real one does (a
 * light hand answers faster than a heavy thigh), and a row the solver cannot meet at once gives
 * like a spring instead of fighting the rows around it: a leg carrying the body passes its weight
 * through a chain of joints and contacts, and rigid rows there made the feet creep and the knees
 * sag with more solver iterations, not less.
 *
 * Limits are swing-twist: the child's X axis must stay inside an elliptical cone around the
 * parent frame's X axis (half angles swingY about Y and swingZ about Z) and the twist about X
 * inside [twistLo, twistHi]. A hinge keeps the frames' Z axes together and limits the angle
 * about Z. Limit rows are one-sided and speculative (they stop a fast limb at the limit instead
 * of letting it through for one step).
 */

#include <btBulletDynamicsCommon.h>

#include "physics/PhysicsWorld.h"

namespace loco {

// Muscle rows as soft constraints (see above); 0 = the rigid implicit spring.
inline constexpr float kDriveSoft = 2.0f;

class MuscleConstraint : public btTypedConstraint {
   public:
    // Not one of Bullet's types: the debug drawer leaves it alone.
    static constexpr btTypedConstraintType kType = MAX_CONSTRAINT_TYPE;

    MuscleConstraint(btRigidBody& a, btRigidBody& b, const btTransform& frameA, const btTransform& frameB, const JointDesc& desc);

    void     getInfo1(btConstraintInfo1* info) override;
    void     getInfo2(btConstraintInfo2* info) override;
    void     setParam(int, btScalar, int) override {}
    btScalar getParam(int, int) const override { return 0; }

    // Child frame in the parent frame, and how far the joint is past its limits right now.
    glm::quat Relative() const;
    JointState State() const;

    btTransform frameA, frameB;  // in each body's local space
    JointDesc   desc;
    JointDrive  drive;
    bool        enabled = true;

    // Warm start (see WarmJointSolver): which kind each row written this substep is, and the
    // impulse each kind of row ended the last substep with.
    enum RowKind : unsigned char { kDriveX, kDriveY, kDriveZ, kLimitSwing, kLimitTwist, kLockX, kLockY, kLinX, kLinY, kLinZ, kLimitSide, kRowKinds };
    static constexpr int kMaxRows = 11;
    unsigned char        rowKind[kMaxRows] = {};
    float                warm[kRowKinds]   = {};
    unsigned             warmTick          = 0;  // the solve those impulses came from
    float                lastFps           = 240.0f;  // substep rate of the last solve (impulse * fps = torque)

   private:
    // Filled by getInfo1 (body state at the start of the step), used by getInfo2.
    struct Cache {
        btQuaternion qa, qb;          // world rotation of each joint frame
        btVector3    pa, pb;          // world position of each pivot
        int          rows = 0;
        bool         drive = false;
        // Limits: distance to the limit (negative when past it) and the row axis (world), for the
        // swing cone, the twist (or hinge) angle.
        float        swingDist = 1e9f, twistDist = 1e9f;
        btVector3    swingAxis{0, 0, 0}, twistAxis{0, 0, 0};
        float        sideDist = 1e9f;  // boxSwing: swingDist / swingAxis are the bend's, these the play's
        btVector3    sideAxis{0, 0, 0};
        float        twistSign = 1.0f;  // +1: the lower bound is the near one (the angle must not decrease)
        float        angle = 0.0f;      // hinge angle about Z
    } c_;
    void Measure();
};

/**
 * Bullet's sequential impulse solver, with the muscle joints warm started.
 *
 * Bullet starts every contact from the impulse it ended the last substep with, but every joint
 * from zero. A body standing on its feet carries its weight through a chain of seven joints (foot,
 * shin, thigh, pelvis, spine, chest, neck): starting from zero, the solver needs dozens of
 * iterations each substep only to pass the weight down the chain again, and with fewer the chain
 * gives a little every substep (a statue on its feet sinks, slides and falls in a few seconds).
 * Here each muscle joint row starts from the impulse the same kind of row ended the last substep
 * with, so the iterations only have to correct what changed.
 */
class WarmJointSolver : public btSequentialImpulseConstraintSolver {
   public:
    float factor         = 1.0f;  // share of the last impulse the next substep starts from
    float frictionFactor = 1.0f;  // the same for contact friction

    void     prepareSolve(int, int) override { ++tick_; }
    btScalar solveGroupCacheFriendlySetup(btCollisionObject** bodies, int numBodies, btPersistentManifold** manifolds, int numManifolds, btTypedConstraint** constraints, int numConstraints, const btContactSolverInfo& info, btIDebugDraw* draw) override;
    btScalar solveGroupCacheFriendlyFinish(btCollisionObject** bodies, int numBodies, const btContactSolverInfo& info) override;

   private:
    unsigned tick_ = 1;
    void     WarmFriction(const btContactSolverInfo& info);
    // Visit the muscle joint rows of this solve: fn(row, joint, row index within the joint).
    template <class Fn>
    void EachMuscleRow(Fn&& fn);
};

}  // namespace loco
