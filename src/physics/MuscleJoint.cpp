#include "physics/MuscleJoint.h"

#include <algorithm>
#include <cstdlib>
#include <iterator>

namespace loco {

namespace {

btVector3    Bv(const glm::vec3& v) { return btVector3(v.x, v.y, v.z); }
glm::vec3    Gv(const btVector3& v) { return glm::vec3(v.x(), v.y(), v.z()); }
glm::quat    Gq(const btQuaternion& q) { return glm::quat(q.w(), q.x(), q.y(), q.z()); }
const glm::vec3 kAxisX{1.0f, 0.0f, 0.0f}, kAxisY{0.0f, 1.0f, 0.0f}, kAxisZ{0.0f, 0.0f, 1.0f};

// Signed angle of the twist of q about X (or Z for a hinge), in (-pi, pi].
float TwistAngle(const glm::quat& q, const glm::vec3& axis) {
    glm::quat t = QuatAbs(TwistAbout(q, axis));
    return WrapAngle(2.0f * std::atan2(glm::dot(glm::vec3(t.x, t.y, t.z), axis), t.w));
}

// Rows are written straight into the solver's arrays (rowskip apart).
struct Rows {
    btTypedConstraint::btConstraintInfo2* info;
    unsigned char*                         kind;  // of each row, for the warm start
    int                                    n = 0;
    btScalar* At(btScalar* base, int row) const { return base + row * info->rowskip; }
    // Angular row: J v = s * (wB - wA) . axis.
    int Angular(unsigned char k, const btVector3& axis, float s, btScalar error, btScalar lo, btScalar hi) {
        int r   = n++;
        kind[r] = k;
        btScalar* j1 = At(info->m_J1angularAxis, r);
        btScalar* j2 = At(info->m_J2angularAxis, r);
        for (int k = 0; k < 3; ++k) {
            j1[k] = -s * axis[k];
            j2[k] = s * axis[k];
        }
        *At(info->m_constraintError, r) = error;
        *At(info->m_lowerLimit, r)      = lo;
        *At(info->m_upperLimit, r)      = hi;
        *At(info->cfm, r)               = 0;
        return r;
    }
};

}  // namespace

MuscleConstraint::MuscleConstraint(btRigidBody& a, btRigidBody& b, const btTransform& fa, const btTransform& fb, const JointDesc& d)
    : btTypedConstraint(kType, a, b), frameA(fa), frameB(fb), desc(d) {
    setOverrideNumSolverIterations(desc.iterations);
}

void MuscleConstraint::Measure() {
    const btTransform wa = m_rbA.getCenterOfMassTransform() * frameA;
    const btTransform wb = m_rbB.getCenterOfMassTransform() * frameB;
    c_.qa                = wa.getRotation();
    c_.qb                = wb.getRotation();
    c_.pa                = wa.getOrigin();
    c_.pb                = wb.getOrigin();
    JointMeasure jm      = MeasureJoint(desc, Gq(c_.qa), Gq(c_.qb));
    c_.angle             = jm.angle;
    c_.swingDist         = jm.swingDist;
    c_.twistDist         = jm.twistDist;
    c_.twistSign         = jm.twistSign;
    c_.swingAxis         = Bv(jm.swingAxis);
    c_.twistAxis         = Bv(jm.twistAxis);
    c_.sideDist          = 1e9f;
    if (desc.boxSwing && !desc.hinge) {
        c_.swingDist = jm.flexDist;
        c_.swingAxis = Bv(jm.flexAxis);
        c_.sideDist  = jm.sideDist;
        c_.sideAxis  = Bv(jm.sideAxis);
    }
}

JointMeasure MeasureJoint(const JointDesc& desc, const glm::quat& qa, const glm::quat& qb) {
    JointMeasure    m;
    const glm::quat rel = glm::conjugate(qa) * qb;
    if (desc.hinge) {
        glm::vec3 x = glm::conjugate(qa) * (qb * kAxisX);
        m.angle     = std::atan2(x.y, x.x);
        float lo = m.angle - desc.lo, hi = desc.hi - m.angle;
        m.twistSign = lo < hi ? 1.0f : -1.0f;
        m.twistDist = std::min(lo, hi);
        m.twistAxis = qa * kAxisZ;
        m.swingDist = 1e9f;
        m.offAxis   = std::acos(std::clamp(glm::dot(qa * kAxisZ, qb * kAxisZ), -1.0f, 1.0f));
        return m;
    }
    // Swing: the angle between the two X axes, about the axis that turns one into the other.
    glm::vec3 xa = qa * kAxisX, xb = qb * kAxisX;
    float     alpha = std::acos(std::clamp(glm::dot(xa, xb), -1.0f, 1.0f));
    glm::vec3 cr    = glm::cross(xa, xb);
    float     s     = glm::length(cr);
    glm::vec3 u     = s > 1e-6f ? cr / s : qa * kAxisY;
    glm::vec3 uA    = glm::conjugate(qa) * u;  // (0, y, z): which way the cone is being left
    float     ly = std::max(desc.swingY, 1e-3f), lz = std::max(desc.swingZ, 1e-3f);
    float     amax = 1.0f / std::sqrt((uA.y / ly) * (uA.y / ly) + (uA.z / lz) * (uA.z / lz) + 1e-12f);
    m.swing        = alpha;
    m.swingDir     = glm::vec2(uA.y, uA.z);
    m.swingDist    = amax - alpha;
    m.swingAxis    = u;
    if (desc.boxSwing) {
        // The bend (about Y: X goes towards -Z) and the play across it (about Z: X goes towards +Y),
        // each against its own bound. Turning about Y changes the bend alone; turning about X x Y
        // changes the play alone.
        const glm::vec3 x  = glm::conjugate(qa) * xb;
        const float     ty = std::atan2(-x.z, x.x), tz = std::asin(std::clamp(x.y, -1.0f, 1.0f));
        const glm::vec3 yW = qa * kAxisY;
        m.flexDist         = desc.swingY - std::abs(ty);
        m.flexAxis         = yW * (ty >= 0.0f ? 1.0f : -1.0f);
        m.sideDist         = desc.swingZ - std::abs(tz);
        m.sideAxis         = SafeNormalize(glm::cross(xb, yW), qa * kAxisZ) * (tz >= 0.0f ? 1.0f : -1.0f);
        m.swingDist        = std::min(m.flexDist, m.sideDist);
    }
    // Twist about X.
    float tw    = TwistAngle(rel, kAxisX);
    float lo    = tw - desc.twistLo, hi = desc.twistHi - tw;
    m.twistSign = lo < hi ? 1.0f : -1.0f;
    m.twistDist = std::min(lo, hi);
    glm::vec3 ta = xa + xb;
    m.twistAxis  = glm::length(ta) > 1e-4f ? glm::normalize(ta) : xa;
    m.angle      = tw;
    return m;
}

glm::quat ClampToLimits(const JointDesc& desc, const glm::quat& relative, float margin) {
    const glm::quat q = glm::normalize(relative);
    if (desc.angularOnly) return q;
    if (desc.hinge) {
        const glm::vec3 x  = q * kAxisX;
        float           lo = desc.lo + margin, hi = desc.hi - margin;
        if (lo > hi) lo = hi = 0.5f * (desc.lo + desc.hi);
        return glm::angleAxis(std::clamp(std::atan2(x.y, x.x), lo, hi), kAxisZ);
    }
    // Swing-twist: q = swing * twist, the twist about X.
    float lo = desc.twistLo + margin, hi = desc.twistHi - margin;
    if (lo > hi) lo = hi = 0.5f * (desc.twistLo + desc.twistHi);
    const glm::quat twist = glm::angleAxis(std::clamp(TwistAngle(q, kAxisX), lo, hi), kAxisX);
    glm::vec3       x     = q * kAxisX;  // where the swing takes X
    if (desc.boxSwing) {
        const float ly = std::max(desc.swingY - margin, 0.0f), lz = std::max(desc.swingZ - margin, 0.0f);
        const float ty = std::clamp(std::atan2(-x.z, x.x), -ly, ly), tz = std::clamp(std::asin(std::clamp(x.y, -1.0f, 1.0f)), -lz, lz);
        x              = glm::vec3(std::cos(tz) * std::cos(ty), std::sin(tz), -std::cos(tz) * std::sin(ty));
    } else {
        const float alpha = std::acos(std::clamp(x.x, -1.0f, 1.0f));
        const glm::vec3 u = glm::cross(kAxisX, x);
        const float     s = glm::length(u);
        if (s > 1e-6f) {
            const float ly = std::max(desc.swingY, 1e-3f), lz = std::max(desc.swingZ, 1e-3f);
            const float uy = u.y / s, uz = u.z / s;
            const float amax = std::max(1.0f / std::sqrt((uy / ly) * (uy / ly) + (uz / lz) * (uz / lz) + 1e-12f) - margin, 0.0f);
            if (alpha > amax) x = glm::angleAxis(amax, u / s) * kAxisX;
        }
    }
    return glm::normalize(FromTo(kAxisX, x) * twist);
}

void MuscleConstraint::getInfo1(btConstraintInfo1* info) {
    info->nub = 0;
    if (!enabled || (m_rbA.getInvMass() == 0.0f && m_rbB.getInvMass() == 0.0f)) {
        info->m_numConstraintRows = 0;
        c_.rows                   = 0;
        return;
    }
    Measure();
    c_.drive = drive.maxTorque > 0.0f;
    if (desc.angularOnly) {
        c_.rows                   = c_.drive ? 3 : 0;
        info->m_numConstraintRows = c_.rows;
        return;
    }
    int rows = 3;
    if (desc.hinge) rows += 2;
    if (c_.swingDist < desc.limitMargin) ++rows;
    if (c_.sideDist < desc.limitMargin) ++rows;
    if (c_.twistDist < desc.limitMargin) ++rows;
    if (c_.drive) rows += desc.hinge ? 1 : 3;
    info->m_numConstraintRows = rows;
    c_.rows                   = rows;
}

void MuscleConstraint::getInfo2(btConstraintInfo2* info) {
    if (c_.rows == 0) return;
    const btScalar fps = info->fps, h = 1.0f / fps;
    lastFps            = static_cast<float>(fps);
    const btTransform& ta = m_rbA.getCenterOfMassTransform();
    const btTransform& tb = m_rbB.getCenterOfMassTransform();
    const glm::quat    qa = Gq(c_.qa), qb = Gq(c_.qb);
    const glm::vec3    wRel = Gv(m_rbB.getAngularVelocity() - m_rbA.getAngularVelocity());
    Rows               rw{info, rowKind};

    // --- Muscle -------------------------------------------------------------------------
    // First, so the limits and the bone connection have the last word in every iteration.
    if (c_.drive) {
        const float k = drive.stiffness, c = drive.damping;
        const float den  = 1.0f + h * c + h * h * k;
        const float maxI = drive.maxTorque * h;
        auto row = [&](unsigned char kind, const glm::vec3& e, float theta, float v0, float vt, float mi) {
            const btVector3 eb = Bv(e);
            if (kDriveSoft <= 0.0f) {
                rw.Angular(kind, eb, 1.0f, vt + ((v0 - vt) + h * k * theta) / den, -mi, mi);
                return;
            }
            const float kp = k * kDriveSoft, cp = c * kDriveSoft, a = h * (h * kp + cp);
            const float jmj = eb.dot(m_rbA.getInvInertiaTensorWorld() * eb) + eb.dot(m_rbB.getInvInertiaTensorWorld() * eb);
            const int   r   = rw.Angular(kind, eb, 1.0f, a > 0.0f ? (kp * theta + cp * vt) / (h * kp + cp) : 0.0f, -mi, mi);
            *rw.At(info->cfm, r) = a > 0.0f && jmj > 0.0f ? 1.0f / (a * jmj) : 1e9f;
        };
        if (desc.hinge) {
            glm::vec3 z     = qa * kAxisZ;
            float     theta = WrapAngle(TwistAngle(drive.target, kAxisZ) - c_.angle);
            row(kDriveZ, z, theta, glm::dot(z, wRel), drive.targetVel.z, maxI);
        } else {
            const glm::quat rel   = glm::conjugate(qa) * qb;
            const glm::vec3 theta = qa * QuatToScaledAxis(drive.target * glm::conjugate(rel));  // world
            const glm::vec3 vt    = qa * drive.targetVel;
            const glm::vec3 axes[3] = {kAxisX, kAxisY, kAxisZ};
            for (int k3 = 0; k3 < 3; ++k3) {
                glm::vec3 e = qa * axes[k3];
                row(static_cast<unsigned char>(kDriveX + k3), e, glm::dot(e, theta), glm::dot(e, wRel), glm::dot(e, vt), maxI * drive.axisShare[k3]);
            }
        }
    }

    if (desc.angularOnly) return;

    // --- Limits ---------------------------------------------------------------------------
    // Past a limit the joint is brought back at a share of the error per step, but never faster than
    // limitRecover: a body that takes over from a clip pose outside its limits (hand-keyed clips
    // have them) eases back in instead of being kicked (0.5 rad out used to mean 36 rad/s; now 8).
    auto limitError = [&](float dist) { return dist >= 0.0f ? -dist * fps : std::min(-dist * fps * desc.limitErp, desc.limitRecover); };
    if (c_.swingDist < desc.limitMargin) rw.Angular(kLimitSwing, c_.swingAxis, -1.0f, limitError(c_.swingDist), 0.0f, SIMD_INFINITY);
    if (c_.sideDist < desc.limitMargin) rw.Angular(kLimitSide, c_.sideAxis, -1.0f, limitError(c_.sideDist), 0.0f, SIMD_INFINITY);
    if (c_.twistDist < desc.limitMargin) rw.Angular(kLimitTwist, c_.twistAxis, c_.twistSign, limitError(c_.twistDist), 0.0f, SIMD_INFINITY);
    if (desc.hinge) {
        // Keep the two Z axes together: two rows about the axes across the hinge.
        glm::vec3 zA = qa * kAxisZ, zB = qb * kAxisZ;
        glm::vec3 e  = glm::cross(zB, zA);
        rw.Angular(kLockX, Bv(qa * kAxisX), 1.0f, fps * desc.lockErp * glm::dot(e, qa * kAxisX), -SIMD_INFINITY, SIMD_INFINITY);
        rw.Angular(kLockY, Bv(qa * kAxisY), 1.0f, fps * desc.lockErp * glm::dot(e, qa * kAxisY), -SIMD_INFINITY, SIMD_INFINITY);
    }

    // --- The bones stay together ------------------------------------------------------------
    {
        const btVector3 a1 = c_.pa - ta.getOrigin(), a2 = c_.pb - tb.getOrigin();
        const btScalar  k  = fps * desc.linearErp;
        for (int j = 0; j < 3; ++j) {
            int r         = rw.n++;
            rowKind[r]    = static_cast<unsigned char>(kLinX + j);
            btScalar* l1 = rw.At(info->m_J1linearAxis, r);
            btScalar* l2 = rw.At(info->m_J2linearAxis, r);
            btScalar* j1 = rw.At(info->m_J1angularAxis, r);
            btScalar* j2 = rw.At(info->m_J2angularAxis, r);
            l1[0] = l1[1] = l1[2] = 0;
            l2[0] = l2[1] = l2[2] = 0;
            l1[j] = 1;
            l2[j] = -1;
            // Rows of skew(-a1) and skew(a2): J v = (vA + wA x a1) - (vB + wB x a2) along axis j.
            btVector3 r1[3], r2[3];
            (-a1).getSkewSymmetricMatrix(&r1[0], &r1[1], &r1[2]);
            a2.getSkewSymmetricMatrix(&r2[0], &r2[1], &r2[2]);
            for (int q = 0; q < 3; ++q) {
                j1[q] = r1[j][q];
                j2[q] = r2[j][q];
            }
            *rw.At(info->m_constraintError, r) = k * (c_.pb[j] - c_.pa[j]);
            *rw.At(info->m_lowerLimit, r)      = -SIMD_INFINITY;
            *rw.At(info->m_upperLimit, r)      = SIMD_INFINITY;
            *rw.At(info->cfm, r)               = 0;
        }
    }
    btAssert(rw.n == c_.rows);
}

glm::quat MuscleConstraint::Relative() const {
    const btTransform wa = m_rbA.getCenterOfMassTransform() * frameA;
    const btTransform wb = m_rbB.getCenterOfMassTransform() * frameB;
    return glm::normalize(glm::conjugate(Gq(wa.getRotation())) * Gq(wb.getRotation()));
}

JointState MuscleConstraint::State() const {
    MuscleConstraint* self = const_cast<MuscleConstraint*>(this);
    Cache             keep = c_;
    self->Measure();
    JointState s;
    s.relative   = glm::normalize(glm::conjugate(Gq(c_.qa)) * Gq(c_.qb));
    s.angle      = c_.angle;
    s.swingLeft  = desc.hinge ? 0.0f : std::min(c_.swingDist, c_.sideDist);
    s.twistLeft  = c_.twistDist;
    s.overLimit  = std::max({0.0f, -c_.twistDist, desc.hinge ? 0.0f : -std::min(c_.swingDist, c_.sideDist)});
    s.separation = (c_.pb - c_.pa).length();
    if (enabled) {
        s.driveTorque    = glm::vec3(warm[kDriveX], warm[kDriveY], warm[kDriveZ]) * lastFps;
        s.limitTorque[0] = warm[kLimitSwing] * lastFps;
        s.limitTorque[1] = warm[kLimitTwist] * lastFps;
    }
    self->c_     = keep;
    return s;
}

// --- Warm start ----------------------------------------------------------------------------------

template <class Fn>
void WarmJointSolver::EachMuscleRow(Fn&& fn) {
    // A joint's rows sit together in the pool, in the order its getInfo2 wrote them.
    const btTypedConstraint* last = nullptr;
    int                      row  = 0;
    for (int i = 0; i < m_tmpSolverNonContactConstraintPool.size(); ++i) {
        btSolverConstraint& c  = m_tmpSolverNonContactConstraintPool[i];
        auto*               tc = static_cast<btTypedConstraint*>(c.m_originalContactPoint);
        row                    = tc == last ? row + 1 : 0;
        last                   = tc;
        if (tc->getConstraintType() == MuscleConstraint::kType && row < MuscleConstraint::kMaxRows) fn(c, *static_cast<MuscleConstraint*>(tc), row);
    }
}

btScalar WarmJointSolver::solveGroupCacheFriendlySetup(btCollisionObject** bodies, int numBodies, btPersistentManifold** manifolds, int numManifolds, btTypedConstraint** constraints, int numConstraints, const btContactSolverInfo& info, btIDebugDraw* draw) {
    btScalar r = btSequentialImpulseConstraintSolver::solveGroupCacheFriendlySetup(bodies, numBodies, manifolds, numManifolds, constraints, numConstraints, info, draw);
    EachMuscleRow([&](btSolverConstraint& c, MuscleConstraint& m, int row) {
        // A soft row: Bullet steps it as if it were rigid (its effective mass leaves the softness
        // out), which overshoots by 1 + cfm and diverges once cfm passes 1. Scale the step back.
        if (c.m_cfm > 0) {
            const btScalar s = 1 / (1 + c.m_cfm);
            c.m_rhs *= s;
            c.m_jacDiagABInv *= s;
            c.m_cfm *= s;
        }
        if (factor <= 0.0f || m.warmTick + 1 != tick_) return;  // not solved last substep (new, disabled or asleep)
        btScalar w = std::clamp(btScalar(m.warm[m.rowKind[row]] * factor), c.m_lowerLimit, c.m_upperLimit);
        if (w == 0) return;
        // As the solver applies a row's impulse (both bodies, same sign: the Jacobian carries it).
        c.m_appliedImpulse = w;
        btSolverBody& a    = m_tmpSolverBodyPool[c.m_solverBodyIdA];
        btSolverBody& b    = m_tmpSolverBodyPool[c.m_solverBodyIdB];
        a.internalApplyImpulse(c.m_contactNormal1 * a.internalGetInvMass(), c.m_angularComponentA, w);
        b.internalApplyImpulse(c.m_contactNormal2 * b.internalGetInvMass(), c.m_angularComponentB, w);
    });
    WarmFriction(info);
    return r;
}

void WarmJointSolver::WarmFriction(const btContactSolverInfo& info) {
    // Bullet warm starts the push of every contact but not its friction, so a foot holding a
    // sideways load starts each substep from no grip and slips a little before it catches up. With
    // fixed friction axes (they only depend on the normal) last substep's friction is the right
    // first guess; within the cone of the warm push.
    const int need = SOLVER_USE_WARMSTARTING | SOLVER_DISABLE_VELOCITY_DEPENDENT_FRICTION_DIRECTION;
    if (frictionFactor <= 0.0f || (info.m_solverMode & need) != need) return;
    const int dirs = info.m_solverMode & SOLVER_USE_2_FRICTION_DIRECTIONS ? 2 : 1;
    for (int i = 0; i < m_tmpSolverContactConstraintPool.size(); ++i) {
        const btSolverConstraint& n     = m_tmpSolverContactConstraintPool[i];
        const auto*               cp    = static_cast<const btManifoldPoint*>(n.m_originalContactPoint);
        const btScalar            limit = n.m_friction * btScalar(n.m_appliedImpulse);
        for (int d = 0; d < dirs; ++d) {
            btSolverConstraint& f = m_tmpSolverContactFrictionConstraintPool[n.m_frictionIndex + d];
            const btScalar      w = std::clamp(btScalar((d ? cp->m_appliedImpulseLateral2 : cp->m_appliedImpulseLateral1) * frictionFactor), -limit, limit);
            if (w == 0) continue;
            f.m_appliedImpulse = w;
            btSolverBody& a    = m_tmpSolverBodyPool[f.m_solverBodyIdA];
            btSolverBody& b    = m_tmpSolverBodyPool[f.m_solverBodyIdB];
            a.internalApplyImpulse(f.m_contactNormal1 * a.internalGetInvMass(), f.m_angularComponentA, w);
            b.internalApplyImpulse(f.m_contactNormal2 * b.internalGetInvMass(), f.m_angularComponentB, w);
        }
    }
}

btScalar WarmJointSolver::solveGroupCacheFriendlyFinish(btCollisionObject** bodies, int numBodies, const btContactSolverInfo& info) {
    EachMuscleRow([&](btSolverConstraint& c, MuscleConstraint& m, int row) {
        if (m.warmTick != tick_) {
            std::fill(std::begin(m.warm), std::end(m.warm), 0.0f);
            m.warmTick = tick_;
        }
        m.warm[m.rowKind[row]] = static_cast<float>(c.m_appliedImpulse);
    });
    return btSequentialImpulseConstraintSolver::solveGroupCacheFriendlyFinish(bodies, numBodies, info);
}

}  // namespace loco
