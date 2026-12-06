#pragma once
/**
 * Pendulum - a thing hanging on the body that swings as the body moves under it: a long gun on
 * its strap on the back, a pistol in its holster on the belt.
 *
 * It hangs from a point (a swivel, a belt loop) as a damped pendulum: a point at its centre of
 * mass held at its distance from that point. Everything is worked out in the frame of the bone
 * that carries it (bind-pose character space carried by that bone), so a body that runs, turns
 * or falls drags it along without flinging it, and a body moved far in one tick (a teleport)
 * takes it with it as it was. In that frame it feels:
 *   - the carrying point's speeding up and slowing down (a share of it: what it hangs on gives),
 *   - a share of the frame's turn it does not follow at once (it lags, swings out),
 *   - gravity beyond the frame's upright (it lies as it should on a body standing up; leaning
 *     over, it swings off the body),
 *   - a spring back to its lie (a strap, a holster's hold) and a loss of speed (cloth, leather).
 * What it lies on stops it going in, how far it may swing out or to the side is limited (the
 * speed into a stop comes back a little), and capsules on bones (a thigh, the hips) knock it out
 * of their way. The point it hangs from rides a stiff short spring (the strap's stretch): it
 * bounces a little at each step.
 */

#include <vector>

#include "anim/Skeleton.h"
#include "core/Math.h"

namespace loco {

// A capsule on a bone: its ends in the bone's frame.
struct BoneCapsule {
    int       bone = -1;
    glm::vec3 a{0.0f}, b{0.0f};
    float     radius = 0.05f;
};

struct PendulumDesc {
    int       bone = -1;          // what carries it
    Xform     restBind;           // it at rest, in character space at the bind pose
    glm::vec3 pivot{0.0f};        // where it hangs from, in its own frame
    glm::vec3 centre{0.0f};       // its centre of mass, in its own frame
    glm::vec3 away{0.0f, 0.0f, -1.0f};  // character space: off what it lies on, at its lie
    float     lieHz      = 0.8f;   // the pull back to its lie, off what it lies on
    float     sideHz     = -1.0f;  // ... and to the side (a strap round the body holds that more): lieHz if < 0
    float     gravity    = 1.0f;   // of gravity beyond the frame's upright it feels (what holds it to the body takes the rest)
    float     damping    = 2.2f;   // 1/s, of its speed against the frame
    float     inertia    = 0.85f;  // of the carrying point's acceleration it feels
    float     turnFollow = 0.8f;   // of the frame's turn it turns with at once
    float     outMin     = -0.02f; // rad: into what it lies on (a little give in the clothes)
    float     outMax     = 0.55f;  // rad: off it
    float     outSoft    = 0.0f;   // rad: before outMax, what holds it off goes tight over this much (0: a stop)
    float     sideMax    = 0.33f;  // rad, either way
    float     bounce     = 0.15f;  // of the speed into a stop that comes back
    float     giveHz     = 3.2f;   // the hanging point on its spring
    float     giveRatio  = 0.3f;
    float     giveMost   = 0.02f;  // m
    float     halfWidth  = 0.028f; // its half thickness (what knocks it is kept this far off)
    std::vector<BoneCapsule> knock;    // what knocks it
    std::vector<glm::vec3>   knockAt;  // the points on it they knock, in its own frame
    // Its shape (triangles, three corners each, in its own frame), the way it faces what it lies
    // on (its own frame), and the bones whose skin it lies on: the skin as skinned keeps it out,
    // `skinGap` off. None: only the stops and what knocks it.
    std::vector<glm::vec3> shape;
    glm::vec3              shapeIn{1.0f, 0.0f, 0.0f};
    std::vector<int>       skinBones;
    float                  skinGap = 0.003f;
    // The bones of a body standing (character space) its lie is fitted on (RestInto); the bind
    // pose if none.
    std::vector<Xform>     fitPose;
};

// A shape flattened along a direction: for each 1 cm cell across it, how far its faces reach
// along that direction (the face on what it lies on: `hi`).
struct ShapeDepth {
    glm::vec3          in{1.0f, 0.0f, 0.0f}, u{0.0f, 1.0f, 0.0f}, v{0.0f, 0.0f, 1.0f};
    float              u0 = 0.0f, v0 = 0.0f, cell = 0.01f;
    int                nu = 0, nv = 0;
    std::vector<float> hi;  // -1e9 where the shape is not

    void  Build(const std::vector<glm::vec3>& triangles, const glm::vec3& in);
    bool  Empty() const { return nu == 0; }
    // How far a point (the shape's frame) is past its face on what it lies on (+ = inside it),
    // and where on that face; false off its outline.
    bool  Into(const glm::vec3& p, float& depth, glm::vec3& face) const;
};

class Pendulum {
   public:
    void Setup(const Skeleton& sk, const PendulumDesc& desc);
    bool Ready() const { return ready_; }
    const Skeleton*     For() const { return sk_; }
    const PendulumDesc& Desc() const { return d_; }

    // Bind-pose character space carried by the carrying bone, in the world.
    Xform Frame(const Xform& world, const std::vector<Xform>& globals) const;
    // One tick: `hung` while it hangs (otherwise it is let be and starts again from its lie);
    // `hold` eases it to its lie (a hand is going for it).
    void  Step(float dt, const Xform& world, const std::vector<Xform>& globals, bool hung, bool hold);
    // Where it is now (its lie when it is not hanging).
    Xform Hung(const Xform& world, const std::vector<Xform>& globals) const;

    // The swing now, radians from the lie: off what it lies on, and to the side (+ = the side
    // that is cross(down along it, away)). How far the hanging point has given (m).
    float Out() const { return out_; }
    float Side() const { return side_; }
    float Give() const { return glm::length(give_); }
    int   Stops() const { return stops_; }    // what last tick's swing hit
    int   Resets() const { return resets_; }  // states gone bad, laid back at the lie
    // Last tick: the carrying point's acceleration as animated and as felt (m/s2), and how far the
    // frame turned (degrees).
    // How far its lie is into the skin of the body standing (PendulumDesc::fitPose), skinGap
    // included (m, + = in; -1 with no shape or skin).
    float RestInto() const { return restInto_; }
    int   SkinPoints() const { return static_cast<int>(skin_.size()); }
    float RawAccel() const { return rawAccel_; }
    float FeltAccel() const { return feltAccel_; }
    float FrameTurn() const { return frameTurn_; }
    // ... and in the frame, about the lie: what it felt (acceleration, gravity beyond upright, m/s2)
    // along (down it, off the body, to the side).
    glm::vec3 FeltLocal() const { return feltL_; }
    glm::vec3 GravityLocal() const { return gravL_; }

   private:
    const Skeleton* sk_    = nullptr;
    bool            ready_ = false;
    PendulumDesc    d_;
    Xform           boneBind_;
    glm::vec3       pivotBind_{0.0f}, restDir_{0.0f, -1.0f, 0.0f}, outDir_{0.0f, 0.0f, -1.0f}, sideDir_{1.0f, 0.0f, 0.0f};
    float           arm_ = 0.3f;

    bool      swinging_ = false;
    glm::vec3 c_{0.0f}, cPrev_{0.0f};       // centre of mass from the hanging point, now and a substep ago (frame)
    glm::vec3 give_{0.0f}, giveVel_{0.0f};  // the hanging point's offset on its spring (frame)
    glm::vec3 pivotWas_[2]{};
    glm::vec3 velFelt_{0.0f};
    float     rawAccel_ = 0.0f, feltAccel_ = 0.0f, frameTurn_ = 0.0f;
    glm::vec3 feltL_{0.0f}, gravL_{0.0f};
    int       pivotSeen_ = 0;
    Xform     frameWas_;
    float     out_ = 0.0f, side_ = 0.0f;
    int       stops_ = 0, resets_ = 0;

    ShapeDepth              depth_;
    std::vector<SkinVertex> skin_;  // the skin points it may lie on
    std::vector<glm::vec3>  skinNow_;
    glm::vec3               lift_{0.0f};  // the hanging point held off the skin (frame), easing back
    float                   restInto_ = -1.0f;
};

}  // namespace loco
