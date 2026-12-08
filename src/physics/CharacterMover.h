#pragma once
/**
 * CharacterMover - Kinematic capsule controller ("floating capsule").
 *
 * The collision capsule covers the body from step height up to the head; the legs are a ground
 * probe underneath it. That lets the character walk over kerbs, stairs and rubble without the
 * capsule catching on edges, and gives a ground height that changes smoothly, which the foot IK
 * then refines per foot.
 *
 * Crouched, the knees and the leading foot are well ahead of the feet's point and the seat a little
 * behind (capsule_fits_body: 0.64 m ahead, 0.21 m behind); sprinting, the head leans 0.5 m ahead. A
 * second capsule as tall, ahead along the facing (Fit), meets a wall before they do; turned or
 * crouched facing a wall, the body goes back to make room.
 */

#include "physics/PhysicsWorld.h"

namespace loco {

struct MoverConfig {
    float radius       = 0.30f;
    float height       = 1.80f;   // standing
    float crouchHeight = 1.25f;
    float crouchAhead  = 0.36f;   // m: crouched, the knees' capsule this far ahead of the feet's (the leading foot at 0.64 ahead, 0.20 aside)
    float leanAhead    = 0.20f;   // m: sprinting (6 m/s), the capsule ahead for the leaning head (0.50 m ahead of the feet)
    // ... and its radius: the crouched feet are spread (0.33 m to either side); two capsules of the
    // standing radius would leave them out where the two meet.
    float kneesRadius  = 0.33f;
    float stepHeight   = 0.38f;   // highest step walked over without jumping
    float maxSlopeDeg  = 46.0f;   // steeper ground is not walkable
    float gravity      = -22.0f;  // game gravity: snappier than 9.81, like most action games
    float pushStrength = 1.0f;    // how hard the character shoves dynamic props
    float mass         = 80.0f;
};

class CharacterMover {
   public:
    void Init(PhysicsWorld* world, const MoverConfig& config, const glm::vec3& feet, int ownerId);
    void Shutdown();

    // Moves by a horizontal velocity; vertical motion is handled internally.
    void Move(const glm::vec3& horizontalVelocity, float dt);
    void Jump(float height);
    // Off the ground: the speed up (+) or down it goes on at from now (what the mover itself does not
    // know of slows or lifts it: water braking a fall). On the ground it does nothing.
    void SetVerticalSpeed(float vy);
    void Teleport(const glm::vec3& feet);
    void SetCrouched(bool crouched);
    // Every tick: the knees' capsule follows the facing (crouched), or comes back in (standing).
    void Fit(const glm::vec3& facing, float dt);
    bool CanStand() const;
    // How deep the world (walls, props, cars) would be inside the capsule standing at `feet`: m, 0 when
    // there is room for it.
    float Penetration(const glm::vec3& feet) const;
    void SetEnabled(bool enabled);  // disabled while ragdolled
    // Swimming: no gravity and no ground, the capsule goes every way (MoveFree), and it is a shorter
    // one about the body lying in the water (from swimLow to swimHigh over the feet's point, the
    // root under the hips), with the second capsule (Fit) out ahead for the head.
    void SetSwimming(bool on);
    bool Swimming() const { return swimming_; }
    // Moves by a velocity every way, colliding and sliding along what it meets (floor, walls, a
    // deck overhead). Swimming only.
    void MoveFree(const glm::vec3& velocity, float dt);
    // The last MoveFree met something under the body (the bottom) or over it.
    bool TouchedBelow() const { return touchBelow_; }
    bool TouchedAbove() const { return touchAbove_; }
    static constexpr float kSwimLow = 0.5f, kSwimHigh = 1.6f, kSwimAhead = 0.35f;

    const glm::vec3& Feet() const { return feet_; }                // smoothed ground contact point
    glm::vec3        Velocity() const { return velocity_; }        // actual, after collisions
    bool             Grounded() const { return grounded_; }
    float            AirTime() const { return airTime_; }
    const glm::vec3& GroundNormal() const { return groundNormal_; }
    float            VerticalSpeed() const { return vy_; }
    float            LandingSpeed() const { return landingSpeed_; }  // downward speed at the last landing
    bool             JustLanded() const { return justLanded_; }
    bool             Crouched() const { return crouched_; }
    float            CurrentHeight() const { return crouched_ ? cfg_.crouchHeight : cfg_.height; }
    int              BodyId() const { return body_; }
    const MoverConfig& Config() const { return cfg_; }
    float            BlockedFraction() const { return blocked_; }  // 0 free .. 1 pushing straight into a wall
    int              BlockedBody() const { return blockedBody_; }  // ... the body the last move first ran into (-1: none)
    const BodyTag&   BlockedBy() const { return blockedBy_; }      // ... and what it is
    const glm::vec3& Ahead() const { return ahead_; }  // the knees' capsule from the feet's (flat; nought standing)
    float            KneesRadius() const;                // ... its radius (grows from the standing one as it comes out)

   private:
    glm::vec3 CapsuleCentre(const glm::vec3& feet) const;
    float     CapsuleSegment() const;  // distance between the capsule's sphere centres
    void      SyncBody();

    PhysicsWorld* world_ = nullptr;
    MoverConfig   cfg_;
    glm::vec3     feet_{0.0f}, velocity_{0.0f}, groundNormal_{0.0f, 1.0f, 0.0f}, ahead_{0.0f};
    float         vy_ = 0.0f, airTime_ = 0.0f, landingSpeed_ = 0.0f, jumpGrace_ = 0.0f, blocked_ = 0.0f;
    bool          grounded_ = true, justLanded_ = false, crouched_ = false, enabled_ = true;
    bool          swimming_ = false, touchBelow_ = false, touchAbove_ = false;
    int           body_ = -1, owner_ = -1;
    BodyTag       blockedBy_;
    int           blockedBody_ = -1;
};

}  // namespace loco
