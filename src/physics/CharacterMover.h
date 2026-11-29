#pragma once
/**
 * CharacterMover - Kinematic capsule controller ("floating capsule").
 *
 * The collision capsule covers the body from step height up to the head; the legs are a ground
 * probe underneath it. That lets the character walk over kerbs, stairs and rubble without the
 * capsule catching on edges, and gives a ground height that changes smoothly, which the foot IK
 * then refines per foot.
 */

#include "physics/PhysicsWorld.h"

namespace loco {

struct MoverConfig {
    float radius       = 0.30f;
    float height       = 1.80f;   // standing
    float crouchHeight = 1.25f;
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
    void Teleport(const glm::vec3& feet);
    void SetCrouched(bool crouched);
    bool CanStand() const;
    void SetEnabled(bool enabled);  // disabled while ragdolled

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

   private:
    glm::vec3 CapsuleCentre(const glm::vec3& feet) const;
    float     CapsuleSegment() const;  // distance between the capsule's sphere centres
    void      SyncBody();

    PhysicsWorld* world_ = nullptr;
    MoverConfig   cfg_;
    glm::vec3     feet_{0.0f}, velocity_{0.0f}, groundNormal_{0.0f, 1.0f, 0.0f};
    float         vy_ = 0.0f, airTime_ = 0.0f, landingSpeed_ = 0.0f, jumpGrace_ = 0.0f, blocked_ = 0.0f;
    bool          grounded_ = true, justLanded_ = false, crouched_ = false, enabled_ = true;
    int           body_ = -1, owner_ = -1;
};

}  // namespace loco
