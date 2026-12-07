#pragma once
/**
 * ThirdPersonCamera - Over-the-shoulder orbit camera.
 *
 * Follows a pivot above the character with a little lag, keeps the character off-centre so the
 * crosshair is clear, pulls in when something is between it and the pivot, tightens up while
 * aiming and kicks with recoil. Pure math + physics queries: usable headless.
 */

#include "physics/PhysicsWorld.h"

namespace loco {

struct CameraTuning {
    float distance = 2.235f, aimDistance = 1.75f, crouchDistance = 2.0f;
    float shoulder = 0.299f, aimShoulder = 0.55f;  // sideways offset to the character's right
    float pivotHeight = 1.462f, crouchPivotHeight = 1.05f, aimPivotHeight = 1.56f;
    float fov = 66.464f, aimFov = 33.602f, sprintFov = 68.0f;
    float followHalflife = 0.019f, zoomHalflife = 0.10f;
    float minPitch = -1.25f, maxPitch = 1.30f;
    float probeRadius = 0.16f;
    // What is no wider than this (m, across in both directions on the ground: a tree trunk, a
    // post) does not pull the camera in for coming between it and the player; only the camera
    // standing in it does, and then only to before it.
    float thinWidth = 1.4f;
    // Driving: further back, no shoulder offset, wider the faster the car goes, and the view
    // swings round behind the car when the mouse is left alone.
    float carDistance = 5.4f, carPivotHeight = 1.35f, carFov = 64.0f, carSpeedFov = 12.0f, carAlignDelay = 1.1f, carAlignRate = 2.2f;
    // What tells of a car's speed, all slight: the view widens (carSpeedFov), the camera trembles a
    // centimetre or two (carShake, m at 200 km/h) and the sides of the picture streak (RenderWorld).
    float carShake    = 0.016f;
    float carMaxTrail = 1.1f;  // m: the furthest the camera's pivot falls behind a car, however fast it goes
    // Held by hand, not on a rail: the view drifts a little all the time (deg, standing, walking,
    // running, aiming), the camera dips with each step (m, walking, running, sprinting) and a
    // landing tips the view down (deg per m/s of the fall, at most landKickMax). motion = false (or
    // LOCO_CAMERA_MOTION=0): none of it.
    bool  motion    = true;
    float swayStill = 0.10f, swayWalk = 0.22f, swayRun = 0.40f, swayAim = 0.025f;
    float bobWalk = 0.007f, bobRun = 0.016f, bobSprint = 0.026f;
    float landKick = 0.35f, landKickMax = 2.2f;
};

struct CameraTarget {
    glm::vec3 feet{0.0f};
    bool      aiming = false, crouched = false, sprinting = false;
    float     recoilPitch = 0.0f;
    int       ignoreBody  = -1;
    glm::vec3 velocity{0.0f};  // the feet's, m/s
    bool      grounded = true;
    // In a car
    bool  vehicle = false;
    float vehicleYaw = 0.0f, vehicleSpeed = 0.0f, vehicleLength = 4.4f;  // heading, signed forward speed, size
    float vehicleMoved = -1.0f;  // s: what the car was moved by in this step, when not dt (the physics steps in 1/240 s)
    // In cover: level, along the wall, the way out past the end it looks to. The camera goes over
    // the shoulder on that side of the picture when the look is meant (coverMeant: looking out, or
    // the stick along the wall) or just taken; else it stays on the side it is on.
    bool      inCover = false, coverMeant = false;
    glm::vec3 coverOpen{0.0f};
};

class ThirdPersonCamera {
   public:
    CameraTuning tuning;

    void Reset(const glm::vec3& feet, float yaw);
    // yawDelta > 0 turns left, pitchDelta > 0 looks up (radians).
    void Update(const CameraTarget& target, float yawDelta, float pitchDelta, const PhysicsWorld& world, float dt);

    const glm::vec3& Position() const { return position_; }
    glm::vec3        Forward() const;      // view direction including recoil
    glm::vec3        FlatForward() const { return DirFromYaw(yaw_); }
    glm::vec3        FlatRight() const { return glm::cross(DirFromYaw(yaw_), kUp); }
    float            Yaw() const { return yaw_; }
    float            Pitch() const { return pitch_; }
    float            Fov() const { return fov_; }
    float            Distance() const { return currentDistance_; }
    float            Shoulder() const { return shoulder_; }  // m right of the pivot (< 0: over the left shoulder)
    // The hand-held motion this step: the view turned off yaw/pitch (rad) and the camera moved (m).
    float            SwayYaw() const { return swayYaw_; }
    float            SwayPitch() const { return swayPitch_ + landPitch_; }
    const glm::vec3& Bob() const { return bob_; }
    const glm::vec3& Pivot() const { return pivot_; }
    void             SetAngles(float yaw, float pitch) {
        yaw_   = yaw;
        pitch_ = pitch;
    }

   private:
    void HandHeld(const CameraTarget& t, float dt);

    float     yaw_ = 0.0f, pitch_ = -0.12f, recoil_ = 0.0f, idleLook_ = 0.0f;
    float     shakeTime_ = 0.0f, alignWeight_ = 0.0f, alignWant_ = 0.0f;  // the swing behind the car: eased in (0..1), towards
    float     leaveDistance_ = 0.0f, leaveVel_ = 0.0f;  // getting out of a car: the wanted distance, eased in
    bool      followingCar_  = false;                   // behind a car: its spring (untrimmed), and where it was last
    glm::vec3 carPivot_{0.0f}, carPivotVel_{0.0f}, carGoal_{0.0f};
    float     currentDistance_ = 3.4f, distanceVel_ = 0.0f, fov_ = 62.0f, fovVel_ = 0.0f;
    float     shoulder_ = 0.48f, shoulderVel_ = 0.0f, height_ = 1.5f, heightVel_ = 0.0f;
    float     side_ = 1.0f;  // which shoulder: 1 right, -1 left
    // Held by hand: the drift's size (deg) and its turn now (rad), the step's phase and size, the
    // landing's dip; was it on its feet last step, and how fast it fell.
    float     motionTime_ = 0.0f, swayAmp_ = 0.0f, swayAmpVel_ = 0.0f, swayYaw_ = 0.0f, swayPitch_ = 0.0f;
    float     stepPhase_ = 0.0f, bobAmp_ = 0.0f, bobAmpVel_ = 0.0f, landPitch_ = 0.0f, landPitchVel_ = 0.0f, fallSpeed_ = 0.0f;
    bool      wasGrounded_ = true, wasInCover_ = false;
    glm::vec3 bob_{0.0f};
    glm::vec3 pivot_{0.0f}, pivotVel_{0.0f}, position_{0.0f, 2.0f, -3.0f};
};

}  // namespace loco
