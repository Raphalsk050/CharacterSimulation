#include "camera/ThirdPersonCamera.h"

namespace loco {

void ThirdPersonCamera::Reset(const glm::vec3& feet, float yaw) {
    yaw_             = yaw;
    pitch_           = -0.12f;
    height_          = tuning.pivotHeight;
    shoulder_        = tuning.shoulder;
    side_            = 1.0f;
    wasInCover_      = false;
    currentDistance_ = tuning.distance;
    leaveDistance_   = 0.0f;
    followingCar_    = false;
    alignWeight_     = 0.0f;
    alignWant_       = yaw;
    fov_           = tuning.fov;
    pivot_           = feet + kUp * height_;
    pivotVel_        = glm::vec3(0.0f);
    position_        = pivot_ - Forward() * currentDistance_;
}

glm::vec3 ThirdPersonCamera::Forward() const {
    float p = std::clamp(pitch_ + recoil_, -1.5f, 1.5f);
    return {std::sin(yaw_) * std::cos(p), std::sin(p), std::cos(yaw_) * std::cos(p)};
}

void ThirdPersonCamera::Update(const CameraTarget& t, float yawDelta, float pitchDelta, const PhysicsWorld& world, float dt) {
    yaw_    = WrapAngle(yaw_ + yawDelta);
    pitch_  = std::clamp(pitch_ + pitchDelta, tuning.minPitch, tuning.maxPitch);
    recoil_ = t.recoilPitch * 0.6f;
    if (t.vehicle) {
        // Left alone, the camera settles behind the car (behind the way it is going: in reverse
        // it turns to look back).
        const bool mouse  = std::abs(yawDelta) + std::abs(pitchDelta) > 1e-4f;
        idleLook_         = mouse ? 0.0f : idleLook_ + dt;
        const bool settle = idleLook_ > tuning.carAlignDelay && std::abs(t.vehicleSpeed) > 1.5f;
        // The swing round eases in and out over a quarter of a second: it began at its full rate at
        // once (a jolt when the mouse had been left alone long enough, when the car came out of a
        // slide, when it went into reverse). The mouse stops it at once.
        alignWeight_ = mouse ? 0.0f : alignWeight_ + ((settle ? 1.0f : 0.0f) - alignWeight_) * Damp(4.0f, dt);
        // The way to settle to is taken only while the car goes fast enough to tell it: stopping,
        // it rocks either side of standing still, and the camera swung round and back.
        if (settle) alignWant_ = t.vehicleSpeed >= 0.0f ? t.vehicleYaw : WrapAngle(t.vehicleYaw + kPi);
        if (alignWeight_ > 1e-3f) {
            float k = Damp(tuning.carAlignRate * alignWeight_, dt);
            yaw_    = WrapAngle(yaw_ + AngleDiff(alignWant_, yaw_) * k);
            pitch_ += (-0.16f - pitch_) * k;
        }
    } else {
        idleLook_ = alignWeight_ = 0.0f;
    }

    float wantHeight   = t.aiming ? (t.crouched ? tuning.crouchPivotHeight + 0.08f : tuning.aimPivotHeight) : t.crouched ? tuning.crouchPivotHeight : tuning.pivotHeight;
    float wantDistance = t.aiming ? tuning.aimDistance : t.crouched ? tuning.crouchDistance : tuning.distance;
    float wantShoulder = t.aiming ? tuning.aimShoulder : tuning.shoulder;
    // In cover, over the shoulder on the open end's side, so what is round the end shows past the
    // body, not behind it. Seen from along the wall either side is as good: kept as it was. (Not
    // on every turn of the body: back from a look round the end, the step in is a slide the other
    // way, and the camera crossed to the other shoulder and back.)
    if (!t.inCover) side_ = 1.0f;
    else if (t.coverMeant || !wasInCover_) {
        const float d = glm::dot(t.coverOpen, FlatRight());
        if (std::abs(d) > 0.25f) side_ = d > 0.0f ? 1.0f : -1.0f;
    }
    wasInCover_ = t.inCover;
    wantShoulder *= side_;
    float wantFov      = t.aiming ? tuning.aimFov : t.sprinting ? tuning.sprintFov : tuning.fov;
    if (t.vehicle) {
        wantHeight   = tuning.carPivotHeight;
        wantDistance = tuning.carDistance * std::max(t.vehicleLength / 4.4f, 0.9f);
        wantShoulder = 0.0f;
        wantFov      = tuning.carFov + tuning.carSpeedFov * Saturate(std::abs(t.vehicleSpeed) / 55.0f);
    }
    // Out of a car the camera comes in from the car's distance to the shoulder's over a moment, as
    // it goes out to it getting in (it came in by a metre and a half in one frame). Something in
    // the way still pulls it in at once.
    if (t.vehicle) leaveDistance_ = wantDistance, leaveVel_ = 0.0f;
    else if (leaveDistance_ > wantDistance + 0.01f) {
        SpringDamper(leaveDistance_, leaveVel_, wantDistance, 0.22f, dt);
        wantDistance = std::max(wantDistance, leaveDistance_);
    } else leaveDistance_ = 0.0f, leaveVel_ = 0.0f;
    SpringDamper(height_, heightVel_, wantHeight, 0.10f, dt);
    SpringDamper(shoulder_, shoulderVel_, wantShoulder, tuning.zoomHalflife, dt);
    SpringDamper(fov_, fovVel_, wantFov, tuning.zoomHalflife, dt);

    // The pivot trails the character slightly: horizontal lag reads as weight, vertical lag
    // hides steps and landings.
    glm::vec3 goal = t.feet + kUp * height_;
    if (!t.vehicle) {
        SpringDamper(pivot_, pivotVel_, goal, tuning.followHalflife, dt);
    } else {
        // Behind a car the spring is stepped as if the car went at an even pace through the frame,
        // from where it was to where it is: it then trails by the same distance however long the
        // frame. (Stepped to the car's new place alone, it fell back further in a long frame than in
        // a short one: the car leapt ahead in the picture for that frame and back in the next.)
        if (!followingCar_ || glm::distance(goal, carGoal_) > 20.0f) carPivot_ = pivot_, carPivotVel_ = pivotVel_, carGoal_ = goal;  // just in, or the car put elsewhere
        const float moved = t.vehicleMoved >= 0.0f ? t.vehicleMoved : dt;  // by the car's time, not the frame's
        if (moved > 0.0f) {
            const float     y    = HalflifeToDamping(tuning.followHalflife) / 2.0f;
            const glm::vec3 pace = (goal - carGoal_) / moved, lag = pace * (2.0f / y);  // lag: the trail at that pace
            const glm::vec3 e0 = carPivot_ - carGoal_ + lag, v0 = carPivotVel_ - pace, j1 = v0 + e0 * y;
            const float     eydt = std::exp(-y * moved);
            carPivot_            = goal - lag + eydt * (e0 + j1 * moved);
            carPivotVel_         = pace + eydt * (v0 - j1 * y * moved);
        }
        carGoal_ = goal;
        // A spring trails what it follows by a distance that grows with its speed, without end:
        // behind a car at 200 km/h the camera was ten metres further back than at rest and still
        // going. The trail shown stops at carMaxTrail: it eases up to it (the car pulls away a little
        // as it gathers speed, which reads as speed) and no further.
        const glm::vec3 behind = carPivot_ - goal;
        const float     far_   = glm::length(behind);
        pivot_                 = far_ > 1e-4f ? goal + behind * (tuning.carMaxTrail * std::tanh(far_ / tuning.carMaxTrail) / far_) : carPivot_;
        pivotVel_              = carPivotVel_;
    }
    followingCar_ = t.vehicle;

    glm::vec3 fwd   = Forward();
    glm::vec3 right = glm::normalize(glm::cross(fwd, kUp));
    // Shoulder offset first (it must not poke through a wall either), then pull back.
    glm::vec3 side = pivot_;
    RayHit    hit;
    const float sign     = shoulder_ < 0.0f ? -1.0f : 1.0f;
    float       shoulder = std::abs(shoulder_);
    if (world.SweepSphere(pivot_, pivot_ + right * (sign * (shoulder + tuning.probeRadius)), tuning.probeRadius, hit, Layer::Static, t.ignoreBody)) {
        shoulder = std::max(0.0f, hit.fraction * (shoulder + tuning.probeRadius) - tuning.probeRadius);
    }
    side += right * (sign * shoulder);

    // Pulled in before the first wide thing between it and the pivot (a wall, a car, the old
    // gnarled tree). A thin one (tuning.thinWidth: a trunk, a post) hides only a strip of the
    // view: passed over, unless the camera would stand in it. (In a wood each trunk the view swung
    // past pulled the camera in to the player and eased it back out: a jolt every time.)
    const float reach   = wantDistance + 0.05f;
    float       allowed = wantDistance;
    bool        passed  = false;
    for (const RayHit& h : world.SweepSphereAll(side, side - fwd * reach, tuning.probeRadius, Layer::Static, t.ignoreBody)) {
        glm::vec3  lo, hi;
        const bool thin = h.body >= 0 && world.Aabb(h.body, lo, hi) && hi.x - lo.x <= tuning.thinWidth && hi.z - lo.z <= tuning.thinWidth;
        if (!thin) {
            allowed = std::max(0.25f, h.fraction * reach - 0.05f);
            break;
        }
        passed = true;
    }
    // In fast, out slow: never show the inside of a wall, never pump on thin obstacles.
    if (allowed < currentDistance_) {
        currentDistance_ = allowed;
        distanceVel_     = 0.0f;
    } else {
        SpringDamper(currentDistance_, distanceVel_, allowed, 0.22f, dt);
    }
    // Something passed over that the camera's place is now in (a trunk at the end of its line, or
    // one it eases back out into): in to the farthest free place on the line, 10 cm at a time.
    if (passed) {
        auto in = [&](float d) { return world.CapsulePenetration(side - fwd * d, 0.12f, 0.001f, Layer::Static, t.ignoreBody) > 0.02f; };
        if (in(currentDistance_)) {
            while (currentDistance_ > 0.25f && in(currentDistance_)) currentDistance_ = std::max(0.25f, currentDistance_ - 0.1f);
            distanceVel_ = 0.0f;
        }
    }
    position_ = side - fwd * currentDistance_;
    // A car at speed: the camera trembles, by the square of the speed (nothing in town, a
    // centimetre and a half at 200 km/h), up and down more than sideways.
    if (t.vehicle) {
        shakeTime_ += dt;
        const float k = Saturate(std::abs(t.vehicleSpeed) / 55.0f), a = tuning.carShake * k * k, s = shakeTime_;
        position_ += kUp * (a * (0.6f * std::sin(s * 47.0f) + 0.4f * std::sin(s * 71.3f + 1.3f))) + right * (a * 0.5f * (0.6f * std::sin(s * 39.1f + 0.7f) + 0.4f * std::sin(s * 63.7f)));
    }
}

}  // namespace loco
