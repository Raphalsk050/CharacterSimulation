#include "physics/CharacterMover.h"

namespace loco {

namespace {
constexpr float kSkin      = 0.015f;
constexpr float kGap       = 0.004f;  // m: the least gap across to a wall slid along (Bullet's sweep touches at 1 mm)
constexpr int   kWorldMask = Layer::Static | Layer::Walkway | Layer::Prop | Layer::Vehicle;
constexpr int   kSolidMask = Layer::Static | Layer::Walkway | Layer::Vehicle;
// m/s the knees' capsule moves at, out or round (crouching down takes some 0.3 s; a crouched body
// turning about, some 0.6 s: an arc of 1.07 m).
constexpr float kAheadRate = 2.0f;
// ... and back in, upright: no faster than the body that leant comes up. (A sprint stopped by a wall
// drew the capsule in at once while the sprint's lean still came out of the pose: the head went 3 cm
// and the swinging arms 20 into the wall.)
constexpr float kAheadInRate = 0.7f;
}  // namespace

float CharacterMover::CapsuleSegment() const {
    if (swimming_) return std::max(kSwimHigh - kSwimLow - 2.0f * cfg_.radius, 0.02f);
    float h = CurrentHeight() - cfg_.stepHeight;
    return std::max(h - 2.0f * cfg_.radius, 0.02f);
}

glm::vec3 CharacterMover::CapsuleCentre(const glm::vec3& feet) const {
    if (swimming_) return feet + kUp * (0.5f * (kSwimLow + kSwimHigh));
    float h = CurrentHeight() - cfg_.stepHeight;
    return feet + kUp * (cfg_.stepHeight + std::max(h, 2.0f * cfg_.radius + 0.02f) * 0.5f);
}

void CharacterMover::Init(PhysicsWorld* world, const MoverConfig& config, const glm::vec3& feet, int ownerId) {
    world_ = world;
    cfg_   = config;
    feet_  = feet;
    owner_ = ownerId;
    ShapeDesc shape;
    shape.type   = ShapeDesc::Capsule;
    shape.radius = cfg_.radius;
    shape.height = CapsuleSegment();
    BodyTag tag{BodyKind::Character, ownerId, -1};
    // Kinematic body so that props collide with the character; the mover itself uses sweeps.
    body_ = world_->AddBody(shape, {CapsuleCentre(feet_), kQuatIdentity}, 1.0f, Layer::Character, Layer::Prop, tag, 0.3f, 0.0f);
    world_->SetKinematic(body_, true);
}

void CharacterMover::Shutdown() {
    if (world_ && body_ >= 0) world_->RemoveBody(body_);
    body_ = -1;
}

void CharacterMover::SyncBody() {
    if (body_ >= 0) world_->MoveKinematic(body_, {CapsuleCentre(feet_), kQuatIdentity});
}

void CharacterMover::SetEnabled(bool enabled) {
    if (enabled_ == enabled) return;
    enabled_ = enabled;
    if (body_ >= 0) world_->SetLayer(body_, enabled ? Layer::Character : Layer::Held, enabled ? Layer::Prop : 0);
}

void CharacterMover::SetSwimming(bool on) {
    if (swimming_ == on) return;
    swimming_   = on;
    crouched_   = false;
    grounded_   = !on;  // (out of the water: the next Move finds the ground, or falls)
    vy_         = on ? vy_ : 0.0f;
    airTime_    = 0.0f;
    jumpGrace_  = 0.0f;
    touchBelow_ = touchAbove_ = false;
    SyncBody();
}

void CharacterMover::Teleport(const glm::vec3& feet) {
    feet_     = feet;
    ahead_    = glm::vec3(0.0f);  // (Fit brings it out again, making room for it)
    velocity_ = glm::vec3(0.0f);
    vy_       = 0.0f;
    grounded_ = true;
    airTime_  = 0.0f;
    if (body_ >= 0) world_->SetPose(body_, {CapsuleCentre(feet_), kQuatIdentity});
}

void CharacterMover::Jump(float height) {
    if (!grounded_) return;
    vy_        = std::sqrt(2.0f * -cfg_.gravity * height);
    grounded_  = false;
    jumpGrace_ = 0.15f;
}

void CharacterMover::SetVerticalSpeed(float vy) {
    if (!grounded_) vy_ = vy;
}

void CharacterMover::SetCrouched(bool crouched) {
    if (crouched == crouched_) return;
    if (!crouched && !CanStand()) return;
    crouched_ = crouched;
}

float CharacterMover::KneesRadius() const {
    return Lerp(cfg_.radius, cfg_.kneesRadius, Saturate(glm::length(ahead_) / std::max(cfg_.crouchAhead, 1e-3f)));
}

void CharacterMover::Fit(const glm::vec3& facing, float dt) {
    if (!enabled_ || dt <= 0.0f) return;
    // (The lean comes in from a run, 4.5 m/s, to a sprint, 6.)
    const float     lean = cfg_.leanAhead * Saturate((glm::length(Flatten(velocity_)) - 4.5f) / 1.5f);
    const glm::vec3 want = SafeNormalize(Flatten(facing), kFwd) * (swimming_ ? kSwimAhead : crouched_ ? cfg_.crouchAhead : lean);
    glm::vec3       step = want - ahead_;
    const float     need = glm::length(step);
    if (need < 1e-5f) return;
    const float rate = !crouched_ && glm::length(want) < glm::length(ahead_) ? kAheadInRate : kAheadRate;
    if (need > rate * dt) step *= rate * dt / need;
    const float seg = CapsuleSegment();
    // The knees' capsule moves by `step`; what of it a wall stops, the feet go back instead.
    auto room = [&](const glm::vec3& from, const glm::vec3& by, float radius) {
        const float len = glm::length(by);
        if (len < 1e-6f) return 0.0f;
        RayHit hit;
        if (!world_->SweepCapsule(from, from + by / len * (len + kSkin), radius, seg, hit, kSolidMask, body_)) return len;
        return std::max(hit.fraction * (len + kSkin) - kSkin, 0.0f);
    };
    const float     len  = glm::length(step);
    const glm::vec3 got  = step * (room(CapsuleCentre(feet_) + ahead_, step, KneesRadius()) / len);
    const glm::vec3 back = got - step;
    ahead_ += step;
    if (glm::length(back) > 1e-5f) {
        // (Both capsules go back with the feet, as far as the one behind can.)
        feet_ += back * (room(CapsuleCentre(feet_), back, cfg_.radius) / glm::length(back));
        SyncBody();
    }
}

float CharacterMover::Penetration(const glm::vec3& feet) const {
    if (!world_) return 0.0f;
    return world_->CapsulePenetration(CapsuleCentre(feet), cfg_.radius, CapsuleSegment(), kWorldMask, body_);
}

bool CharacterMover::CanStand() const {
    if (!crouched_) return true;
    RayHit    hit;
    glm::vec3 from = feet_ + kUp * (cfg_.crouchHeight - cfg_.radius);
    glm::vec3 to   = feet_ + kUp * (cfg_.height - cfg_.radius);
    return !world_->SweepSphere(from, to, cfg_.radius * 0.9f, hit, kSolidMask, body_);
}

void CharacterMover::Move(const glm::vec3& horizontalVelocity, float dt) {
    justLanded_ = false;
    if (!enabled_ || dt <= 0.0f) return;
    const glm::vec3 start = feet_;
    const float     seg   = CapsuleSegment();
    const float     minNy = std::cos(Radians(cfg_.maxSlopeDeg));

    // --- Horizontal: collide and slide -----------------------------------------------------
    glm::vec3 remaining = Flatten(horizontalVelocity) * dt;
    float     wanted    = glm::length(remaining);
    glm::vec3 pos       = feet_;
    blockedBody_        = -1;
    // The feet's capsule and, crouched, the knees' ahead of it: the first either meets stops both.
    // In the air, what is not to be climbed (the edge of the map) is a wall down to the feet too:
    // the capsule starts a step up, and a jump at the apex took it over a 1.2 m parapet, onto its
    // top and off the far side into the drop.
    const float     lowSeg = std::max(cfg_.stepHeight - 0.05f, 0.02f);
    const glm::vec3 lowOff = kUp * (0.05f + cfg_.radius + 0.5f * lowSeg - (CapsuleCentre(feet_).y - feet_.y));
    auto sweep = [&](const glm::vec3& from, const glm::vec3& to, RayHit& hit) {
        bool got = world_->SweepCapsule(from, to, cfg_.radius, seg, hit, kWorldMask, body_);
        RayHit knees;
        if (glm::length(ahead_) > 1e-3f && world_->SweepCapsule(from + ahead_, to + ahead_, KneesRadius(), seg, knees, kWorldMask, body_) && (!got || knees.fraction < hit.fraction)) {
            hit = knees;
            got = true;
        }
        RayHit low;
        if (!grounded_ && world_->SweepCapsule(from + lowOff, to + lowOff, cfg_.radius, lowSeg, low, kWorldMask, body_) && low.tag.noClimb && std::abs(low.normal.y) < 0.7f &&
            (!got || low.fraction < hit.fraction)) {
            hit = low;
            got = true;
        }
        return got;
    };
    for (int iter = 0; iter < 4 && glm::length(remaining) > 1e-5f; ++iter) {
        RayHit    hit;
        glm::vec3 from = CapsuleCentre(pos);
        glm::vec3 dir  = glm::normalize(remaining);
        float     len  = glm::length(remaining);
        if (!sweep(from, from + dir * (len + kSkin), hit)) {
            pos += remaining;
            break;
        }
        // Stop short by the skin, and by more at a grazing angle, so that the gap across to the wall
        // is kGap at least. The skin alone, taken along the way, left a hair across (0.8 mm at 3
        // degrees), under the 1 mm Bullet's sweep already counts as touching: the next sweep met the
        // wall at once, with a normal it could not tell, and the character running along it stopped
        // dead every few ticks. (What is held back here is slid along the wall below, not lost.)
        glm::vec3   n      = Flatten(hit.normal);
        const float nLen   = glm::length(n);
        n                  = nLen > 1e-4f ? n / nLen : glm::vec3(0.0f);
        if (glm::dot(n, dir) > 0.0f) n = -n;
        const float across = -glm::dot(dir, n);  // 1 head on, 0 alongside
        const float reach  = hit.fraction * (len + kSkin);
        float       travel = std::max(reach - (across > 1e-3f ? std::max(kSkin, kGap / across) : kSkin), 0.0f);
        pos += dir * travel;
        // Already nearer than that when the sweep began (it met the wall at once): step out to it.
        if (const float gap = (reach - travel) * across; nLen > 1e-4f && gap < kGap) {
            RayHit          side;
            const float     out = kGap - gap;
            const glm::vec3 c   = CapsuleCentre(pos);
            pos += n * (sweep(c, c + n * (out + kSkin), side) ? std::max(side.fraction * (out + kSkin) - kSkin, 0.0f) : out);
        }
        if (blockedBody_ < 0) blockedBody_ = hit.body, blockedBy_ = hit.tag;
        // Shove dynamic props out of the way; they are not walls.
        if (hit.tag.kind == BodyKind::Prop && world_->Mass(hit.body) > 0.0f) {
            float m = world_->Mass(hit.body);
            float k = std::min(1.0f, cfg_.mass / (m * 4.0f)) * cfg_.pushStrength;
            world_->ApplyImpulse(hit.body, dir * (glm::length(Flatten(horizontalVelocity)) * m * 0.35f * k), hit.point);
        }
        if (nLen < 1e-4f) break;
        remaining = dir * (len - travel);
        remaining -= n * glm::dot(remaining, n);  // slide along the wall
        if (glm::dot(remaining, Flatten(horizontalVelocity)) <= 0.0f) break;  // never slide backwards
    }
    blocked_ = wanted > 1e-5f ? 1.0f - Saturate(glm::length(Flatten(pos - feet_)) / wanted) : 0.0f;

    // --- Vertical ----------------------------------------------------------------------------
    jumpGrace_ = std::max(0.0f, jumpGrace_ - dt);
    if (!grounded_) vy_ += cfg_.gravity * dt;
    float probeR = cfg_.radius * 0.75f;
    float rise   = std::max(vy_ * dt, 0.0f);
    if (rise > 0.0f) {
        // Head bump.
        RayHit    hit;
        glm::vec3 from = CapsuleCentre(pos);
        if (world_->SweepCapsule(from, from + kUp * (rise + kSkin), cfg_.radius, seg, hit, kSolidMask, body_)) {
            rise = std::max(hit.fraction * (rise + kSkin) - kSkin, 0.0f);
            vy_  = 0.0f;
        }
        pos.y += rise;
    }

    // Ground probe: a sphere dropped from above the step height.
    bool      wasGrounded = grounded_;
    // In the air only the ground just under the feet counts (no snapping up onto ledges).
    float     probeTop    = wasGrounded ? cfg_.stepHeight + probeR + 0.02f : probeR + 0.10f;
    float     drop        = wasGrounded ? cfg_.stepHeight : std::max(-vy_ * dt, 0.0f) + 0.02f;
    glm::vec3 from        = pos + kUp * probeTop;
    glm::vec3 to          = pos - kUp * (drop - probeR);
    RayHit    ground;
    bool      found = false;
    float     groundY = pos.y;
    // A thing lying at the feet (a crate's edge, a bar that was thrown) can be the first hit and too
    // steep to stand on: the floor under it still holds the character. Without the second look the
    // capsule lost the ground, sank through the floor and "landed" again, several times a second.
    for (int mask : {kWorldMask, kSolidMask}) {
        if (found || jumpGrace_ > 0.0f || vy_ > 0.01f) break;
        if (!world_->SweepSphere(from, to, probeR, ground, mask, body_)) continue;
        glm::vec3 centre = glm::mix(from, to, ground.fraction);
        glm::vec3 n      = ground.normal;
        if (n.y >= minNy) {
            // Height of the contact plane straight below the capsule axis.
            float planeY = ground.point.y - (n.x * (centre.x - ground.point.x) + n.z * (centre.z - ground.point.z)) / std::max(n.y, 0.3f);
            groundY      = planeY;
            found        = true;
            groundNormal_ = n;
        } else if (mask == kSolidMask && ground.point.y <= pos.y + 0.05f) {
            // Too steep to stand on: slide down along the slope.
            glm::vec3 downhill = Flatten(n);
            if (glm::length(downhill) > 1e-4f) pos += glm::normalize(downhill) * (3.0f * dt);
        }
    }

    if (found) {
        if (!wasGrounded) {
            landingSpeed_ = -vy_;
            justLanded_   = true;
            pos.y         = groundY;
        } else {
            // Follow the ground at a limited rate so steps turn into short ramps.
            float hs      = glm::length(Flatten(pos - start)) / dt;
            float maxRate = 1.6f + hs * 0.9f;
            float delta   = groundY - pos.y;
            pos.y += std::clamp(delta, -maxRate * dt * 1.5f, maxRate * dt);
        }
        grounded_ = true;
        vy_       = 0.0f;
        airTime_  = 0.0f;
    } else {
        if (wasGrounded && vy_ <= 0.0f) vy_ = 0.0f;  // walked off a ledge
        grounded_ = false;
        if (rise <= 0.0f) pos.y += vy_ * dt;
        airTime_ += dt;
        groundNormal_ = kUp;
    }

    feet_     = pos;
    velocity_ = (feet_ - start) / dt;
    SyncBody();
}

void CharacterMover::MoveFree(const glm::vec3& velocity, float dt) {
    justLanded_ = false;
    touchBelow_ = touchAbove_ = false;
    if (!enabled_ || dt <= 0.0f) return;
    const glm::vec3 start = feet_;
    const float     seg   = CapsuleSegment();
    // Both capsules (the body's and the head's, ahead of it); the first either meets stops both.
    auto sweep = [&](const glm::vec3& from, const glm::vec3& to, RayHit& hit) {
        bool   got = world_->SweepCapsule(from, to, cfg_.radius, seg, hit, kWorldMask, body_);
        RayHit head;
        if (glm::length(ahead_) > 1e-3f && world_->SweepCapsule(from + ahead_, to + ahead_, KneesRadius(), seg, head, kWorldMask, body_) && (!got || head.fraction < hit.fraction)) {
            hit = head;
            got = true;
        }
        return got;
    };
    glm::vec3   remaining = velocity * dt;
    const float wanted    = glm::length(remaining);
    glm::vec3   pos       = feet_;
    blockedBody_          = -1;
    for (int iter = 0; iter < 4 && glm::length(remaining) > 1e-5f; ++iter) {
        RayHit          hit;
        const glm::vec3 from = CapsuleCentre(pos);
        const float     len  = glm::length(remaining);
        const glm::vec3 dir  = remaining / len;
        if (!sweep(from, from + dir * (len + kSkin), hit)) {
            pos += remaining;
            break;
        }
        glm::vec3 n = hit.normal;
        if (glm::length(n) < 1e-4f) break;
        n = glm::normalize(n);
        if (glm::dot(n, dir) > 0.0f) n = -n;
        const float across = -glm::dot(dir, n);
        const float reach  = hit.fraction * (len + kSkin);
        const float travel = std::max(reach - (across > 1e-3f ? std::max(kSkin, kGap / across) : kSkin), 0.0f);
        pos += dir * travel;
        if (n.y > 0.6f) touchBelow_ = true;
        if (n.y < -0.6f) touchAbove_ = true;
        if (blockedBody_ < 0) blockedBody_ = hit.body, blockedBy_ = hit.tag;
        // (Something floating is pushed aside, as on land.)
        if (hit.tag.kind == BodyKind::Prop && world_->Mass(hit.body) > 0.0f) {
            const float m = world_->Mass(hit.body);
            const float k = std::min(1.0f, cfg_.mass / (m * 4.0f)) * cfg_.pushStrength;
            world_->ApplyImpulse(hit.body, dir * (glm::length(velocity) * m * 0.35f * k), hit.point);
        }
        remaining = dir * (len - travel);
        remaining -= n * glm::dot(remaining, n);  // slide along it
        if (glm::dot(remaining, velocity) <= 0.0f) break;
    }
    blocked_  = wanted > 1e-5f ? 1.0f - Saturate(glm::length(pos - feet_) / wanted) : 0.0f;
    grounded_ = false;
    airTime_  = 0.0f;
    feet_     = pos;
    velocity_ = (feet_ - start) / dt;
    vy_       = velocity_.y;
    groundNormal_ = kUp;
    SyncBody();
}

}  // namespace loco
