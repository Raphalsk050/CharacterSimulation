// CharacterProcedural.cpp - everything layered on top of the sampled animation: orientation
// warp, lean, hit springs, aim IK, hand IK, foot placement and locking, look-at, attachments,
// and the quality metrics.
#include "character/Character.h"

namespace loco {

namespace {

float Approach(float value, float target, float rate, float dt) {
    float d = target - value, step = rate * dt;
    return std::abs(d) <= step ? target : value + (d > 0.0f ? step : -step);
}

glm::vec3 ClampLength(const glm::vec3& v, float maxLen) {
    float l = glm::length(v);
    return l > maxLen ? v * (maxLen / l) : v;
}

const glm::vec3 kAxisX{1.0f, 0.0f, 0.0f};
const glm::vec3 kAxisZ{0.0f, 0.0f, 1.0f};

}  // namespace

Xform Character::HandGripWorld(Side s) const { return World() * globals_[sk_->Map().hand[s]] * gripInHand_[s]; }

Xform Character::WeaponWorld() const {
    int prop = WeaponProp(equipped_);
    if (prop < 0) return {};
    const PropDef& def  = host_->Props()[prop].def;
    Xform          hand = World() * globals_[sk_->Map().hand[kRight]];
    glm::quat      rot  = glm::normalize(hand.rot * GunInHand());
    glm::vec3      palm = (hand * gripInHand_[kRight]).pos;
    return {palm - rot * def.grip, rot};
}

// Where a weapon rides when it is not in the hand.
Xform Character::HolsterWorld(bool rifle) const {
    const auto& m = sk_->Map();
    if (rifle) {
        // Across the back, muzzle up over the left shoulder.
        const Xform& chest = (*sk_)[m.chest].bindGlobal;
        glm::vec3    z     = glm::normalize(glm::vec3(0.38f, 0.92f, 0.0f));
        glm::vec3    y     = -kFwd;
        glm::vec3    x     = glm::cross(y, z);
        Xform        bind{chest.pos + glm::vec3(0.0f, 0.02f, -0.17f), glm::normalize(glm::quat_cast(glm::mat3(x, y, z)))};
        return World() * globals_[m.chest] * (chest.Inverse() * bind);
    }
    // On the right thigh, muzzle down.
    const Xform& thigh = (*sk_)[m.thigh[kRight]].bindGlobal;
    glm::vec3    z     = -kUp;
    glm::vec3    y     = kFwd;
    glm::vec3    x     = glm::cross(y, z);
    Xform        bind{thigh.pos + glm::vec3(-0.115f, -0.10f, 0.0f), glm::normalize(glm::quat_cast(glm::mat3(x, y, z)))};
    return World() * globals_[m.thigh[kRight]] * (thigh.Inverse() * bind);
}

void Character::ApplyProcedural(const CharacterInput& in, float dt) {
    const auto&     m      = sk_->Map();
    const glm::quat yawQ   = YawQuat(yaw_);
    const glm::quat yawInv = glm::conjugate(yawQ);
    // The hips will be lowered by the foot placement at the end. Start from where they were last
    // frame: everything solved in between (aim, hands) then sees the body where it will be.
    prePelvis_ = pelvisOffset_ * footIKWeight_;
    if (std::abs(prePelvis_) > 1e-5f) pose_.local[sk_->Root()].pos.y += prePelvis_;
    ComputeGlobals(*sk_, pose_, globals_);
    const bool onFeet = state_ == BodyState::Locomotion || state_ == BodyState::Land || state_ == BodyState::JumpStart;

    // Springs that always run.
    SpringDamper(recoilAngle_, recoilVel_, 0.0f, 0.055f, dt);
    SpringDamper(recoilBack_, recoilBackVel_, 0.0f, 0.05f, dt);
    DecaySpring(hitSpine_, hitSpineVel_, 0.10f, dt);
    DecaySpring(hitHead_, hitHeadVel_, 0.09f, dt);
    DecaySpring(hitHips_, hitHipsVel_, 0.12f, dt);
    for (int s = 0; s < 2; ++s) DecaySpring(hitArm_[s], hitArmVel_[s], 0.10f, dt);
    hitSpine_ = ClampLength(hitSpine_, 0.55f);
    hitHead_  = ClampLength(hitHead_, 0.6f);
    hitHips_  = ClampLength(hitHips_, 0.18f);

    // (1. The orientation warp is part of the animation: see EvaluateBase.)
    debug_.warpDeg = Degrees(warp_);

    // --- 2. Lean into acceleration and turns ---------------------------------------------------
    {
        glm::vec3 acc   = yawInv * simAcc_;
        float     speed = glm::length(Flatten(simVel_));
        glm::vec3 target(0.0f);
        if (tuning.lean && onFeet) {
            target.x = std::clamp(acc.z * 0.011f, -0.13f, 0.16f);                                 // pitch (about +X): forward when speeding up
            target.z = std::clamp(-(acc.x * 0.012f + yawVel_ * speed * 0.0075f), -0.17f, 0.17f);  // roll (about +Z): into the turn
            target *= tuning.leanAmount;
        }
        SpringDamper(leanAngles_, leanVel_, target, 0.12f, dt);
        if (glm::length(leanAngles_) > 1e-4f) {
            glm::quat lean = glm::angleAxis(leanAngles_.z, kAxisZ) * glm::angleAxis(leanAngles_.x, kAxisX);
            RotateGlobal(*sk_, pose_, globals_, m.hips, lean);
            // The head stays more level than the body.
            RotateGlobal(*sk_, pose_, globals_, m.head, glm::slerp(kQuatIdentity, glm::conjugate(lean), 0.6f));
        }
    }

    // --- 3. Hit reaction springs ---------------------------------------------------------------
    if (tuning.hitSprings) {
        if (glm::length(hitHips_) > 1e-4f) {
            pose_.local[sk_->Root()].pos += hitHips_;
            ComputeGlobals(*sk_, pose_, globals_);
        }
        if (glm::length(hitSpine_) > 1e-4f && !m.spineChain.empty()) {
            glm::quat q = QuatFromScaledAxis(hitSpine_ / static_cast<float>(m.spineChain.size()));
            for (int b : m.spineChain) RotateGlobal(*sk_, pose_, globals_, b, q);
        }
        if (glm::length(hitHead_) > 1e-4f) {
            glm::quat q = QuatFromScaledAxis(hitHead_ / static_cast<float>(std::max<size_t>(m.neckChain.size(), 1)));
            for (int b : m.neckChain) RotateGlobal(*sk_, pose_, globals_, b, q);
        }
        for (int s = 0; s < 2; ++s) {
            if (glm::length(hitArm_[s]) > 1e-4f) RotateGlobal(*sk_, pose_, globals_, m.upperArm[s], QuatFromScaledAxis(hitArm_[s]));
        }
    }

    // --- 4. Weapon: obstacle check, aim, muzzle lift ---------------------------------------------
    metrics_.aimErrorDeg = 0.0f;
    int weaponProp       = WeaponProp(equipped_);
    // What the barrel points at. Far away it is the crosshair point itself. Close up, the camera
    // and the weapon see that point from very different angles, and converging on it would wrench
    // the arms: there the barrel runs parallel to the view instead (the shot still goes to the
    // crosshair point).
    {
        const float kConverge = 6.0f;
        glm::vec3   eyeLevel  = mover_.Feet() + kUp * (mover_.CurrentHeight() * 0.85f);
        glm::vec3   view      = SafeNormalize(in.aimDir, Forward());
        float       ahead     = glm::dot(in.aimPoint - eyeLevel, view);
        lastAimPoint_         = ahead >= kConverge ? in.aimPoint : in.aimPoint + view * (kConverge - ahead);
    }
    {
        // Is something in the way of where the weapon would point? Probe from the body's axis at
        // shoulder height (not from the animated shoulder: the answer must not depend on the pose
        // it changes), for the length the weapon reaches when it is up, plus where the body will
        // be in a moment.
        float block = 0.0f;
        if (weaponProp >= 0 && (aimAlpha_ > 0.02f || weaponAlpha_ > 0.5f)) {
            glm::vec3 origin = mover_.Feet() + kUp * (mover_.CurrentHeight() * 0.78f);
            glm::vec3 dir    = SafeNormalize(lastAimPoint_ - origin, Forward());
            float     closing = std::max(glm::dot(Flatten(mover_.Velocity()), dir), 0.0f);
            float     reach   = aimReach_[static_cast<int>(equipped_)] + 0.16f + closing * 0.14f;
            RayHit    hit;
            if (host_->Physics().SweepSphere(origin, origin + dir * reach, 0.05f, hit, Layer::Static | Layer::Prop, mover_.BodyId())) {
                block = Saturate((reach - hit.fraction * reach) / (reach * 0.42f));
            }
        }
        wallBlock_ += (block - wallBlock_) * Damp(block > wallBlock_ ? 26.0f : 6.0f, dt);
        if (wallBlock_ < 1e-3f) wallBlock_ = 0.0f;
        metrics_.wallBlock = wallBlock_;
    }
    float aimW = SmoothStep01(aimAlpha_) * weaponAlpha_ * (1.0f - wallBlock_);
    shouldered_ = 0.0f;
    if (weaponProp >= 0) {
        const PropDef& def = host_->Props()[weaponProp].def;
        int            k   = static_cast<int>(equipped_);
        auto           muzzle = [&](glm::vec3& pos, glm::vec3& dir) {
            Xform     hand = globals_[m.hand[kRight]];
            glm::quat rot  = hand.rot * GunInHand();
            pos            = (hand * gripInHand_[kRight]).pos + rot * (def.weapon.muzzle - def.grip);
            dir            = rot * kAxisZ;
        };
        glm::vec3 pos, dir;
        bool      swayed = false;
        if (aimW > 0.01f && tuning.aimIK) {
            auto wanted = [&](const glm::vec3& muzzlePos) {
                glm::vec3 to = lastAimPoint_ - World().Apply(muzzlePos);
                glm::vec3 d  = glm::length(to) > 1.0f ? yawInv * glm::normalize(to) : debug_.aimDirChar;
                // Recoil lifts the muzzle; the shot itself has already left along the true line.
                return glm::normalize(d + kUp * std::tan(std::min(recoilAngle_, 0.5f)));
            };
            std::vector<float> shares(m.spineChain.size(), 1.0f);
            // The muzzle moves as the body turns, so the line to the target changes with it:
            // turn the spine, then lay the weapon on the line and bring the arms to it.
            muzzle(pos, dir);
            AimChain(*sk_, pose_, globals_, m.spineChain, shares, dir, wanted(pos), aimW, Radians(70.0f));
            // The steps move the shoulders on top of that; the weapon is laid after, so the
            // barrel stays on the line while the body under it sways.
            ApplySway(SmoothStep01(weaponAlpha_) * Lerp(1.0f, 0.55f, aimW) * (1.0f - CarriedLow()), dt);
            swayed = true;
            muzzle(pos, dir);
            HoldOnTarget(wanted, pos, aimW);
            muzzle(pos, dir);
            metrics_.aimErrorDeg = Degrees(std::acos(std::clamp(glm::dot(dir, wanted(pos)), -1.0f, 1.0f)));
        }
        if (!swayed) ApplySway(SmoothStep01(weaponAlpha_) * (1.0f - CarriedLow()), dt);
        // A pistol by the side: the gun arm goes back to its own swing.
        if (const float low = CarriedLow(); low > 0.0f && !freeArm_.empty()) {
            for (const auto& [bone, rot] : freeArm_) pose_.local[static_cast<size_t>(bone)].rot = glm::slerp(pose_.local[static_cast<size_t>(bone)].rot, rot, low);
            ComputeGlobals(*sk_, pose_, globals_);
            if (aimW > 0.01f && tuning.aimIK) {
                muzzle(pos, dir);
                const glm::vec3 to = lastAimPoint_ - World().Apply(pos);
                metrics_.aimErrorDeg = Degrees(std::acos(std::clamp(glm::dot(dir, glm::length(to) > 1.0f ? yawInv * glm::normalize(to) : debug_.aimDirChar), -1.0f, 1.0f)));
            }
        }
        // Not aimed, a long gun is carried level or a little down, never with the muzzle up:
        // the lasting part of any rise in the hold is taken out at the wrist (the support hand,
        // placed afterwards, follows), the swing of the steps stays.
        if (equipped_ == WeaponKind::Rifle) {
            muzzle(pos, dir);
            const float pitch = std::asin(std::clamp(dir.y, -1.0f, 1.0f));
            gunPitch_         = gunPitchKnown_ ? gunPitch_ + (pitch - gunPitch_) * (1.0f - std::exp(-dt / 0.35f)) : pitch;
            gunPitchKnown_    = true;
            const float excess = std::max(0.0f, gunPitch_ - Radians(-5.0f));
            const float w      = SmoothStep01(weaponAlpha_) * (1.0f - SmoothStep01(aimAlpha_)) * (1.0f - wallBlock_);
            if (excess * w > 1e-4f) RotateGlobal(*sk_, pose_, globals_, m.hand[kRight], glm::angleAxis(excess * w, SafeNormalize(glm::cross(kUp, dir), kAxisX)));
        }
        // Something in the way: the forearm comes down with the weapon (low ready). The wrist
        // alone, below, cannot turn a barrel far enough to clear a wall it was pointing at.
        if (wallBlock_ > 0.0f) RotateGlobal(*sk_, pose_, globals_, m.lowerArm[kRight], glm::angleAxis(SmoothStep01(wallBlock_) * weaponAlpha_ * (1.0f - CarriedLow()) * Radians(35.0f), kAxisX));
    }
    // --- Obstacle at the weapon: the hand comes back out of the wall, and the barrel swings away
    // from it. Both are measured against the real geometry (whatever way the weapon points: a
    // lowered rifle lies across the body), on the pose as animated, so the answer does not chase
    // its own correction.
    {
        glm::vec3 wantCorr(0.0f), wantRot(0.0f);  // character space: palm offset, barrel rotation (axis * angle)
        debug_.wallFree = -1.0f;
        if (weaponProp >= 0 && weaponAlpha_ > 0.05f) {
            const PropDef& def   = host_->Props()[weaponProp].def;
            const Xform    W     = World();
            auto&          phys  = host_->Physics();
            Xform          hand  = globals_[m.hand[kRight]];
            glm::quat      rot   = hand.rot * GunInHand();
            glm::vec3      ahead = Flatten(mover_.Velocity()) * 0.09f;  // where the body will be in a moment
            glm::vec3      palm  = W.Apply((hand * gripInHand_[kRight]).pos) + ahead;
            glm::vec3      tip   = palm + W.rot * (rot * (def.weapon.muzzle - def.grip));
            glm::vec3      origin(mover_.Feet().x, palm.y, mover_.Feet().z);
            RayHit         hit;
            glm::vec3      corr(0.0f);
            // 1. The hand itself: on the way from the body's axis to the palm, is there a wall?
            glm::vec3 toPalm = palm - origin;
            float     reach  = glm::length(toPalm);
            if (reach > 0.05f && phys.Raycast(origin, palm + toPalm / reach * 0.08f, hit, Layer::Static)) {
                float depth = glm::dot(hit.point - palm, hit.normal) + 0.08f;  // palm behind the surface, plus room for the fist
                if (depth > 0.0f) corr = hit.normal * std::min(depth, 0.35f);
            }
            // 2. The barrel, from the corrected hand.
            glm::vec3 from   = palm + corr;
            glm::vec3 barrel = tip - palm;
            float     length = glm::length(barrel);
            if (length > 0.02f) {
                glm::vec3 dir = barrel / length;
                glm::vec3 end = from + dir * (length + 0.06f);
                if (phys.Raycast(from, end, hit, Layer::Static)) {
                    float depth = glm::dot(hit.point - end, hit.normal) + 0.02f;  // muzzle behind the surface
                    // Swing the barrel away from the wall, muzzle going down, until it is clear. The
                    // angle that takes depends on how the barrel meets the wall (head on, far more
                    // than when it already runs along it), so it is solved for, not estimated.
                    glm::vec3 to   = glm::normalize(hit.normal - kUp * 0.6f);
                    glm::vec3 side = to - dir * glm::dot(to, dir);
                    if (depth > 0.0f && glm::length(side) > 1e-3f) {
                        side         = glm::normalize(side);
                        float a      = glm::dot(dir, hit.normal), b = glm::dot(side, hit.normal);
                        float most   = std::sqrt(a * a + b * b);
                        float need   = a + depth / (length + 0.06f);
                        float best   = std::atan2(b, a);  // the swing that takes it furthest out
                        if (best < 0.0f) best += 2.0f * kPi;  // a barrel tipped up head on goes the long way, down
                        float angle  = most > 1e-4f ? best - std::acos(std::clamp(need / most, -1.0f, 1.0f)) : 0.0f;
                        wantRot      = yawInv * (glm::normalize(glm::cross(dir, side)) * std::clamp(angle * 1.1f, 0.0f, 1.45f));
                    }
                    debug_.wallFree = hit.fraction * (length + 0.06f);
                }
            }
            wantCorr = yawInv * corr;
        }
        // In quickly, out slowly, each on its own (pulling the hand back must not drop the swing).
        wallCorr_ += (wantCorr - wallCorr_) * Damp(glm::length(wantCorr) > glm::length(wallCorr_) ? 32.0f : 5.0f, dt);
        wallRot_ += (wantRot - wallRot_) * Damp(glm::length(wantRot) > glm::length(wallRot_) ? 32.0f : 3.0f, dt);
        if (glm::length(wallCorr_) < 1e-4f) wallCorr_ = glm::vec3(0.0f);
        if (glm::length(wallRot_) < 1e-4f) wallRot_ = glm::vec3(0.0f);
        debug_.wallPull = glm::length(wallCorr_);
        debug_.wallLift = glm::length(wallRot_);
        // The swing happens at the wrist; SolveHands then moves the hand itself.
        if (weaponProp >= 0 && glm::length(wallRot_) > 0.0f) RotateGlobal(*sk_, pose_, globals_, m.hand[kRight], QuatFromScaledAxis(wallRot_));
    }

    // The gun has weight: held without aiming, it is left behind when the body sets off, stops or
    // turns, and catches up. (Aimed, the arms hold it to the line.)
    {
        const glm::vec3 vel  = Flatten(mover_.Velocity());
        glm::vec3       acc  = (vel - gunCarrierVel_) / std::max(dt, 1e-4f);
        const float     turn = WrapAngle(yaw_ - gunCarrierYaw_) / std::max(dt, 1e-4f);
        gunCarrierVel_       = vel;
        gunCarrierYaw_       = yaw_;
        const bool held = weaponProp >= 0 && state_ == BodyState::Locomotion && drawT_ < 0.0f;
        gunFree_        = held ? weaponAlpha_ * (1.0f - SmoothStep01(aimAlpha_)) * (1.0f - wallBlock_) * (1.0f - CarriedLow()) : 0.0f;
        if (!held || glm::length(acc) > 40.0f) acc = glm::vec3(0.0f);  // a teleport is not a push
        acc *= std::min(1.0f, 12.0f / std::max(glm::length(acc), 1e-4f));
        glm::vec3 goal = yawInv * acc * -0.006f;
        goal *= std::min(1.0f, 0.05f / std::max(glm::length(goal), 1e-4f));
        SpringDamper(gunLag_, gunLagVel_, goal, 0.09f, dt);
        SpringDamper(gunTwist_, gunTwistVel_, held && std::abs(turn) < 20.0f ? std::clamp(turn * -0.04f, -0.14f, 0.14f) : 0.0f, 0.09f, dt);
        if (gunFree_ > 0.0f) RotateGlobal(*sk_, pose_, globals_, m.hand[kRight], glm::angleAxis(gunTwist_ * gunFree_, kUp));
    }

    SolveHands(in, dt);

    // Muzzle for the next shot and for debug drawing.
    if (weaponProp >= 0) {
        const PropDef& def = host_->Props()[weaponProp].def;
        Xform          w   = WeaponWorld();
        debug_.muzzleWorld    = w.Apply(def.weapon.muzzle);
        debug_.muzzleDirWorld = w.rot * kAxisZ;
    }

    // --- 6. Feet -------------------------------------------------------------------------------
    SolveFeet(dt);
    if (travMove_ >= 0) TraverseFeet();  // climbing: no foot below what it is over

    // --- 7. Look-at ----------------------------------------------------------------------------
    {
        glm::vec3 want   = kFwd;
        float     weight = 0.0f;
        bool      canLook = state_ != BodyState::Action && state_ != BodyState::GetUp;
        if (tuning.lookAt && canLook) {
            if (aimAlpha_ > 0.3f) {
                want   = debug_.aimDirChar;
                weight = 1.0f;
            } else if (in.hasLookPoint) {
                glm::vec3 to = yawInv * (in.lookPoint - HeadWorld());
                if (glm::length(to) > 0.3f) {
                    want = glm::normalize(to);
                    // Things behind the shoulders are ignored instead of wrenching the neck.
                    weight = Remap(glm::dot(want, kFwd), -0.25f, 0.2f, 0.0f, 1.0f);
                }
            }
            // The sneak pose hangs the head towards the ground; a person crouch-walking still
            // looks where they are going.
            if (weight < 0.05f && crouchAlpha_ > 0.3f && state_ == BodyState::Locomotion) {
                want   = kFwd;
                weight = 0.75f * crouchAlpha_;
            }
        }
        lookWeight_ = Approach(lookWeight_, weight, 3.5f, dt);
        lookDir_    = SafeNormalize(glm::mix(lookDir_, want, Damp(7.0f, dt)), kFwd);
        if (lookWeight_ > 0.01f && !m.neckChain.empty()) {
            glm::vec3 headFwd = (globals_[m.head].rot * glm::conjugate((*sk_)[m.head].bindGlobal.rot)) * kFwd;
            std::vector<float> shares(m.neckChain.size(), 1.0f);
            shares.back() = 1.6f;
            AimChain(*sk_, pose_, globals_, m.neckChain, shares, headFwd, lookDir_, lookWeight_ * 0.85f, Radians(62.0f));
        }
    }
    eyeInChest_ = globals_[m.chest].Inverse().Apply(EyeChar());  // before the cheek goes down: no feedback
    CheekToStock();

    // --- 8. Fingers close around whatever the hand holds ---------------------------------------
    for (int s = 0; s < 2; ++s) {
        float target = 0.0f;
        if (twoHand_ >= 0) target = 0.25f;
        else if (item_[s] >= 0) target = 0.75f;
        else if (s == kRight && equipped_ != WeaponKind::None) target = gripPosed_[static_cast<int>(equipped_)] ? 0.0f : 1.0f;
        else if (s == kLeft && equipped_ != WeaponKind::None && item_[kLeft] < 0)
            target = gripPosed_[static_cast<int>(equipped_)] ? 0.0f : equipped_ == WeaponKind::Rifle ? 0.7f : 0.55f * aimAlpha_;
        itemAlpha_[s] = Approach(itemAlpha_[s], target * (state_ == BodyState::GetUp ? 0.0f : 1.0f), 6.0f, dt);
        if (itemAlpha_[s] < 0.02f) continue;
        glm::vec3 axis = SafeNormalize((globals_[m.hand[s]].rot * glm::conjugate((*sk_)[m.hand[s]].bindGlobal.rot)) * fingerAxis_[s], kAxisX);
        const float angles[3] = {Radians(52.0f), Radians(64.0f), Radians(38.0f)};
        for (int f = 1; f < 5; ++f) {
            for (int k = 0; k < 3; ++k) {
                int b = m.finger[s][f][k];
                if (b >= 0) RotateGlobal(*sk_, pose_, globals_, b, glm::angleAxis(angles[k] * itemAlpha_[s], axis));
            }
        }
    }
    if (const int held = WeaponProp(equipped_); held >= 0 && twoHand_ < 0 && drawT_ < 0.0f && state_ != BodyState::GetUp) {
        const Xform     hand = globals_[m.hand[kRight]];
        const glm::quat rot  = hand.rot * GunInHand();
        const Xform     weapon{(hand * gripInHand_[kRight]).pos - rot * host_->Props()[held].def.grip, rot};
        WrapFingers(kRight, weapon, SmoothStep01(weaponAlpha_), dt);
        // Aiming, the index goes into the guard; not aiming it lies along the side, off it.
        const float inGuard = SmoothStep01(aimAlpha_) * SmoothStep01(weaponAlpha_) * (1.0f - wallBlock_) * (1.0f - CarriedLow());
        const WeaponDef& gun = host_->Props()[held].def.weapon;
        if (inGuard > 0.01f) TriggerFinger(weapon, gun.trigger + glm::vec3(0.0f, 0.0f, 0.008f - 0.007f * triggerPull_), inGuard);
        // (the support hand round a pistol closes on the other hand, as the clip has it)
        if (equipped_ == WeaponKind::Rifle && item_[kLeft] < 0) WrapFingers(kLeft, weapon, supportW_, dt);
    }
}

void Character::TriggerFinger(const Xform& weapon, const glm::vec3& pad, float weight) {
    const auto& m = sk_->Map();
    const int   j[3] = {m.finger[kRight][1][0], m.finger[kRight][1][1], m.finger[kRight][1][2]};
    if (j[0] < 0 || j[1] < 0 || j[2] < 0) return;
    const glm::vec3 axis   = SafeNormalize((globals_[m.hand[kRight]].rot * glm::conjugate((*sk_)[m.hand[kRight]].bindGlobal.rot)) * fingerAxis_[kRight], kAxisX);
    const glm::vec3 tip    = glm::conjugate((*sk_)[j[2]].bindGlobal.rot) * (((*sk_)[j[2]].bindGlobal.pos - (*sk_)[j[1]].bindGlobal.pos) * 0.8f);
    const glm::vec3 target = weapon.Apply(pad);
    const glm::quat start[3] = {pose_.local[static_cast<size_t>(j[0])].rot, pose_.local[static_cast<size_t>(j[1])].rot, pose_.local[static_cast<size_t>(j[2])].rot};
    // Cyclic coordinate descent on the middle of the last segment: the knuckle turns any way, the
    // two joints beyond it only bend.
    for (int pass = 0; pass < 12; ++pass) {
        for (int k = 2; k >= 0; --k) {
            const glm::vec3 at   = (globals_[j[2]].pos + globals_[j[2]].Apply(tip)) * 0.5f;
            const glm::vec3 from = at - globals_[j[k]].pos, to = target - globals_[j[k]].pos;
            glm::quat       turn = kQuatIdentity;
            if (k == 0) {
                if (glm::length(from) > 1e-4f && glm::length(to) > 1e-4f) turn = FromTo(glm::normalize(from), glm::normalize(to));
            } else {
                const glm::vec3 a = from - axis * glm::dot(from, axis), b = to - axis * glm::dot(to, axis);
                if (glm::length(a) > 1e-4f && glm::length(b) > 1e-4f) turn = glm::angleAxis(std::atan2(glm::dot(glm::cross(a, b), axis), glm::dot(a, b)), axis);
            }
            RotateGlobal(*sk_, pose_, globals_, j[k], turn);
            // no joint bends more than a finger can from where the hold has it
            glm::quat& now   = pose_.local[static_cast<size_t>(j[k])].rot;
            const float most = Radians(k == 0 ? 50.0f : k == 1 ? 75.0f : 50.0f);
            const float off  = 2.0f * std::acos(std::min(1.0f, std::abs(glm::dot(start[k], now))));
            if (off > most) now = glm::slerp(start[k], glm::dot(start[k], now) < 0.0f ? -now : now, most / off);
            ComputeGlobals(*sk_, pose_, globals_);
        }
    }
    for (int k = 0; k < 3; ++k) {
        glm::quat& now = pose_.local[static_cast<size_t>(j[k])].rot;
        now            = glm::slerp(start[k], glm::dot(start[k], now) < 0.0f ? -now : now, weight);
    }
    ComputeGlobals(*sk_, pose_, globals_);
}

void Character::WrapFingers(Side s, const Xform& weapon, float weight, float dt) {
    const auto& m     = sk_->Map();
    const auto& parts = PropLibrary::Parts(equipped_);
    const Xform inv   = weapon.Inverse();
    // The support thumb does not fold like the others: its first two bones swing so that the joint
    // beyond each rests on the surface, towards it or out of it.
    if (s == kLeft) {
        for (int k = 0; k < 2; ++k) {
            const int b = m.finger[s][0][k], next = m.finger[s][0][k + 1];
            if (b < 0 || next < 0) continue;
            const glm::vec3 pivot = globals_[b].pos, end = globals_[next].pos;
            auto distance = [&](const glm::vec3& at) {
                float least = 1.0f;
                for (const WeaponPart& part : parts) least = std::min(least, PartDistance(part, at));
                return least;
            };
            const glm::vec3 q = inv.Apply(end);
            const float     d = distance(q);
            glm::vec3       want(0.0f);  // a turn, as axis * angle
            if (std::abs(d - 0.009f) > 0.002f) {
                const float     h = 0.002f;
                const glm::vec3 out(distance(q + glm::vec3(h, 0, 0)) - distance(q - glm::vec3(h, 0, 0)), distance(q + glm::vec3(0, h, 0)) - distance(q - glm::vec3(0, h, 0)),
                                    distance(q + glm::vec3(0, 0, h)) - distance(q - glm::vec3(0, 0, h)));
                const glm::vec3 from = end - pivot, to = end + weapon.rot * SafeNormalize(out, glm::vec3(1, 0, 0)) * (0.009f - d) - pivot;
                const glm::vec3 axis = glm::cross(from, to);
                if (glm::length(axis) > 1e-7f) {
                    const float angle = std::min(std::abs(d - 0.009f) / std::max(glm::length(from), 1e-3f), Radians(45.0f));
                    want              = glm::normalize(axis) * angle;
                }
            }
            glm::vec3& held = thumbWrap_[k];
            held += (want - held) * (1.0f - std::exp(-dt / 0.05f));
            if (glm::length(held) * weight > 1e-4f) RotateGlobal(*sk_, pose_, globals_, b, QuatFromScaledAxis(held * weight));
        }
    }
    // The index of the gun hand lies along the trigger, the thumbs where the hold puts them.
    for (int f = s == kRight ? 2 : 1; f < 5; ++f) {
        for (int k = 0; k < 3; ++k) {
            const int b = m.finger[s][f][k];
            if (b < 0) continue;
            const glm::vec3 axis  = SafeNormalize((globals_[m.hand[s]].rot * glm::conjugate((*sk_)[m.hand[s]].bindGlobal.rot)) * fingerAxis_[s], kAxisX);
            const glm::vec3 pivot = globals_[b].pos;
            // The far end of this segment: the next joint, or the finger tip past the last one.
            glm::vec3 end;
            if (k < 2 && m.finger[s][f][k + 1] >= 0) {
                end = globals_[m.finger[s][f][k + 1]].pos;
            } else {
                const int prev = m.finger[s][f][std::max(k - 1, 0)];
                end            = globals_[b].Apply(glm::conjugate((*sk_)[b].bindGlobal.rot) * (((*sk_)[b].bindGlobal.pos - (*sk_)[prev].bindGlobal.pos) * 0.8f));
            }
            auto gap = [&](float angle) {  // skin to surface, negative when through it
                const glm::quat turn = glm::angleAxis(angle, axis);
                auto            skin = [&](float at) {
                    const glm::vec3 q     = inv.Apply(pivot + turn * ((end - pivot) * at));
                    float           least = 1.0f;
                    for (const WeaponPart& part : parts) least = std::min(least, PartDistance(part, q) - 0.009f);
                    return least;
                };
                // The far end is what should touch; the middle of the segment only must not sink in.
                return std::min(skin(1.0f), skin(0.55f) + 0.004f);
            };
            const float now  = gap(0.0f);
            float       want = 0.0f;
            const float side = now > 0.0015f ? 1.0f : now < -0.002f ? -1.0f : 0.0f;  // close on it, or come out of it
            if (side != 0.0f) {
                float best = std::abs(now);
                for (int i = 1; i <= 14; ++i) {
                    const float angle = side * Radians(3.5f) * static_cast<float>(i);
                    const float g     = gap(angle);
                    if (g * side <= 0.0f) {  // crossed the surface: between this step and the last
                        float lo = angle - side * Radians(3.5f), hi = angle;
                        for (int j = 0; j < 5; ++j) {
                            const float mid           = 0.5f * (lo + hi);
                            (gap(mid) * side > 0.0f ? lo : hi) = mid;
                        }
                        want = 0.5f * (lo + hi);
                        break;
                    }
                    if (std::abs(g) < best) best = std::abs(g), want = angle;
                }
            }
            float& held = wrap_[s][f][k];
            held += (want - held) * (1.0f - std::exp(-dt / 0.05f));
            if (std::abs(held * weight) > 1e-4f) RotateGlobal(*sk_, pose_, globals_, b, glm::angleAxis(held * weight, axis));
        }
    }
}

// ------------------------------------------------------------------------------------------
glm::vec3 Character::EyeChar() const {
    const int head = sk_->Map().head;
    return globals_[head].pos + (globals_[head].rot * glm::conjugate((*sk_)[head].bindGlobal.rot)) * glm::vec3(-0.032f, 0.07f, 0.09f);
}

// Aiming, the weapon is laid where a shooter puts it and both arms come to it: a rifle with its
// butt in the pocket of the shoulder, a pistol with its sights between the eye and the target.
void Character::HoldOnTarget(const std::function<glm::vec3(const glm::vec3&)>& lineFrom, const glm::vec3& muzzleNow, float weight) {
    const auto&      m    = sk_->Map();
    const PropDef&   def  = host_->Props()[WeaponProp(equipped_)].def;
    const int        k    = static_cast<int>(equipped_);
    const int        ua = m.upperArm[kRight], la = m.lowerArm[kRight], hand = m.hand[kRight], cl = m.clavicle[kRight];
    const glm::quat  chestQ = globals_[m.chest].rot * glm::conjugate((*sk_)[m.chest].bindGlobal.rot);
    const glm::vec3  eye    = globals_[m.chest].Apply(eyeInChest_);
    const float      armLen = glm::length((*sk_)[la].bindGlobal.pos - (*sk_)[ua].bindGlobal.pos) + glm::length((*sk_)[hand].bindGlobal.pos - (*sk_)[la].bindGlobal.pos);
    const glm::vec3  pole    = CurrentPole(globals_, ua, la, hand, -kUp);
    const bool       rifle   = equipped_ == WeaponKind::Rifle;
    if (rifle && cl >= 0) {  // the shoulder comes up and forward to meet the stock
        const glm::vec3 arm = globals_[ua].pos - globals_[cl].pos;
        const glm::vec3 to  = arm + chestQ * glm::vec3(0.0f, 0.03f, 0.02f);
        RotateGlobal(*sk_, pose_, globals_, cl, glm::slerp(kQuatIdentity, FromTo(glm::normalize(arm), glm::normalize(to)), weight));
    }
    // The muzzle's place decides the line to the target, and the line the muzzle's place.
    glm::quat rot, handRot;
    glm::vec3 centre, muzzle = muzzleNow;
    for (int refine = 0; refine < 2; ++refine) {
    const glm::vec3 aimDir = lineFrom(muzzle);
    const glm::vec3 x      = SafeNormalize(glm::cross(kUp, aimDir), glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::vec3 y      = glm::cross(aimDir, x);
    rot                    = glm::normalize(glm::quat_cast(glm::mat3(x, y, aimDir)));  // level, sights up
    handRot                = glm::normalize(rot * glm::conjugate(GunInHand()));
    if (rifle) {
        // The pocket: inside the shoulder joint and in front of it, as high as brings the sights
        // to the eye within what a shoulder offers.
        glm::vec3   pocket = globals_[ua].pos + chestQ * glm::vec3(0.055f, 0.045f, 0.07f);
        const float under  = def.weapon.sight - def.weapon.butt.y;  // the sights above the butt
        pocket += y * std::clamp(glm::dot(eye - pocket, y) - under, -0.03f, 0.05f);
        centre      = pocket - rot * def.weapon.butt - aimDir * recoilBack_;
        shouldered_ = weight;
    } else {
        // Arms out towards the target, no further than they comfortably reach.
        const Xform     h    = globals_[hand];
        const glm::vec3 held = (h * gripInHand_[kRight]).pos - (h.rot * GunInHand()) * def.grip;  // as animated
        float           out  = std::clamp(glm::dot(held - eye, aimDir), 0.42f, 0.60f);
        for (int pass = 0; pass < 3; ++pass) {
            centre                = eye + aimDir * out - y * def.weapon.sight;
            const glm::vec3 wrist = centre + rot * def.grip - handRot * gripInHand_[kRight].pos;
            const float     over  = glm::length(wrist - globals_[ua].pos) - armLen * 0.97f;
            if (over <= 0.0f) break;
            out -= over * 1.1f;
        }
    }
    muzzle = centre + rot * def.weapon.muzzle;
    }
    const glm::vec3 wrist = centre + rot * def.grip - handRot * gripInHand_[kRight].pos;
    SolveTwoBone(*sk_, pose_, globals_, ua, la, hand, wrist, pole, weight, &handRot);
}

// A shooter brings the head down beside the stock until the eye is behind the sights.
void Character::CheekToStock() {
    const auto& m = sk_->Map();
    if (shouldered_ <= 0.01f || m.neckChain.size() < 2 || WeaponProp(equipped_) < 0) return;
    const PropDef& def  = host_->Props()[WeaponProp(equipped_)].def;
    const int      base = m.neckChain.front();
    const size_t   n    = m.neckChain.size() - 1;  // the head itself keeps looking where it looked
    float          left = Radians(32.0f) * shouldered_;
    for (int pass = 0; pass < 3 && left > 1e-3f; ++pass) {
        const Xform     hand = globals_[m.hand[kRight]];
        const glm::quat rot  = hand.rot * GunInHand();
        const glm::vec3 centre = (hand * gripInHand_[kRight]).pos - rot * def.grip;
        const glm::vec3 axis   = rot * kAxisZ;
        const glm::vec3 eye    = EyeChar();
        glm::vec3       err    = centre + rot * glm::vec3(0.0f, def.weapon.sight, 0.0f) - eye;
        err -= axis * glm::dot(err, axis);  // anywhere along the sight line will do
        if (glm::length(err) < 0.008f) break;
        const glm::vec3 lever = eye - globals_[base].pos;
        glm::vec3       turn  = QuatToScaledAxis(FromTo(glm::normalize(lever), glm::normalize(lever + err))) * shouldered_;
        const float     angle = glm::length(turn);
        if (angle < 1e-4f) break;
        turn *= std::min(angle, left) / angle;
        left -= std::min(angle, left);
        const glm::quat looking = globals_[m.head].rot;
        const glm::quat share   = QuatFromScaledAxis(turn / static_cast<float>(n));
        for (size_t i = 0; i < n; ++i) RotateGlobal(*sk_, pose_, globals_, m.neckChain[i], share);
        // Most of the way back to where it looked: the cheek lies a little over onto the stock.
        const glm::quat back = glm::slerp(kQuatIdentity, looking * glm::conjugate(globals_[m.head].rot), 0.85f);
        RotateGlobal(*sk_, pose_, globals_, m.head, back);
    }
}

// ------------------------------------------------------------------------------------------
void Character::SolveHands(const CharacterInput& in, float dt) {
    (void)in;
    if (reachWeight_ <= 0.01f) {
        reachLean_ += (0.0f - reachLean_) * Damp(11.0f, dt);
        reachShift_ += (0.0f - reachShift_) * Damp(9.0f, dt);
    }
    const auto&     m      = sk_->Map();
    const Xform     W      = World();
    const glm::quat yawInv = glm::conjugate(YawQuat(yaw_));
    metrics_.handError[0] = metrics_.handError[1] = 0.0f;
    if (!tuning.handIK) return;

    // Wrist position that puts the palm centre on `palmTarget` (character space).
    auto reach = [&](Side s, const glm::vec3& palmTarget, float weight, const glm::quat* handRot = nullptr) {
        if (weight <= 0.005f) return;
        int       hand = m.hand[s];
        glm::vec3 pole = CurrentPole(globals_, m.upperArm[s], m.lowerArm[s], hand, -kUp);
        // Twice: the wrist offset depends on the hand's orientation, which the solve changes.
        for (int iter = 0; iter < 2; ++iter) {
            glm::vec3 wrist = palmTarget - (handRot ? NLerp(globals_[hand].rot, *handRot, weight) : globals_[hand].rot) * gripInHand_[s].pos;
            SolveTwoBone(*sk_, pose_, globals_, m.upperArm[s], m.lowerArm[s], hand, wrist, pole, weight, handRot);
        }
        glm::vec3 palm = (globals_[hand] * gripInHand_[s]).pos;
        metrics_.handError[s]  = std::max(metrics_.handError[s], glm::distance(palm, palmTarget) * (weight > 0.95f ? 1.0f : 0.0f));
        debug_.handTarget[s]   = W.Apply(palmTarget);
    };

    // --- The gun's weight (the support hand follows the weapon) ---------------------------------------
    if (WeaponProp(equipped_) >= 0 && gunFree_ * glm::length(gunLag_) > 2e-4f) {
        reach(kRight, (globals_[m.hand[kRight]] * gripInHand_[kRight]).pos + gunLag_ * gunFree_, 1.0f);
    }

    // --- Obstacle: weapon hand moved back out of the wall -------------------------------------------
    if (WeaponProp(equipped_) >= 0 && glm::length(wallCorr_) > 0.0f) {
        reach(kRight, (globals_[m.hand[kRight]] * gripInHand_[kRight]).pos + wallCorr_, 1.0f);
    }

    // --- Recoil: the shot shoves the weapon hand back (the support hand follows the weapon) ----
    // A shouldered rifle is pushed back by HoldOnTarget, the shoulder giving with it.
    if (WeaponProp(equipped_) >= 0 && recoilBack_ > 1e-4f && weaponAlpha_ > 0.5f) {
        Xform     hand = globals_[m.hand[kRight]];
        glm::vec3 fwd  = (hand.rot * GunInHand()) * kAxisZ;
        reach(kRight, (hand * gripInHand_[kRight]).pos - fwd * recoilBack_, 1.0f - shouldered_);
    }

    // --- Drawing / holstering: the hand travels to where the weapon rides --------------------
    {
        float want = 0.0f;
        if (drawT_ >= 0.0f) {
            float t = Saturate(drawT_);
            // Draw: down to the holster in the first half, back up in the second. Holster: one way.
            want          = drawOut_ ? (t < 0.5f ? SmoothStep01(t * 2.0f) : 1.0f - SmoothStep01((t - 0.5f) * 2.0f)) : SmoothStep01(t);
            drawHandKind_ = drawKind_;
            drawHandW_    = want;
        } else {
            // The hand lets go of the holstered weapon and drifts back to where the animation has it.
            drawHandW_ = std::max(0.0f, drawHandW_ - dt * 4.5f);
        }
        if (drawHandW_ > 0.005f && WeaponProp(drawHandKind_) >= 0) {
            const PropDef& def  = host_->Props()[WeaponProp(drawHandKind_)].def;
            glm::vec3      grip = HolsterWorld(drawHandKind_ == WeaponKind::Rifle).Apply(def.grip);
            reach(kRight, yawInv * (grip - W.pos), drawHandW_);
        }
    }

    // --- Reaching for something to pick up -----------------------------------------------------
    if (reachWeight_ > 0.01f) {
        glm::vec3 target = yawInv * (reachPoint_ - W.pos);
        // Lean towards the object by as much as the arm falls short: hinge at the hips (the feet
        // are re-planted by the foot IK) and round the back, the way a person leans over a table.
        glm::vec3 flat = Flatten(target);
        float     need = 0.0f;
        // The weight goes over the front foot first: the hips slide towards the object.
        if (reachShift_ > 1e-3f && glm::length(flat) > 0.05f) {
            // ... and sink a little, more for things on the floor.
            pose_.local[sk_->Root()].pos += glm::normalize(flat) * reachShift_ - kUp * (reachShift_ * (0.3f + 0.5f * reachLow_));
            ComputeGlobals(*sk_, pose_, globals_);
        }
        float shiftNeed = 0.0f;
        if (glm::length(flat) > 0.05f) {
            int   sh     = m.upperArm[reachHand_];
            float armLen = glm::length((*sk_)[m.lowerArm[reachHand_]].bindGlobal.pos - (*sk_)[sh].bindGlobal.pos) +
                           glm::length((*sk_)[m.hand[reachHand_]].bindGlobal.pos - (*sk_)[m.lowerArm[reachHand_]].bindGlobal.pos);
            float shortBy = glm::length(target - globals_[sh].pos) - armLen * 0.90f;
            float lever   = std::max(globals_[sh].pos.y - globals_[m.hips].pos.y, 0.25f);
            need          = std::clamp(shortBy / lever, 0.0f, 1.05f);
            shiftNeed     = std::clamp((shortBy + reachShift_) * 0.6f, 0.0f, 0.28f);
        }
        reachShift_ += (shiftNeed * reachWeight_ - reachShift_) * Damp(9.0f, dt);
        reachLean_ += (need * reachWeight_ - reachLean_) * Damp(14.0f, dt);
        if (reachLean_ > 1e-3f && glm::length(flat) > 0.05f) {
            glm::vec3 axis = glm::normalize(glm::cross(kUp, glm::normalize(flat)));
            RotateGlobal(*sk_, pose_, globals_, m.hips, glm::angleAxis(reachLean_ * 0.55f, axis));
            for (int b : m.spineChain) RotateGlobal(*sk_, pose_, globals_, b, glm::angleAxis(reachLean_ * 0.45f / static_cast<float>(m.spineChain.size()), axis));
            // Keep the eyes on the object, not on the floor.
            RotateGlobal(*sk_, pose_, globals_, m.head, glm::angleAxis(-reachLean_ * 0.5f, axis));
        }
        bool both = reachProp_ >= 0 && host_->Props()[reachProp_].def.carry == CarryKind::TwoHand;
        if (both) {
            const Prop& p    = host_->Props()[reachProp_];
            float       half = p.def.shape.half.x + 0.01f;
            // Hands go to the sides of the crate as seen from the character.
            reach(kLeft, target + kAxisX * half, reachWeight_);
            reach(kRight, target - kAxisX * half, reachWeight_);
        } else {
            reach(reachHand_, target, reachWeight_);
        }
    }

    // --- Two-hand carry: the crate rides in front of the chest, hands on its sides -----------
    if (twoHand_ >= 0) {
        const PropDef& def = host_->Props()[twoHand_].def;
        glm::vec3      chest = globals_[m.chest].pos;
        glm::vec3      centre(chest.x * 0.5f, chest.y - 0.16f, chest.z + def.shape.half.z + 0.21f);
        twoHandChar_.pos = glm::mix(twoHandChar_.pos, centre, carryAlpha_ >= 1.0f ? 1.0f : 0.35f);
        twoHandChar_.rot = kQuatIdentity;
        float w = SmoothStep01(carryAlpha_) * (1.0f - reachWeight_);
        float half = def.shape.half.x + 0.012f;
        reach(kLeft, twoHandChar_.pos + kAxisX * half, w);
        reach(kRight, twoHandChar_.pos - kAxisX * half, w);
        twoHandWorld_ = W * twoHandChar_;
    }

    // --- Support hand on the weapon --------------------------------------------------------------
    supportW_      = 0.0f;
    int weaponProp = WeaponProp(equipped_);
    if (weaponProp >= 0 && item_[kLeft] < 0 && weaponAlpha_ > 0.01f && reachWeight_ < 0.5f) {
        int   k = static_cast<int>(equipped_);
        float w = equipped_ == WeaponKind::Rifle ? SmoothStep01(weaponAlpha_) : SmoothStep01(weaponAlpha_) * SmoothStep01(aimAlpha_) * (1.0f - CarriedLow());
        w *= 1.0f - reachWeight_;
        if (reloadTime_ >= 0.0f) w = 0.0f;  // the reload clip moves the hand itself
        if (drawT_ >= 0.0f) w *= drawOut_ ? Saturate((drawT_ - 0.6f) / 0.4f) : 1.0f - Saturate(drawT_ / 0.3f);
        Xform     hand = globals_[m.hand[kRight]];
        glm::quat rot  = hand.rot * GunInHand();
        Xform     weapon{(hand * gripInHand_[kRight]).pos, rot};
        const glm::vec3 target = weapon.Apply(supportNow_);
        // Turned on the weapon as in the hold, not rolled with the forearm.
        const glm::quat onIt = glm::normalize(weapon.rot * supportRotNow_);
        supportW_ = w;
        reach(kLeft, target, w, &onIt);
        // A long gun's support hand is out at the end of the arm: the shoulder goes out after it.
        const int lua = m.upperArm[kLeft], lcl = m.clavicle[kLeft];
        if (equipped_ == WeaponKind::Rifle && w > 0.005f && lcl >= 0) {
            const int   lla    = m.lowerArm[kLeft], lhand = m.hand[kLeft];
            const float armLen = glm::length((*sk_)[lla].bindGlobal.pos - (*sk_)[lua].bindGlobal.pos) + glm::length((*sk_)[lhand].bindGlobal.pos - (*sk_)[lla].bindGlobal.pos);
            // How far beyond the arm the wrist would have to be (continuous, unlike the miss).
            // Twice: the forearm turns the hand as it reaches, which moves the wrist wanted.
            for (int pass = 0; pass < 2; ++pass) {
                const glm::vec3 to   = target - onIt * gripInHand_[kLeft].pos - globals_[lua].pos;
                const float     over = glm::length(to) - armLen * 0.975f;
                if (over <= 0.0f) break;
                const glm::vec3 collar = globals_[lua].pos - globals_[lcl].pos;
                const glm::vec3 want   = collar + glm::normalize(to) * (over * 1.3f);
                const glm::quat turn   = FromTo(glm::normalize(collar), glm::normalize(want));
                const float     angle  = glm::length(QuatToScaledAxis(turn));
                RotateGlobal(*sk_, pose_, globals_, lcl, glm::slerp(kQuatIdentity, turn, w * std::min(1.0f, Radians(20.0f) / std::max(angle, 1e-4f))));
                metrics_.handError[kLeft] = 0.0f;
                reach(kLeft, target, w, &onIt);
            }
        }
    }

    // --- Climbing and vaulting: the hands rest on the real edge, not where the clip's was -----
    if (travMove_ >= 0) {
        for (int s = 0; s < 2; ++s) {
            glm::vec3 wristWorld;
            float     w = TraverseHandTarget(static_cast<Side>(s), wristWorld);
            if (w <= 0.005f) continue;
            glm::vec3 wrist = yawInv * (wristWorld - W.pos);
            // Out of reach of where the clip has the hand (a top much lower than the clip's):
            // let the hand be rather than wrench the arm.
            float gap = glm::distance(wrist, globals_[m.hand[s]].pos);
            w *= Saturate((0.18f - gap) / 0.1f);
            // ... or beyond the arm's length from the shoulder.
            float armLen = glm::length((*sk_)[m.lowerArm[s]].bindGlobal.pos - (*sk_)[m.upperArm[s]].bindGlobal.pos) +
                           glm::length((*sk_)[m.hand[s]].bindGlobal.pos - (*sk_)[m.lowerArm[s]].bindGlobal.pos);
            float span   = glm::distance(wrist, globals_[m.upperArm[s]].pos);
            w *= Saturate((armLen * 0.99f - span) / (armLen * 0.05f));
            reach(static_cast<Side>(s), wrist + globals_[m.hand[s]].rot * gripInHand_[s].pos, w);
        }
    }
}

// ------------------------------------------------------------------------------------------
void Character::SolveFeet(float dt) {
    const auto&     m      = sk_->Map();
    const Xform     W      = World();
    const glm::quat yawInv = glm::conjugate(W.rot);
    auto&           phys   = host_->Physics();
    const bool      onFeet = (state_ == BodyState::Locomotion || state_ == BodyState::Land || state_ == BodyState::JumpStart) && mover_.Grounded();
    footIKWeight_          = Approach(footIKWeight_, (onFeet && tuning.footIK) ? 1.0f : 0.0f, 7.0f, dt);
    const float speed      = glm::length(Flatten(mover_.Velocity()));
    const bool  standing   = speed < 0.2f && glm::length(Flatten(simVel_)) < 0.25f && state_ == BodyState::Locomotion;

    glm::vec3 animAnkle[2], animToe[2], target[2];
    glm::quat animRot[2], targetRot[2];
    float     offset[2] = {0.0f, 0.0f};

    // --- Pass 1: ground under each foot ------------------------------------------------------
    for (int s = 0; s < 2; ++s) {
        // Animated positions, without the hip drop that was already applied this frame.
        animAnkle[s] = globals_[m.foot[s]].pos - kUp * prePelvis_;
        animToe[s]   = m.toe[s] >= 0 ? globals_[m.toe[s]].pos - kUp * prePelvis_ : animAnkle[s];
        animRot[s]   = globals_[m.foot[s]].rot;
        glm::vec3 world = W.Apply(animAnkle[s]) + foot_[s].offset;
        float     feetY = mover_.Feet().y;
        RayHit    hit;
        float     groundY = feetY;
        glm::vec3 normal  = kUp;
        if (phys.Raycast({world.x, feetY + 0.55f, world.z}, {world.x, feetY - 0.75f, world.z}, hit, Layer::Static) && hit.normal.y > 0.5f) {
            groundY = hit.point.y;
            normal  = hit.normal;
        }
        FootState& f = foot_[s];
        // Ground samples jump at step edges; smooth them so the foot glides up instead of popping.
        if (footIKWeight_ <= 0.01f) {
            f.groundY = groundY;
            f.normal  = normal;
        } else {
            f.groundY += (groundY - f.groundY) * Damp(24.0f, dt);
            f.normal = glm::normalize(glm::mix(f.normal, normal, Damp(14.0f, dt)));
        }
        offset[s] = f.groundY - feetY;
    }

    // --- Pass 2: where each foot should be -----------------------------------------------------
    bool strayed = false;
    for (int s = 0; s < 2; ++s) {
        FootState& f    = foot_[s];
        Side       side = static_cast<Side>(s);
        target[s]       = animAnkle[s];
        target[s].y += offset[s];
        glm::vec3 animWorld = W.Apply(target[s]);
        // Heading of the foot on the ground plane (world), from the animation.
        glm::vec3 fwdLocal = glm::conjugate((*sk_)[m.foot[s]].bindGlobal.rot) * kFwd;
        float     animYaw  = YawOf(Flatten(W.rot * (animRot[s] * fwdLocal)));
        // Horizontal reach from the hip joint; past this the leg cannot plant the foot at all.
        glm::vec3 hip     = globals_[m.thigh[s]].pos - kUp * prePelvis_;
        float     legLen  = sk_->LegLength(side);

        // Foot locking: a planted foot stays where it landed. The lock is an offset from the
        // animated foot: engaging starts from wherever the foot is now, releasing lets the
        // offset decay, so the foot never jumps.
        bool wantLock = tuning.footLock && onFeet && contact_[s] > 0.5f;
        if (wantLock && !f.locked && !f.released) {
            f.locked   = true;
            f.lockPos  = animWorld + f.offset;
            f.lockYaw  = animYaw + f.yawOffset;
            f.stepping = false;
        } else if (!wantLock) {
            f.locked   = false;
            f.released = false;  // the next contact may lock again
            f.stepping = false;
        }
        if (f.locked) {
            float drift   = glm::length(Flatten(animWorld - f.lockPos));
            float yawDiff = std::abs(AngleDiff(animYaw, f.lockYaw));
            if (standing) {
                // Standing still: the body turned or shifted, so take a small step to follow.
                bool otherBusy = foot_[1 - s].stepping;
                if (f.stepping && f.stepRelative) f.stepping = false;  // a step begun while moving: start over, standing
                // One foot ahead of the other is how someone who just stopped stands: only a foot
                // a long way ahead or behind steps back into line, a sideways one much sooner.
                // (With one limit for both, the leading foot was drawn back after every stop.)
                const glm::vec3 off  = yawInv * Flatten(animWorld - f.lockPos);
                // (Getting up from picking something up is not stopping: there the foot comes back.)
                const bool      away = std::abs(off.x) > 0.13f || std::abs(off.z) > (rehomeFeet_ ? 0.12f : 0.30f);
                strayed |= away;
                if (!f.stepping && !otherBusy && (away || yawDiff > Radians(32.0f))) {
                    f.stepping    = true;
                    f.stepRelative = false;
                    f.stepT       = 0.0f;
                    f.stepFrom    = f.lockPos;
                    f.stepYawFrom = f.lockYaw;
                }
                if (f.stepping) {
                    f.stepT += dt / 0.26f;
                    float k   = SmoothStep01(f.stepT);
                    f.lockPos = glm::mix(f.stepFrom, animWorld, k);
                    f.lockYaw = f.stepYawFrom + AngleDiff(animYaw, f.stepYawFrom) * k;
                    if (f.stepT >= 1.0f) f.stepping = false;
                }
            } else {
                // The planted point has become one the leg cannot hold: the animation moved on
                // (a change of gait under a planted foot), or the hip is too far from it. The
                // foot does not drag itself to the new place: it picks up and puts down again,
                // a quick corrective step, and holds there.
                glm::vec3 lockChar = yawInv * (f.lockPos - W.pos);
                float     reach    = glm::length(Flatten(lockChar - hip));
                if (f.stepping && !f.stepRelative) f.stepping = false;  // a step begun standing still
                if (!f.stepping && (drift > tuning.footLockMaxDist || reach > legLen * 0.80f)) {
                    f.stepping    = true;
                    f.stepRelative = true;
                    f.stepT       = 0.0f;
                    f.stepFrom    = f.lockPos - animWorld;  // measured from the animated foot: the body is moving
                    f.stepYawFrom = AngleDiff(f.lockYaw, animYaw);
                    ++debug_.resteps;
                }
                if (f.stepping) {
                    // The step closes the distance to the animated foot, which travels with the
                    // body. (From a point fixed in the world, a running body would leave the foot
                    // a stride behind before the step is over.)
                    f.stepT += dt / 0.15f;
                    float k   = SmoothStep01(f.stepT);
                    f.lockPos = animWorld + f.stepFrom * (1.0f - k);
                    f.lockYaw = animYaw + f.stepYawFrom * (1.0f - k);
                    if (f.stepT >= 1.0f) f.stepping = false;
                }
            }
        }
        if (f.locked) {
            f.offset    = Flatten(f.lockPos - animWorld);
            f.yawOffset = std::clamp(AngleDiff(f.lockYaw, animYaw), -Radians(55.0f), Radians(55.0f));
        } else {
            float decay = std::exp(-dt * 12.0f);
            f.offset *= decay;
            f.yawOffset *= decay;
        }
        f.blend = Approach(f.blend, f.locked ? 1.0f : 0.0f, f.locked ? 14.0f : 6.0f, dt);

        glm::vec3 offChar = yawInv * f.offset;
        target[s].x += offChar.x;
        target[s].z += offChar.z;
        if (f.stepping) target[s].y += std::sin(kPi * Saturate(f.stepT)) * 0.045f;
        glm::quat rot = glm::angleAxis(f.yawOffset, kUp) * animRot[s];

        // Grounding: while in contact, the lowest point of the foot sits exactly on the ground
        // (clips float or sink by a few centimetres, and blends of clips more so).
        float low = animAnkle[s].y - sk_->AnkleHeight(side);
        if (m.toe[s] >= 0) low = std::min(low, animToe[s].y - (*sk_)[m.toe[s]].bindGlobal.pos.y);
        f.ground = Approach(f.ground, (onFeet && contact_[s] > 0.5f) ? 1.0f : 0.0f, contact_[s] > 0.5f ? 14.0f : 7.0f, dt);
        target[s].y -= low * f.ground;
        // A swinging foot must still clear the ground it passes over.
        float clearance = (target[s].y - offset[s]) - sk_->AnkleHeight(side);
        if (clearance < 0.0f) target[s].y -= clearance;

        // Sole follows the slope while the foot is near the ground.
        float     nearGround = 1.0f - Saturate((low * (1.0f - f.ground)) / 0.14f);
        glm::vec3 nChar      = yawInv * f.normal;
        rot                  = glm::slerp(kQuatIdentity, FromTo(kUp, nChar), nearGround) * rot;
        // On a slope the ankle rises by the sole's tilt; keep the sole on the surface.
        target[s].y += (1.0f / std::max(nChar.y, 0.6f) - 1.0f) * sk_->AnkleHeight(side) * nearGround;
        // The toes must clear the ground too (a foot pitched down in its swing would dig in).
        if (m.toe[s] >= 0) {
            glm::vec3 toeOffset = rot * (glm::conjugate(animRot[s]) * (animToe[s] - animAnkle[s]));
            float     toeY      = target[s].y + toeOffset.y;
            float     floorY    = offset[s] + (*sk_)[m.toe[s]].bindGlobal.pos.y;
            if (toeY < floorY) target[s].y += floorY - toeY;
        }
        targetRot[s] = rot;
    }

    if (!standing || (!strayed && !foot_[0].stepping && !foot_[1].stepping)) rehomeFeet_ = false;

    // --- Pelvis: lower it just enough for both feet to reach their targets -------------------
    float need = 0.0f;
    if (onFeet) {
        for (int s = 0; s < 2; ++s) {
            glm::vec3 hip   = globals_[m.thigh[s]].pos - kUp * prePelvis_;
            float     reach = sk_->LegLength(static_cast<Side>(s)) * 0.975f;
            glm::vec3 d     = target[s] - hip;
            float     h     = glm::length(Flatten(d));
            if (h >= reach) continue;  // out of reach sideways; dropping the hips will not help
            float maxDown = std::sqrt(reach * reach - h * h);
            // Near the edge of its reach a foot would ask for the hips to come all the way down to
            // its own height (and for nothing just beyond the edge). Such a foot is about to let
            // go; it gets less and less of a say.
            float say = Saturate((reach - h) / (0.3f * reach));
            need      = std::max(need, (-d.y - maxDown) * say);
        }
    }
    // Down quickly (a foot must reach), up slowly: on a slope the need comes and goes with every
    // stride, and following it both ways would make the hips bob.
    float pelvisTarget = -std::min(need, 0.5f);
    SpringDamper(pelvisOffset_, pelvisVel_, pelvisTarget, pelvisTarget < pelvisOffset_ ? tuning.pelvisHalflife * 0.7f : 0.28f, dt);
    // The spring gives the feel; reach is a hard limit on top of it (still continuous, since
    // the need itself changes smoothly).
    if (pelvisOffset_ > pelvisTarget + 0.012f) {
        pelvisOffset_ = pelvisTarget + 0.012f;
        pelvisVel_    = std::min(pelvisVel_, 0.0f);
    }
    pelvisOffset_         = std::min(pelvisOffset_, 0.0f);
    metrics_.pelvisOffset = pelvisOffset_;
    float pelvisDelta = pelvisOffset_ * footIKWeight_ - prePelvis_;  // only what changed this frame
    if (std::abs(pelvisDelta) > 1e-6f) {
        pose_.local[sk_->Root()].pos.y += pelvisDelta;
        ComputeGlobals(*sk_, pose_, globals_);
    }

    // --- Pass 3: solve the legs ----------------------------------------------------------------
    for (int s = 0; s < 2; ++s) {
        FootState& f          = foot_[s];
        debug_.footTarget[s]  = W.Apply(target[s]);
        debug_.footLockPos[s] = f.lockPos;
        debug_.locked[s]      = f.locked;
        debug_.contact[s]     = contact_[s];
        metrics_.legStretch[s] = 0.0f;
        if (footIKWeight_ <= 0.0f) continue;
        glm::vec3 pole = CurrentPole(globals_, m.thigh[s], m.calf[s], m.foot[s], kFwd);
        auto      res  = SolveTwoBone(*sk_, pose_, globals_, m.thigh[s], m.calf[s], m.foot[s], target[s], pole, footIKWeight_, &targetRot[s]);
        metrics_.legStretch[s] = res.stretch;
    }
}

// ------------------------------------------------------------------------------------------
void Character::UpdateAttachments(float dt) {
    auto&       phys  = host_->Physics();
    auto&       props = host_->Props();
    const auto& m     = sk_->Map();
    const Xform W     = World();
    // A freshly grabbed prop travels the last few centimetres into the hand instead of jumping.
    auto place = [&](int prop, const Xform& target) {
        Prop& p = props[prop];
        p.attachT += dt;
        float k = SmoothStep01(p.attachT / 0.16f);
        phys.MoveKinematic(p.body, k >= 1.0f ? target : XformLerp(p.attachFrom, target, k));
    };

    // Equipped weapon in the hand; the other one holstered on the body.
    auto holster = [&](int prop, bool rifle) {
        if (prop >= 0) place(prop, HolsterWorld(rifle));
    };
    if (pistolProp_ >= 0) {
        if (equipped_ == WeaponKind::Pistol) place(pistolProp_, WeaponWorld());
        else holster(pistolProp_, false);
    }
    if (rifleProp_ >= 0) {
        if (equipped_ == WeaponKind::Rifle) place(rifleProp_, WeaponWorld());
        else holster(rifleProp_, true);
    }
    for (int s = 0; s < 2; ++s) {
        if (item_[s] < 0) continue;
        const PropDef& def   = props[item_[s]].def;
        float          thick = def.shape.type == ShapeDesc::Sphere ? def.shape.radius : def.shape.type == ShapeDesc::Cylinder ? def.shape.half.x : def.shape.half.y;
        Xform          palm  = W * globals_[m.hand[s]] * gripInHand_[s];
        glm::quat      rot   = palm.rot;
        // Flat things (bricks) lie against the palm: their thin axis along the palm normal.
        if (def.shape.type == ShapeDesc::Box) rot = palm.rot * FromTo(kUp, palmNormalLocal_[s]);
        place(item_[s], {palm.pos + palm.rot * palmNormalLocal_[s] * (thick + 0.004f), rot});
    }
    if (twoHand_ >= 0) place(twoHand_, twoHandWorld_);
}

// ------------------------------------------------------------------------------------------
void Character::UpdateMetrics(float dt) {
    const auto& m = sk_->Map();
    const Xform W = World();
    // Bone angular speed and its change: pops and jitter show up as spikes here.
    float maxSpeed = 0.0f, maxAccel = 0.0f;
    const bool comparable = prevGlobals_.size() == globals_.size();
    auto track = [&](int b) {
        if (b < 0 || !comparable) return;
        glm::vec3 w = QuatToScaledAxis(globals_[b].rot * glm::conjugate(prevGlobals_[b].rot)) / dt;
        maxSpeed    = std::max(maxSpeed, glm::length(w));
        maxAccel    = std::max(maxAccel, glm::length(w - prevBoneVel_[b]) / dt);
        prevBoneVel_[b] = w;
    };
    // Feet, hands and fingers are left out: heel strikes and grips are legitimately abrupt.
    track(m.hips);
    for (int b : m.spineChain) track(b);
    for (int b : m.neckChain) track(b);
    for (int s = 0; s < 2; ++s) {
        track(m.upperArm[s]);
        track(m.lowerArm[s]);
        track(m.thigh[s]);
        track(m.calf[s]);
    }
    metrics_.poseSpeed      = maxSpeed;
    metrics_.poseAccel      = maxAccel;
    metrics_.inertialEnergy = inertial_.Energy();

    const bool onFeet = state_ == BodyState::Locomotion && mover_.Grounded() && footIKWeight_ > 0.95f;
    for (int s = 0; s < 2; ++s) {
        glm::vec3  world = W.Apply(globals_[m.foot[s]].pos);
        FootState& f     = foot_[s];
        // Planted according to the animation, whether or not the lock is holding it: a foot that
        // let go early and skates still counts.
        bool       planted = onFeet && contact_[s] > 0.5f && !f.stepping && f.ground > 0.9f;
        metrics_.footSlide[s]   = planted ? glm::length(Flatten(world - f.prevWorld)) / dt : 0.0f;
        metrics_.footPlanted[s] = planted;
        // Lowest point of the foot against the ground under it: > 0 floats, < 0 sinks in.
        float low = world.y - sk_->AnkleHeight(static_cast<Side>(s));
        if (m.toe[s] >= 0) low = std::min(low, W.Apply(globals_[m.toe[s]].pos).y - (*sk_)[m.toe[s]].bindGlobal.pos.y);
        float gap             = low - f.groundY;
        metrics_.footError[s] = !onFeet ? 0.0f : planted ? gap : std::min(gap, 0.0f);
        f.prevWorld           = world;
    }
    // Weapon handling.
    {
        auto& phys = host_->Physics();
        metrics_.gripError = metrics_.weaponRollDeg = metrics_.stockGap = metrics_.aimMiss = metrics_.muzzleInWall = 0.0f;
        metrics_.eyeOffSight = -1.0f;
        metrics_.recoil    = recoilAngle_;
        int w = WeaponProp(equipped_);
        if (w >= 0 && state_ != BodyState::Ragdoll && state_ != BodyState::Dead) {
            const Prop& prop   = host_->Props()[w];
            Xform       weapon = phys.GetPose(prop.body);
            glm::vec3   palm   = HandGripWorld(kRight).pos;
            if (prop.attachT > 0.2f) metrics_.gripError = glm::distance(weapon.Apply(prop.def.grip), palm);
            glm::vec3 muzzle = weapon.Apply(prop.def.weapon.muzzle), dir = weapon.rot * kAxisZ;
            RayHit    hit;
            float     len = glm::distance(palm, muzzle);
            if (len > 1e-3f && phys.Raycast(palm, muzzle, hit, Layer::Static)) metrics_.muzzleInWall = (1.0f - hit.fraction) * len;
            bool steady = aimAlpha_ > 0.97f && weaponAlpha_ > 0.97f && wallBlock_ < 0.02f && drawT_ < 0.0f && prop.attachT > 0.3f;
            if (steady) {
                metrics_.weaponRollDeg = Degrees(std::asin(std::clamp(std::abs((weapon.rot * kAxisX).y), 0.0f, 1.0f)));
                glm::vec3 to = lastAimPoint_ - muzzle;
                // Distance from the crosshair point to the barrel's line, with the recoil climb taken out.
                glm::vec3 unkicked = glm::normalize(dir - kUp * std::tan(std::min(recoilAngle_, 0.5f)));
                metrics_.aimMiss   = Degrees(std::acos(std::clamp(glm::dot(unkicked, SafeNormalize(to, unkicked)), -1.0f, 1.0f)));
                if (equipped_ == WeaponKind::Rifle) {
                    glm::vec3 stock    = weapon.Apply(prop.def.weapon.butt);
                    metrics_.stockGap  = glm::distance(stock, W.Apply(globals_[m.upperArm[kRight]].pos));
                }
                const glm::vec3 eye  = W.Apply(EyeChar()) - weapon.Apply({0.0f, prop.def.weapon.sight, 0.0f});
                metrics_.eyeOffSight = glm::length(eye - dir * glm::dot(eye, dir));
            }
        }
        for (int s = 0; s < 2; ++s) {
            metrics_.itemGap[s] = 0.0f;
            if (item_[s] >= 0 && host_->Props()[item_[s]].attachT > 0.2f) {
                metrics_.itemGap[s] = glm::distance(phys.GetPose(host_->Props()[item_[s]].body).pos, HandGripWorld(static_cast<Side>(s)).pos);
            }
        }
    }
    glm::vec3 headUp   = (globals_[m.head].rot * glm::conjugate((*sk_)[m.head].bindGlobal.rot)) * kUp;
    metrics_.headTilt  = Degrees(std::acos(std::clamp(headUp.y, -1.0f, 1.0f)));
    debug_.phase       = phase_;
    debug_.playRate    = playRate_;
}

}  // namespace loco
