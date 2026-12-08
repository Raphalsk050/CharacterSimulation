// CharacterAnim.cpp - clip selection and blending: locomotion blend spaces, air/action clips and
// the upper-body layers (weapons, carrying, throwing, flinches).
#include "character/Character.h"

namespace loco {

namespace {

// Time at which the fastest motion of `bone` happens (used to find a throw's release frame).
float PeakSpeedTime(const Clip& c, const Skeleton& sk, int bone) {
    Pose               p;
    std::vector<Xform> g;
    glm::vec3          prev(0.0f);
    float              best = 0.0f, bestT = c.duration * 0.5f;
    const int          n = std::max(2, static_cast<int>(c.duration * 60.0f));
    for (int i = 0; i <= n; ++i) {
        float t = c.duration * static_cast<float>(i) / static_cast<float>(n);
        c.Sample(t, p, sk);
        ComputeGlobals(sk, p, g);
        if (i > 0) {
            float v = glm::length(g[bone].pos - prev);
            if (v > best) {
                best  = v;
                bestT = t;
            }
        }
        prev = g[bone].pos;
    }
    return bestT;
}

float Approach(float value, float target, float rate, float dt) {
    float d = target - value, step = rate * dt;
    return std::abs(d) <= step ? target : value + (d > 0.0f ? step : -step);
}

// Keeps the lowest foot at standing height: jump clips carry their own vertical motion, and the
// capsule already provides the real one. Up (a jump's rise) and down: some falling loops drop the
// whole body through the clip (the Epic one falls 26 m in 3.3 s) and would sink the hips below
// the capsule.
void RemoveVerticalRootMotion(const Skeleton& sk, Pose& pose) {
    std::vector<Xform> g;
    ComputeGlobals(sk, pose, g);
    const auto& m   = sk.Map();
    float       low = 1e9f;
    for (int s = 0; s < 2; ++s) {
        low = std::min(low, g[m.foot[s]].pos.y - sk.AnkleHeight(static_cast<Side>(s)));
        if (m.toe[s] >= 0) low = std::min(low, g[m.toe[s]].pos.y - sk[m.toe[s]].bindGlobal.pos.y);
    }
    if (std::abs(low) < 100.0f) pose.local[sk.Root()].pos.y -= low;
}

}  // namespace

// Every clip is placed at a speed the game actually asks for, when that is within a playback rate
// nobody notices. Steady walking, jogging, sprinting and strafing then play one clip at (almost)
// its own speed, and two clips only mix on the way from one gait to the next.
float Character::FitRate(const char* slot, std::initializer_list<float> targets) const {
    const Clip* c    = anims_->Get(slot);
    float       rate = anims_->Rate(slot);
    if (!c || c->speed * rate < 0.05f) return rate;
    constexpr float kSlowest = 0.85f, kFastest = 1.2f;
    float           natural = c->speed * rate, best = 1.0f, bestBy = 1e9f;
    for (float target : targets) {
        float k  = target / natural;
        float by = std::abs(std::log(k));
        if (by < bestBy) {
            bestBy = by;
            best   = k;
        }
    }
    return rate * std::clamp(best, kSlowest, kFastest);  // out of reach: as near as the limits allow
}

void Character::BuildBlendSpaces() {
    standSpace_.Clear();
    crouchSpace_.Clear();
    auto get = [&](const char* slot) { return anims_->Get(slot); };
    auto fit = [&](const char* slot, std::initializer_list<float> targets) { return FitRate(slot, targets); };
    const CharacterTuning& t = tuning;
    standSpace_.AddAt(get(idleSlot_.c_str()) ? get(idleSlot_.c_str()) : get("idle"), glm::vec2(0.0f));
    for (const char* slot : {"walk_f", "jog_f", "run_f", "sprint_f"}) standSpace_.Add(get(slot), fit(slot, {t.walkSpeed, t.jogSpeed, t.sprintSpeed}));
    for (const char* slot : {"walk_b", "walk_l", "walk_r", "run_b", "run_l", "run_r"}) standSpace_.Add(get(slot), fit(slot, {t.aimSpeed, t.aimJogSpeed}));
    // The diagonals, where the set has them: between two of the four ways the legs were turned
    // (orientation warp) up to 56 degrees off the clip, a planted foot held where it was, and the
    // swinging leg went through it (aim_player). Each way within 22.5 degrees of a clip instead.
    for (const char* slot : {"walk_fl", "walk_fr", "walk_bl", "walk_br", "run_fl", "run_fr", "run_bl", "run_br"})
        if (get(slot)) standSpace_.Add(get(slot), fit(slot, {t.aimSpeed, t.aimJogSpeed}));
    crouchSpace_.AddAt(get("crouch_idle"), glm::vec2(0.0f));
    crouchSpace_.Add(get("crouch_f"), fit("crouch_f", {t.crouchSpeed}));
    // Crouched walking every way, where the set has it (the new pack's sneaking walk).
    for (const char* slot : {"crouch_walk_b", "crouch_walk_l", "crouch_walk_r", "crouch_walk_fl", "crouch_walk_fr", "crouch_walk_bl", "crouch_walk_br"})
        if (get(slot)) crouchSpace_.Add(get(slot), fit(slot, {t.crouchSpeed}));
    // The crouched run, every way (a set without these clips has the slow walk alone, played faster).
    for (const char* slot : {"crouch_run_f", "crouch_run_b", "crouch_run_l", "crouch_run_r", "crouch_run_fl", "crouch_run_fr", "crouch_run_bl", "crouch_run_br"}) {
        if (get(slot)) crouchSpace_.Add(get(slot), fit(slot, {t.crouchRunSpeed}));
    }
    standSpace_.Analyze(*sk_);
    crouchSpace_.Analyze(*sk_);
    builtFor_[0] = t.walkSpeed, builtFor_[1] = t.jogSpeed, builtFor_[2] = t.sprintSpeed, builtFor_[3] = t.aimSpeed, builtFor_[4] = t.aimJogSpeed, builtFor_[5] = t.crouchSpeed, builtFor_[6] = t.crouchRunSpeed;
    BuildMotionDatabase();  // (the same clips at the same rates)
}

void Character::Rebind() {
    animVersion_ = anims_->Version();
    BuildBlendSpaces();
    BuildCoverClips();
    BuildSlopeClips();
    BuildMeleeClips();
    // (Read off the clips alone: again only when they change, not for a new idle.)
    if (travVersion_ != animVersion_) {
        BuildTraverseMoves();
        BuildTurns();
        travVersion_ = animVersion_;
    }
    const auto& m = sk_->Map();
    // The body parts that touch in a standing pose (arm against the chest) do not collide.
    if (const Clip* idle = anims_->Get(idleSlot_.c_str())) {
        Pose               p;
        std::vector<Xform> g;
        idle->Sample(0.0f, p, *sk_);
        ComputeGlobals(*sk_, p, g);
        ragdoll_.SetupSelfCollision(*sk_, g);
    }
    body_.Init(sk_, anims_, &ragdoll_, &host_->Physics(), idleSlot_);

    jumpTakeoff_ = 0.25f;
    if (const Clip* c = anims_->Get("jump_start")) {
        jumpTakeoff_ = c->duration * 0.35f;
        for (int f = 0; f < c->frames; ++f) {
            if (std::min(c->footHeight[kLeft][f], c->footHeight[kRight][f]) > 0.06f) {
                jumpTakeoff_ = c->duration * static_cast<float>(f) / static_cast<float>(c->frames - 1);
                break;
            }
        }
    }
    landContact_ = 0.0f;
    if (const Clip* c = anims_->Get("jump_land")) {
        for (int f = 0; f < c->frames; ++f) {
            if (std::min(c->footHeight[kLeft][f], c->footHeight[kRight][f]) < 0.03f) {
                landContact_ = c->duration * static_cast<float>(f) / static_cast<float>(c->frames - 1);
                break;
            }
        }
    }
    throwRelease_ = 0.5f;
    if (const Clip* c = anims_->Get("throw")) throwRelease_ = PeakSpeedTime(*c, *sk_, m.hand[kRight]);

    // Weapon orientation in the hand, calibrated so that the aim pose points the muzzle straight
    // ahead with the sights up; the support-hand position is taken from the same pose.
    auto calibrate = [&](WeaponKind kind, const char* slot, bool axisFromHands) {
        const Clip* c = anims_->Get(slot);
        int         k = static_cast<int>(kind);
        supportInWeapon_[k]    = glm::vec3(0.0f, -0.02f, 0.12f);
        supportRotInWeapon_[k] = kQuatIdentity;
        socketAds_[k]          = kQuatIdentity;
        if (!c) return;
        Pose               p;
        std::vector<Xform> g;
        c->Sample(0.0f, p, *sk_);
        ComputeGlobals(*sk_, p, g);
        Xform     right = g[m.hand[kRight]] * gripInHand_[kRight];
        Xform     left  = g[m.hand[kLeft]] * gripInHand_[kLeft];
        glm::vec3 z     = kFwd;
        if (axisFromHands) {
            glm::vec3 d = left.pos - right.pos;
            if (glm::length(d) > 0.12f && glm::normalize(d).z > 0.3f) z = glm::normalize(d);
        }
        glm::vec3 x    = SafeNormalize(glm::cross(kUp, z), glm::vec3(1, 0, 0));
        glm::vec3 y    = glm::cross(z, x);
        glm::quat rot  = glm::normalize(glm::quat_cast(glm::mat3(x, y, z)));
        weaponRotInHand_[k] = glm::normalize(glm::conjugate(g[m.hand[kRight]].rot) * rot);
        Xform weapon{right.pos, rot};
        supportInWeapon_[k]    = weapon.Inverse().Apply(left.pos);
        supportRotInWeapon_[k] = glm::normalize(glm::conjugate(rot) * g[m.hand[kLeft]].rot);
        if (!c->SocketAt(0.0f, socketAds_[k])) socketAds_[k] = kQuatIdentity;
    };
    // How far the muzzle reaches from the shoulder in the aim pose (used to probe for walls).
    auto reachOf = [&](WeaponKind kind, const char* slot, float muzzleAhead) {
        const Clip* c = anims_->Get(slot);
        if (!c) return;
        Pose               p;
        std::vector<Xform> g;
        c->Sample(0.0f, p, *sk_);
        ComputeGlobals(*sk_, p, g);
        glm::vec3 palm = (g[m.hand[kRight]] * gripInHand_[kRight]).pos;
        aimReach_[static_cast<int>(kind)] = glm::length(Flatten(palm - g[m.upperArm[kRight]].pos)) + muzzleAhead;
    };
    reachOf(WeaponKind::Pistol, "pistol_aim", 0.16f);
    reachOf(WeaponKind::Rifle, "rifle_aim", 0.58f);
    calibrate(WeaponKind::Pistol, "pistol_aim", false);
    calibrate(WeaponKind::Rifle, "rifle_aim", true);
    // How far up and down the aim poses point (whatever their source, read off the pose itself).
    auto tiltOf = [&](WeaponKind kind, const char* slot, int i) {
        const int k   = static_cast<int>(kind);
        aimTilt_[k][i] = Radians(tuning.aimPoseAngle) * (i == 0 ? 1.0f : -1.0f);
        const Clip* c = anims_->Get(slot);
        if (!c) return;
        Pose               p;
        std::vector<Xform> g;
        c->Sample(0.0f, p, *sk_);
        ComputeGlobals(*sk_, p, g);
        const float pitch = std::asin(std::clamp(((g[m.hand[kRight]].rot * weaponRotInHand_[k]) * kFwd).y, -1.0f, 1.0f));
        if (pitch * (i == 0 ? 1.0f : -1.0f) > Radians(15.0f)) aimTilt_[k][i] = pitch;
    };
    // Whether the hold clip closes the hand on the grip itself (then nothing is to be added).
    auto posed = [&](WeaponKind kind, const char* slot) {
        const int   k = static_cast<int>(kind);
        gripPosed_[k] = false;
        const Clip* c = anims_->Get(slot);
        const int   a = m.finger[kRight][2][0], b = m.finger[kRight][2][1], d = m.finger[kRight][2][2];
        if (!c || a < 0 || b < 0 || d < 0) return;
        Pose               p;
        std::vector<Xform> g;
        c->Sample(0.0f, p, *sk_);
        ComputeGlobals(*sk_, p, g);
        const float bend = std::acos(std::clamp(glm::dot(glm::normalize(g[b].pos - g[a].pos), glm::normalize(g[d].pos - g[b].pos)), -1.0f, 1.0f));
        gripPosed_[k]    = bend > Radians(35.0f);  // the middle finger's second joint, wrapped round
    };
    // Where the right eye is on the chest, until the first tick has posed the head.
    {
        const Xform& chest = (*sk_)[m.chest].bindGlobal;
        eyeInChest_        = chest.Inverse().Apply((*sk_)[m.head].bindGlobal.pos + glm::vec3(-0.032f, 0.07f, 0.09f));
    }
    posed(WeaponKind::Pistol, "pistol_aim");
    posed(WeaponKind::Rifle, "rifle_aim");
    tiltOf(WeaponKind::Pistol, "pistol_aim_up", 0);
    tiltOf(WeaponKind::Pistol, "pistol_aim_down", 1);
    tiltOf(WeaponKind::Rifle, "rifle_aim_up", 0);
    tiltOf(WeaponKind::Rifle, "rifle_aim_down", 1);
    BuildArmedLayers();
}

const Clip* Character::ReloadClip() const {
    if (const WeaponModel model = EquippedModel(); model != WeaponModel::None)
        if (const Clip* c = anims_->Get(Weapons::Reload(model).slot.c_str())) return c;
    if (equipped_ == WeaponKind::Rifle)
        if (const Clip* c = anims_->Get("rifle_reload")) return c;
    return anims_->Get("pistol_reload");
}

// --------------------------------------------------------------------------------------------
void Character::EvaluateBase(float dt, Pose& out) {
    ++animTick_;
    debug_.match.on    = false;
    debug_.slopeWeight = 0.0f;  // (laid over the locomotion only: ApplySlope)
    gaitVel_ = glm::vec2(0.0f);  // set again below while walking about
    debug_.blend.clear();
    debug_.clipName.clear();
    const glm::quat yawInv = glm::conjugate(YawQuat(yaw_));
    // Into a crouch and out of it no harder than a body can go: gravity is all that takes it
    // down, so the movement speeds up and brakes within that (half a second for the whole way).
    {
        // (Up off the ground, out of the crouch a get-up ends in, the legs push the body up, and not
        // as fast as it drops: at 15 the head rose at 2.1 m/s, where the actor of the plain get-up
        // stands up out of its crouch at up to 1.55; at half that, about 1.5.)
        if (crouched_ || crouchAlpha_ <= 0.0f) riseOffGround_ = false;
        const float kAccel = riseOffGround_ ? 7.5f : 15.0f;  // per s^2: about 0.8 g over a half-metre drop
        const float target = crouched_ ? 1.0f : 0.0f;
        const float left   = target - crouchAlpha_;
        crouchVel_         = Approach(crouchVel_, std::copysign(std::sqrt(2.0f * kAccel * std::abs(left)), left), kAccel, dt);
        float next         = crouchAlpha_ + crouchVel_ * dt;
        if ((target - next) * left <= 0.0f) next = target, crouchVel_ = 0.0f;
        crouchAlpha_ = next;
    }
    idleTime_ += dt;

    if (previewClip_ != previewShown_) {
        previewShown_ = previewClip_;
        TransitionNow(0.12f);
    }
    if (previewClip_ && state_ == BodyState::Locomotion) {
        previewClip_->Sample(previewTime_, out, *sk_);
        debug_.clipName = previewClip_->name + " (preview)";
        for (int s = 0; s < 2; ++s) contact_[s] = previewClip_->ContactAt(static_cast<Side>(s), previewTime_) ? 1.0f : 0.0f;
        return;
    }

    switch (state_) {
        case BodyState::JumpStart: {
            const Clip* c = anims_->Get("jump_start");
            if (c) {
                // Only the last stretch before take-off: a quick dip and push, not the deep squat
                // the clip starts from (that reads as a standing jump, and costs response time).
                float window = std::min(jumpTakeoff_, 0.16f);
                c->Sample(jumpTakeoff_ - window + Saturate(stateTime_ / std::max(tuning.jumpDelay, 1e-3f)) * window, out, *sk_);
                debug_.clipName = c->name;
            } else {
                out.SetBind(*sk_);
            }
            // (Not both feet put down, whatever they were doing: a foot half-way through its swing
            // was pulled a hand's width down to the ground in a tenth of a second.)
            contact_[0] = jumpContact_[0] ? 1.0f : 0.0f, contact_[1] = jumpContact_[1] ? 1.0f : 0.0f;
            return;
        }
        case BodyState::Air: {
            const Clip* start = fromJump_ ? anims_->Get("jump_start") : nullptr;
            const Clip* loop  = anims_->Get("jump_loop");
            float       t     = jumpTakeoff_ + stateTime_;
            if (start && t < start->duration - 0.05f) {
                // The rise is the capsule's: the clip's own goes out of the pose by the hips, held
                // at their height at the take-off, so the legs tuck and trail about them. (Put on
                // the lowest foot instead, the whole body followed each leg in turn: the hips
                // jerked at 525 m/s^2 just after leaving the ground.)
                start->Sample(jumpTakeoff_, out, *sk_);
                std::vector<Xform> g;
                ComputeGlobals(*sk_, out, g);
                const float hips0 = g[static_cast<size_t>(sk_->Map().hips)].pos.y;
                start->Sample(t, out, *sk_);
                ComputeGlobals(*sk_, out, g);
                out.local[static_cast<size_t>(sk_->Root())].pos.y -= g[static_cast<size_t>(sk_->Map().hips)].pos.y - hips0;
                debug_.clipName = start->name;
                airLoop_        = false;
            } else {
                if (loop) {
                    if (!airLoop_ && start) TransitionNow(0.12f);
                    airLoop_ = true;
                    loop->Sample(stateTime_, out, *sk_);
                    debug_.clipName = loop->name;
                } else {
                    out.SetBind(*sk_);
                }
                RemoveVerticalRootMotion(*sk_, out);
            }
            contact_[0] = contact_[1] = 0.0f;
            return;
        }
        case BodyState::Land: {
            const Clip* c = anims_->Get("jump_land");
            if (c) {
                c->Sample(landContact_ + stateTime_ * 1.15f, out, *sk_);
                RemoveVerticalRootMotion(*sk_, out);
                debug_.clipName = c->name;
                contact_[0] = contact_[1] = 1.0f;
                return;
            }
            break;  // no landing clip: fall through to locomotion
        }
        case BodyState::Swim: {
            EvaluateSwim(dt, out);  // (CharacterSwim.cpp)
            return;
        }
        case BodyState::Action:
        case BodyState::GetUp: {
            if (actionClip_) {
                float t = std::min(actionTime_, actionClip_->duration);
                actionClip_->Sample(t, out, *sk_);
                // Climbing: the rise rides in the root (see TraverseRoot), not in the pose.
                if (travMove_ >= 0) out.local[static_cast<size_t>(sk_->Root())].pos.y -= TraverseLift(t);
                debug_.clipName = actionClip_->name;
                for (int s = 0; s < 2; ++s) contact_[s] = actionClip_->ContactAt(static_cast<Side>(s), t) ? 1.0f : 0.0f;
                return;
            }
            break;
        }
        default: break;
    }

    // --- Cover (CharacterCover.cpp) ----------------------------------------------------------
    if (EvaluateCover(dt, out)) return;

    // --- Locomotion ---------------------------------------------------------------------------
    glm::vec3 local = yawInv * simVel_;
    // Running into a wall: the legs slow down with the capsule instead of running on the spot.
    float     actual = glm::length(Flatten(mover_.Velocity()));
    float     wanted = glm::length(Flatten(simVel_));
    if (wanted > 0.3f && mover_.BlockedFraction() > 0.2f) local *= std::clamp((actual + 0.25f) / wanted, 0.0f, 1.0f);
    // Free movement always runs "forwards" (the body turns to face the travel direction);
    // only when the facing is held by the camera (aiming) do the strafe and backward clips come in.
    strafeAlpha_ = Approach(strafeAlpha_, wantAim_ ? 1.0f : 0.0f, 5.0f, dt);
    glm::vec2 vel = glm::mix(glm::vec2(0.0f, glm::length(Flatten(local))), glm::vec2(local.x, local.z), SmoothStep01(strafeAlpha_));
    float     speed = glm::length(vel);
    gaitVel_        = vel;

    // The clips sit at the tuned speeds: re-place them when the tuning is edited.
    {
        const float now[7] = {tuning.walkSpeed, tuning.jogSpeed, tuning.sprintSpeed, tuning.aimSpeed, tuning.aimJogSpeed, tuning.crouchSpeed, tuning.crouchRunSpeed};
        if (!std::equal(now, now + 7, builtFor_)) BuildBlendSpaces();
    }
    // Motion matching (CharacterMatch.cpp): the frame of any locomotion clip that goes where the
    // capsule is about to go, in place of the blend. Into it and out of it like any other switch.
    {
        const bool was = mmOn_ && mmTick_ + 1 == animTick_;
        mmOn_          = EvaluateMatched(dt, out, speed, local);
        // (Not on a character's first ticks: there is no pose yet to ease from, and eased from the
        // bind pose the feet were locked where that had them, not where the stand has them.)
        if (mmOn_ != was && animTick_ > 2) {
            TransitionNow(0.14f);
            ++debug_.switches;
            wasMoving_ = false;  // (out of it, the blend sets off from where the feet are)
        }
        if (mmOn_) {
            mmTick_ = animTick_;
            ApplySlope(out);
            WarpLowerBody(out);
            return;
        }
    }

    // One weight for everything that mixes the two stances: pose, speed, cadence and contacts.
    const float crouchMix = crouchAlpha_;  // already eased: it accelerates and brakes
    glm::vec2 producedStand  = standSpace_.Evaluate(vel);
    glm::vec2 producedCrouch = crouchMix > 0.0f ? crouchSpace_.Evaluate(vel) : glm::vec2(0.0f);
    glm::vec2 produced       = glm::mix(producedStand, producedCrouch, crouchMix);
    float     producedSpeed  = glm::length(produced);
    // Another lane or another gear is another set of clips: switch at once and let the difference decay.
    bool laneChanged = (crouchMix < 1.0f && standSpace_.Switched()) || (crouchMix > 0.0f && crouchSpace_.Switched());

    // Cadence: blend stride frequencies of the two stances.
    float strideA = standSpace_.StrideTime(), strideB = crouchMix > 0.0f ? crouchSpace_.StrideTime() : 0.0f;
    float freq    = (strideA > 0.0f ? (1.0f - crouchMix) / strideA : 0.0f) + (strideB > 0.0f ? crouchMix / strideB : 0.0f);
    float rate    = producedSpeed > 0.15f ? std::clamp(speed / producedSpeed, 0.55f, 1.65f) : 1.0f;

    // The blend may not cover the direction we move in (e.g. only a forward crouch walk): turn
    // the lower body towards the motion, or play the cycle backwards when moving the other way.
    float      warpTarget  = 0.0f;
    const bool wasReversed = reverse_;
    if (tuning.orientationWarp && speed > 0.25f && producedSpeed > 0.15f) {
        float ang = AngleDiff(std::atan2(vel.x, vel.y), std::atan2(produced.x, produced.y));
        if (std::abs(ang) > Radians(reverse_ ? 80.0f : 100.0f)) {
            reverse_ = true;
            ang      = WrapAngle(ang - kPi);
        } else {
            reverse_ = false;
        }
        warpTarget = std::clamp(ang, -Radians(65.0f), Radians(65.0f)) * Saturate(speed / 0.8f);
    } else if (speed < 0.2f) {
        reverse_ = false;
    }
    if (laneChanged || reverse_ != wasReversed) {
        // The clips changed under the warp: it belongs to the new ones from this tick on. The
        // jump in the pose is taken up by the inertializer, like any other switch.
        warp_ = warpTarget;
        TransitionNow(0.14f);
        ++debug_.switches;
    } else {
        warp_ += (warpTarget - warp_) * Damp(10.0f, dt);
    }

    standSpace_.Advance(dt, laneChanged);
    if (crouchMix > 0.0f) crouchSpace_.Advance(dt, laneChanged);
    // Setting off from a standstill: begin the cycle where its feet are nearest to the stance the
    // character is in.
    const bool moving = speed > 0.05f;
    if (moving && matchGait_) {
        phase_     = (crouchMix > 0.5f ? crouchSpace_ : standSpace_).MatchPhase(*sk_, matchFeet_, matchFootVel_, stride_);
        matchGait_ = false;
    } else if (moving && !wasMoving_ && static_cast<int>(globals_.size()) == sk_->Count()) {
        const auto&     m       = sk_->Map();
        const glm::vec3 feet[2] = {globals_[m.foot[kLeft]].pos, globals_[m.foot[kRight]].pos};
        phase_                  = (crouchMix > 0.5f ? crouchSpace_ : standSpace_).StartPhase(*sk_, feet);
    }
    wasMoving_ = moving;
    if (!moving) matchGait_ = false;
    cycleTime_ = freq > 0.0f && rate > 0.0f ? 1.0f / (rate * freq) : 0.0f;
    if (freq > 0.0f) {
        phase_ += (reverse_ ? -1.0f : 1.0f) * dt * rate * freq;
        const float whole = std::floor(phase_);
        stride_ += static_cast<int>(whole);  // (back one when the cycle runs in reverse)
        phase_ -= whole;
    }
    playRate_ = rate;

    float contactA[2] = {1.0f, 1.0f}, contactB[2] = {1.0f, 1.0f};
    glm::vec3 feetA[2], feetB[2];
    standSpace_.Sample(phase_, idleTime_, *sk_, out, contactA, feetA, stride_);
    if (crouchMix > 0.0f) {
        crouchSpace_.Sample(phase_, idleTime_, *sk_, scratch2_, contactB, feetB, stride_);
        BlendPose(out, out, scratch2_, crouchMix);
        // Standing to crouched is a mix of leg poses like any other: the feet go where the two
        // stances' feet average out.
        const glm::vec3 feet[2] = {glm::mix(feetA[0], feetB[0], crouchMix), glm::mix(feetA[1], feetB[1], crouchMix)};
        PlaceFeet(*sk_, out, feet);
        for (int s = 0; s < 2; ++s) contact_[s] = Lerp(contactA[s], contactB[s], crouchMix);
    } else {
        contact_[0] = contactA[0];
        contact_[1] = contactA[1];
    }

    // Debug (SetPlanFeet): where each foot is going to be put down. The blend is sampled ahead along
    // its cycle to the foot's next plant; the body carries on at its velocity until then. (The clips
    // decide where a foot lands; the foot IK only holds it there, or steps it again when it cannot.)
    debug_.footPlanIn[0] = debug_.footPlanIn[1] = -1.0f;
    debug_.footPlanStride = freq > 0.0f ? speed / (rate * freq) : 0.0f;
    debug_.gaitReversed   = reverse_ && speed > 0.3f;
    if (planFeet_ && moving && freq > 0.0f) {
        const BlendSpace2D& space    = crouchMix > 0.5f ? crouchSpace_ : standSpace_;
        const float         dir      = reverse_ ? -1.0f : 1.0f, perSecond = rate * freq;
        const Xform         W        = World();
        const glm::quat     warpRot  = glm::angleAxis(warp_, kUp);
        const glm::vec3     carried  = Flatten(Velocity());
        float               was[2]   = {contact_[0], contact_[1]}, c[2];
        bool                found[2] = {false, false};
        glm::vec3           at[2];
        constexpr int       kSteps = 40;  // per cycle (a plant is found to within 1/40 of it)
        for (int i = 1; i <= kSteps && !(found[0] && found[1]); ++i) {
            const float ahead = static_cast<float>(i) / kSteps;
            float       ph    = phase_ + dir * ahead;
            const int   st    = stride_ + static_cast<int>(std::floor(ph));
            ph -= std::floor(ph);
            space.Sample(ph, idleTime_, *sk_, planPose_, c, at, st);
            for (int s = 0; s < 2; ++s) {
                if (!found[s] && was[s] <= 0.5f && c[s] > 0.5f) {
                    found[s]              = true;
                    debug_.footPlanIn[s]  = ahead / perSecond;
                    debug_.footPlan[s]    = W.Apply(warpRot * at[s]) + carried * debug_.footPlanIn[s];
                }
                was[s] = c[s];
            }
        }
    }

    ApplySlope(out);
    WarpLowerBody(out);

    metrics_.speedError = std::abs(producedSpeed * rate - speed);
    debug_.strideTime   = freq > 0.0f ? 1.0f / freq : 0.0f;
    for (const auto& s : standSpace_.Samples()) {
        if (s.weight > 0.01f && s.clip) debug_.blend.push_back({s.clip->name, s.weight * (1.0f - crouchMix)});
    }
    if (crouchMix > 0.0f) {
        for (const auto& s : crouchSpace_.Samples()) {
            if (s.weight > 0.01f && s.clip) debug_.blend.push_back({s.clip->name, s.weight * crouchMix});
        }
    }
}

// Orientation warp: the lower body turns to the direction of travel and the spine turns back, so
// the chest keeps facing where the character faces. Done as part of the animation, so that a lane
// change is inertialized together with the warp that goes with it.
void Character::WarpLowerBody(Pose& out) {
    if (std::abs(warp_) <= Radians(0.5f)) return;
    const auto& m = sk_->Map();
    ComputeGlobals(*sk_, out, warpGlobals_);
    RotateGlobal(*sk_, out, warpGlobals_, m.hips, glm::angleAxis(warp_, kUp));
    if (!m.spineChain.empty()) {
        glm::quat back = glm::angleAxis(-warp_ / static_cast<float>(m.spineChain.size()), kUp);
        for (int b : m.spineChain) RotateGlobal(*sk_, out, warpGlobals_, b, back);
    }
}

// --------------------------------------------------------------------------------------------
void Character::EvaluateUpper(const CharacterInput& in, float dt, Pose& pose) {
    upperTime_ += dt;
    const auto& m      = sk_->Map();
    bool        mobile = state_ != BodyState::Action && state_ != BodyState::GetUp;

    // --- Reach / pick up: the lower the object, the more the whole body folds down -----------
    if (reachProp_ >= 0) {
        const Prop& p = host_->Props()[reachProp_];
        if (!reachGrabbed_ && (p.heldBy >= 0 || p.body < 0)) {
            reachProp_ = -1;  // someone else took it
        } else {
            if (!reachGrabbed_) reachPoint_ = ReachPointOf(p);
            if (reachApproach_) {
                reachApproachT_ += dt;
                float       gap     = glm::length(Flatten(reachPoint_ - mover_.Feet()));
                const float speed   = glm::length(Flatten(mover_.Velocity()));
                bool        blocked = reachApproachT_ > 0.35f && speed < 0.12f;  // a table is in the way
                // The body runs on after the walk is let go of (its speed follows the legs' some
                // quarter of a second behind): stopped where the reach was to start from, at 1 m/s
                // it ended 0.2 m further on, the ball at its toes.
                // Something else just ahead at the knees (the next crate of the pile, a table, a box on
                // the floor): stopped short of it, and reached from there, rather than walked into it
                // (the crates in front were kicked about to get at the one behind).
                bool bumping = false;
                {
                    const glm::vec3 from = mover_.Feet() + kUp * 0.4f, ahead = SafeNormalize(Flatten(reachPoint_ - mover_.Feet()), Forward());
                    RayHit          hit;
                    bumping = host_->Physics().SweepSphere(from, from + ahead * (0.06f + speed * 0.2f), mover_.Config().radius, hit, Layer::Static | Layer::Prop, mover_.BodyId()) && hit.body != p.body;
                }
                if (gap - speed * 0.22f <= ReachStandOff() || blocked || bumping || reachApproachT_ > 1.8f) reachApproach_ = false;
            }
            if (!reachApproach_) {
                // The hand closes on the object only once it is there: hold the reach at its peak
                // for a moment if the palm is still on its way. (Asked before the step rather than
                // of it, the tick that took the reach past its peak grabbed wherever the palm was:
                // 0.2 m short of a ball on the floor, which then flew to the hand.)
                const float next     = reachT_ + dt / reachDuration_;
                const bool  arriving = !reachGrabbed_ && next >= 0.5f && reachHold_ < 0.6f && ReachGap() > 0.045f;
                if (arriving) reachT_ = std::min(next, 0.4999f), reachHold_ += dt;
                else reachT_ = next;
                if (!reachGrabbed_ && reachT_ >= 0.5f) {
                    GrabProp(reachProp_);
                    reachGrabbed_ = true;
                }
            }
            if (reachT_ >= 1.0f) reachProp_ = -1, rehomeFeet_ = true;
        }
    }
    // The same reach to touch a point (a handle, a button): the hand arrives, and goes back.
    if (reachTouch_) {
        const float next     = reachT_ + dt / reachDuration_;
        const bool  arriving = !reachGrabbed_ && next >= 0.5f && reachHold_ < 0.6f && glm::distance(PalmWorld(reachHand_), reachPoint_) > 0.06f;
        if (arriving) reachT_ = std::min(next, 0.4999f), reachHold_ += dt;
        else reachT_ = next;
        if (!reachGrabbed_ && reachT_ >= 0.5f) {
            reachGrabbed_ = true;
            touched_      = true;
        }
        if (reachT_ >= 1.0f) reachTouch_ = false, rehomeFeet_ = true;
    }
    // A sip: at the top of it the drink is one sip shorter.
    if (sipT_ >= 0.0f) {
        sipT_ += dt / 1.7f;
        const int drink = item_[sipHand_];
        if (drink < 0 || host_->Props()[drink].def.sips <= 0) {
            sipT_ = -1.0f;  // it left the hand on the way
        } else {
            if (!sipTaken_ && sipT_ >= 0.5f) {
                sipTaken_ = true;
                host_->Props()[drink].sips = std::max(0, host_->Props()[drink].sips - 1);
                host_->Note(id_, "drank", drink);
            }
            if (sipT_ >= 1.0f) sipT_ = -1.0f;
        }
    }
    float reachW = Reaching() ? std::sin(kPi * Saturate(reachT_)) : 0.0f;
    reachW       = reachW * reachW * (3.0f - 2.0f * reachW);
    reachWeight_ += (reachW - reachWeight_) * Damp(22.0f, dt);
    if (reachWeight_ > 0.01f && reachLow_ > 0.0f) {
        if (const Clip* crouch = anims_->Get("crouch_idle")) {
            crouch->Sample(idleTime_, scratch2_, *sk_);
            BlendPose(pose, pose, scratch2_, Saturate(reachLow_ * reachWeight_ * 0.85f));
        }
    }

    // --- Layer weights ---------------------------------------------------------------------
    // --- Draw / holster ----------------------------------------------------------------------
    if (drawT_ >= 0.0f) {
        drawT_ += dt / drawDuration_;
        // The hand goes no faster than a hand goes (SolveHands): still on its way to the weapon as
        // the draw gets to where it takes it (or the holster to where it lets go), the draw waits
        // for it, a quarter of a second at the most. (Taken on time, the rifle on the back was 0.27 m
        // off the hand, and flew to it at 0.19 m a tick.)
        const float handsOn = drawOut_ && !drawSwapped_ ? DrawSplit() : !drawOut_ ? 1.0f : 2.0f;
        if (drawT_ >= handsOn && drawHandKind_ == drawKind_ && drawTakeUse_ < 0.97f && drawHold_ < 0.25f) {
            drawT_ = handsOn - 1e-4f;
            drawHold_ += dt;
        }
        if (drawOut_ && !drawSwapped_ && drawT_ >= DrawSplit()) {
            drawHold_ = 0.0f;
            // The hand is on the holstered weapon: from here on it comes with the hand.
            drawSwapped_ = true;
            int w = WeaponProp(drawKind_);
            if (w >= 0) {
                host_->Props()[w].attachFrom = host_->Physics().GetPose(host_->Props()[w].body);
                host_->Props()[w].attachT    = 0.0f;
                equipped_                    = drawKind_;
                TransitionNow(0.10f);
            } else {
                drawT_ = -1.0f;
            }
        }
        if (drawT_ >= 1.0f) {
            drawHold_ = 0.0f;
            if (!drawOut_) {
                // Weapon is at its holster: let go of it there.
                int w = WeaponProp(equipped_);
                if (w >= 0) {
                    host_->Props()[w].attachFrom = host_->Physics().GetPose(host_->Props()[w].body);
                    host_->Props()[w].attachT    = 0.0f;
                }
                equipped_ = WeaponKind::None;
                TransitionNow(0.10f);
            }
            drawT_ = -1.0f;
            StartDraw();  // continues with the draw of the requested weapon, if any
        }
    }
    bool holstering = drawT_ >= 0.0f && !drawOut_;
    bool armed      = equipped_ != WeaponKind::None && twoHand_ < 0 && mobile && !holstering;
    weaponAlpha_ = Approach(weaponAlpha_, armed ? 1.0f : 0.0f, 6.5f, dt);
    // While the hand travels to or from the holster the weapon pose follows that motion, so the
    // arm goes down (or comes up) over the whole movement instead of dropping at once.
    if (drawT_ >= 0.0f) {
        float t = Saturate(drawT_);
        // Linear here: the layer blend applies its own ease on top.
        if (!drawOut_) weaponAlpha_ = std::min(holsterFrom_, 1.0f) * (1.0f - t);
        else if (drawSwapped_) weaponAlpha_ = Saturate((t - DrawSplit()) / (1.0f - DrawSplit()));
        else weaponAlpha_ = 0.0f;
    } else {
        holsterFrom_ = weaponAlpha_;
    }
    // Raised with something to get it over or round (a wall top under the way up, a face it would
    // meet), the weapon comes up carefully: the corrections keep up with it.
    // (With a top to get over, a little slower than in the clear, not half as slow: the lift that
    // takes the weapon over it keeps up now.)
    aimAlpha_    = Approach(aimAlpha_, (armed && wantAim_) ? 1.0f : 0.0f, careful_ && wantAim_ ? 5.5f : 7.5f, dt);
    // Up from the hip: quicker than to the eye (it goes less far). The pistol's one-handed hold
    // (ALS's sweep) has the arm right out, about 0.6 m from where it hangs: at the rifle's rate
    // the gun went 0.17 m in a tick on the way up. It comes up as fast as the hand comes up from
    // low (pistolLow_), the two one movement (twice that, the arm's swing out on top of the hand's
    // rise took the gun 0.14 m in a tick); the shot waits on the hand anyway, so this costs it nothing.
    const float hipRate = equipped_ == WeaponKind::Pistol ? 3.6f : 9.0f;
    hipAlpha_    = Approach(hipAlpha_, (armed && wantHip_) ? 1.0f : 0.0f, hipRate, dt);
    carryAlpha_  = Approach(carryAlpha_, (twoHand_ >= 0 && mobile) ? 1.0f : 0.0f, 5.0f, dt);
    const bool lowPistol = !wantAim_ && !wantHip_ && !crouched_ && reloadTime_ < 0.0f;
    if (equipped_ != WeaponKind::Pistol) pistolLow_ = lowPistol ? 1.0f : 0.0f;  // drawn, it comes out as it will be held
    // Up in a bit over a quarter of a second (a fast hand), down more gently; being put away or taken out,
    // the hand goes from where it is.
    else if (drawT_ < 0.0f) pistolLow_ = Approach(pistolLow_, lowPistol ? 1.0f : 0.0f, lowPistol ? 3.0f : (careful_ ? 3.0f : 3.6f), dt);
    const float low = equipped_ == WeaponKind::Pistol ? SmoothStep01(pistolLow_) : 0.0f;
    debug_.carriedLow = low;
    debug_.careful    = careful_;

    glm::vec3 aimDir = glm::conjugate(YawQuat(yaw_)) * SafeNormalize(in.aimPoint - (mover_.Feet() + kUp * (sk_->Height() * 0.82f)), in.aimDir);
    debug_.aimDirChar = aimDir;
    float pitch       = std::asin(std::clamp(aimDir.y, -1.0f, 1.0f));

    // --- Weapon pose -----------------------------------------------------------------------
    if (weaponAlpha_ <= 0.0f) chestFixKnown_ = false;
    debug_.hipSweepT = -1.0f;
    if (weaponAlpha_ > 0.0f) {
        Pose& weapon = scratch2_;
        bool  have   = false;
        float aim    = SmoothStep01(aimAlpha_) * (1.0f - wallBlock_);  // an obstacle ahead brings the weapon down to low ready
        // From the hip (fired without aiming): a rifle's hold turned towards the target by its own
        // aim offsets, at the waist; a pistol out in the gun hand alone (HoldOnTarget lays it on).
        const float hip = SmoothStep01(hipAlpha_) * (1.0f - SmoothStep01(aimAlpha_)) * (1.0f - wallBlock_);
        const bool  rifle = equipped_ == WeaponKind::Rifle;
        const Clip* idle  = anims_->Get(rifle ? "rifle_lower" : "pistol_idle");
        const Clip* aimC  = anims_->Get(rifle ? "rifle_aim" : "pistol_aim");
        if (idle || aimC) {
            SampleCarry(glm::length(gaitVel_), dt, weapon);
            if (aimC && aim > 0.0f) {
                Pose aimPose;
                aimC->Sample(upperTime_, aimPose, *sk_);
                // The aim offsets do the bulk of the pitch and the turn, IK the rest. A set
                // without them: the up and down poses alone.
                const bool  up   = pitch > 0.0f;
                const Clip* tilt = anims_->Get(rifle ? (up ? "rifle_aim_up" : "rifle_aim_down") : (up ? "pistol_aim_up" : "pistol_aim_down"));
                if (aimGrid_[static_cast<int>(equipped_)].ok) {
                    AimOffset(aimPose, std::atan2(aimDir.x, aimDir.z), pitch);
                } else if (tilt) {
                    Pose tiltPose;
                    tilt->Sample(0.0f, tiltPose, *sk_);
                    BlendPose(aimPose, aimPose, tiltPose, Saturate(pitch / aimTilt_[static_cast<int>(equipped_)][up ? 0 : 1]));
                }
                BlendPose(weapon, weapon, aimPose, aim);
                MixSocket(aimC, upperTime_, aim);
            }
            if (hip > 0.0f) {
                const float yawTo = std::atan2(aimDir.x, aimDir.z);
                if (rifle) {
                    if (hipGrid_[static_cast<int>(WeaponKind::Rifle)].ok) {
                        Pose hipPose = weapon;
                        AimOffset(hipPose, yawTo, pitch, true);
                        BlendPose(weapon, weapon, hipPose, hip);
                    }
                } else {
                    // A one-handed hold of its own if the set has one; else the aimed hold, whose
                    // other arm is left out below and whose gun arm the IK puts out. A sweep (ALS's,
                    // high to low over its frames) is played at the frame that points at the aim's
                    // pitch, its crouched one mixed in as the body goes down; IK takes the turn.
                    const Clip* one = anims_->Get("pistol_hip");
                    const Clip* src = one ? one : aimC;
                    if (src) {
                        Pose        hipPose;
                        const bool  sweep = one && !hipSweep_[0].pitch.empty();
                        const float at    = sweep ? SweepTime(0, pitch) : upperTime_;
                        debug_.hipSweepT  = sweep ? at : -1.0f;
                        src->Sample(at, hipPose, *sk_);
                        if (sweep && crouchAlpha_ > 0.0f && !hipSweep_[1].pitch.empty()) {
                            Pose low;
                            anims_->Get("pistol_hip_crouch")->Sample(SweepTime(1, pitch), low, *sk_);
                            BlendPose(hipPose, hipPose, low, crouchAlpha_);
                        }
                        if (!one && aimGrid_[static_cast<int>(WeaponKind::Pistol)].ok) AimOffset(hipPose, yawTo, pitch);
                        BlendPose(weapon, weapon, hipPose, hip);
                        MixSocket(src, at, hip);
                    }
                }
            }
            ReadSupport(weapon);
            have = true;
        }
        if (have) {
            // A hand that carries something keeps its own arm motion.
            BoneMask mask = maskUpper_;
            if (item_[kLeft] >= 0) {
                for (size_t i = 0; i < mask.size(); ++i) mask[i] *= 1.0f - maskArm_[kLeft][i];
            } else if (!rifle && hip > 0.0f) {
                // A pistol from the hip is in one hand: the other arm goes on with the body's motion.
                for (size_t i = 0; i < mask.size(); ++i) mask[i] *= 1.0f - maskArm_[kLeft][i] * hip;
            }
            // Carried low, the body walks and runs as it does empty-handed. The gun arm is laid out
            // as for the hold and brought back to its own swing afterwards (BlendFreeArm), by one
            // factor, so that coming up is a single even movement.
            freeArm_.clear();
            if (low > 0.0f) {
                const int clav = m.clavicle[kRight] >= 0 ? m.clavicle[kRight] : m.upperArm[kRight];
                for (int i = 0; i < sk_->Count(); ++i) {
                    const bool finger = i != m.hand[kRight] && sk_->IsDescendant(i, m.hand[kRight]);
                    if (i == clav || sk_->IsDescendant(i, clav)) {
                        if (!finger) freeArm_.push_back({i, pose.local[static_cast<size_t>(i)].rot});
                    } else {
                        mask[static_cast<size_t>(i)] *= 1.0f - low;
                    }
                }
            }
            // Where the chest points in the weapon pose itself (character space).
            std::vector<Xform> wg;
            ComputeGlobals(*sk_, weapon, wg);
            glm::quat authoredChest = wg[m.chest].rot;
            // (In cover the cover clips hold the weapon: their arms, not the hold's.)
            const float coverKeep = 1.0f - coverUpper_;
            BlendMasked(pose, weapon, mask, SmoothStep01(weaponAlpha_) * coverKeep);
            // Mesh-space blend: the layer was blended bone by bone, so the chest inherits whatever
            // the hips are doing: strafe clips swing them a lot, and these legs stand squarer than
            // the holds were made on. The lasting part of that is taken out whole, so the weapon
            // points where its hold points it; of the swinging with the stride, unaimed, most stays.
            float stabilise = SmoothStep01(weaponAlpha_) * (1.0f - low) * coverKeep;
            if (stabilise > 0.01f && !m.spineChain.empty()) {
                std::vector<Xform> g;
                ComputeGlobals(*sk_, pose, g);
                glm::quat delta = glm::normalize(authoredChest * glm::conjugate(g[m.chest].rot));
                chestFix_       = chestFixKnown_ ? NLerp(chestFix_, delta, 1.0f - std::exp(-dt / 0.3f)) : delta;
                chestFixKnown_  = true;
                RotateGlobal(*sk_, pose, g, m.spineChain.front(), NLerp(kQuatIdentity, NLerp(chestFix_, delta, 0.35f + 0.65f * std::max(aim, hip)), stabilise));
            }
        }
    }
    reloadBlend_ = 0.0f;
    if (reloadTime_ >= 0.0f) {
        const Clip* c = ReloadClip();
        if (c && equipped_ != WeaponKind::None && reloadTime_ < c->duration) {
            c->Sample(reloadTime_, scratch2_, *sk_);
            float w = Saturate(reloadTime_ / 0.12f) * Saturate((c->duration - reloadTime_) / 0.2f);
            BlendMasked(pose, scratch2_, maskUpper_, w * weaponAlpha_);
            reloadBlend_   = w * weaponAlpha_;
            reloadSampleT_ = reloadTime_;
            const int prop = WeaponProp(equipped_);
            reloadTime_ += dt * (prop >= 0 ? host_->Props()[prop].def.weapon.reloadRate : 1.0f);
        } else {
            reloadTime_ = -1.0f;  // over: UpdateWeaponAnim closes it
        }
    }
    // A pull on an empty weapon: the hands look it over.
    if (dryTime_ >= 0.0f) {
        const Clip* c = equipped_ == WeaponKind::None ? nullptr : anims_->Get(equipped_ == WeaponKind::Rifle ? "rifle_dryfire" : "pistol_dryfire");
        if (c && dryTime_ < c->duration && reloadTime_ < 0.0f) {
            c->Sample(dryTime_, scratch2_, *sk_);
            const float w = Saturate(dryTime_ / 0.1f) * Saturate((c->duration - dryTime_) / 0.2f);
            BlendMasked(pose, scratch2_, maskUpper_, w * weaponAlpha_);
            dryTime_ += dt;
        } else {
            dryTime_ = -1.0f;
        }
    }

    // --- Two-hand carry --------------------------------------------------------------------
    if (carryAlpha_ > 0.0f) {
        if (const Clip* c = anims_->Get("carry")) {
            c->Sample(upperTime_, scratch2_, *sk_);
            BlendMasked(pose, scratch2_, maskUpper_, SmoothStep01(carryAlpha_));
        }
    }

    // --- Throw -------------------------------------------------------------------------------
    if (throwTime_ >= 0.0f) {
        const Clip* c = anims_->Get("throw");
        if (!c || item_[kRight] < 0 && throwTime_ < throwRelease_) {
            throwTime_ = -1.0f;
        } else {
            float prev = throwTime_;
            throwTime_ += dt * 1.15f;
            c->Sample(throwTime_, scratch2_, *sk_);
            float w = Saturate(throwTime_ / 0.12f) * Saturate((c->duration - throwTime_) / 0.25f);
            BlendMasked(pose, scratch2_, maskUpper_, w);
            if (prev < throwRelease_ && throwTime_ >= throwRelease_ && item_[kRight] >= 0) {
                glm::vec3 from = HandGripWorld(kRight).pos;
                glm::vec3 vel  = BallisticVelocity(from, in.aimPoint, 14.0f);
                glm::vec3 dir  = SafeNormalize(Flatten(vel), Forward());
                ReleaseProp(item_[kRight], vel, glm::cross(kUp, dir) * 6.0f);
            }
            if (throwTime_ >= c->duration) throwTime_ = -1.0f;
        }
    }

    // --- Firing: the clip's jolt of shoulders and trunk, on top of whatever holds the weapon ----
    if (fireAnim_ >= 0.0f) {
        const char* slot = equipped_ == WeaponKind::Rifle ? (EquippedModel() == WeaponModel::Shotgun || EquippedModel() == WeaponModel::GrenadeLauncher ? "shotgun_shoot" : "rifle_shoot") : "pistol_shoot";
        const Clip* c    = equipped_ == WeaponKind::None ? nullptr : anims_->Get(slot);
        if (!c && equipped_ == WeaponKind::Rifle) c = anims_->Get("rifle_shoot");
        if (c && fireAnim_ < c->duration) {
            Pose ref;
            c->Sample(0.0f, ref, *sk_);
            c->Sample(fireAnim_, scratch2_, *sk_);
            // Toned down: whole, the pistol's throws the shoulder 18 degrees per shot.
            AddDelta(pose, ref, scratch2_, weaponAlpha_ * (equipped_ == WeaponKind::Rifle ? 0.7f : 0.35f), &maskUpper_);
            fireAnim_ += dt;
        } else {
            fireAnim_ = -1.0f;
        }
    }

    // --- Bullet flinch (additive, upper body) ----------------------------------------------
    if (flinchTime_ >= 0.0f && flinchClip_) {
        Pose ref;
        flinchClip_->Sample(0.0f, ref, *sk_);
        flinchClip_->Sample(flinchTime_, scratch2_, *sk_);
        AddDelta(pose, ref, scratch2_, 0.8f * tuning.flinchScale, &maskUpper_);
        flinchTime_ += dt;
        if (flinchTime_ >= flinchClip_->duration) flinchTime_ = -1.0f;
    }
    (void)m;
    debug_.weaponAlpha = weaponAlpha_;
    debug_.aimAlpha    = aimAlpha_;
    debug_.hipAlpha    = hipAlpha_;
    debug_.carryAlpha  = carryAlpha_;
    debug_.crouchAlpha = crouchAlpha_;
    debug_.strafeAlpha = strafeAlpha_;
}

}  // namespace loco
