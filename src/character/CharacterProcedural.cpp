// CharacterProcedural.cpp - everything layered on top of the sampled animation: orientation
// warp, lean, hit springs, aim IK, hand IK, foot placement and locking, look-at, attachments,
// and the quality metrics.
#include "character/Character.h"
#include "world/WeaponBake.h"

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

// How long a rifle taken off the back takes to settle into the hand (UpdateAttachments).
constexpr float kRifleIntoHand = 0.32f;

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
    if (rifle && sling_.Ready() && sling_.For() == sk_) return sling_.Hung(World(), globals_);  // on its strap (Sling.h)
    if (rifle) {
        // Across the back, the stock up behind the right shoulder, the muzzle down by the left
        // hip: its grip lies just over and behind the top of the right shoulder, where a hand
        // that goes up over the shoulder finds it with the elbow still open. (It rode muzzle
        // up, its grip in the middle of the back: no arm gets there, and the one that tried
        // bent every way it does not.)
        const Xform& chest = (*sk_)[m.chest].bindGlobal;
        glm::vec3    z     = glm::normalize(glm::vec3(0.40f, -0.92f, 0.0f));
        glm::vec3    y     = -kFwd;
        glm::vec3    x     = glm::cross(y, z);
        const glm::quat rot  = glm::normalize(glm::quat_cast(glm::mat3(x, y, z)));
        const glm::vec3 grip = rifleProp_ >= 0 ? host_->Props()[rifleProp_].def.grip : glm::vec3(0.0f);
        const glm::vec3 shoulder = (*sk_)[m.upperArm[kRight]].bindGlobal.pos;
        Xform           bind{shoulder + glm::vec3(0.03f, 0.12f, -0.11f) - rot * grip, rot};
        return World() * globals_[m.chest] * (chest.Inverse() * bind);
    }
    if (holster_.Ready() && holster_.For() == sk_) return holster_.Hung(World(), globals_);  // swinging on the belt
    // On the right thigh, muzzle down.
    const Xform& thigh = (*sk_)[m.thigh[kRight]].bindGlobal;
    glm::vec3    z     = -kUp;
    glm::vec3    y     = kFwd;
    glm::vec3    x     = glm::cross(y, z);
    Xform        bind{thigh.pos + glm::vec3(-0.115f, -0.10f, 0.0f), glm::normalize(glm::quat_cast(glm::mat3(x, y, z)))};
    return World() * globals_[m.thigh[kRight]] * (thigh.Inverse() * bind);
}

// The pistol in its holster: on the outside of the right thigh, muzzle down, the grip up by the
// belt, hanging from the belt loop at the top of the holster and strapped round the thigh lower
// down. It rides the thigh and swings a little on it: a holster is snug and leather is stiff,
// quick back to its lie and losing a swing at once.
// (Carried by the hips, the thigh going out under it in a dodge knocked it past its stop, the
// stop put it back into the thigh, and it shook 60 degrees a tick.)
void Character::SetupSling() {
    const WeaponModel model = host_ && rifleProp_ >= 0 && rifleProp_ < static_cast<int>(host_->Props().size()) ? host_->Props()[rifleProp_].def.weapon.model : WeaponModel::None;
    if (sling_.For() == sk_ && slingModel_ == model) return;
    slingModel_ = model;
    std::vector<glm::vec3> shape;
    if (model != WeaponModel::None) {
        const WeaponBake& bake = WeaponBakes::Get(model);
        shape = bake.Corners({WeaponPiece::Body, WeaponPiece::Slide, WeaponPiece::Charger, WeaponPiece::Magazine, WeaponPiece::Trigger});
    }
    std::vector<Xform> standing;
    if (const Clip* idle = anims_ ? anims_->Get("idle") : nullptr) {
        Pose pose;
        pose.SetBind(*sk_);
        idle->Sample(0.0f, pose, *sk_);
        ComputeGlobals(*sk_, pose, standing);
    }
    sling_.Setup(*sk_, shape, standing);
}

void Character::SetupHolster() {
    const auto& m = sk_->Map();
    if (m.thigh[kRight] < 0) return;
    const Xform&    thigh = (*sk_)[m.thigh[kRight]].bindGlobal;
    const glm::vec3 z     = -kUp;
    const glm::vec3 y     = kFwd;
    const glm::vec3 x     = glm::cross(y, z);
    PendulumDesc    d;
    d.bone       = m.thigh[kRight];
    d.restBind   = {thigh.pos + glm::vec3(-0.115f, -0.10f, 0.0f), glm::normalize(glm::quat_cast(glm::mat3(x, y, z)))};
    d.pivot      = {0.0f, -0.01f, -0.07f};  // the belt loop, above the back of the slide
    d.centre     = {0.0f, -0.02f, 0.02f};   // pistol and holster
    d.away       = kRightDir;
    // (Feeling 0.6 of the thigh's swing on a 3 Hz hold it sat at its stops at a walk: the strap
    // round the thigh carries most of it with the leg.)
    // Along the leg it is held stiffer, by the thigh strap: on 4 Hz both ways the strides of a
    // sprint (some 3 a second) rocked it to and fro along the leg, 0.17 rad each way, 3.4 degrees a
    // tick through the middle.
    d.lieHz      = 4.0f;
    d.sideHz     = 6.0f;
    d.gravity    = 0.3f;
    d.damping    = 14.0f;
    d.inertia    = 0.35f;
    d.turnFollow = 0.95f;
    d.outMin     = -0.02f;
    d.outMax     = 0.15f;
    d.sideMax    = 0.18f;
    d.bounce     = 0.1f;
    d.giveHz     = 6.0f;
    d.giveRatio  = 0.5f;
    d.giveMost   = 0.004f;
    d.halfWidth  = 0.022f;
    holster_.Setup(*sk_, d);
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
        float block = 0.0f, lift = 0.0f, top = -1.0f;
        bool  rise  = false;
        coverFace_.valid = false;
        if (weaponProp >= 0 && (aimAlpha_ > 0.02f || weaponAlpha_ > 0.5f)) {
            const PropDef& def = host_->Props()[weaponProp].def;
            glm::vec3 origin = mover_.Feet() + kUp * (mover_.CurrentHeight() * 0.78f);
            // Where the weapon points: aimed (or about to be), at what the crosshair is on; only
            // carried, the way the body faces, and not as far out. (It was probed along the camera
            // whatever the hands were doing: someone standing with their back to a wall had the
            // weapon swung up to the sky for looking at that wall over their shoulder.)
            const float held  = wantAim_ || wantHip_ ? 1.0f : SmoothStep01(std::max(aimAlpha_, hipAlpha_));
            glm::vec3   dir   = SafeNormalize(glm::mix(Forward(), SafeNormalize(lastAimPoint_ - origin, Forward()), held), Forward());
            float     closing = std::max(glm::dot(Flatten(mover_.Velocity()), dir), 0.0f);
            float     reach   = (aimReach_[static_cast<int>(equipped_)] + 0.16f) * glm::mix(0.8f, 1.0f, held) + closing * 0.14f;
            RayHit    hit;
            if (host_->Physics().SweepSphere(origin, origin + dir * reach, 0.05f, hit, Layer::Static | Layer::Prop, mover_.BodyId())) {
                block = Saturate((reach - hit.fraction * reach) / (reach * 0.42f));
            }
            // Aimed, what counts is the line the weapon is held on (the sights on the eye line, the
            // bore under them): something lower than that is aimed over, whatever the shoulder meets.
            if (wantAim_ && state_ != BodyState::Air && state_ != BodyState::JumpStart) {
                const float      eyeNow = World().Apply(globals_[m.chest].Apply(eyeInChest_)).y - mover_.Feet().y;
                const float      cover  = reach + 0.35f;
                // Decided on the level lines (aim over it or not), lifted as far as the real line
                // needs (a little more than the level one allows: aimed a little down). Both from
                // where the eyes are once aimed in this stance (held off, the head is not yet down
                // on the sights; standing up, they are on their way).
                const float      toAimed = eyeNow - glm::mix(eyeH_[0], eyeH_[1], crouchAlpha_);
                const CoverAhead c       = FindCover(def, cover, toAimed, true);
                const CoverAhead onLine  = FindCover(def, cover, toAimed);
                debug_.coverNeed        = onLine.need;
                debug_.coverEyeOver     = onLine.eyeOver;
                debug_.coverDist        = onLine.wall ? onLine.dist : -1.0f;
                debug_.coverEye         = eyeNow;
                float aimedBlock        = 0.0f;
                if (c.wall || onLine.wall) {
                    // Lifting already, it keeps on a little past where it would start.
                    // Held up over it to fire blind: the eyes stay under the top, and the weapon goes up
                    // by as much as it takes (to arm's length), not by a hand's width.
                    const CoverAhead& over  = c.wall && c.topKnown ? c : onLine;
                    const bool        blind = blindFire_ && crouched_ && over.wall && over.topKnown && std::max(c.wall ? c.need : 0.0f, onLine.wall ? onLine.need : 0.0f) <= kBlindLift;
                    if (blind) {
                        lift       = std::clamp(std::max(c.wall ? c.need : 0.0f, onLine.wall ? onLine.need : 0.0f) + 0.03f, 0.0f, kBlindLift);
                        top        = over.top;
                        coverFace_ = {true, over.at, over.normal, over.top};
                    } else if (c.Clears(coverLift_ > 0.03f ? 0.03f : 0.0f)) {
                        lift = onLine.wall ? std::clamp(onLine.need, 0.0f, kCoverLift + 0.04f) : 0.0f;
                        const CoverAhead& face = c.wall && c.topKnown ? c : onLine;
                        if (face.wall && face.topKnown) {
                            top        = face.top;
                            coverFace_ = {true, face.at, face.normal, face.top};
                        }
                        // The lines the weapon will be on, lifted: still something in the way of them?
                        const CoverAhead lifted = FindCover(def, cover, toAimed - lift);
                        if (lifted.wall && lifted.need > 0.01f) aimedBlock = Saturate((reach - lifted.dist) / (reach * 0.42f));
                    } else {
                        aimedBlock = Saturate((reach - c.dist) / (reach * 0.42f));
                    }
                }
                // Crouched behind something only standing clears: stand while aiming over it. Judged
                // from the eyes of each stance, not from where they are now (on the way up they are
                // between the two, and the answer must not change on the way), and once up, it takes
                // a clear margin to go down again.
                if (crouched_ || coverRise_) {
                    const CoverAhead asCrouched = FindCover(def, cover, eyeNow - eyeH_[1], true);
                    const CoverAhead asStanding = FindCover(def, cover, eyeNow - eyeH_[0], true);
                    debug_.coverLowNeed         = asCrouched.need;
                    debug_.coverLowEyeOver      = asCrouched.eyeOver;
                    debug_.coverLowDist         = asCrouched.wall ? (asCrouched.topKnown ? asCrouched.dist : -2.0f) : -1.0f;
                    if (!coverRise_) rise = crouched_ && !asCrouched.Clears() && asStanding.Clears() && mover_.CanStand();
                    else rise = !asCrouched.Clears(-0.03f) && asStanding.Clears(0.03f);
                    if (blindFire_) rise = false;  // (it stays down: that is the point of it)
                }
                block = glm::mix(block, aimedBlock, SmoothStep01(aimAlpha_));
            }
            // The eyes' height in each stance, aimed and steady (the weapon up on the line, not held
            // off something), for the next decision.
            if (aimAlpha_ > 0.9f && wallBlock_ < 0.05f && state_ == BodyState::Locomotion && stateTime_ > 0.5f && (crouched_ ? crouchAlpha_ > 0.98f : crouchAlpha_ < 0.02f)) {
                const glm::vec3 eye = World().Apply(globals_[m.chest].Apply(eyeInChest_));
                float&          h   = eyeH_[crouched_ ? 1 : 0];
                h += (std::clamp(eye.y - mover_.Feet().y, 0.8f, 1.9f) - h) * Damp(2.0f, dt);
            }
        }
        coverRise_ = rise;
        SpringTo(coverLift_, coverLiftVel_, lift, lift > coverLift_ ? 30.0f : 18.0f, dt);
        if (coverLift_ < 1e-4f && std::abs(coverLiftVel_) < 1e-3f) coverLift_ = coverLiftVel_ = 0.0f;
        coverLift_ = std::max(coverLift_, 0.0f);
        metrics_.coverLift = coverLift_;
        metrics_.coverTop  = top;
        metrics_.coverRise = coverRise_;
        wallBlock_ += (block - wallBlock_) * Damp(block > wallBlock_ ? 26.0f : 12.0f, dt);
        if (wallBlock_ < 1e-3f) wallBlock_ = 0.0f;
        metrics_.wallBlock = wallBlock_;
    }
    // Reloading, the hands work on the weapon as the clip has them: it is not held on the target.
    // From the hip the weapon is laid on the line as well, held where the hip hold has it.
    const float aimS = SmoothStep01(aimAlpha_);
    const float hipW = SmoothStep01(hipAlpha_) * (1.0f - aimS) * weaponAlpha_ * (1.0f - wallBlock_) * (1.0f - reloadBlend_);
    float       aimW = aimS * weaponAlpha_ * (1.0f - wallBlock_) * (1.0f - reloadBlend_) + hipW;
    holdHip_         = aimW > 1e-4f ? hipW / aimW : 0.0f;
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
            // The wrist keeps the gun off the leg: the arm swings as it does empty, and a long
            // barrel (22 cm from the grip to the muzzle) came within 7 cm of the thigh's bone line
            // at a walk. The muzzle and the gun's middle are turned out until each is kLegRoom
            // from the leg.
            if (m.thigh[kRight] >= 0 && m.calf[kRight] >= 0 && m.foot[kRight] >= 0) {
                constexpr float kLegRoom = 0.095f;
                const Xform     hand     = globals_[m.hand[kRight]];
                const glm::quat rot      = hand.rot * GunInHand();
                const glm::vec3 grip     = (hand * gripInHand_[kRight]).pos;
                float           turn     = 0.0f;
                glm::vec3       axis(0.0f);
                for (const glm::vec3& at : {def.weapon.muzzle, glm::vec3(0.0f)}) {
                    const glm::vec3 q = grip + rot * (at - def.grip);
                    glm::vec3       nearest(0.0f);
                    float           least = 1e9f;
                    for (const auto& [from, to] : {std::pair<int, int>{m.thigh[kRight], m.calf[kRight]}, std::pair<int, int>{m.calf[kRight], m.foot[kRight]}}) {
                        const glm::vec3 a = globals_[from].pos, b = globals_[to].pos;
                        const glm::vec3 c = a + (b - a) * Saturate(glm::dot(q - a, b - a) / std::max(glm::dot(b - a, b - a), 1e-6f));
                        if (glm::distance(q, c) < least) least = glm::distance(q, c), nearest = c;
                    }
                    const glm::vec3 arm = q - hand.pos;
                    if (least >= kLegRoom || glm::length(arm) < 0.03f) continue;
                    const glm::vec3 away = SafeNormalize(q - nearest, kAxisX);
                    const glm::vec3 spin = glm::cross(arm, away);
                    const float     need = (kLegRoom - least) / glm::length(arm);
                    if (need > turn && glm::length(spin) > 1e-6f) turn = need, axis = glm::normalize(spin);
                }
                if (turn > 0.0f) RotateGlobal(*sk_, pose_, globals_, m.hand[kRight], glm::angleAxis(std::min(turn, Radians(30.0f)) * low, axis));
            }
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
            const float w      = SmoothStep01(weaponAlpha_) * (1.0f - SmoothStep01(std::max(aimAlpha_, hipAlpha_))) * (1.0f - wallBlock_);
            if (excess * w > 1e-4f) RotateGlobal(*sk_, pose_, globals_, m.hand[kRight], glm::angleAxis(excess * w, SafeNormalize(glm::cross(kUp, dir), kAxisX)));
        }
        // Something in the way that it cannot be aimed over: the forearm comes up with the weapon
        // (high ready, muzzle up, as in front of a wall). The wrist alone, below, cannot turn a
        // barrel far enough to clear a wall it was pointing at.
        if (wallBlock_ > 0.0f) RotateGlobal(*sk_, pose_, globals_, m.lowerArm[kRight], glm::angleAxis(-SmoothStep01(wallBlock_) * weaponAlpha_ * (1.0f - CarriedLow()) * Radians(50.0f), kAxisX));
    }
    // --- Obstacle at the weapon: the hand comes back out of the wall, and the barrel swings away
    // from it. Both are measured against the real geometry (whatever way the weapon points: a
    // lowered rifle lies across the body), on the pose as animated, so the answer does not chase
    // its own correction.
    {
        glm::vec3 wantCorr(0.0f), wantRot(0.0f);  // character space: palm offset, barrel rotation (axis * angle)
        float     raiseWant = 0.0f;               // m the whole weapon goes up by to pass over a top (1b)
        bool      underTop  = false;              // a top ahead the weapon is still below: it will have to come up over it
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
            // The weapon's own motion (raised, lowered, swung) in the body's frame: where it will be
            // in a moment. The body's own is in `ahead`.
            glm::vec3 leadPalm(0.0f), leadTip(0.0f);
            {
                const glm::vec3 palmC = (hand * gripInHand_[kRight]).pos, tipC = palmC + rot * (def.weapon.muzzle - def.grip);
                if (prevWeaponKnown_ && dt > 1e-4f) {
                    constexpr float kLead = 0.08f;  // s: about what the correction's spring takes to get there
                    // How far ahead it looks at most. A pistol brought up from the low carry moves its
                    // muzzle 0.2 m a tick: in front of a face too tall to aim over, looking 0.25 m
                    // ahead let it into the face for two ticks (4.8 cm). In front of a top it goes
                    // over (or nothing), looking further holds it back too early and it comes over late.
                    const float most = tallAhead_ ? 0.4f : 0.25f;
                    auto        lead = [&](const glm::vec3& now, const glm::vec3& before) {
                        glm::vec3 v = W.rot * ((now - before) * (kLead / dt));
                        return glm::length(v) > most ? v * (most / glm::length(v)) : v;
                    };
                    leadPalm = lead(palmC, prevPalmW_);
                    leadTip  = lead(tipC, prevTipW_);
                }
                prevPalmW_       = palmC;
                prevTipW_        = tipC;
                prevWeaponKnown_ = true;
            }
            // 1. The hand itself: on the way from the body's axis to the palm, is there a wall?
            glm::vec3 toPalm = palm - origin;
            float     reach  = glm::length(toPalm);
            if (reach > 0.05f && phys.Raycast(origin, palm + toPalm / reach * 0.08f, hit, Layer::Static)) {
                float depth = glm::dot(hit.point - palm, hit.normal) + 0.08f;  // palm behind the surface, plus room for the fist
                if (depth > 0.0f) corr = hit.normal * std::min(depth, 0.35f);
            }
            // 1b. Over a top it is aimed over (FindCover): the weapon goes up over it, all of it
            // lifted, not swung (a barrel tipped up over a wall points at the sky).
            const glm::vec3 p0 = palm + leadPalm - kUp * kFist;  // under the hand
            const glm::vec3 p1 = tip + leadTip - kUp * 0.015f;   // under the muzzle
            // Nothing on the lines aimed, but the weapon on its way up (or down) below them may pass
            // a face: its top is cleared on the way. One too tall to see over: the weapon stays in
            // front of it (it comes up to high ready, its muzzle never through the face).
            CoverAhead tall;
            if (!coverFace_.valid && aimAlpha_ > 0.02f) {
                const CoverAhead under = FindFaceUnder(std::min(p0.y, p1.y));
                if (under.wall && under.topKnown) coverFace_ = {true, under.at, under.normal, under.top};
                else if (under.wall) tall = under;
            }
            constexpr float kZone = 0.12f, kRamp = 0.10f;  // m in front of the face it starts; m over which it grows
            tallAhead_ = tall.wall;
            if (tall.wall) {
                // The hand, where it will be in a moment and as already brought back (1.), kept
                // room for the fist in front of it (the barrel is the swing's, 2.).
                const float d = glm::dot(palm + leadPalm + corr - tall.at, -tall.normal);
                corr += tall.normal * std::max(d + 0.08f, 0.0f);
            }
            if (glm::length(corr) > 0.35f) corr *= 0.35f / glm::length(corr);
            debug_.coverFaceTop = coverFace_.valid ? coverFace_.top : -1.0f;
            debug_.coverDeficit = 0.0f;
            underTop = coverFace_.valid && std::min(p0.y, p1.y) + corr.y < coverFace_.top + kCoverClear;
            // 1b, continued. The weapon comes up over the top as a person brings one up behind a wall:
            // up close to the body first, then out over it. A pose on its way up swings the hand
            // out long before it lifts it (an arm coming up from hanging), so the lift it needs at
            // the face can grow far faster than a hand goes up: the lift (raise) follows on a spring
            // of its own, and whatever of the weapon is still under the top once raised is held a
            // fist's room in front of the face meanwhile (back).
            if (coverFace_.valid && aimAlpha_ > 0.02f) {
                const glm::vec3 into = SafeNormalize(Flatten(-coverFace_.normal), Forward());
                const float     over = coverFace_.top + kCoverClear * 0.6f;  // what the weapon must be above to pass
                const float     d0 = glm::dot(p0 + corr - coverFace_.point, into), d1 = glm::dot(p1 + corr - coverFace_.point, into);
                float           sa = d1 > d0 ? 1.0f : 0.0f, sb = sa;  // far off, the end nearest the face
                if (std::max(d0, d1) > -kZone) {
                    sa = 0.0f, sb = 1.0f;  // the part of the segment in the zone
                    if (d0 < -kZone) sa = (-kZone - d0) / (d1 - d0);
                    else if (d1 < -kZone) sb = (-kZone - d0) / (d1 - d0);
                }
                const float lowest = std::min(glm::mix(p0.y, p1.y, sa), glm::mix(p0.y, p1.y, sb)) + corr.y;
                // Grows as the weapon as animated comes to the face (where it is, not where it will
                // be: that one jumps when it sets off), from 0.3 m out, all of it 5 cm out.
                const float now = std::max(glm::dot(palm + corr - coverFace_.point, into), glm::dot(tip + corr - coverFace_.point, into));
                raiseWant       = std::clamp(over - lowest, 0.0f, 0.6f) * SmoothStep01(Saturate((now + 0.30f) / 0.25f));
                // Held back by as much as each end is still under the top (softly, over 6 cm, so it
                // lets go as it comes over and takes hold again on the way down).
                float back = 0.0f;
                for (const auto& [y, d] : {std::pair{p0.y, d0}, std::pair{p1.y, d1}})
                    back = std::max(back, (d + kFist) * Saturate((over - (y + corr.y + coverRaise_)) / 0.06f));
                corr -= into * std::clamp(back, 0.0f, 0.35f);
                debug_.coverDeficit = raiseWant;
                debug_.coverNow     = now;
                debug_.coverLowest  = lowest;
                debug_.coverPalmY   = palm.y - mover_.Feet().y;
                debug_.coverTipY    = tip.y - mover_.Feet().y;
            }
            // 2. The barrel, from the corrected hand (lifted as far as it is by now).
            glm::vec3 from   = palm + leadPalm + corr + kUp * coverRaise_;  // where it will be in a moment
            glm::vec3 barrel = (tip + leadTip) - (palm + leadPalm);
            float     length = glm::length(barrel);
            if (length > 0.02f) {
                glm::vec3 dir = barrel / length;
                glm::vec3 end = from + dir * (length + 0.06f);
                if (phys.Raycast(from, end, hit, Layer::Static)) {
                    float depth = glm::dot(hit.point - end, hit.normal) + 0.02f;  // muzzle behind the surface
                    // Swing the barrel away from the wall, muzzle going up (high ready), until it is
                    // clear. The angle that takes depends on how the barrel meets the wall (head on,
                    // far more than when it already runs along it), so it is solved for, not estimated.
                    glm::vec3 to   = glm::normalize(hit.normal + kUp * 0.6f);
                    glm::vec3 side = to - dir * glm::dot(to, dir);
                    if (depth > 0.0f && glm::length(side) > 1e-3f) {
                        side         = glm::normalize(side);
                        float a      = glm::dot(dir, hit.normal), b = glm::dot(side, hit.normal);
                        float most   = std::sqrt(a * a + b * b);
                        float need   = a + depth / (length + 0.06f);
                        float best   = std::atan2(b, a);  // the swing that takes it furthest out
                        if (best < 0.0f) best += 2.0f * kPi;  // a barrel tipped down head on goes the long way, up
                        float angle  = most > 1e-4f ? best - std::acos(std::clamp(need / most, -1.0f, 1.0f)) : 0.0f;
                        wantRot      = yawInv * (glm::normalize(glm::cross(dir, side)) * std::clamp(angle * 1.1f, 0.0f, 1.45f));
                    }
                    debug_.wallFree = hit.fraction * (length + 0.06f);
                }
            }
            wantCorr = yawInv * corr;
        } else {
            prevWeaponKnown_ = tallAhead_ = false;
        }
        // In quickly, out a little less so, each on its own (pulling the hand back must not drop
        // the swing), and each on a spring: a hand sets off and arrives gently, it does not jump
        // off and then creep the last of the way. The lift over a top in about a quarter of a
        // second (a hand brings a weapon up over a wall as fast as it brings it up anywhere).
        SpringTo(wallPush_, wallCorrVel_, wantCorr, glm::length(wantCorr) > glm::length(wallPush_) ? 34.0f : 16.0f, dt);
        SpringTo(coverRaise_, coverRaiseVel_, raiseWant, raiseWant > coverRaise_ ? 24.0f : 16.0f, dt);
        if (glm::length(wallPush_) < 1e-4f && glm::length(wallCorrVel_) < 1e-3f) wallPush_ = wallCorrVel_ = glm::vec3(0.0f);
        if (std::abs(coverRaise_) < 1e-4f && std::abs(coverRaiseVel_) < 1e-3f) coverRaise_ = coverRaiseVel_ = 0.0f;
        wallCorr_ = wallPush_ + kUp * coverRaise_;
        // Known before it starts: with a top to get over, the weapon comes up deliberately from the
        // first moment, not only once the corrections are already chasing it.
        careful_       = underTop || raiseWant > 0.02f || glm::length(wantCorr) > 0.02f || glm::length(wantRot) > 0.1f;
        // The swing: up at once, and back down in a third of a second (it took over a second: the
        // weapon hung up at the sky long after the wall was gone from in front of it).
        SpringTo(wallRot_, wallRotVel_, wantRot, glm::length(wantRot) > glm::length(wallRot_) ? 40.0f : 14.0f, dt);
        if (glm::length(wallRot_) < 1e-4f && glm::length(wallRotVel_) < 1e-3f) wallRot_ = wallRotVel_ = glm::vec3(0.0f);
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
        gunFree_        = held ? weaponAlpha_ * (1.0f - SmoothStep01(std::max(aimAlpha_, hipAlpha_))) * (1.0f - wallBlock_) * (1.0f - CarriedLow()) : 0.0f;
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
            if (aimAlpha_ > 0.3f || hipAlpha_ > 0.3f) {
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
        const float inGuard = SmoothStep01(std::max(aimAlpha_, hipAlpha_)) * SmoothStep01(weaponAlpha_) * (1.0f - wallBlock_) * (1.0f - CarriedLow());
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
    const auto&      parts = PropLibrary::Parts(EquippedModel());
    const HandField& field = Weapons::Hand(EquippedModel(), s == kLeft);
    const Xform      inv   = weapon.Inverse();
    // The model's own surface where the hand is (the parts are boxes: on a rounded or flared handle
    // the fingers closed on them stood 4 to 9 mm off the drawn one); its parts where there is none,
    // and further from it than the field reads (there it reads the same everywhere, and a finger
    // standing up past a slim handguard did not close: closing changed nothing it could see).
    auto distance = [&](const glm::vec3& at) {
        if (field.Covers(at)) {
            const float d = field.Distance(at);
            if (d < field.band - field.cell) return d;
        }
        float least = 1.0f;
        for (const WeaponPart& part : parts) least = std::min(least, PartDistance(part, at));
        return least;
    };
    // The support thumb does not fold like the others: its first two bones swing so that the joint
    // beyond each rests on the surface, towards it or out of it.
    if (s == kLeft) {
        for (int k = 0; k < 2; ++k) {
            const int b = m.finger[s][0][k], next = m.finger[s][0][k + 1];
            if (b < 0 || next < 0) continue;
            const glm::vec3 pivot = globals_[b].pos, end = globals_[next].pos;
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
                auto            skin = [&](float at) { return distance(inv.Apply(pivot + turn * ((end - pivot) * at))) - 0.009f; };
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
    const float      sighted = weight * (1.0f - holdHip_);  // (from the hip: not to the eye, not in the shoulder)
    if (rifle && cl >= 0) {  // the shoulder comes up and forward to meet the stock
        const glm::vec3 arm = globals_[ua].pos - globals_[cl].pos;
        const glm::vec3 to  = arm + chestQ * glm::vec3(0.0f, 0.045f, 0.025f);
        RotateGlobal(*sk_, pose_, globals_, cl, glm::slerp(kQuatIdentity, FromTo(glm::normalize(arm), glm::normalize(to)), sighted));
    }
    // The muzzle's place decides the line to the target, and the line the muzzle's place.
    const WeaponLook& look = Weapons::Look(def.weapon.model);
    glm::quat         rot, handRot;
    glm::vec3         centre, muzzle = muzzleNow, aimDir(0.0f, 0.0f, 1.0f), rest(0.0f);
    for (int refine = 0; refine < 2; ++refine) {
    aimDir            = lineFrom(muzzle);
    const glm::vec3 x = SafeNormalize(glm::cross(kUp, aimDir), glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::vec3 y = glm::cross(aimDir, x);
    rot               = glm::normalize(glm::quat_cast(glm::mat3(x, y, aimDir)));  // level, sights up
    handRot           = glm::normalize(rot * glm::conjugate(GunInHand()));
    if (rifle) {
        // The pocket: inside the shoulder joint and in front of it, the plate's middle a little
        // above the joint so that its top is at the top of the shoulder. Raised or lowered towards
        // the eye only as far as the plate still has the shoulder behind it; the head comes down
        // the rest of the way (CheekToStock). Along the line of the gun the butt plate goes onto
        // the skin there, a little into it.
        glm::vec3   pocket = globals_[ua].pos + chestQ * glm::vec3(0.05f, 0.015f, 0.06f);
        const float under  = def.weapon.sight - def.weapon.butt.y;  // the sights above the butt
        pocket += y * std::clamp(glm::dot(eye - pocket, y) - under, -0.03f, 0.015f);
        rest = pocket - rot * def.weapon.butt;
        if (const float onSkin = PlateToSkin(look, rot, rest); std::isfinite(onSkin)) rest += aimDir * onSkin;
        centre      = rest - aimDir * recoilBack_;
        shouldered_ = sighted;
        if (holdHip_ > 0.0f) {
            // From the hip: the stock stays under the arm where the hold has it, the weapon turned
            // about the gun hand onto the line.
            const Xform h = globals_[hand];
            centre        = glm::mix(centre, (h * gripInHand_[kRight]).pos - rot * def.grip - aimDir * recoilBack_, holdHip_);
        }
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
        if (holdHip_ > 0.0f) {
            // From the hip, in one hand: the arm out at the target from the shoulder, the elbow a
            // little bent, the pistol at shoulder height under the eyes (pointed, not sighted).
            const glm::vec3 wrist = globals_[ua].pos + aimDir * (armLen * 0.9f);
            centre                = glm::mix(centre, wrist + handRot * gripInHand_[kRight].pos - rot * def.grip, holdHip_);
        }
    }
    // Over the top of what is in front: the weapon goes up as far as its line needs (FindCover),
    // a long gun's stock up off the shoulder with it.
    centre += kUp * coverLift_;
    muzzle = centre + rot * def.weapon.muzzle;
    }
    if (rifle) shouldered_ = sighted * (1.0f - Saturate(coverLift_ / 0.04f));
    SolveTwoBone(*sk_, pose_, globals_, ua, la, hand, centre + rot * def.grip - handRot * gripInHand_[kRight].pos, pole, weight, &handRot);
    if (rifle && sighted > 0.5f && coverLift_ < 0.01f) {
        // The arm's solve moved the skin over the front of the shoulder (the deltoid goes with the
        // upper arm): once more onto where it is now.
        if (const float onSkin = PlateToSkin(look, rot, rest); std::isfinite(onSkin) && std::abs(onSkin) > 0.002f) {
            centre += aimDir * onSkin;
            SolveTwoBone(*sk_, pose_, globals_, ua, la, hand, centre + rot * def.grip - handRot * gripInHand_[kRight].pos, pole, 1.0f, &handRot);
        }
    }
}

// What is in front of the bore's line, aimed: the first face it meets within `reach` of the body's
// axis, and the top of that, found straight down from above just behind the face. A top the ray
// from above cannot reach (it starts inside: a wall higher than the head) is not known: too tall.
Character::CoverAhead Character::FindCover(const PropDef& def, float reach, float drop, bool level) const {
    CoverAhead      best;
    const auto&     m    = sk_->Map();
    auto&           phys = host_->Physics();
    const glm::vec3 eye  = World().Apply(globals_[m.chest].Apply(eyeInChest_)) - kUp * drop;
    const glm::vec3 dir  = level ? SafeNormalize(Flatten(lastAimPoint_ - eye), Forward()) : SafeNormalize(lastAimPoint_ - eye, Forward());
    // The weapon's origin with the sights on the eye line, over the body's axis.
    const glm::vec3 origin(mover_.Feet().x, eye.y - def.weapon.sight, mover_.Feet().z);
    // Two lines: under the weapon (the closed hands round the grips, the lowest of it held up) as
    // far as it reaches from the body, and the bore, the rounds' line, beyond.
    float low = def.grip.y;
    if (glm::length(def.weapon.foregrip) > 1e-4f) low = std::min(low, def.weapon.foregrip.y);
    low -= kFist;
    const float holds = aimReach_[static_cast<int>(equipped_)] + 0.1f;
    const struct {
        float y, length;
    } lines[2] = {{low, std::min(holds, reach)}, {def.weapon.muzzle.y, reach}};
    for (const auto& line : lines) {
        const glm::vec3 from = origin + kUp * line.y;
        RayHit          hit;
        if (!phys.SweepSphere(from, from + dir * line.length, 0.03f, hit, Layer::Static | Layer::Prop, mover_.BodyId())) continue;
        if (std::abs(hit.normal.y) > 0.6f) continue;  // a floor or a ceiling, not a face
        CoverAhead c;
        c.wall                 = true;
        c.dist                 = hit.fraction * line.length;
        c.at                   = from + dir * c.dist;
        c.normal               = SafeNormalize(Flatten(hit.normal), -Flatten(dir));
        const glm::vec3 above  = glm::vec3(c.at.x, eye.y + 0.5f, c.at.z) - c.normal * 0.06f;
        RayHit          down;
        if (phys.Raycast(above, glm::vec3(above.x, c.at.y - 0.05f, above.z), down, Layer::Static | Layer::Prop) && down.normal.y > 0.7f && down.fraction > 1e-3f) {
            c.topKnown = true;
            c.top      = down.point.y;
        }
        c.need    = c.top + kCoverClear - c.at.y;
        c.eyeOver = eye.y + dir.y * c.dist - c.top;
        // A top out of sight wins (too tall), then whichever needs the most.
        const bool worse = !best.wall || (best.topKnown && (!c.topKnown || c.need > best.need));
        if (worse) best = c;
    }
    return best;
}

Character::CoverAhead Character::FindFaceUnder(float y) const {
    CoverAhead      c;
    const auto&     m    = sk_->Map();
    auto&           phys = host_->Physics();
    const glm::vec3 eye  = World().Apply(globals_[m.chest].Apply(eyeInChest_));
    const glm::vec3 from(mover_.Feet().x, y, mover_.Feet().z);
    const glm::vec3 dir    = SafeNormalize(Flatten(lastAimPoint_ - from), Forward());
    const float     length = aimReach_[static_cast<int>(equipped_)] + 0.1f;
    RayHit          hit;
    debug_.coverUnderY = from.y;
    debug_.coverUnder  = 1;
    if (!phys.SweepSphere(from, from + dir * length, 0.03f, hit, Layer::Static | Layer::Prop, mover_.BodyId())) return c;
    debug_.coverUnder = 2;
    if (std::abs(hit.normal.y) > 0.6f) return c;
    c.wall                = true;  // a face; its top known only if the eyes see over it
    c.dist                = hit.fraction * length;
    c.at                  = from + dir * c.dist;
    c.normal              = SafeNormalize(Flatten(hit.normal), -dir);
    const glm::vec3 above = glm::vec3(c.at.x, eye.y + 0.5f, c.at.z) - c.normal * 0.06f;
    RayHit          down;
    debug_.coverUnder = 3;
    if (!phys.Raycast(above, glm::vec3(above.x, c.at.y - 0.05f, above.z), down, Layer::Static | Layer::Prop) || down.normal.y < 0.7f || down.fraction < 1e-3f) return c;
    debug_.coverUnder = 4;
    if (down.point.y > eye.y - 0.02f) return c;  // out of the eyes' sight: not aimed over
    debug_.coverUnder = 5;
    c.topKnown = true;
    c.top      = down.point.y;
    c.eyeOver  = eye.y - c.top;
    return c;
}

// How far the weapon (at `centre`, turned `rot`) has to go along its own axis for its butt plate
// to lie on the skin of the right shoulder: > 0 forward (the plate is in the body), < 0 back onto
// it. The shoulder is round and the plate flat, and flesh gives: half of the plate (nine points of
// it) goes kPlateMedianIn into the skin, no point of it more than kPlateMostIn. NaN when there is
// no skin behind the plate.
float Character::PlateToSkin(const WeaponLook& look, const glm::quat& rot, const glm::vec3& centre) {
    float     in[9];
    const int n = PlateDepths(look, rot, centre, in);
    if (n == 0) return std::numeric_limits<float>::quiet_NaN();
    const float median = n % 2 ? in[n / 2] : 0.5f * (in[n / 2 - 1] + in[n / 2]);
    return std::max(median - kPlateMedianIn, in[n - 1] - kPlateMostIn);
}

// How far nine points of the butt plate are inside the skin of the right shoulder (- in front of
// it), least first; returns how many have skin behind them at all.
int Character::PlateDepths(const WeaponLook& look, const glm::quat& rot, const glm::vec3& centre, float* in) {
    const SkinPatch& skin = sk_->ShoulderSkin(kRight);
    if (skin.triangles.empty() || look.plateHalfX <= 0.0f) return 0;
    const glm::quat inv = glm::conjugate(rot);
    skinNow_.resize(skin.vertices.size());
    for (size_t i = 0; i < skin.vertices.size(); ++i) skinNow_[i] = inv * (sk_->Skinned(skin.vertices[i], globals_) - centre);  // the weapon's frame
    glm::vec2 at[9];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) at[r * 3 + c] = {look.plateHalfX * 0.6f * static_cast<float>(c - 1), look.plateY0 + 0.012f + (look.plateY1 - look.plateY0 - 0.024f) * 0.5f * static_cast<float>(r)};
    }
    float front[9];
    FrontAlongZ(skinNow_, skin.triangles, at, 9, look.plateZ - 0.2f, look.plateZ + 0.2f, front);
    int n = 0;
    for (float f : front) {
        if (f > -1e8f) in[n++] = f - look.plateZ;
    }
    std::sort(in, in + n);
    return n;
}

// A shooter brings the head down beside the stock until the eye is behind the sights.
void Character::CheekToStock() {
    const auto& m         = sk_->Map();
    metrics_.cheekNeckDeg = 0.0f;
    if (shouldered_ <= 0.01f || m.neckChain.size() < 2 || WeaponProp(equipped_) < 0) return;
    const PropDef& def  = host_->Props()[WeaponProp(equipped_)].def;
    const int      base = m.neckChain.front();
    const size_t   n    = m.neckChain.size() - 1;  // the head itself keeps looking where it looked
    // The neck flexes and bends sideways up to about 45 degrees in a person.
    const float    budget = Radians(45.0f) * shouldered_;
    float          left   = budget;
    // Each pass gets only part of the way (the head turning back moves the eye too): several.
    for (int pass = 0; pass < 8 && left > 1e-3f; ++pass) {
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
    metrics_.cheekNeckDeg = Degrees(budget - left);
}

// ------------------------------------------------------------------------------------------
constexpr float kReachLeanMost  = 0.92f;  // rad: as far as the trunk leans to reach something
constexpr float kReachTrunkMost = 1.08f;  // rad off upright: as far over as the trunk is in all, with what the pose has already
constexpr float kReachHipsLeast = 0.44f;  // m over the feet: the hips of a deep squat (at 0.34, a ball on the floor had the
                                          // knee on the ground and the head down at the knees)
constexpr float kReachHipsBack  = 0.12f;  // m the hips sit back behind the feet in a squat over a thing on the floor

void Character::SolveHands(const CharacterInput& in, float dt) {
    (void)in;
    if (reachWeight_ <= 0.01f) {
        reachLean_ += (0.0f - reachLean_) * Damp(11.0f, dt);
        reachSink_ += (0.0f - reachSink_) * Damp(10.0f, dt);
        reachNeed_ = reachSinkNeed_ = reachShiftCut_ = 0.0f;
        reachShift_ += (0.0f - reachShift_) * Damp(9.0f, dt);
    }
    const auto&     m      = sk_->Map();
    const Xform     W      = World();
    const glm::quat yawInv = glm::conjugate(YawQuat(yaw_));
    metrics_.handError[0] = metrics_.handError[1] = 0.0f;
    if (!tuning.handIK) return;

    // Wrist position that puts the palm centre on `palmTarget` (character space).
    // Each elbow's hinge in its upper arm's own frame: in the bind pose (arms out to the sides) the
    // forearm folds forwards.
    glm::vec3 hingeIn[2];
    for (int s = 0; s < 2; ++s) {
        const glm::vec3 ub = (*sk_)[m.lowerArm[s]].bindGlobal.pos - (*sk_)[m.upperArm[s]].bindGlobal.pos;
        hingeIn[s]         = glm::conjugate((*sk_)[m.upperArm[s]].bindGlobal.rot) * SafeNormalize(glm::cross(SafeNormalize(ub, kAxisX), kFwd), kUp);
        // A riding reach (below) not run last tick starts its blends afresh.
        if (!rideRan_[s]) rideKeep_[s][0].valid = rideKeep_[s][1].valid = false, rideOpenWas_[s] = false;
        rideRan_[s] = false;
    }
    // `ride`: the hand is carried by the forearm, the wrist turning by no more than a wrist does
    // towards holding handRot, all the way only at the end of the reach (a rifle taken over the
    // shoulder hangs from the hand, muzzle down, as the elbow comes up; turned to its place on the
    // back by the hand alone, it went through the head, the wrist bent double and wrung round).
    // Otherwise the hand is turned to handRot by the weight.
    // (`progress`: how far along a riding reach is, when that is not its weight. `exact`: the hand
    // turned to handRot whatever the wrist; otherwise it bends no further than a wrist does.)
    auto reach = [&](Side s, const glm::vec3& palmTarget, float weight, const glm::quat* handRot = nullptr, const glm::vec3* elbow = nullptr, bool ride = false, float progress = -1.0f,
                     bool exact = false) {
        if (progress < 0.0f) progress = weight;
        if (weight <= 0.005f) return;
        int       hand = m.hand[s];
        glm::vec3 pole = CurrentPole(globals_, m.upperArm[s], m.lowerArm[s], hand, -kUp);
        // Told which way the elbow goes (a hand going over the shoulder: up and out), it goes there
        // for the whole of the reach: the weight alone takes the arm to it and back. (Turned from
        // the pose's own elbow to this one as the weight changed, the elbow went through the line
        // from shoulder to hand on the way, and the arm span round in a tick.)
        if (elbow) pole = *elbow;
        // The hand's twist about the forearm (from the bind pose's), radians.
        const int la         = m.lowerArm[s];
        auto      wristTwist = [&]() {
            const glm::quat rel   = glm::conjugate(globals_[la].rot) * globals_[hand].rot;
            const glm::quat bind  = glm::conjugate((*sk_)[la].bindGlobal.rot) * (*sk_)[hand].bindGlobal.rot;
            const glm::quat d     = glm::normalize(glm::conjugate(bind) * rel);
            const glm::vec3 along = glm::conjugate((*sk_)[hand].bindGlobal.rot) * SafeNormalize((*sk_)[hand].bindGlobal.pos - (*sk_)[la].bindGlobal.pos, kAxisX);
            return WrapAngle(2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), along), d.w));
        };
        // ... and how far it is bent off the forearm (the swing, the twist split off), radians.
        const glm::quat bindRel   = glm::conjugate((*sk_)[la].bindGlobal.rot) * (*sk_)[hand].bindGlobal.rot;
        const glm::vec3 handAlong = glm::conjugate((*sk_)[hand].bindGlobal.rot) * SafeNormalize((*sk_)[hand].bindGlobal.pos - (*sk_)[la].bindGlobal.pos, kAxisX);
        auto            wristBend = [&](glm::quat& tw, glm::quat& sw) {
            glm::quat d = glm::normalize(glm::conjugate(bindRel) * glm::conjugate(globals_[la].rot) * globals_[hand].rot);
            if (d.w < 0.0f) d = -d;
            tw = glm::quat(d.w, handAlong * glm::dot(glm::vec3(d.x, d.y, d.z), handAlong));
            tw = glm::length(tw) > 1e-4f ? glm::normalize(tw) : kQuatIdentity;
            sw = glm::normalize(d * glm::conjugate(tw));
            if (sw.w < 0.0f) sw = -sw;
            return 2.0f * std::acos(std::clamp(sw.w, 0.0f, 1.0f));
        };
        const bool  ownWrist    = (*sk_)[hand].parent == la;
        ride                    = ride && handRot && ownWrist;
        if (ride) rideRan_[s] = true;
        const float twistBefore = handRot ? wristTwist() : 0.0f;
        glm::quat   twNow, swNow;
        const float     bendBefore = handRot && ownWrist ? wristBend(twNow, swNow) : 0.0f;
        const glm::quat ownLocal   = pose_.local[static_cast<size_t>(hand)].rot;
        // Riding: the wrist as it would have to be to hold handRot now, bent and wrung no further
        // than the limits (opened over the last third of the reach: the bend to what a wrist does,
        // some 80 degrees, the turn to all of it), and turned that way from the pose's own over the
        // first third. (Bent all the way, crouched, the hand on the rifle at the back bent 93.)
        // The limits open no faster than over a fifth of a second: the reach's weight can take its
        // last third in a tick or two where the palm hardly moves, and the hand went round 50 degrees
        // in a tick, the forearm taking half, 25. (Holding the hand's whole turn back instead left it
        // behind as the reach faded, and it sprang to the pose's as the reach let go: 0.17 m.)
        constexpr float kOpenRate = 5.0f;
        float           open      = SmoothStep01((progress - 0.67f) / 0.33f);
        if (ride && rideOpenWas_[s]) open = std::clamp(open, rideOpen_[s] - kOpenRate * dt, rideOpen_[s] + kOpenRate * dt);
        // ... and the hand is wrung round on its forearm no faster than a quick hand turns, some 570
        // degrees a second, the short way round, from the pose's own wring as the reach starts.
        // (Wanted near half a turn, the wring falls to none and comes back the other way, below: as
        // fast as the arm went, the forearm turned 12 degrees a tick, down and up again in four.)
        constexpr float kHandTurn = 10.0f;
        float           twisted   = 0.0f;
        auto rideWrist = [&]() {
            glm::quat d = glm::normalize(glm::conjugate(bindRel) * glm::conjugate(globals_[la].rot) * *handRot);
            if (d.w < 0.0f) d = -d;
            float       twist = 2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), handAlong), d.w);
            twist             = WrapAngle(twist);
            const float twMost = Lerp(Radians(75.0f), kPi, open), swMost = Lerp(Radians(45.0f), Radians(80.0f), open);
            const glm::quat tw = glm::angleAxis(twist, handAlong);
            // Wanted near half a turn either way, the wrist holds back towards straight: the two
            // ways round meet there and the hand goes from one to the other without a jump (as it
            // was, it went from one limit to the other in a tick, the forearm taking half; kept
            // to one way round, it had all of it to unwind at the end, the rifle turning 27
            // degrees a tick). Not at the end of the reach, where the hand takes all of it.
            const float offHalf = SmoothStep01((kPi - std::abs(twist)) / Radians(45.0f));
            twist               = std::clamp(twist, -twMost, twMost) * Lerp(offHalf, 1.0f, open);
            const float was = rideOpenWas_[s] ? rideTwist_[s] : twistBefore;
            twist           = WrapAngle(was + std::clamp(WrapAngle(twist - was), -kHandTurn * dt, kHandTurn * dt));
            twisted = twist;
            glm::quat       sw = glm::normalize(d * glm::conjugate(tw));
            if (sw.w < 0.0f) sw = -sw;
            const float bend = 2.0f * std::acos(std::clamp(sw.w, 0.0f, 1.0f));
            if (bend > swMost) sw = glm::slerp(kQuatIdentity, sw, swMost / bend);
            const glm::quat goal = bindRel * sw * glm::angleAxis(twist, handAlong);
            pose_.local[static_cast<size_t>(hand)].rot = NLerp(ownLocal, glm::normalize(goal), SmoothStep01(progress / 0.33f));
            UpdateSubtree(*sk_, pose_, globals_, hand);
        };
        // Twice: the wrist offset depends on the hand's orientation, which the solve changes.
        for (int iter = 0; iter < 2; ++iter) {
            const glm::quat turn  = handRot && !ride ? NLerp(globals_[hand].rot, *handRot, weight) : globals_[hand].rot;
            glm::vec3       wrist = palmTarget - turn * gripInHand_[s].pos;
            SolveTwoBone(*sk_, pose_, globals_, m.upperArm[s], m.lowerArm[s], hand, wrist, pole, weight, ride ? nullptr : handRot, 0.995f, &hingeIn[s], ride ? &rideKeep_[s][iter] : nullptr);
            if (ride) rideWrist();
        }
        if (ride) rideOpen_[s] = open, rideTwist_[s] = twisted, rideOpenWas_[s] = true;
        // A hand turned to something: the forearm takes half of what that turned it about itself
        // (its two bones roll over each other; the wrist itself hardly twists).
        if (handRot && ownWrist) {
            const float t = WrapAngle(wristTwist() - twistBefore);
            if (std::abs(t) > 1e-3f) {
                const glm::quat keep = globals_[hand].rot;
                RotateGlobal(*sk_, pose_, globals_, la, glm::angleAxis(0.5f * t, SafeNormalize(globals_[hand].pos - globals_[la].pos, kAxisX)));
                if (s == kRight) debug_.foreShare = Degrees(0.5f * t);
                pose_.local[static_cast<size_t>(hand)].rot = glm::normalize(glm::conjugate(globals_[static_cast<size_t>(la)].rot) * keep);
                UpdateSubtree(*sk_, pose_, globals_, hand);
            }
            // ... and the reach bends it off the forearm no further than a wrist bends (some 70
            // degrees; or than the pose had it already: only what the reach adds is held back, so
            // a light reach changes a light amount). What is left over, the weapon makes up as it settles.
            // (Not with `exact`: a weapon held on its target as it is moved off a wall keeps its line,
            // however the wrist comes out; held back, a rifle lifted over a wall tipped 5 degrees off.)
            glm::quat   tw, sw;
            const float bend = wristBend(tw, sw);
            const float most = std::max(Radians(70.0f), bendBefore);
            if (!ride && !exact && bend > most) {
                sw = glm::slerp(kQuatIdentity, sw, most / bend);
                pose_.local[static_cast<size_t>(hand)].rot = glm::normalize(bindRel * (sw * tw));
                UpdateSubtree(*sk_, pose_, globals_, hand);
            }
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
        // Moved, not turned: the weapon keeps pointing where it did (a barrel lifted over a top
        // stays on the target; the swing away from a wall is wallRot_'s, at the wrist).
        const glm::quat keep = globals_[m.hand[kRight]].rot;
        reach(kRight, (globals_[m.hand[kRight]] * gripInHand_[kRight]).pos + wallCorr_, 1.0f, &keep, nullptr, false, -1.0f, true);
    }

    // --- Recoil: the shot shoves the weapon hand back (the support hand follows the weapon) ----
    // A shouldered rifle is pushed back by HoldOnTarget, the shoulder giving with it.
    if (WeaponProp(equipped_) >= 0 && recoilBack_ > 1e-4f && weaponAlpha_ > 0.5f) {
        // (Straight back: the hand keeps its turn. Left to the arm's solve, it tipped the barrel
        // up to 7 degrees off the target for as long as the shove lasted, the stock off the
        // shoulder over a wall; the climb is recoilAngle_'s.)
        Xform           hand = globals_[m.hand[kRight]];
        const glm::quat keep = hand.rot;
        glm::vec3       fwd  = (hand.rot * GunInHand()) * kAxisZ;
        reach(kRight, (hand * gripInHand_[kRight]).pos - fwd * recoilBack_, 1.0f - shouldered_, &keep);
    }

    // --- Drawing / holstering: the hand travels to where the weapon rides --------------------
    {
        // A reach let go of (another weapon wanted now) goes on fading from where it was, and the
        // new one takes over from it: dropped at once, the hand jumped up to a metre in a tick.
        // Let go of, the hand comes back in some 0.4 s, no faster than it went: the weight is the
        // arm's turn from the pose's, and the arm turns most of the way over the shoulder in the
        // low part of it (at 4.5/s the hand came down from the back at 0.2 m a tick).
        const float letGo = 2.6f;
        drawLeaveW_       = std::max(0.0f, drawLeaveW_ - dt * letGo);
        if (drawT_ >= 0.0f) {
            float t = Saturate(drawT_);
            // Draw: down to the holster in the first half, back up in the second. Holster: one way.
            const float split = DrawSplit();
            const float want  = drawOut_ ? (t < split ? SmoothStep01(t / split) : 1.0f - SmoothStep01((t - split) / (1.0f - split))) : SmoothStep01(t);
            if (drawHandW_ > 0.005f && drawHandKind_ != drawKind_ && drawHandW_ > drawLeaveW_) {
                drawLeaveW_    = drawHandW_;
                drawLeaveKind_ = drawHandKind_;
                drawHandW_     = 0.0f;
                drawLeaveUse_  = drawTakeUse_;
                drawTakeUse_   = 0.0f;
            }
            // The same weapon again while the hand is still on its way back: it turns back from
            // where it is (falling no faster than it was until the new reach takes over).
            drawHandW_    = drawHandKind_ == drawKind_ ? std::max(want, drawHandW_ - dt * letGo) : want;
            drawHandKind_ = drawKind_;
        } else {
            // The hand lets go of the holstered weapon and drifts back to where the animation has it.
            drawHandW_ = std::max(0.0f, drawHandW_ - dt * letGo);
        }
        float take  = drawHandW_ > 0.005f ? drawHandW_ : 0.0f;
        float leave = drawLeaveW_ > 0.005f ? drawLeaveW_ : 0.0f;
        // The hand no faster than a quick hand goes, some 5 m/s: the weight is the arm's turn, and
        // over the shoulder the hand covers most of its way in a narrow part of it (followed as they
        // were, the weights took the hand past the ear at 12 m/s, 0.2 m in a tick). How far the
        // palm goes per unit of weight is last tick's, or what the rifle's path says it is about where
        // the weight goes next if that is more (measured alone, it was half of the next tick's near
        // the end of the path: crouched, the hand went 0.145 m in a tick as the rifle came out).
        constexpr float kHandSpeed = 5.0f;
        // ... and the rifle's elbow no faster than an arm swings round, some 460 degrees a second.
        constexpr float kSwivel = 8.0f;
        if (WeaponProp(drawHandKind_) < 0) drawTakeUse_ = take = 0.0f;
        if (WeaponProp(drawLeaveKind_) < 0) drawLeaveUse_ = leave = 0.0f;
        float moved = 0.0f;
        {
            const float dTake = take - drawTakeUse_, dLeave = leave - drawLeaveUse_;
            const float dw    = std::abs(dTake) + std::abs(dLeave);
            const float rate  = std::max(drawRate_, drawRateAhead_);
            float       scale = dw > 1e-5f && rate * dw > kHandSpeed * dt ? kHandSpeed * dt / (rate * dw) : 1.0f;
            if (dw > 1e-5f && drawTurnAhead_ * dw * scale > kSwivel * dt) scale = kSwivel * dt / (drawTurnAhead_ * dw);
            drawTakeUse_ += dTake * scale;
            drawLeaveUse_ += dLeave * scale;
            moved = dw * scale;
        }
        take  = drawTakeUse_ > 0.005f ? drawTakeUse_ : 0.0f;
        leave = drawLeaveUse_ > 0.005f ? drawLeaveUse_ : 0.0f;
        if (take + leave <= 0.005f) drawOffsetPrev_ = glm::vec3(0.0f), headGapPrev_ = -1.0f, headPush_ = glm::vec3(0.0f), holsterPoleWas_ = pistolPoleWas_ = drawRollWas_ = false, drawRateAhead_ = drawTurnAhead_ = 0.0f;
        debug_.drawTake = take, debug_.drawLeave = leave, debug_.foreShare = 0.0f, debug_.overShoulder = debug_.headPush = debug_.headWant = debug_.headGap = 0.0f;
        drawAway_ = 0.0f;
        if (take + leave > 0.005f) {
            // To the back: the hand goes round the right flank and in behind the back for the grip (the
            // gun hangs muzzle down on its strap, Sling.h). Out, down and so on of the trunk as it
            // leans, not of the upright: crouched, the trunk is bent over. (elbowUp: which way the
            // elbow goes where the pose's says nothing, its arm straight.)
            const glm::quat lean    = glm::normalize(globals_[m.chest].rot * glm::conjugate((*sk_)[m.chest].bindGlobal.rot));
            const glm::vec3 elbowUp = lean * glm::normalize(glm::vec3(-0.6f, -0.75f, -0.25f));
            // At the grip the elbow is out at the flank and further behind the shoulder than the grip,
            // the forearm coming in along the back to it, behind it (an upper arm some 30 degrees
            // behind the trunk). (Behind by 0.20, it went 60 to 84 degrees behind; level with the
            // shoulder, the forearm came from in front, through the side of the body.)
            const glm::vec3 backElbow = lean * (glm::vec3(-0.17f, -0.17f, -0.14f) * (sk_->Height() / 1.8f));
            // Where the hand goes for a weapon in its holster, and how it is turned there: put
            // away, the weapon is in its place and its way round as the hand lets go (it turned on
            // by itself afterwards, a rifle right over, through the body); drawn, the hand closes on
            // it as it lies.
            // The forearm's way in the hand's frame (from the elbow to the wrist).
            const glm::vec3 foreInHand = glm::conjugate((*sk_)[m.hand[kRight]].bindGlobal.rot) *
                                         SafeNormalize((*sk_)[m.hand[kRight]].bindGlobal.pos - (*sk_)[m.lowerArm[kRight]].bindGlobal.pos, kAxisX);
            auto holsterHand = [&](WeaponKind kind, glm::vec3& pos, glm::quat& rot) {
                const PropDef& def  = host_->Props()[WeaponProp(kind)].def;
                const bool     back = kind == WeaponKind::Rifle;
                const Xform    h    = HolsterWorld(back);
                pos                 = yawInv * (h.Apply(def.grip) - W.pos);
                rot                 = glm::normalize(yawInv * h.rot * glm::conjugate(weaponRotInHand_[static_cast<int>(kind)]));
                if (back) {
                    // Hanging muzzle down, the gun held as it is held to shoot would put the forearm
                    // straight up the back from the grip. The hand closes on the grip turned about
                    // it instead, the forearm coming to it from the elbow out at the flank, along the
                    // back (the gun turns the rest of the way in the hand as it comes off the back:
                    // UpdateAttachments).
                    const glm::vec3 axis  = SafeNormalize(yawInv * (h.rot * glm::vec3(0.0f, -1.0f, -0.3f)), kAxisX);
                    const glm::vec3 sh    = globals_[m.upperArm[kRight]].pos;
                    const glm::vec3 elbow = sh + backElbow;
                    const glm::vec3 now   = -(rot * foreInHand);                     // from the hand to its elbow
                    const glm::vec3 want  = SafeNormalize(elbow - pos, now);
                    const glm::vec3 a0 = now - axis * glm::dot(now, axis), b0 = want - axis * glm::dot(want, axis);
                    if (glm::length(a0) > 1e-4f && glm::length(b0) > 1e-4f) {
                        const glm::vec3 na = glm::normalize(a0), nb = glm::normalize(b0);
                        const float     ang = std::atan2(glm::dot(glm::cross(na, nb), axis), glm::dot(na, nb));
                        rot                 = glm::normalize(glm::angleAxis(ang, axis) * rot);
                    }
                    // No nearer the shoulder than an arm folds without shutting (however the trunk is
                    // bent: crouched, the shoulder comes forward over the weapon's place).
                    const glm::vec3 d   = pos - sh;
                    const float     len = glm::length(d), least = 0.275f;
                    if (len < least) pos = sh + (len > 1e-4f ? d / len : kUp) * least;
                }
            };
            // The reach let go of first, then the new one from where that leaves the hand: each by
            // its own weight, so the hand goes on smoothly from one to the other. (The two places
            // mixed by the share of each slid the hand from one holster to the other in a few ticks.)
            const int la = m.lowerArm[kRight], hd = m.hand[kRight];
            // Which way off the line from the shoulder to the hand the pose's elbow is: taken only
            // where the arm is bent (hanging straight, its way out is nowhere, and the reach bent the
            // elbow the wrong way, the arm rolling half round).
            auto poseElbow = [&]() {
                glm::vec3       own = elbowUp;
                const glm::vec3 a = globals_[m.upperArm[kRight]].pos, b = globals_[la].pos, ac = globals_[hd].pos - a;
                const float     len2 = glm::dot(ac, ac);
                if (len2 > 1e-8f) {
                    const glm::vec3 off = b - (a + ac * (glm::dot(b - a, ac) / len2));
                    const float     d   = glm::length(off);
                    if (d > 1e-5f) own = SafeNormalize(glm::mix(elbowUp, off / d, SmoothStep01((d - 0.01f) / 0.03f)), elbowUp);
                }
                return own;
            };
            auto go = [&](WeaponKind kind, float w) {
                glm::vec3 to;
                glm::quat rot;
                holsterHand(kind, to, rot);
                if (kind != WeaponKind::Rifle) {
                    // The elbow's way out: the pose's own as the reach starts, then back and a little
                    // out as the hand comes down to the hip (a hand goes to a pistol on the belt with
                    // the elbow going back), each across the line from the shoulder to where the hand
                    // goes, and turned on from last tick's no faster than an arm swings round. (Left to
                    // the pose's, sprinting, its elbow lay near that line, the pose's arm pumping out in
                    // front, and what of it lay across the line turned fast: the upper arm turned about
                    // itself 17 degrees in a tick as the pistol came into the hand; with the pose's way
                    // held to an arm's swing, 13.)
                    const glm::vec3 sh     = globals_[m.upperArm[kRight]].pos;
                    const glm::vec3 line   = SafeNormalize(to - sh, -kUp);
                    auto            across = [&](const glm::vec3& e, const glm::vec3& alt) { return SafeNormalize(e - line * glm::dot(e, line), alt); };
                    const glm::vec3 back   = across(lean * glm::normalize(glm::vec3(-0.35f, 0.0f, -0.94f)), elbowUp);
                    glm::vec3       pole   = across(glm::mix(poseElbow(), back, SmoothStep01(w / 0.5f)), back);
                    if (pistolPoleWas_) {
                        const float     ang  = std::acos(std::clamp(glm::dot(pistolPole_, pole), -1.0f, 1.0f)), most = kSwivel * dt;
                        const glm::vec3 axis = glm::cross(pistolPole_, pole);
                        if (ang > most && glm::length(axis) > 1e-6f) pole = glm::angleAxis(most, glm::normalize(axis)) * pistolPole_;
                    }
                    pistolPole_ = pole, pistolPoleWas_ = true;
                    debug_.drawPole = glm::conjugate(lean) * pole;
                    reach(kRight, to, w, &rot, &pole);
                    return;
                }
                const glm::vec3 sh = globals_[m.upperArm[kRight]].pos;
                // The hand's way: from where the pose has it down to the waist at the right hip, and
                // behind it and up the back to the grip, as a hand goes to a back pocket and up from
                // there (and the same way back, the gun in the hand). The weight is how far along it
                // the hand is; the arm is the pose's only at the very start. (Left to the weight's
                // blend of the pose's arm and the reach's, the hand went up over the shoulder, 0.44 m
                // above it with the gun as it came off the back, the gun going 0.19 m a tick. Out
                // round the flank at the height of the chest, the elbow had to go back past the hand,
                // the upper arm 60 to 73 degrees behind the trunk. With the hand 6 cm behind the
                // shoulder at the hip, the upper arm was still 55 behind there as the gun came out.)
                // Halfway along the weight, the hand is at `via`.
                const glm::vec3 from = (globals_[hd] * gripInHand_[kRight]).pos;
                const glm::vec3 via  = sh + lean * (glm::vec3(-0.13f, -0.38f, -0.02f) * (sk_->Height() / 1.8f));
                const glm::vec3 ctrl = 2.0f * via - 0.5f * (from + to);
                const float     s = w, r = 1.0f - w;
                const glm::vec3 at   = r * r * from + 2.0f * s * r * ctrl + s * s * to;
                // How far the palm goes per unit of weight about here, for the hand's governor: along
                // the path as the arm takes it, and from the pose's hand to the path as the arm's
                // weight comes in over the first fifth (the palm about where the two mix). Looked at
                // a tick's weight either side too, as the weight goes on.
                auto rateAt = [&](float x) {
                    x                  = Saturate(x);
                    const float     q  = 1.0f - x, u = std::min(x / 0.2f, 1.0f);
                    const glm::vec3 p  = q * q * from + 2.0f * x * q * ctrl + x * x * to;
                    const glm::vec3 dp = 2.0f * q * (ctrl - from) + 2.0f * x * (to - ctrl);
                    return glm::length(SmoothStep01(u) * dp + (6.0f * u * (1.0f - u) / 0.2f) * (p - from));
                };
                drawRateAhead_ = std::max({drawRateAhead_, rateAt(w), rateAt(w - 0.04f), rateAt(w + 0.04f)});
                debug_.drawFrom = glm::conjugate(lean) * (from - sh), debug_.drawAt = glm::conjugate(lean) * (at - sh), debug_.drawArm = SmoothStep01(w / 0.2f);
                const glm::vec3 own = poseElbow();
                // Which way off the line from the shoulder to the hand the elbow goes, along the way:
                // the pose's own while the arm is still near the pose (to a fifth of the way, where the
                // arm's weight comes in: the reach and the pose then bend the arm the same way); back
                // and out, as the hand comes to the hip; out, as it goes behind and up the back; and
                // out at the flank behind the back at the grip (backElbow). Each lies well across the
                // line of its part of the way, and each is less than a quarter turn from the next.
                // (Ways that ran near the line: what of them lay across it was short and turned about
                // fast, or pointed forward; the elbow came round in front, the forearm through the side
                // of the body, the upper arm turning about itself up to 50 degrees a tick. Mixed with
                // the pose's from the start, the arm's weight blended two arms bent different ways,
                // and it went right round over the head.)
                // (More back than out, the upper arm went 53 degrees behind the trunk at the hip; as
                // much back as 0.6 to 0.8 out, still 55 as the gun came out, crouched or jogging.)
                const glm::vec3 backOut = lean * glm::normalize(glm::vec3(-0.9f, 0.0f, -0.44f));
                const glm::vec3 out     = lean * glm::normalize(glm::vec3(-0.98f, 0.0f, -0.2f));
                auto            poleAt  = [&](float x) {
                    x                    = Saturate(x);
                    const float     q    = 1.0f - x;
                    const glm::vec3 line = SafeNormalize(q * q * from + 2.0f * x * q * ctrl + x * x * to - sh, -kUp);
                    auto            across = [&](const glm::vec3& e) { return SafeNormalize(e - line * glm::dot(e, line), own); };
                    glm::vec3       way;
                    if (x < 0.5f) way = glm::mix(own, across(backOut), SmoothStep01((x - 0.2f) / 0.3f));
                    else if (x < 0.75f) way = glm::mix(backOut, out, SmoothStep01((x - 0.5f) / 0.25f));
                    else way = glm::mix(out, SafeNormalize(backElbow, out), SmoothStep01((x - 0.75f) / 0.25f));
                    return across(way);
                };
                glm::vec3 pole = poleAt(s);
                // How fast that way turns per unit of weight about here, for the governor: the weight
                // goes on no faster than the elbow swings round. (Drawn from the arm hanging, its elbow
                // back, the way turned 80 degrees in 4 ticks; the elbow, held to its swing below,
                // stayed back, the upper arm 52 degrees behind the trunk.)
                {
                    auto turn = [](const glm::vec3& a, const glm::vec3& b) { return std::acos(std::clamp(glm::dot(a, b), -1.0f, 1.0f)); };
                    drawTurnAhead_ = std::max({drawTurnAhead_, turn(poleAt(w - 0.04f), pole) / 0.04f, turn(pole, poleAt(w + 0.04f)) / 0.04f});
                }
                // The elbow's way out turned on from last tick's no faster than an arm swings round,
                // some 460 degrees a second. (Mixed by the weight's ease, it swung 13 degrees in the
                // tick the weight jumped near the end of the reach, the upper arm rolling with it.)
                if (holsterPoleWas_) {
                    const float ang = std::acos(std::clamp(glm::dot(holsterPole_, pole), -1.0f, 1.0f)), most = kSwivel * dt;
                    const glm::vec3 axis = glm::cross(holsterPole_, pole);
                    if (ang > most && glm::length(axis) > 1e-6f) pole = glm::angleAxis(most, glm::normalize(axis)) * holsterPole_;
                }
                holsterPole_ = pole, holsterPoleWas_ = true;
                debug_.drawPole = glm::conjugate(lean) * pole;
                rideKeep_[kRight][0].shortNear = rideKeep_[kRight][1].shortNear = true;
                reach(kRight, at, SmoothStep01(w / 0.2f), &rot, &pole, true, w);
                rideKeep_[kRight][0].shortNear = rideKeep_[kRight][1].shortNear = false;
            };
            const glm::vec3 palmBefore = (globals_[hd] * gripInHand_[kRight]).pos;
            drawRateAhead_ = drawTurnAhead_ = 0.0f;
            if (leave > 0.0f) go(drawLeaveKind_, leave);
            if (take > 0.0f) go(drawHandKind_, take);
            const glm::vec3 offset = (globals_[hd] * gripInHand_[kRight]).pos - palmBefore;
            // (Measured on the reaches' own share: the pose's swing under them is no part of it.)
            if (moved > 0.004f) drawRate_ = std::clamp(glm::distance(offset, drawOffsetPrev_) / moved, 0.2f, 6.0f);
            drawOffsetPrev_ = offset;
            drawAway_       = glm::length(offset);
            // The rifle in the hand kept off the head on its way over the shoulder. The hand brings
            // it level across the head, muzzle to the left, from in front of the face to behind it
            // (and back, drawn): followed as it was, the weapon went through the head for some 3
            // ticks. Pushed out of the head (its line from base to crown, by its half width and the
            // weapon's) away from a point down in the neck: straight across the head that is up
            // over the crown, by its edge hardly at all, and the way out never turns over as the
            // weapon goes from in front of the face to behind it (pushed out sideways, it did).
            // Only on the way over the shoulder: a rifle brought up to the eye lies along the cheek
            // (pushed off it as the reach faded out after a draw, the aim over a wall missed the board).
            // Nor at the back, where the weapon lies as its strap hangs it, the butt up by the head:
            // pushed off the head there, the hand was taken up to 0.3 m off the grip, the arm folded
            // shut and the upper arm turned 99 degrees in a tick.
            const float toBack       = (drawHandKind_ == WeaponKind::Rifle ? take : 0.0f) + (drawLeaveKind_ == WeaponKind::Rifle ? leave : 0.0f);
            const float overShoulder = SmoothStep01((take + leave) / 0.2f) * (1.0f - SmoothStep01((toBack - 0.55f) / 0.3f)) * (1.0f - std::max(aimAlpha_, hipAlpha_));
            if (equipped_ == WeaponKind::Rifle && WeaponProp(equipped_) >= 0 && overShoulder > 0.0f) {
                const Prop&     prop = host_->Props()[WeaponProp(equipped_)];
                const PropDef&  def  = prop.def;
                const Xform&    hand = globals_[hd];
                const glm::quat wr   = glm::normalize(hand.rot * GunInHand());
                const glm::vec3 palm = (hand * gripInHand_[kRight]).pos;
                // Where the weapon will be: still easing into the hand off the back (UpdateAttachments).
                Xform gun{palm - wr * def.grip, wr};
                if (prop.attachT > 1e-6f) gun = gun * XformLerp(prop.attachRel, Xform{}, SmoothStep01((prop.attachT + dt) / kRifleIntoHand));
                const glm::vec3 a = gun.Apply(def.weapon.butt), b = gun.Apply(def.weapon.muzzle);
                const Xform&    head = globals_[m.head];
                const glm::vec3 h0 = head.pos, h1 = head.pos + (head.rot * glm::conjugate((*sk_)[m.head].bindGlobal.rot)) * glm::vec3(0.0f, 0.09f, 0.02f);
                constexpr float kClear = 0.12f;
                auto            gapTo = [&](const glm::vec3& x) {
                    const glm::vec3 hh = h1 - h0;
                    return glm::distance(x, h0 + hh * std::clamp(glm::dot(x - h0, hh) / std::max(glm::dot(hh, hh), 1e-6f), 0.0f, 1.0f));
                };
                float     gap = 1e9f;
                glm::vec3 onRifle(0.0f);
                for (int i = 0; i <= 16; ++i) {
                    const glm::vec3 x = glm::mix(a, b, static_cast<float>(i) / 16.0f);
                    if (const float g = gapTo(x); g < gap) gap = g, onRifle = x;
                }
                // Eased in from further off, and the push itself no faster than kPushSpeed: the
                // weapon kept just clear (pushed out by as much as it went in) went up over the
                // crown 0.1 m in a tick as a jog brought the head under it, and dropped back as fast
                // once past. Wanted clear by the gap it would have plus a part of what it lacks of
                // kBand, all of kClear at the head; the gap taken as it will be three ticks on while
                // it closes, so the push starts before the head is near.
                constexpr float kBand = 0.30f, kEase = kClear / (kBand * kBand), kPushSpeed = 3.0f;
                const float closing = headGapPrev_ >= 0.0f ? std::min(0.0f, gap - headGapPrev_) : 0.0f;
                const float ahead   = std::clamp(gap + 3.0f * closing, 0.0f, kBand);
                headGapPrev_        = gap;
                glm::vec3 wanted(0.0f);
                if (ahead < kBand) {
                    const float     want = gap + kEase * (kBand - ahead) * (kBand - ahead);
                    const glm::vec3 from = h0 - SafeNormalize(h1 - h0, kUp) * 0.25f;
                    const glm::vec3 ray  = onRifle - from;
                    // (The whole weapon off the head, not only the point of it that was nearest: pushed
                    // till that point was clear, another came as near, and a turn of the head into
                    // it left 0.09 m of the 0.12 wanted.)
                    auto            clearBy = [&](float k) {
                        float g = 1e9f;
                        for (int i = 0; i <= 16; ++i) g = std::min(g, gapTo(glm::mix(a, b, static_cast<float>(i) / 16.0f) + ray * (k - 1.0f)));
                        return g;
                    };
                    float in = 1.0f, out = 1.0f;
                    while (out < 8.0f && clearBy(out) < want) out *= 1.5f;
                    for (int i = 0; i < 20; ++i) {
                        const float mid = 0.5f * (in + out);
                        (clearBy(mid) < want ? in : out) = mid;
                    }
                    wanted = ray * (out - 1.0f);
                }
                // (The push as the hand is given it, the share over the shoulder in it, is what turns
                // on no faster than kPushSpeed: put on after the limit, the share fading out at the end
                // of a draw took up to 0.09 m of push off in a tick.)
                wanted *= overShoulder;
                const glm::vec3 was  = head.rot * headPush_;
                const glm::vec3 to   = wanted - was;
                // (Let go of at half the speed while the weapon is still coming at the head: the push
                // given back then as fast as it came went the same way as the hand, 0.128 m in a tick
                // together. Once it is going away, at the full speed: held longer, it was still there
                // as the reach faded out at the end, and the upper arm turned 13.7 degrees in a tick.)
                const bool      slow = glm::length(wanted) < glm::length(was) && closing < 0.0f;
                const float     most = (slow ? 0.5f : 1.0f) * kPushSpeed * dt, len = glm::length(to);
                const glm::vec3 push = was + (len > most ? to * (most / len) : to);
                headPush_            = glm::conjugate(head.rot) * push;
                debug_.overShoulder = overShoulder, debug_.headPush = glm::length(push), debug_.headWant = glm::length(wanted), debug_.headGap = gap;
                if (glm::length(push) > 1e-4f) {
                    const glm::quat keep = hand.rot;
                    reach(kRight, palm + push, 1.0f, &keep);
                }
            } else {
                headGapPrev_ = -1.0f;
                headPush_    = glm::vec3(0.0f);
            }
            // The upper arm rolls about itself no faster than people roll it (12 to 15 degrees a
            // tick in a run's turn or a mantle): what it would roll past that is left in the elbow,
            // the forearm where the reach put it, so the hand does not move. (Jogging, the pose's
            // swing and the reach coming in rolled it 13.2 degrees in a tick as the rifle came off
            // the back.)
            {
                constexpr float kRoll = 11.5f;  // rad/s, 11 degrees a tick
                const int       ua = m.upperArm[kRight], fa = m.lowerArm[kRight];
                const auto      local = [&]() { return glm::conjugate(globals_[(*sk_)[ua].parent].rot) * globals_[ua].rot; };
                if (drawRollWas_) {
                    const glm::vec3 along = glm::conjugate((*sk_)[ua].bindGlobal.rot) * SafeNormalize((*sk_)[fa].bindGlobal.pos - (*sk_)[ua].bindGlobal.pos, glm::vec3(1.0f, 0.0f, 0.0f));
                    glm::quat       d     = glm::normalize(glm::conjugate(drawRoll_) * local());
                    if (d.w < 0.0f) d = -d;
                    const float roll = 2.0f * std::atan2(glm::dot(glm::vec3(d.x, d.y, d.z), along), d.w), most = kRoll * dt;
                    if (std::abs(roll) > most) {
                        const glm::vec3 axis = globals_[ua].rot * along;
                        const float     back = roll - std::copysign(most, roll);
                        RotateGlobal(*sk_, pose_, globals_, ua, glm::angleAxis(-back, axis));
                        RotateGlobal(*sk_, pose_, globals_, fa, glm::angleAxis(back, axis));
                    }
                }
                drawRoll_ = local(), drawRollWas_ = true;
            }
        }
    }

    // --- Empty hands kept out of walls ------------------------------------------------------------
    // A hand the pose swings or holds out into a wall stops on its face (the arms of a run brought
    // up short by a wall went 20 cm into it). From the shoulder out to the fingertips; a hand that
    // holds something, reaches for something or goes for a weapon has its own way.
    if ((state_ == BodyState::Locomotion || state_ == BodyState::Land) && WeaponProp(equipped_) < 0 && drawHandW_ <= 0.005f && drawLeaveW_ <= 0.005f && drawTakeUse_ <= 0.005f && drawLeaveUse_ <= 0.005f && reachWeight_ < 0.01f && carryAlpha_ < 0.01f) {
        auto& phys = host_->Physics();
        for (int s = 0; s < 2; ++s) {
            if (itemAlpha_[s] > 0.01f) {
                handWall_[s] = glm::vec3(0.0f);
                continue;
            }
            const glm::vec3 palm = (globals_[m.hand[s]] * gripInHand_[s]).pos;
            const glm::vec3 sh   = W.Apply(globals_[m.upperArm[s]].pos);
            const glm::vec3 tips = W.Apply(palm + (palm - globals_[m.hand[s]].pos) * 0.8f);
            const float     len  = glm::length(tips - sh);
            RayHit          hit;
            glm::vec3       back(0.0f);
            if (len >= 1e-3f && phys.SweepSphere(sh, tips, 0.04f, hit, Layer::Static, mover_.BodyId()) && std::abs(hit.normal.y) <= 0.5f)
                back = yawInv * ((tips - sh) / len * ((1.0f - hit.fraction) * len + 0.01f));
            // Eased, in within a couple of ticks and out a little slower: taken back whole in the
            // tick the swing first met the wall, and let go whole in the tick it left, the arm of a
            // sprint's start beside a wall went at 6700 rad/s^2.
            handWall_[s] += (back - handWall_[s]) * Damp(glm::length(back) > glm::length(handWall_[s]) ? 40.0f : 15.0f, dt);
            if (glm::length(handWall_[s]) > 1e-3f) reach(static_cast<Side>(s), palm - handWall_[s], 1.0f);
        }
    } else {
        handWall_[0] = handWall_[1] = glm::vec3(0.0f);
    }

    // --- Reaching for something to pick up -----------------------------------------------------
    // Where a crate is carried: against the stomach, held up by the forearms, the upper arms hanging
    // (the hands, on its sides half way up, are as high as the elbows); its near side a little off
    // the front of the body, which is some 0.11 m before the chest bone. (0.21 m off it, and the hands
    // near its top, it was carried before the face on straight arms.)
    // (Measured on the pose before a reach bends it, and held to that for the tick: measured again
    // after the bend for the carry, the crate dropped 6 cm in the tick the lift ended.)
    const glm::vec3 carryAt = [&] {
        const glm::vec3 chest    = globals_[m.chest].pos;
        const float     shoulder = 0.5f * (globals_[m.upperArm[0]].pos.y + globals_[m.upperArm[1]].pos.y);
        const float     upper    = glm::length((*sk_)[m.lowerArm[0]].bindGlobal.pos - (*sk_)[m.upperArm[0]].bindGlobal.pos);
        return glm::vec3(chest.x * 0.5f, shoulder - upper * 0.95f, chest.z + 0.11f + 0.03f + twoHandHalf_.z);
    }();
    const bool both    = reachWeight_ > 0.01f && reachProp_ >= 0 && host_->Props()[reachProp_].def.carry == CarryKind::TwoHand;
    const bool lifting = both && reachGrabbed_ && twoHand_ == reachProp_;
    if (reachWeight_ > 0.01f) {
        glm::vec3 target = yawInv * (reachPoint_ - W.pos);
        // Taken: up with the hands, from where it lay (turned as it lay) to where it is carried,
        // over the rest of the reach; and the body comes up with it, as far up as the thing is:
        // the bend that took the hands to it goes as the thing comes in. (Unbent by the reach's
        // weight alone, the back was still bent most of the way when the top crate of a pile came
        // to the chest, and the crate went up through the face over it.)
        const float up    = lifting ? SmoothStep01(Saturate((reachT_ - 0.5f) / 0.5f)) : 0.0f;
        const float bodyW = reachWeight_ * (1.0f - up);
        if (lifting) {
            twoHandHold_     = glm::mix(twoHandPickHold_, twoHandCarryHold_, up);
            twoHandChar_.pos = glm::mix(twoHandPick_.pos, carryAt, up);
            twoHandChar_.rot = glm::normalize(glm::slerp(twoHandPick_.rot, twoHandCarry_.rot, up));
            target           = twoHandChar_.Apply(twoHandHold_);
        }
        // Lean towards the object by as much as the arm falls short: hinge at the hips (the feet
        // are re-planted by the foot IK) and round the back, the way a person leans over a table.
        glm::vec3 flat = Flatten(target);
        float     need = 0.0f;
        // The weight goes over the front foot first: the hips slide towards the object.
        // (Or, bent over a thing at the toes, they go back, as a squat sits back.)
        if (std::abs(reachShift_) > 1e-3f && glm::length(flat) > 0.05f) {
            // ... and sink a little, more for things on the floor.
            // (The sink no lower than a squat's hips: with the crouch the reach starts from, it took
            // them to 0.31 m.)
            const float drop = std::min(std::abs(reachShift_) * (0.3f + 0.5f * reachLow_), std::max(globals_[m.hips].pos.y - kReachHipsLeast, 0.0f));
            pose_.local[sk_->Root()].pos += glm::normalize(flat) * reachShift_ - kUp * drop;
            ComputeGlobals(*sk_, pose_, globals_);
        }
        // What the pose it reaches from leaves to bend: a trunk no further over than a person's
        // goes to pick something up (some sixty degrees off upright, however much of that the pose
        // has already), and hips no lower than a squat's.
        {
            const glm::vec3 trunk = globals_[m.chest].pos - globals_[m.hips].pos;
            const float     over  = std::acos(std::clamp(trunk.y / std::max(glm::length(trunk), 1e-4f), -1.0f, 1.0f));
            // (Further over for a thing on the floor, some 70 degrees: with the hips no lower than a
            // squat's, a brick was 0.13 m beyond the hand at 62.)
            reachLeanCap_ = std::clamp(kReachTrunkMost + 0.14f * reachLow_ - over, 0.0f, kReachLeanMost);
            reachSinkCap_ = std::clamp(globals_[m.hips].pos.y - kReachHipsLeast, 0.0f, 0.42f);
        }
        // Lower still for what a bent back does not get to: the knees bend (the feet stay where
        // they are, the foot IK folds the legs under the hips).
        reachSinkNeed_ = std::min(reachSinkNeed_, reachSinkCap_);
        reachSink_ += (reachSinkNeed_ * bodyW - reachSink_) * Damp(10.0f, dt);
        if (reachSink_ > 1e-3f) {
            pose_.local[sk_->Root()].pos -= kUp * reachSink_;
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
            shiftNeed     = std::clamp(std::max((shortBy + reachShift_) * 0.6f, 0.0f) - reachShiftCut_, -kReachHipsBack * reachLow_, 0.28f);
        }
        // What the arm is short by, over the lever from hips to shoulder, is only a first guess at
        // the lean: bent far over (something on the floor) the shoulder goes down more than it goes
        // forward, and the guess leaves the hand a hand's width short. So the lean is felt for:
        // each step it grows by what the reach still lacks with the lean it already has (measured
        // below, after the trunk is bent), until the arm is long enough.
        reachNeed_ = std::clamp(std::max(reachNeed_, need * 0.6f), 0.0f, reachLeanCap_);
        reachShift_ += (shiftNeed * bodyW - reachShift_) * Damp(9.0f, dt);
        reachLean_ += (reachNeed_ * bodyW - reachLean_) * Damp(14.0f, dt);
        if (reachLean_ > 1e-3f && glm::length(flat) > 0.05f) {
            glm::vec3 axis = glm::normalize(glm::cross(kUp, glm::normalize(flat)));
            RotateGlobal(*sk_, pose_, globals_, m.hips, glm::angleAxis(reachLean_ * 0.55f, axis));
            for (int b : m.spineChain) RotateGlobal(*sk_, pose_, globals_, b, glm::angleAxis(reachLean_ * 0.45f / static_cast<float>(m.spineChain.size()), axis));
            // Keep the eyes on the object, not on the floor.
            RotateGlobal(*sk_, pose_, globals_, m.head, glm::angleAxis(-reachLean_ * 0.5f, axis));
        }
        // The head and the chest kept out of what is about: the pile the thing is in, the crate itself,
        // a table's top. Swept from over the hips to each; by as much as either goes into something,
        // the hips come back and the back up, and the knees take the rest. (Bent on regardless, the
        // head went into the crate above the one reached for, and down onto a crate on the floor.)
        float into = 0.0f;
        if (glm::length(flat) > 0.05f) {
            const glm::vec3 headUp = (globals_[m.head].rot * glm::conjugate((*sk_)[m.head].bindGlobal.rot)) * kUp;
            const glm::vec3 base   = W.Apply(globals_[m.hips].pos + kUp * 0.15f - glm::normalize(flat) * 0.10f);
            const glm::vec3 parts[2] = {globals_[m.head].pos + headUp * 0.09f, globals_[m.chest].pos};
            const float     radii[2] = {0.10f, 0.12f};
            for (int k = 0; k < 2; ++k) {
                const glm::vec3 to  = W.Apply(parts[k]);
                const float     len = glm::distance(base, to);
                RayHit          hit;
                if (len > 1e-3f && host_->Physics().SweepSphere(base, to, radii[k], hit, Layer::Static | Layer::Prop, mover_.BodyId())) into = std::max(into, (1.0f - hit.fraction) * len);
            }
            // The hips the same, out over what is in front of them (a pile's lower crates, a table's
            // edge): there it is the weight going over that stops short, not the back. (The top crate of
            // a pile was reached for with the hips pushed into the crate under it.) Not once the thing
            // is taken: it comes up past them.
            if (!reachGrabbed_) {
                const glm::vec3 dir  = glm::normalize(flat);
                const glm::vec3 from = W.Apply(globals_[m.hips].pos - dir * 0.15f), to = W.Apply(globals_[m.hips].pos + dir * 0.02f);
                RayHit          hit;
                if (host_->Physics().SweepSphere(from, to, 0.13f, hit, Layer::Static | Layer::Prop, mover_.BodyId()))
                    reachShiftCut_ = std::min(reachShiftCut_ + (1.0f - hit.fraction) * glm::distance(from, to) * std::min(1.0f, 8.0f * dt), 0.28f + kReachHipsBack);
            }
        }
        if (glm::length(flat) > 0.05f) {
            // As bent as it now is: how much further (or less far) the shoulder has to go.
            const int   sh     = m.upperArm[reachHand_];
            const float armLen = glm::length((*sk_)[m.lowerArm[reachHand_]].bindGlobal.pos - (*sk_)[sh].bindGlobal.pos) +
                                 glm::length((*sk_)[m.hand[reachHand_]].bindGlobal.pos - (*sk_)[m.lowerArm[reachHand_]].bindGlobal.pos);
            const float rest   = glm::length(target - globals_[sh].pos) - armLen * 0.90f;
            const float lever  = std::max(glm::distance(globals_[sh].pos, globals_[m.hips].pos), 0.25f);
            const float step = std::min(1.0f, 8.0f * dt);
            // How far in front of the shoulder the thing is, along the ground. Out past it (a thing
            // at the toes: bent over, the shoulder goes beyond it), more of the back takes the
            // shoulder further away, not nearer: the knees take what is left, and the hips come
            // back and the back up by as much as the shoulder is past it. (Leaning on, the shoulder
            // went 0.48 m past a ball on the floor and the hand stopped 0.27 m short, behind it.)
            const float ahead = glm::dot(Flatten(target - globals_[sh].pos), glm::normalize(flat));
            const float over  = std::max(-(ahead + 0.03f), into > 0.01f ? into : 0.0f);  // m past it, or into something
            const bool  past  = over > 0.0f;
            // The back first; bent as far as a person bends it to pick something up (the head does
            // not go down to the knees), the rest is the knees'. And back the same way: up off the
            // knees before the back straightens.
            if (rest > 0.0f && (reachNeed_ >= reachLeanCap_ - 1e-3f || past)) reachSinkNeed_ = std::clamp(reachSinkNeed_ + rest * step, 0.0f, reachSinkCap_);
            else if (rest < 0.0f && reachSinkNeed_ > 0.0f) reachSinkNeed_ = std::max(reachSinkNeed_ + rest * step, 0.0f);
            else reachNeed_ = std::clamp(reachNeed_ + std::clamp(rest / lever, -0.5f, 0.5f) * step, 0.0f, reachLeanCap_);
            if (past) {
                reachShiftCut_ = std::min(reachShiftCut_ + over * step, 0.28f + kReachHipsBack);
                reachNeed_     = std::clamp(reachNeed_ - std::min(over / lever, 0.5f) * step, 0.0f, reachLeanCap_);
            }
        }
        // The last few centimetres are the shoulder's: the collarbone drops it and brings it forward,
        // as a long reach does, by as much as the arm is still short of the thing (7 cm at the most).
        auto shoulderTo = [&](Side s, const glm::vec3& at) {
            const int cl = m.clavicle[s], ua = m.upperArm[s];
            if (cl < 0 || (*sk_)[ua].parent != cl) return;
            const float     arm   = glm::length((*sk_)[m.lowerArm[s]].bindGlobal.pos - (*sk_)[ua].bindGlobal.pos) + glm::length((*sk_)[m.hand[s]].bindGlobal.pos - (*sk_)[m.lowerArm[s]].bindGlobal.pos);
            const glm::vec3 c     = globals_[cl].pos, from = globals_[ua].pos - c, to = at - c;
            const float     short_ = glm::length(at - globals_[ua].pos) - (arm * 0.97f + 0.06f);
            glm::vec3       axis   = glm::cross(from, to);
            if (short_ <= 0.0f || glm::length(axis) < 1e-6f || glm::length(from) < 1e-3f) return;
            const float most  = std::acos(std::clamp(glm::dot(glm::normalize(from), glm::normalize(to)), -1.0f, 1.0f));
            const float angle = std::min({std::min(short_, 0.07f) / glm::length(from), most, 0.5f}) * reachWeight_;
            RotateGlobal(*sk_, pose_, globals_, cl, glm::angleAxis(angle, glm::normalize(axis)));
        };
        // And whatever the body has still to do, the thing coming up never goes into the head or the
        // chest: it is held out from each, along the ground away from the body, by as much as it would
        // go in. (Pushed off the shortest way, it went down onto the crate under it when the head was
        // over it.)
        if (lifting) {
            const glm::vec3 half     = host_->Props()[reachProp_].def.shape.half;
            const glm::vec3 headUp   = (globals_[m.head].rot * glm::conjugate((*sk_)[m.head].bindGlobal.rot)) * kUp;
            const glm::vec3 parts[2] = {globals_[m.head].pos + headUp * 0.09f, globals_[m.chest].pos};
            const float     radii[2] = {0.11f, 0.15f};
            // How far the part's ball goes into the box (< 0: clear of it).
            const auto into_ = [&](const glm::vec3& at, float r) {
                const glm::vec3 local   = glm::conjugate(twoHandChar_.rot) * (at - twoHandChar_.pos);
                const glm::vec3 nearest = glm::clamp(local, -half, half);
                const glm::vec3 pen     = half - glm::abs(local);
                return local == nearest ? std::min({pen.x, pen.y, pen.z}) + r : r - glm::length(local - nearest);
            };
            for (int k = 0; k < 2; ++k) {
                if (into_(parts[k], radii[k]) <= 0.0f) continue;
                const glm::vec3 away = SafeNormalize(Flatten(twoHandChar_.pos - parts[k]), kFwd);
                const glm::vec3 from = twoHandChar_.pos;
                // Out a centimetre at a time until clear, then to the millimetre (by whole centimetres,
                // it moved in steps the hands shook with).
                float s = 0.01f;
                for (; s < 0.6f; s += 0.01f) {
                    twoHandChar_.pos = from + away * s;
                    if (into_(parts[k], radii[k]) <= 0.0f) break;
                }
                float lo = s - 0.01f, hi = s;
                for (int i = 0; i < 6; ++i) {
                    const float mid  = 0.5f * (lo + hi);
                    twoHandChar_.pos = from + away * mid;
                    (into_(parts[k], radii[k]) <= 0.0f ? hi : lo) = mid;
                }
                twoHandChar_.pos = from + away * hi;
            }
            target = twoHandChar_.Apply(twoHandHold_);
        }
        if (both) {
            // Hands go to the sides of the crate as seen from the character: the ends of its own
            // axis that lies most across the body, however it lies (on a pile it is turned every way).
            const Prop&     p     = host_->Props()[reachProp_];
            const glm::quat lies  = lifting ? twoHandChar_.rot : yawInv * host_->Physics().GetPose(p.body).rot;
            float           half  = 0.0f;
            const glm::vec3 side  = BoxSide(lies, p.def.shape.half, lifting ? twoHandAcross_ : AcrossAxis(lies), half);
            half += 0.01f;
            shoulderTo(kLeft, target + side * half);
            shoulderTo(kRight, target - side * half);
            reach(kLeft, target + side * half, reachWeight_);
            reach(kRight, target - side * half, reachWeight_);
        } else {
            shoulderTo(reachHand_, target);
            reach(reachHand_, target, reachWeight_);
        }
    }

    // --- A sip: the hand with the drink comes up to the mouth and goes back --------------------
    if (sipT_ >= 0.0f) {
        float w = std::sin(kPi * Saturate(sipT_));
        w       = w * w * (3.0f - 2.0f * w);
        // Before the mouth: the head bone is at the skull's base, the mouth a hand's width up and forward.
        reach(sipHand_, globals_[m.head].pos + glm::vec3(0.0f, 0.03f, 0.15f), w);
    }

    // --- Two-hand carry: the crate rides in front of the chest, hands on its sides -----------
    if (twoHand_ >= 0) {
        const PropDef& def = host_->Props()[twoHand_].def;
        // (Still being lifted, it is where the reach has it.)
        if (!lifting) {
            twoHandChar_.pos = glm::mix(twoHandChar_.pos, carryAt, carryAlpha_ >= 1.0f ? 1.0f : 0.35f);
            twoHandChar_.rot = twoHandCarry_.rot;
            twoHandHold_     = twoHandCarryHold_;
        }
        float           w    = SmoothStep01(carryAlpha_) * (1.0f - reachWeight_);
        float           half = 0.0f;
        const glm::vec3 side = BoxSide(twoHandChar_.rot, def.shape.half, twoHandAcross_, half);
        const glm::vec3 at   = twoHandChar_.Apply(twoHandHold_);
        half += 0.012f;
        reach(kLeft, at + side * half, w);
        reach(kRight, at - side * half, w);
        twoHandWorld_ = W * twoHandChar_;
    }

    // --- Support hand on the weapon --------------------------------------------------------------
    supportW_ = debug_.supportW = debug_.supportGap = 0.0f;
    int weaponProp = WeaponProp(equipped_);
    if (weaponProp >= 0 && item_[kLeft] < 0 && weaponAlpha_ > 0.01f && reachWeight_ < 0.5f - 1e-4f) {
        int   k = static_cast<int>(equipped_);
        float w = equipped_ == WeaponKind::Rifle ? SmoothStep01(weaponAlpha_) : SmoothStep01(weaponAlpha_) * SmoothStep01(aimAlpha_) * (1.0f - CarriedLow());
        // Not while a reach has that hand, and back on it as the reach lets go (cut off where the reach
        // fell through half, the hand went half way to the weapon in a tick: a pistol picked up off a table).
        {
            const float free = Saturate(1.0f - 2.0f * reachWeight_);
            w *= free * free;
        }
        // (A rifle off the back is still swinging down at 0.6 of the draw: the other hand takes it
        // once it has nearly arrived, and lets go of it at once when it is put away.)
        const float joins = drawKind_ == WeaponKind::Rifle ? 0.84f : 0.6f, leaves = drawKind_ == WeaponKind::Rifle ? 0.16f : 0.3f;
        if (drawT_ >= 0.0f) w *= drawOut_ ? SmoothStep01(Saturate((drawT_ - joins) / (1.0f - joins))) : 1.0f - Saturate(drawT_ / leaves);
        // ... and not before the weapon has come to it: by how far the weapon hand still has to bring
        // it to where the hold has it, after the draw too if it is still on its way. (By the draw's
        // time alone, it took a rifle off the back 0.53 m away, 0.84 m crouched: the little of the
        // reach it had flung the arm round to it, the forearm turning 30 degrees in a tick.)
        if (!(drawT_ >= 0.0f && !drawOut_)) w *= SmoothStep01((0.3f - drawAway_) / 0.22f);
        Xform     hand = globals_[m.hand[kRight]];
        glm::quat rot  = hand.rot * GunInHand();
        Xform     weapon{(hand * gripInHand_[kRight]).pos, rot};
        if (reloadTime_ >= 0.0f) {
            // The reload clip moves the hand itself, but about the clip's weapon, and the aim and the
            // hold have this one elsewhere (12 to 28 cm): where the hand works on the weapon it
            // does so about the one in hand, as the clip has it about its own. (Without this the new
            // magazine flew the last 28 cm into a pistol's well at 3.6 m/s.)
            w                  = 0.0f;
            const float follow = ReloadHandFollow();
            const Clip* clip   = ReloadClip();
            if (follow > 0.005f && clip) {
                clip->Sample(reloadSampleT_, reloadPose_, *sk_);
                ComputeGlobals(*sk_, reloadPose_, reloadGlobals_);
                const Xform cr = reloadGlobals_[m.hand[kRight]];
                const Xform clipWeapon{(cr * gripInHand_[kRight]).pos, glm::normalize(cr.rot * GunInHand())};
                const Xform handL = weapon * (clipWeapon.Inverse() * reloadGlobals_[m.hand[kLeft]]);
                reach(kLeft, (handL * gripInHand_[kLeft]).pos, follow, &handL.rot);
            }
        }
        const glm::vec3 target = weapon.Apply(supportNow_);
        // Turned on the weapon as in the hold, not rolled with the forearm.
        const glm::quat onIt = glm::normalize(weapon.rot * supportRotNow_);
        debug_.supportGap = glm::distance(target, (globals_[m.hand[kLeft]] * gripInHand_[kLeft]).pos);
        supportW_ = debug_.supportW = w;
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
    const glm::quat yawInv = glm::conjugate(YawQuat(yaw_));
    auto&           phys   = host_->Physics();
    const bool      onFeet = (state_ == BodyState::Locomotion || state_ == BodyState::Land || state_ == BodyState::JumpStart) && mover_.Grounded();
    footIKWeight_          = Approach(footIKWeight_, (onFeet && tuning.footIK) ? 1.0f : 0.0f, 7.0f, dt);
    const float speed      = glm::length(Flatten(mover_.Velocity()));
    const bool  standing   = speed < 0.2f && glm::length(Flatten(simVel_)) < 0.25f && state_ == BodyState::Locomotion;

    // A step, taken by the capsule in one tick: the body as drawn stays where it was and comes up
    // (or down) to the capsule over a moment. Only what is more than a slope gives in a tick (a
    // ramp is followed as it is: held back on it, the body would sink into the ramp).
    {
        const float feetNow = mover_.Feet().y;
        // (Walking, whether or not the capsule counts itself on the ground in the very tick it goes
        // up a step: it is in that tick that it often does not.)
        const bool walking = state_ == BodyState::Locomotion && !carWorldOn_;
        if (walking && lastOnFeet_) {
            // What the ground's own slope under the capsule accounts for is not a step: on a ramp
            // the capsule rises by the ramp, and so does the body. All the rest is: a tile's edge
            // ridden up over a few ticks as much as a kerb taken in one.
            const glm::vec3 gn    = mover_.GroundNormal();
            const float     ramp  = gn.y > 0.5f ? -glm::dot(Flatten(mover_.Velocity()), Flatten(gn)) / gn.y * dt : 0.0f;
            const float     moved = feetNow - lastFeetY_;
            const float     step  = std::abs(moved - ramp) > 0.0015f ? moved - ramp : 0.0f;
            visualOffsetY_    = std::clamp(visualOffsetY_ - step, -0.4f, 0.4f);
        }
        if (!walking) visualOffsetY_ *= std::exp(-dt * 20.0f), visualOffsetVel_ = 0.0f;
        SpringDamper(visualOffsetY_, visualOffsetVel_, 0.0f, 0.18f, dt);
        lastFeetY_  = feetNow;
        lastOnFeet_ = walking;
    }
    const Xform W = World();  // (with the body where it is drawn)

    glm::vec3 animAnkle[2], animToe[2], target[2];
    glm::quat animRot[2], targetRot[2];
    float     offset[2] = {0.0f, 0.0f};

    // The ground is asked for under the whole sole, not under the ankle alone: with one ray there,
    // a foot put down across the edge of a step had its toes inside the riser (or its heel in the
    // step behind), and a foot swinging forwards went through a step before the ankle had come to
    // it. How much higher than the plane under the ankle (its height `groundY` and its `normal`)
    // the ground is `along` metres ahead of the ankle, the foot pointing along `heading`.
    const float feetLevel = mover_.Feet().y;
    const auto  rise      = [&](const glm::vec3& ankleWorld, const glm::vec3& heading, float along, float groundY, const glm::vec3& normal) {
        const glm::vec3 p = ankleWorld + heading * along;
        RayHit          hit;
        if (!phys.Raycast({p.x, feetLevel + 0.55f, p.z}, {p.x, feetLevel - 0.75f, p.z}, hit, Layer::Static) || hit.normal.y <= 0.5f) return 0.0f;
        // (On a slope the ground ahead is higher by the slope itself: that is the sole's tilt, not a step.)
        const float plane = groundY - glm::dot(Flatten(normal), heading) / std::max(normal.y, 0.5f) * along;
        const float up    = hit.point.y - plane;
        return up > 0.015f && up < 0.5f ? up : 0.0f;
    };
    constexpr float kHeel = -0.07f, kTip = 0.07f;  // m behind the ankle the heel ends; m past the toe bone the toes do
    glm::vec3       heading[2];
    float           toeAlong[2];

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
        // ... and under the rest of the sole: the heel, the ball, the tip of the toes. Any of them
        // over a step higher than the ankle's ground: the foot is on that step (the sole lies on
        // the highest thing under it). A foot in the air also looks a stride's start ahead: it rises
        // over a step before it reaches it, as a foot is lifted, not as one that kicks it.
        {
            const glm::vec3 fwdLocal = glm::conjugate((*sk_)[m.foot[s]].bindGlobal.rot) * kFwd;
            heading[s]  = SafeNormalize(Flatten(glm::angleAxis(f.yawOffset, kUp) * (W.rot * (animRot[s] * fwdLocal))), Forward());
            toeAlong[s] = m.toe[s] >= 0 ? glm::length(Flatten(animToe[s] - animAnkle[s])) : 0.12f;
            float lift  = 0.0f;
            for (float along : {kHeel, toeAlong[s], toeAlong[s] + kTip}) lift = std::max(lift, rise(world, heading[s], along, groundY, normal));
            // (The way the foot itself goes, not the body: turning about, a foot swings round
            // sideways while the body hardly moves.)
            const glm::vec3 moved = Flatten(world - f.lastAnkle);
            f.lastAnkle           = world;
            f.speed               = dt > 1e-5f && glm::length(moved) < 0.5f ? glm::length(moved) / dt : 0.0f;
            if (onFeet && contact_[s] <= 0.5f && glm::length(moved) > 0.004f && glm::length(moved) < 0.5f) {
                const glm::vec3 going = glm::normalize(moved);
                // From whichever end of the foot leads (going backwards it is the heel), and from its middle.
                for (float from : {kHeel, 0.5f * toeAlong[s], toeAlong[s] + kTip}) {
                    for (float ahead : {0.08f, 0.16f, 0.24f}) lift = std::max(lift, rise(world + heading[s] * from, going, ahead, groundY, normal));
                }
            }
            groundY += lift;
        }
        // Ground samples jump at step edges; smooth them so the foot glides up instead of popping.
        if (footIKWeight_ <= 0.01f) {
            f.groundY   = groundY;
            f.groundVel = 0.0f;
            f.normal    = normal;
        } else {
            // (Eased in as well as out: followed at a rate that was full from the first tick, the
            // ground's jump at a step's edge was a jump in the foot's speed, and the thigh's.)
            SpringDamper(f.groundY, f.groundVel, groundY, 0.035f, dt);
            f.normal = glm::normalize(glm::mix(f.normal, normal, Damp(14.0f, dt)));
        }
        offset[s] = f.groundY - (feetY + visualOffsetY_);  // (from where the body is drawn)
    }

    // --- Pass 2: where each foot should be -----------------------------------------------------
    bool strayed = false;
    // Standing, the body is over its feet. Gone on past both of them by more than a short step, the
    // feet come up under it, the one further behind first, whatever left them there. (Each foot
    // judged alone, a body that ran on over planted feet as it stopped to pick something up stood
    // leaning over them for good, both 0.17 and 0.29 m behind.) Only forwards: out of a climb the feet
    // are ahead of a body that walks on over them, and are not drawn back. Not while a reach has the
    // body over on purpose: the feet hold while the hands are out.
    int        lagging = -1;
    const bool judged  = standing && reachWeight_ < 0.01f && foot_[0].locked && foot_[1].locked && !foot_[0].stepping && !foot_[1].stepping;
    if (judged) {
        glm::vec3 off[2];
        for (int s = 0; s < 2; ++s) off[s] = yawInv * Flatten(W.Apply(animAnkle[s] + kUp * offset[s]) - foot_[s].lockPos);
        if (0.5f * (off[0].z + off[1].z) > 0.10f) {
            lagging     = off[0].z >= off[1].z ? 0 : 1;
            rehomeFeet_ = true;  // (and the other after it)
        } else if (rehomeFeet_) {
            // Got up from a reach in a stride (the walk up to it ended mid-step), each foot a little
            // off its place one way and the other: the one further off steps in. A stride, not a
            // stance, is feet split by more again than the stance itself has them (the idle pose
            // has them 0.10 m apart). (Each foot judged alone, the one behind left 0.09 and 0.12 m
            // off its place, they stood 0.22-0.23 m apart for good.)
            const float stance = std::abs(animAnkle[0].z - animAnkle[1].z);
            if (std::abs(off[0].z - off[1].z) > std::max(stance, 0.08f)) lagging = std::abs(off[0].z) >= std::abs(off[1].z) ? 0 : 1;
        }
    }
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
            // (Where the foot is: a foot put down while it was going round the other leg is put
            // down out there and the push handed over to the lock, or it jumped back in by it.)
            f.lockPos  = animWorld + f.offset + Flatten(W.rot * legRound_[s]);
            legRound_[s] = legRoundVel_[s] = glm::vec3(0.0f);
            f.lockYaw  = animYaw + f.yawOffset;
            f.stepping = false;
            // Put down across the edge of a step with only the toes' tip over it (or only the
            // heel's end): nobody stands so. The foot comes down a few centimetres short of the
            // step (or past it), whole on the one it is on.
            {
                const glm::vec3 h = DirFromYaw(f.lockYaw);
                RayHit          hit;
                glm::vec3       at = f.lockPos;
                for (int i = 0; i < 6; ++i) {
                    float           groundY = feetLevel;
                    glm::vec3       normal  = kUp;
                    if (phys.Raycast({at.x, feetLevel + 0.55f, at.z}, {at.x, feetLevel - 0.75f, at.z}, hit, Layer::Static) && hit.normal.y > 0.5f) groundY = hit.point.y, normal = hit.normal;
                    const bool tip = rise(at, h, toeAlong[s] + kTip, groundY, normal) > 0.0f, ball = rise(at, h, toeAlong[s] - 0.02f, groundY, normal) > 0.0f;
                    const bool heel = rise(at, h, kHeel, groundY, normal) > 0.0f;
                    if (tip && !ball && !heel) at -= h * 0.03f;       // the toes' tip alone on the next step: short of it
                    else if (heel && !tip && !ball) at += h * 0.03f;  // the heel's end alone on the step behind: past it
                    else break;
                }
                f.lockPos = at;
            }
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
                const bool      away = std::abs(off.x) > 0.13f || std::abs(off.z) > (rehomeFeet_ ? 0.12f : 0.30f) || s == lagging;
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
            f.sinceLock = 0.0f;
        } else {
            // Let go, the foot goes back to where the animation has it: gently at first (it was
            // held still a moment ago; sent off at once at the full rate, the leg jerked at every
            // take-off and every lifted foot), then as fast as before.
            f.sinceLock += dt;
            float decay = std::exp(-dt * 12.0f * SmoothStep01(f.sinceLock / 0.10f));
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

    // (Kept while the body is still settling from the reach, not walking off: let go in the tick
    // the reach ended, the body not yet quite still, the feet were never brought back. Kept too
    // until the feet have been judged with the reach faded out and both planted, and nothing found:
    // cleared the tick the reach ended, or the tick one foot's step back ended, the other foot was
    // never judged, and a body that walked up mid-stride stood 0.22-0.23 m split for good. Nor judged
    // while it stands up out of a crouch: the feet it is judged by are still the crouch's, and a body
    // up off the ground face down stood 0.48 m split for good.)
    const bool walkingOff = speed > 0.5f || state_ != BodyState::Locomotion;
    if ((!standing && walkingOff) || (judged && crouchVel_ == 0.0f && lagging < 0 && !strayed && !foot_[0].stepping && !foot_[1].stepping)) rehomeFeet_ = false;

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
            // (And only a foot that is on the ground, or coming down to it: the hips do not follow a
            // foot that has left the step behind and is swinging through the air. They used to,
            // down a hand's width at every stride up a steep flight, with the leg in front folded
            // under them.)
            need      = std::max(need, (-d.y - maxDown) * say * foot_[s].ground);
        }
    }
    // ... and no lower than the other leg has room for. On a steep flight of stairs the foot behind
    // is a step or two down and the foot ahead a step or two up: hips brought down until the one
    // behind reached left the one ahead with a fifth of its length to fold into (thigh against
    // shin, and out again with a snap). A leg folds to a little over half its length and no
    // further; the foot behind is then short of its step, straightens and comes off it, which is
    // what a foot behind does on stairs.
    // Pushing off for a jump the legs straighten and the heels come up: the hips are not held down
    // so that the soles may stay flat on the ground until the last tick.
    if (state_ == BodyState::JumpStart) need = std::min(need, 0.03f);
    float legRoom = 0.5f;
    if (onFeet) {
        float room = 0.5f;
        for (int s = 0; s < 2; ++s) {
            const glm::vec3 hip   = globals_[m.thigh[s]].pos - kUp * prePelvis_;
            const glm::vec3 d     = target[s] - hip;
            const float     least = sk_->LegLength(static_cast<Side>(s)) * 0.56f, h = glm::length(Flatten(d));
            if (h >= least) continue;  // (far enough out sideways: it cannot be folded shut from above)
            room = std::min(room, std::max(-d.y - std::sqrt(least * least - h * h), 0.0f));
        }
        need    = std::min(need, room);
        legRoom = room;
    }
    // Down quickly (a foot must reach), up slowly: on a slope the need comes and goes with every
    // stride, and following it both ways would make the hips bob. (Up quickly too where they are
    // lower than a leg has room for: a foot just put down on a step above them.)
    float       pelvisTarget = -std::min(need, 0.5f);
    const float pelvisBefore = pelvisOffset_;
    SpringDamper(pelvisOffset_, pelvisVel_, pelvisTarget, pelvisTarget < pelvisOffset_ ? tuning.pelvisHalflife * 1.15f : -pelvisOffset_ > legRoom + 0.02f ? 0.09f : 0.28f, dt);
    // The spring gives the feel; reach is a hard limit on top of it (still continuous, since
    // the need itself changes smoothly).
    // (Held to it at a body's pace, not put there: where the need itself jumps, a foot locking on a
    // step far below, the hips went down a hand's width in one tick.)
    if (pelvisOffset_ > pelvisTarget + 0.03f) {
        pelvisOffset_ = std::max(pelvisTarget + 0.03f, std::min(pelvisOffset_, pelvisBefore - 2.2f * dt));
        pelvisVel_    = std::min((pelvisOffset_ - pelvisBefore) / std::max(dt, 1e-4f), 0.0f);  // (the speed they are in fact going down at)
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
        debug_.hipWorld[s]    = W.Apply(globals_[m.thigh[s]].pos);
        debug_.footLockPos[s] = f.lockPos;
        debug_.locked[s]      = f.locked;
        debug_.contact[s]     = contact_[s];
        metrics_.legStretch[s] = 0.0f;
        if (footIKWeight_ <= 0.0f) continue;
        glm::vec3 pole = LimbPole(*sk_, globals_, m.thigh[s], m.calf[s], m.foot[s], kFwd);
        // A foot is not put down or swung into a wall: the stride on its way when the body is
        // stopped by one ends short of it. (The capsule stops a walking body 0.32 m from a wall and
        // the stride that was on its way reached 0.4 m ahead of the feet: the toes went 7 cm into a
        // low wall.) Looked for from the capsule's axis out to the tip of the toes, above what the
        // body steps up onto (a kerb, a stair: the foot goes onto those).
        if (onFeet) {
            const glm::vec3 ankle = W.Apply(target[s]);
            const glm::vec3 tip   = ankle + heading[s] * (toeAlong[s] + kTip);
            const float     y     = feetLevel + mover_.Config().stepHeight + 0.08f;
            const glm::vec3 from(mover_.Feet().x, y, mover_.Feet().z), to(tip.x, y, tip.z);
            const float     len = glm::length(to - from);
            RayHit          hit;
            if (len > 1e-3f && phys.SweepSphere(from, to, 0.05f, hit, Layer::Static, mover_.BodyId()) && std::abs(hit.normal.y) < 0.5f) {
                const glm::vec3 back = (to - from) / len * ((1.0f - hit.fraction) * len + 0.01f);
                target[s] -= glm::conjugate(W.rot) * back;
            }
        }
        // A leg is never asked for more than its length. A foot left behind at the end of a fast
        // stride (a sprint's push-off, with the hips a little late coming down) used to be asked
        // for two or three per cent more: the knee snapped straight and stayed locked until the
        // foot let go. The last three per cent of the leg's reach are taken ever more slowly
        // instead (the distance asked for nears the leg's length and never gets there), so the
        // knee straightens smoothly and the foot comes off the ground the last few millimetres.
        {
            const glm::vec3 hipAt = globals_[m.thigh[s]].pos;
            const glm::vec3 d     = target[s] - hipAt;
            const float     len   = sk_->LegLength(static_cast<Side>(s)), soft = 0.03f * len, free = len - soft, dist = glm::length(d);
            if (dist > free) {
                // What it is short by is taken off the height, not off the way there: the foot stays
                // over the place it was going to and is that much higher (a heel that lifts at the
                // end of a push, a foot still on its way down to a step). Drawn in along the line
                // to the hip instead, a foot reaching down for a step was pulled back into the
                // nose of the step above.
                const float     may  = free + soft * (1.0f - std::exp(-(dist - free) / soft));
                const glm::vec3 flat = Flatten(d);
                const float     h    = glm::length(flat);
                if (d.y < 0.0f && h < may * 0.98f) target[s] = hipAt + flat - kUp * std::sqrt(may * may - h * h);
                else target[s] = hipAt + d * (may / dist);
            }
        }
        auto      res  = SolveTwoBone(*sk_, pose_, globals_, m.thigh[s], m.calf[s], m.foot[s], target[s], pole, footIKWeight_, &targetRot[s]);
        metrics_.legStretch[s] = res.stretch;
    }
    // A leg swinging by the planted one goes round it, as a person's does, never through it. The
    // planted foot is held where it was put down and the swing comes from the clip; where the two
    // disagree (strafing aimed, the legs warped off the clip between two ways, or the body setting
    // off slower than the clip goes) the swinging shin went 5 to 9 cm into the planted leg
    // (aim_player). The swinging foot is moved out, on the side it is on, by what it is in, and
    // the leg solved again; the planted foot does not move.
    // (Eased in and out, and begun a little before the legs meet: put out by all of it in the tick
    // they met, the foot was flicked out and back, the worst jolts in the legs doubled. A foot put
    // down while out is put down there: see the lock.)
    if (onFeet && footIKWeight_ > 0.0f && legBody_.capsules.empty()) legBody_.Build(*sk_);
    for (int s = 0; s < 2; ++s) {
        const int  o        = 1 - s;
        const bool swinging = !foot_[s].locked && contact_[s] < 0.5f;
        // (Both feet free, which a blend of a stand with a walk has (neither clip's foot down at the
        // same time), and a leg went through the other: then the faster goes round the slower.)
        const bool planted  = foot_[o].locked || contact_[o] >= 0.5f || foot_[o].speed < foot_[s].speed;
        // What the swinging leg is in, or within `spare` of: the push out of it, and the least room.
        // (Every pair of the two legs the body model has, the feet and the thighs too, each with
        // what it has in the bind pose already: the thighs touch at the top there.)
        auto sideOf = [&](int cap) {
            for (int k = 0; k < 2; ++k)
                if (cap == legBody_.thigh[k] || cap == legBody_.shin[k] || cap == legBody_.foot[k]) return k;
            return -1;
        };
        auto into = [&](float spare, glm::vec3& push) {
            float room = 1.0f;
            push       = glm::vec3(0.0f);
            for (const BodyPair& pr : legBody_.pairs) {
                int a = pr.a, b = pr.b;
                if (sideOf(a) == o && sideOf(b) == s) std::swap(a, b);
                if (sideOf(a) != s || sideOf(b) != o) continue;
                glm::vec3 a0, a1, b0, b1, ca, cb;
                legBody_.Ends(a, globals_, a0, a1);
                legBody_.Ends(b, globals_, b0, b1);
                const float d     = SegmentDistance(a0, a1, b0, b1, &ca, &cb);
                const float touch = legBody_.capsules[static_cast<size_t>(a)].radius + legBody_.capsules[static_cast<size_t>(b)].radius - std::max(pr.allowance, 0.0f);
                room              = std::min(room, d - touch);
                if (d >= touch + spare) continue;
                glm::vec3 away = Flatten(ca - cb);
                if (glm::length(away) < 1e-4f) away = Flatten(globals_[m.thigh[s]].pos - globals_[m.thigh[o]].pos);
                if (glm::length(away) < 1e-4f) continue;
                away = glm::normalize(away) * (touch + spare - d);
                if (glm::length(away) > glm::length(push)) push = away;
            }
            return room;
        };
        glm::vec3  want(0.0f);
        if (onFeet && footIKWeight_ > 0.0f && swinging && planted) {
            const glm::vec3 free = target[s];
            // Room to spare: 2 cm (the legs pass that close in the clips themselves), and more the
            // faster the legs close on each other, what they will close in the next 0.05 s. (Turning
            // from backwards to forwards the swinging leg came at the planted one 4 cm a tick and was
            // through it and out again in two ticks, before an eased push had begun to move.)
            glm::vec3   push;
            const float room    = into(0.0f, push);
            const float closing = dt > 1e-5f && legGapWas_[s] < 0.99f ? std::max(0.0f, legGapWas_[s] - room) / dt : 0.0f;
            const float spare   = 0.02f + std::min(closing * 0.05f, 0.08f);
            legGapWas_[s]       = room;
            for (int pass = 0; pass < 3; ++pass) {  // (moved at the ankle, a shin met near the knee, a thigh, comes out less: again)
                into(spare, push);
                if (glm::length(push) <= 0.0f) break;
                want += push;
                // (No more than a stride's width out: past that the leg is in a place no gait has.)
                if (glm::length(want) > 0.25f) want *= 0.25f / glm::length(want);
                const glm::vec3 pole = LimbPole(*sk_, globals_, m.thigh[s], m.calf[s], m.foot[s], kFwd);
                SolveTwoBone(*sk_, pose_, globals_, m.thigh[s], m.calf[s], m.foot[s], free + want, pole, footIKWeight_, &targetRot[s]);
            }
        }
        else legGapWas_[s] = 1.0f;
        // Out at a step's pace (a foot swings 0.3-0.4 s: halflife 0.03 s is there in a tenth of it),
        // back in more gently. (The way out eased too, not only how far: taken at once, it turns
        // over within a tenth of a second as a leg crossing over is gone round in front, then
        // behind, and the legs jolted 2 to 3 times harder. Eased, a crossing over at a key swapped
        // every half second leaves the shin 3 cm in the other for two ticks.)
        SpringDamper(legRound_[s], legRoundVel_[s], want, glm::length(want) > glm::length(legRound_[s]) ? 0.03f : 0.06f, dt);
        if (!onFeet || footIKWeight_ <= 0.0f || glm::length(legRound_[s]) < 1e-4f) {
            if (glm::length(want) > 0.0f) {  // (measured with the push: put back as it was)
                const glm::vec3 pole = LimbPole(*sk_, globals_, m.thigh[s], m.calf[s], m.foot[s], kFwd);
                metrics_.legStretch[s] = SolveTwoBone(*sk_, pose_, globals_, m.thigh[s], m.calf[s], m.foot[s], target[s], pole, footIKWeight_, &targetRot[s]).stretch;
            }
            continue;
        }
        target[s] += legRound_[s];
        const glm::vec3 pole = LimbPole(*sk_, globals_, m.thigh[s], m.calf[s], m.foot[s], kFwd);
        metrics_.legStretch[s] = SolveTwoBone(*sk_, pose_, globals_, m.thigh[s], m.calf[s], m.foot[s], target[s], pole, footIKWeight_, &targetRot[s]).stretch;
    }
}

// ------------------------------------------------------------------------------------------
void Character::UpdateAttachments(float dt) {
    auto&       phys  = host_->Physics();
    auto&       props = host_->Props();
    const auto& m     = sk_->Map();
    const Xform W     = World();
    // A freshly grabbed prop travels the last few centimetres into the hand instead of jumping.
    // It eases in the frame of where it is going (a hand, a holster: both move), along a path
    // settled when the easing starts. (Eased between a fixed place and the moving one, a weapon
    // that had to turn right over, hand to back, took now one way round and now the other as its
    // goal moved: it jumped most of a metre in a tick.)
    auto place = [&](int prop, const Xform& target, float seconds = 0.16f) {
        Prop& p = props[prop];
        if (p.attachT <= 1e-6f) p.attachRel = target.Inverse() * p.attachFrom;
        p.attachT += dt;
        float       k    = SmoothStep01(p.attachT / seconds);
        const Xform pose = k >= 1.0f ? target : target * XformLerp(p.attachRel, Xform{}, k);
        phys.MoveKinematic(p.body, pose);
        return pose;
    };

    // The bag on the back: between the shoulder blades, hanging a little below them.
    if (wornBag_ >= 0) place(wornBag_, W * (globals_[m.chest] * Xform{glm::vec3(0.0f, -0.10f, -0.19f), kQuatIdentity}));

    // Equipped weapon in the hand; the other one holstered on the body.
    auto holster = [&](int prop, bool rifle) {
        if (prop >= 0) place(prop, HolsterWorld(rifle), rifle ? 0.36f : 0.16f);  // (to the back it turns right over: given longer)
    };
    if (pistolProp_ >= 0) {
        // In its holster it swings on the belt (held still at its lie while a hand goes for it).
        if (holster_.For() != sk_) SetupHolster();
        holster_.Step(dt, W, globals_, equipped_ != WeaponKind::Pistol, Drawing() && drawKind_ == WeaponKind::Pistol);
        if (equipped_ == WeaponKind::Pistol) place(pistolProp_, WeaponWorld());
        else holster(pistolProp_, false);
    }
    if (rifleProp_ >= 0) {
        // On its strap: it swings on the back (held still at its lie while a hand goes for it or
        // has just let it go); the strap is held at the gun wherever it is, on the body while the
        // gun is on the back and settled there.
        SetupSling();
        const bool onBack = equipped_ != WeaponKind::Rifle;
        if (slingJoint_ >= 0) {
            // Down: the gun is a body on its joint (SlingPhysics), the strap held at it as it lies,
            // the ground under them both.
            sling_.Swing(dt, W, globals_, false, false);
            float           floorY = -1e9f;
            const glm::vec3 chest  = BoneWorld(m.chest).pos;
            RayHit          hit;
            if (phys.Raycast(chest + kUp * 0.5f, chest - kUp * 2.5f, hit, Layer::Static | Layer::Vehicle)) floorY = hit.point.y;
            sling_.Strap(dt, W, globals_, phys.GetPose(props[rifleProp_].body), true, false, floorY);
        } else {
            sling_.Swing(dt, W, globals_, onBack, Drawing() && drawKind_ == WeaponKind::Rifle);
            const Xform gun = equipped_ == WeaponKind::Rifle ? place(rifleProp_, WeaponWorld(), kRifleIntoHand) : place(rifleProp_, HolsterWorld(true), 0.36f);
            sling_.Strap(dt, W, globals_, gun, onBack && props[rifleProp_].attachT >= 0.36f, Drawing() && drawKind_ == WeaponKind::Rifle);
        }
    } else {
        sling_.Hide();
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
    UpdateWeaponAnim(dt);
}

float Character::ReloadHandFollow() const {
    const int prop = WeaponProp(equipped_);
    if (reloadTime_ < 0.0f || reloadSampleT_ < 0.0f || prop < 0) return 0.0f;
    const WeaponModel     model = host_->Props()[static_cast<size_t>(prop)].def.weapon.model;
    const ReloadTimeline& L     = Weapons::Reload(model);
    const float           t     = reloadSampleT_;
    auto window = [&](float a0, float a1, float b1, float b2) {
        return SmoothStep01(Saturate((t - a0) / std::max(a1 - a0, 1e-3f))) * (1.0f - SmoothStep01(Saturate((t - b1) / std::max(b2 - b1, 1e-3f))));
    };
    // From the belt to the well (the hand comes over to the weapon on the way), home, then the slide.
    float w = window(L.magGrab, L.magGrab + 0.6f * (L.magIn - L.magGrab), L.rackTo + 0.1f, L.rackTo + 0.3f);
    // A magazine that does not fall out by itself is taken off the well by the hand.
    if (!Weapons::Look(model).dropFree) w = std::max(w, window(L.magOut - 0.25f, L.magOut - 0.05f, L.magOut + 0.05f, L.magOut + 0.2f));
    return w * reloadBlend_;
}

// The weapon's moving parts, and the magazines of a reload: out of the well, in the hand, falling,
// the new one in. The rounds go in when it seats.
void Character::UpdateWeaponAnim(float dt) {
    auto& props = host_->Props();
    if (reloadRun_.prop >= 0 && (reloadTime_ < 0.0f || reloadRun_.prop != WeaponProp(equipped_))) EndReload();
    const int held = WeaponProp(equipped_);
    for (int k : {pistolProp_, rifleProp_}) {
        if (k < 0 || k == held) continue;
        WeaponAnim& a = props[static_cast<size_t>(k)].anim;
        a.trigger = a.charger = 0.0f;
        a.magInHand   = false;
        a.magInWeapon = true;
    }
    if (held < 0) return;
    Prop&             p     = props[static_cast<size_t>(held)];
    WeaponAnim&       a     = p.anim;
    const WeaponModel model = p.def.weapon.model;
    const WeaponLook& look  = Weapons::Look(model);
    a.trigger               = triggerPull_;
    // Each shot throws the slide (bolt) back and it comes home; on the last round it stays back.
    if (slideCycle_ >= 0.0f) {
        slideCycle_ += dt;
        const float t = slideCycle_;
        float       s = t < 0.018f ? t / 0.018f : 1.0f - Saturate((t - 0.018f) / 0.045f);
        if (p.ammo <= 0 && look.lockBack && t >= 0.018f) s = 1.0f;
        a.slide = s;
        if (t > 0.07f) slideCycle_ = -1.0f;
    }
    if (reloadRun_.prop != held) return;

    const ReloadTimeline& line = Weapons::Reload(model);
    // On the clock of the pose drawn this tick (reloadTime_ is already the next tick's): a tick
    // apart, a hand going in at 3 m/s was 5 cm off the magazine it holds.
    const float t = reloadSampleT_ >= 0.0f ? reloadSampleT_ : reloadTime_;
    const Xform           weapon = WeaponWorld();
    const Xform           palm   = HandGripWorld(kLeft);
    reloadRun_.palmVel           = (palm.pos - reloadRun_.palmPrev) / std::max(dt, 1e-4f);
    reloadRun_.palmPrev          = palm.pos;
    if (!reloadRun_.out && t >= line.magOut) {
        reloadRun_.out = true;
        a.magInWeapon  = false;
        if (look.dropFree) {
            // A pistol's falls out of the grip by itself.
            host_->Drop({model, false, weapon, mover_.Velocity() - kUp * 0.6f, weapon.rot * glm::vec3(1.5f, 0.0f, 0.0f)});
            reloadRun_.dropped = true;
        } else {
            reloadRun_.oldInPalm = palm.Inverse() * weapon;  // the hand has it where it was
        }
    }
    if (reloadRun_.out && !reloadRun_.dropped && t >= line.magDrop) {
        reloadRun_.dropped = true;
        host_->Drop({model, false, palm * reloadRun_.oldInPalm, reloadRun_.palmVel, palm.rot * glm::vec3(2.0f, 0.5f, 1.0f)});
    }
    if (!reloadRun_.grabbed && t >= line.magGrab) reloadRun_.grabbed = true;
    // It seats on the tick nearest the clip's moment, not the first one after it: the hand goes on
    // past the well (to the slide), and half a tick at 2.5 m/s is 2 cm.
    const float halfTick = 0.5f * dt * p.def.weapon.reloadRate;
    if (!reloadRun_.in && t >= line.magIn - halfTick) {
        reloadRun_.in      = true;
        reloadRun_.seatGap = reloadRun_.grabbed ? glm::distance((palm * reloadRun_.newInPalm).pos, weapon.pos) : -1.0f;
        a.magInWeapon      = true;
        // What was left in the old one goes back to the spare rounds; the new one is filled from them.
        p.reserve += p.ammo;
        p.ammo        = std::min(p.def.weapon.magazine, p.reserve);
        p.reserve    -= p.ammo;
    }
    a.magInHand = false;
    if (reloadRun_.out && !reloadRun_.dropped) {
        a.magWorld  = palm * reloadRun_.oldInPalm;
        a.magInHand = true;
    } else if (reloadRun_.grabbed && !reloadRun_.in) {
        // In the palm all the way: the hand brings it to the well (SolveHands has the hand work
        // about this weapon), and it seats where the palm has it then (ReloadSeatGap).
        // (Slid in on its own over the last 0.14 s, it left the hand 10 cm behind on a pistol.)
        const Xform inPalm = palm * reloadRun_.newInPalm;
        a.magWorld         = inPalm;
        a.magInHand        = true;
        reloadRun_.slip    = std::max(reloadRun_.slip, glm::distance(a.magWorld.pos, inPalm.pos));
    }
    // The slide (a long gun's charging handle) is worked; one held back goes home.
    if (t >= line.rackFrom && t <= line.rackTo + 0.1f) {
        const float u    = Saturate((t - line.rackFrom) / std::max(line.rackTo - line.rackFrom, 0.01f));
        const float pull = u < 0.45f ? SmoothStep01(u / 0.45f) : 1.0f - SmoothStep01((u - 0.45f) / 0.55f);
        const float bolt = reloadRun_.locked ? (u < 0.45f ? 1.0f : 1.0f - SmoothStep01((u - 0.45f) / 0.55f)) : pull;
        a.slide          = bolt;
        if (p.def.weapon.kind == WeaponKind::Rifle) a.charger = pull;
    }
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
        const float a = glm::length(w - prevBoneVel_[b]) / dt;
        if (a > maxAccel) {
            maxAccel         = a;
            debug_.accelBone = b;
        }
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
        metrics_.gripError = metrics_.weaponRollDeg = metrics_.stockGap = metrics_.aimMiss = metrics_.muzzleInWall = metrics_.plateGap = 0.0f;
        metrics_.plateIn   = -1.0f;
        metrics_.eyeOffSight = -1.0f;
        metrics_.recoil    = recoilAngle_;
        int w = WeaponProp(equipped_);
        if (w >= 0 && state_ != BodyState::Ragdoll && state_ != BodyState::Dead) {
            const Prop& prop   = host_->Props()[w];
            Xform       weapon = phys.GetPose(prop.body);
            glm::vec3   palm   = HandGripWorld(kRight).pos;
            // (Once it has eased into the hand: a rifle off the back is given longer, UpdateAttachments.)
            const float eased = equipped_ == WeaponKind::Rifle ? 0.34f : 0.2f;
            if (prop.attachT > eased) metrics_.gripError = glm::distance(weapon.Apply(prop.def.grip), palm);
            glm::vec3 muzzle = weapon.Apply(prop.def.weapon.muzzle), dir = weapon.rot * kAxisZ;
            RayHit    hit;
            float     len = glm::distance(palm, muzzle);
            if (len > 1e-3f && phys.Raycast(palm, muzzle, hit, Layer::Static)) metrics_.muzzleInWall = (1.0f - hit.fraction) * len;
            bool steady = aimAlpha_ > 0.97f && weaponAlpha_ > 0.97f && wallBlock_ < 0.02f && drawT_ < 0.0f && prop.attachT > eased + 0.1f;
            if (steady) {
                metrics_.weaponRollDeg = Degrees(std::asin(std::clamp(std::abs((weapon.rot * kAxisX).y), 0.0f, 1.0f)));
                glm::vec3 to = lastAimPoint_ - muzzle;
                // Distance from the crosshair point to the barrel's line, with the recoil climb taken out.
                glm::vec3 unkicked = glm::normalize(dir - kUp * std::tan(std::min(recoilAngle_, 0.5f)));
                metrics_.aimMiss   = Degrees(std::acos(std::clamp(glm::dot(unkicked, SafeNormalize(to, unkicked)), -1.0f, 1.0f)));
                if (equipped_ == WeaponKind::Rifle) {
                    glm::vec3 stock    = weapon.Apply(prop.def.weapon.butt);
                    metrics_.stockGap  = glm::distance(stock, W.Apply(globals_[m.upperArm[kRight]].pos));
                    const Xform inChar = W.Inverse() * weapon;
                    float       in[9];
                    if (const int n = PlateDepths(Weapons::Look(prop.def.weapon.model), inChar.rot, inChar.pos, in); n > 0) {
                        metrics_.plateGap = -(n % 2 ? in[n / 2] : 0.5f * (in[n / 2 - 1] + in[n / 2]));
                        metrics_.plateIn  = in[n - 1];
                    }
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
