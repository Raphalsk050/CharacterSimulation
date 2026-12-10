// Character.cpp - lifecycle, intent, motion model, items/weapons and ragdoll state.
#include "character/Character.h"

#include <cstdlib>

namespace loco {

const char* ToString(BodyState s) {
    switch (s) {
        case BodyState::Locomotion: return "Locomotion";
        case BodyState::JumpStart: return "JumpStart";
        case BodyState::Air: return "Air";
        case BodyState::Land: return "Land";
        case BodyState::Action: return "Action";
        case BodyState::Ragdoll: return "Ragdoll";
        case BodyState::GetUp: return "GetUp";
        case BodyState::Dead: return "Dead";
        case BodyState::Vehicle: return "Vehicle";
        case BodyState::Swim: return "Swim";
    }
    return "?";
}

const char* ToString(ActionKind a) {
    switch (a) {
        case ActionKind::None: return "None";
        case ActionKind::Pickup: return "Pickup";
        case ActionKind::Climb: return "Climb";
        case ActionKind::Knockback: return "Knockback";
        case ActionKind::Interact: return "Interact";
        case ActionKind::Vault: return "Vault";
        case ActionKind::Turn: return "Turn";
        case ActionKind::Punch: return "Punch";
    }
    return "?";
}

bool Character::Init(int id, ICharacterHost* host, const Skeleton* sk, const AnimSet* anims, const glm::vec3& feet, float yaw, const Character* like) {
    MarkCut();
    id_    = id;
    host_  = host;
    sk_    = sk;
    anims_ = anims;
    yaw_   = yaw;
    simYaw_ = yaw;
    // LOCO_MM=1 / 0: motion matching on or off for everyone, whatever the tuning says (to compare).
    if (const char* mm = std::getenv("LOCO_MM")) tuning.motionMatching = mm[0] == '1';
    if (const char* e = std::getenv("LOCO_SLOPE_ANIM")) tuning.slopeClips = e[0] != '0';
    if (const char* e = std::getenv("LOCO_SLOPE_PACE")) tuning.slopePace = e[0] != '0';
    // The gaits go at the pace the set's clips are made at, where the set says.
    tuning.walkSpeed      = anims->Speed("walk", tuning.walkSpeed);
    tuning.jogSpeed       = anims->Speed("jog", tuning.jogSpeed);
    tuning.sprintSpeed    = anims->Speed("sprint", tuning.sprintSpeed);
    tuning.crouchSpeed    = anims->Speed("crouch", tuning.crouchSpeed);
    tuning.crouchRunSpeed = anims->Speed("crouchRun", tuning.crouchRunSpeed);
    tuning.aimSpeed       = anims->Speed("aim", tuning.aimSpeed);
    tuning.aimJogSpeed    = anims->Speed("aimJog", tuning.aimJogSpeed);
    health_ = tuning.maxHealth;
    MoverConfig cfg;
    cfg.height = sk->Height();
    mover_.Init(&host->Physics(), cfg, feet, id);
    if (like && like->sk_ == sk && like->anims_ == anims && like->animVersion_ == anims->Version() && like->travVersion_ == anims->Version()) {
        ragdollCal_  = like->ragdollCal_;
        travMoves_   = like->travMoves_;
        turns_       = like->turns_;
        travVersion_ = like->travVersion_;
    } else {
        // The elbows and knees of the body fold about the axes the clips fold them about.
        std::vector<std::vector<Xform>> samples;
        Pose                            p;
        // (Not a pack's clips made on another rig: ALS's two pistol sweeps moved the axes enough
        // that a shove from behind took 8 steps to catch, not 2.)
        for (const auto& slot : anims->Slots()) {
            if (!slot.clip || !slot.hinges) continue;
            for (int f = 0; f <= 20; ++f) {
                slot.clip->Sample(slot.clip->duration * static_cast<float>(f) / 20.0f, p, *sk);
                samples.emplace_back();
                ComputeGlobals(*sk, p, samples.back());
            }
        }
        ragdollCal_        = Ragdoll::Calibrate(*sk, samples);
        ragdollCal_.hinges = anims->HingesClean();
    }
    ragdoll_.Build(&host->Physics(), *sk, id, 78.0f, &ragdollCal_);

    pose_.SetBind(*sk);
    prevPose_     = pose_;
    prevPrevPose_ = pose_;
    ComputeGlobals(*sk, pose_, globals_);
    prevGlobals_ = globals_;
    inertial_.Reset(sk->Count());
    prevBoneVel_.assign(static_cast<size_t>(sk->Count()), glm::vec3(0.0f));

    const auto& m = sk->Map();
    maskUpper_    = MaskUpperBody(*sk);
    maskFull_.assign(static_cast<size_t>(sk->Count()), 1.0f);
    for (int s = 0; s < 2; ++s) {
        maskArm_[s] = MaskArm(*sk, static_cast<Side>(s));
        // Palm frame from the bind pose: Z along the fingers, Y towards the thumb side.
        const Xform& hand = (*sk)[m.hand[s]].bindGlobal;
        int          mid  = m.finger[s][2][0] >= 0 ? m.finger[s][2][0] : m.finger[s][1][0];
        glm::vec3    F    = SafeNormalize(mid >= 0 ? (*sk)[mid].bindGlobal.pos - hand.pos : hand.pos - (*sk)[m.lowerArm[s]].bindGlobal.pos, kFwd);
        int          th   = m.finger[s][0][0];
        glm::vec3    Tt   = th >= 0 ? (*sk)[th].bindGlobal.pos - hand.pos : kFwd;
        glm::vec3    T    = SafeNormalize(Tt - F * glm::dot(Tt, F), kFwd);
        glm::vec3    N    = s == kLeft ? glm::cross(F, T) : glm::cross(T, F);  // out of the palm
        glm::vec3    X    = glm::cross(T, F);
        float        sc   = sk->Height() / 1.8f;
        Xform        palm{hand.pos + F * (0.085f * sc) + N * (0.028f * sc), glm::normalize(glm::quat_cast(glm::mat3(X, T, F)))};
        gripInHand_[s]      = hand.Inverse() * palm;
        palmNormalLocal_[s] = glm::conjugate(palm.rot) * N;
        fingerAxis_[s]      = glm::cross(F, N);
    }
    for (auto& q : weaponRotInHand_) q = gripInHand_[kRight].rot;
    Rebind();
    Teleport(feet, yaw);
    return true;
}

void Character::Shutdown() {
    ragdoll_.Destroy();
    mover_.Shutdown();
}

void Character::MarkCut() {
    static int counter = 0;
    cut_ = ++counter;
}

void Character::Teleport(const glm::vec3& feet, float yaw) {
    MarkCut();
    LeaveCover("moved");
    coverVault_ = 0.0f;
    followT_   = 0.0f;
    matchGait_ = false;
    if (turn_ >= 0 && action_ == ActionKind::Turn) {
        action_ = ActionKind::None;
        SetState(BodyState::Locomotion);
    }
    turn_ = -1, turnSeen_ = -1.0f, turnRest_ = 0.0f;
    if (travMove_ >= 0) {
        CancelTraverse();
        mover_.SetEnabled(true);
        action_ = ActionKind::None;
        SetState(BodyState::Locomotion);
    }
    if (state_ == BodyState::Vehicle) LeaveCar(false);
    carPhase_ = CarPhase::None;
    car_      = -1;
    // Put somewhere by hand while swimming: on its feet there (in water again, it swims again).
    if (state_ == BodyState::Swim) {
        mover_.SetSwimming(false);
        SetState(BodyState::Locomotion);
    }
    swimOnce_ = nullptr;
    swimVel_  = glm::vec3(0.0f);
    swimPitch_ = swimPitchVel_ = 0.0f;
    mover_.Teleport(feet);
    yaw_    = yaw;
    simYaw_ = yaw;
    yawVel_ = 0.0f;
    simVel_ = simAcc_ = glm::vec3(0.0f);
    for (auto& f : foot_) f = FootState{};
    pelvisOffset_ = pelvisVel_ = 0.0f;
}

int Character::Ammo() const {
    int p = WeaponProp(equipped_);
    return p >= 0 ? host_->Props()[p].ammo : 0;
}

int Character::Reserve() const {
    int p = WeaponProp(equipped_);
    return p >= 0 ? host_->Props()[p].reserve : 0;
}

WeaponModel Character::EquippedModel() const {
    int p = WeaponProp(equipped_);
    return p >= 0 ? host_->Props()[p].def.weapon.model : WeaponModel::None;
}

const WeaponLook* Character::LookInHand() const {
    const WeaponModel m = EquippedModel();
    return m == WeaponModel::None ? nullptr : &Weapons::Look(m);
}

float Character::ReloadProgress() const {
    const Clip* c = ReloadClip();
    return reloadTime_ >= 0.0f && c && c->duration > 0.0f ? Saturate(reloadTime_ / c->duration) : 0.0f;
}

bool Character::StartReload() {
    const int prop = WeaponProp(equipped_);
    if (prop < 0 || reloadTime_ >= 0.0f || drawT_ >= 0.0f || twoHand_ >= 0 || item_[kLeft] >= 0) return false;
    if (state_ != BodyState::Locomotion && state_ != BodyState::Land && state_ != BodyState::Air && state_ != BodyState::JumpStart) return false;
    Prop& p = host_->Props()[prop];
    if (p.ammo >= p.def.weapon.magazine || p.reserve <= 0) return false;
    const Clip* clip = ReloadClip();
    if (!clip) return false;
    const ReloadTimeline& line = Weapons::Reload(p.def.weapon.model);
    reloadTime_                = 0.0f;
    reloadSampleT_             = -1.0f;
    dryTime_                   = -1.0f;
    autoReload_                = -1.0f;
    shotQueued_                = false;
    reloadRun_                 = ReloadRun{};
    reloadRun_.prop            = prop;
    reloadRun_.locked          = p.anim.slide > 0.9f;
    // Where the new magazine sits in the left hand: as the clip has the hand when it goes in.
    {
        const auto&        m = sk_->Map();
        Pose               pose;
        std::vector<Xform> g;
        clip->Sample(std::min(line.magIn, clip->duration), pose, *sk_);
        ComputeGlobals(*sk_, pose, g);
        const Xform     right = g[m.hand[kRight]] * gripInHand_[kRight];
        const glm::quat rot   = glm::normalize(g[m.hand[kRight]].rot * GunInHand());
        const Xform     weapon{right.pos - rot * p.def.grip, rot};
        const Xform     left = g[m.hand[kLeft]] * gripInHand_[kLeft];
        reloadRun_.newInPalm = left.Inverse() * weapon;
    }
    reloadRun_.palmPrev = HandGripWorld(kLeft).pos;
    return true;
}

void Character::EndReload() {
    if (reloadRun_.prop >= 0 && reloadRun_.prop < static_cast<int>(host_->Props().size())) {
        WeaponAnim& a = host_->Props()[reloadRun_.prop].anim;
        if (!reloadRun_.in) {
            // Broken off before the new one went in: the weapon is as it was.
            a.magInWeapon = true;
            a.slide       = reloadRun_.locked ? 1.0f : 0.0f;
        }
        a.magInHand = false;
        a.charger   = 0.0f;
        lastReload_ = reloadRun_;
    }
    reloadRun_     = ReloadRun{};
    reloadTime_    = -1.0f;
    reloadSampleT_ = -1.0f;
}

void Character::TakeWeapon(int prop, bool equip) {
    if (prop < 0 || prop >= static_cast<int>(host_->Props().size())) return;
    Prop& p = host_->Props()[prop];
    if (p.def.carry != CarryKind::Weapon || p.heldBy >= 0) return;
    const WeaponKind kind = p.def.weapon.kind;
    if (WeaponProp(kind) >= 0) ReleaseProp(WeaponProp(kind), Forward() * 0.5f, glm::vec3(0.0f));
    auto& phys = host_->Physics();
    if (kind == WeaponKind::Pistol) pistolProp_ = prop;
    else rifleProp_ = prop;
    p.heldBy     = id_;
    if (kind == WeaponKind::Rifle) SetupSling();
    if (kind == WeaponKind::Pistol && holster_.For() != sk_) SetupHolster();
    p.attachFrom = HolsterWorld(kind == WeaponKind::Rifle);
    p.attachT    = 1.0f;
    phys.SetKinematic(p.body, true);
    phys.SetLayer(p.body, Layer::Held, 0);
    phys.SetPose(p.body, p.attachFrom);
    if (equip && twoHand_ < 0) Equip(kind);
}

void Character::WeaponChanged(int prop) {
    if (reloadRun_.prop == prop) {
        reloadRun_.in = true;  // nothing to put back: it is a new weapon
        EndReload();
    }
    if (WeaponProp(equipped_) == prop) {
        fireCooldown_ = 0.0f;
        slideCycle_   = -1.0f;
        autoReload_   = -1.0f;
        dryTime_      = -1.0f;
        shotQueued_   = false;
        TransitionNow(0.12f);
    }
}

bool Character::Holds(int prop) const {
    return prop >= 0 && (prop == pistolProp_ || prop == rifleProp_ || prop == item_[0] || prop == item_[1] || prop == twoHand_);
}

// The hand-over from the push to the flight. The capsule leaves at the launch speed in a tick
// (6.8 m/s) while the push had the hips going up at 1.4 to 5.5, and the flight's pose is not the
// push's (off the ground, no leg reaching down for it pulls the hips): the body as shown is carried
// from where the push would have had it this tick (height, speed, speeding up) onto the flight's
// by an offset that fades out over a quarter second, matched to the push's acceleration (a
// quintic, as an inertializer's). (Followed by a spring from the push's hips, the hips took
// 165 m/s^2 in the tick the flight took over: the spring started from a pose the inertializer and
// the leg reach then moved again.)
void Character::JumpHandOver(float dt) {
    constexpr float kT = 0.25f;
    const auto      hips = static_cast<size_t>(sk_->Map().hips);
    if (jumpHandOver_) {
        jumpHandOver_ = false;
        const float a   = std::clamp(jumpHipsAy_, -150.0f, 150.0f);
        const float v   = jumpHipsVy_ + a * dt;
        const float raw = World().pos.y + (World().rot * globals_[hips].pos).y;
        jumpOff0_  = jumpHipsY_ + v * dt - raw;
        jumpOffV0_ = v - mover_.VerticalSpeed();
        jumpOffA0_ = a - mover_.Config().gravity;
        jumpOffT_  = 0.0f;
    }
    if (jumpOffT_ < 0.0f) return;
    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead || jumpOffT_ >= kT) {
        jumpOffT_ = -1.0f;
        return;
    }
    const float x0 = jumpOff0_, v0 = jumpOffV0_, a0 = jumpOffA0_, T = kT, t = jumpOffT_;
    const float A = -(a0 * T * T + 6.0f * v0 * T + 12.0f * x0) / (2.0f * T * T * T * T * T);
    const float B = (3.0f * a0 * T * T + 16.0f * v0 * T + 30.0f * x0) / (2.0f * T * T * T * T);
    const float C = -(3.0f * a0 * T * T + 12.0f * v0 * T + 20.0f * x0) / (2.0f * T * T * T);
    const float off = (((((A * t + B) * t + C) * t + 0.5f * a0) * t + v0) * t) + x0;
    const glm::vec3 up = glm::conjugate(World().rot) * glm::vec3(0.0f, off, 0.0f);
    for (Xform& g : globals_) g.pos += up;
    pose_.local[static_cast<size_t>(sk_->Root())].pos += up;
    jumpOffT_ += dt;
}

// A dead hand goes slack: the fingers ease, over half a second, from the grip they had to 15% of it
// from the bind pose. (They stayed as they were, curled round a gun that was gone, and the
// fingertips lay 3 to 4 cm into the floor, past the hand's box.)
void Character::RelaxFingers(float dt) {
    const auto& m = sk_->Map();
    if (slackFrom_.empty()) {
        slackFrom_.resize(static_cast<size_t>(sk_->Count()));
        for (int b = 0; b < sk_->Count(); ++b) slackFrom_[static_cast<size_t>(b)] = pose_.local[b].rot;
    }
    const float k = 1.0f - std::exp(-4.0f * dt);
    for (int s = 0; s < 2; ++s) {
        for (int f = 0; f < 5; ++f) {
            for (int j = 0; j < 3; ++j) {
                const int b = m.finger[s][f][j];
                if (b < 0) continue;
                const glm::quat slack = glm::slerp((*sk_)[b].bindLocal.rot, slackFrom_[static_cast<size_t>(b)], 0.15f);
                pose_.local[b].rot    = glm::normalize(glm::slerp(pose_.local[b].rot, slack, k));
            }
        }
    }
}

void Character::SetState(BodyState s) {
    if (state_ == s) return;
    if (s != BodyState::Dead) slackFrom_.clear();
    // The dead lie on shapes fitted to the skin; the living keep the built ones (Ragdoll::FitToSkin).
    ragdoll_.UseDeadShapes(s == BodyState::Dead);
    // Out of the water whichever way (a climb out, knocked limp, stood up): the capsule is the
    // standing one again, with its gravity.
    if (state_ == BodyState::Swim) {
        mover_.SetSwimming(false);
        swim_.on = false;
        swimOnce_ = nullptr;
    }
    state_     = s;
    stateTime_ = 0.0f;
    if (s != BodyState::Locomotion) LeaveCover("off its feet");
    // Down, the slung gun falls with the body as a body of its own (on its swivel, on the ground);
    // up again, back on its strap. (Dead, it is let go of below.)
    if (host_ && s == BodyState::Ragdoll) SlingPhysics(true);
    else if (host_ && s != BodyState::Dead) SlingPhysics(false);
    // The dead hold nothing: what was in a hand, across the back or at the hip is let go of,
    // however they came to die. (It was let go of only by someone killed on their feet: knocked
    // down first and finished on the ground, or killed by the fall, they lay there with the
    // weapon still stuck to the hand.)
    if (s == BodyState::Dead && host_) {
        if (twoHand_ >= 0) ReleaseProp(twoHand_, glm::vec3(0.0f), glm::vec3(0.0f));
        for (int k = 0; k < 2; ++k) {
            if (item_[k] >= 0) ReleaseProp(item_[k], glm::vec3(0.0f), glm::vec3(0.0f));
        }
        if (pistolProp_ >= 0) ReleaseProp(pistolProp_, glm::vec3(0.0f), glm::vec3(0.0f));
        if (rifleProp_ >= 0) ReleaseProp(rifleProp_, glm::vec3(0.0f), glm::vec3(0.0f));
    }
}

void Character::StartAction(ActionKind kind, const Clip* clip, float halflife) {
    if (!clip) return;
    action_     = kind;
    actionClip_ = clip;
    actionTime_ = 0.0f;
    actionRate_ = 1.0f;
    SetState(BodyState::Action);
    TransitionNow(halflife);
}

// --------------------------------------------------------------------------------------------
// Items and weapons
// --------------------------------------------------------------------------------------------
void Character::CarryWayRound(const glm::quat& rot, const glm::vec3& half, int across, glm::quat& carry, glm::vec3& halfSeen) {
    auto axis = [](int a) {
        glm::vec3 e(0.0f);
        e[a] = 1.0f;
        return e;
    };
    // Stood up: its own axis nearest the vertical turned onto it (not the one the hands hold it by).
    int   up = across == 1 ? 0 : 1;
    float most = -1.0f;
    for (int a = 0; a < 3; ++a) {
        const float d = std::abs((rot * axis(a)).y);
        if (a != across && d > most) most = d, up = a;
    }
    const glm::vec3 upNow = rot * axis(up);
    glm::quat       stood = glm::normalize(FromTo(upNow.y >= 0.0f ? upNow : -upNow, kUp) * rot);
    // ... and turned about the vertical by as little as puts the sides the hands hold square across
    // the body.
    const glm::vec3 side = stood * axis(across);
    const float     turn = std::atan2(-side.z, side.x);
    const float     snap = std::abs(turn) < kPi * 0.5f ? 0.0f : (turn > 0.0f ? kPi : -kPi);
    carry                = glm::normalize(glm::angleAxis(snap - turn, kUp) * stood);
    halfSeen             = {half[across], half[up], half[3 - across - up]};
}

int Character::AcrossAxis(const glm::quat& rot) {
    int   across = 0;
    float most   = -1.0f;
    for (int a = 0; a < 3; ++a) {
        glm::vec3 e(0.0f);
        e[a]          = 1.0f;
        const float d = std::abs((rot * e).x);
        if (d > most) most = d, across = a;
    }
    return across;
}

glm::vec3 Character::BoxSide(const glm::quat& rot, const glm::vec3& half, int across, float& halfAcross) {
    glm::vec3 e(0.0f);
    e[across]     = 1.0f;
    glm::vec3 dir = rot * e;
    halfAcross    = half[across];
    return dir.x < 0.0f ? -dir : dir;
}

// m from a body's origin up to its highest point, and down to its lowest, as it is turned.
static float TopOf(const ShapeDesc& s, const glm::quat& rot, bool down = false) {
    const glm::mat3 R = glm::mat3_cast(rot);
    switch (s.type) {
        case ShapeDesc::Sphere: return s.radius;
        case ShapeDesc::Box: return std::abs(R[0].y) * s.half.x + std::abs(R[1].y) * s.half.y + std::abs(R[2].y) * s.half.z;
        case ShapeDesc::Cylinder: {
            const float c = std::abs(R[1].y);
            return c * s.half.y + std::sqrt(std::max(1.0f - c * c, 0.0f)) * s.half.x;
        }
        case ShapeDesc::Capsule: return std::abs(R[1].y) * s.height * 0.5f + s.radius;
        case ShapeDesc::Hull: {
            float most = 0.0f;
            for (const glm::vec3& q : s.points) most = std::max(most, down ? -(rot * q).y : (rot * q).y);
            return most;
        }
    }
    return 0.0f;
}

// m out from a body's origin to its furthest side (along the ground, however it is turned about the vertical).
static float WideOf(const ShapeDesc& s) {
    switch (s.type) {
        case ShapeDesc::Box: return std::max(s.half.x, s.half.z);
        case ShapeDesc::Cylinder: return s.half.x;
        case ShapeDesc::Hull: {
            float most = 0.0f;
            for (const glm::vec3& q : s.points) most = std::max(most, glm::length(Flatten(q)));
            return most;
        }
        default: return s.radius;
    }
}

glm::vec3 Character::ReachPointOf(const Prop& p) const {
    const Xform pose = host_->Physics().GetPose(p.body);
    glm::vec3   at   = pose.Apply(p.def.grip);
    const float up   = TopOf(p.def.shape, pose.rot) - (at.y - pose.pos.y);  // from the grip to its top
    if (p.def.carry == CarryKind::TwoHand) {
        // A crate is taken by its sides high up, the hands a little under the top edge (round its
        // middle, a crate on the floor had the head down on it and the knee on the ground).
        at.y += std::clamp(up - 0.08f, 0.0f, 0.10f);
    } else {
        // A small thing down low is taken from above: the palm on it, the fingers round it (its
        // middle is a hand's height nearer the floor than a hand comes down to it).
        at.y += std::clamp(up, 0.0f, 0.06f) * Saturate((0.6f - (at.y - mover_.Feet().y)) / 0.3f);
    }
    return at;
}

int Character::OnTopOf(int prop) const {
    // What lies on it: its underside on the other's top, the two over each other.
    const auto&  props = host_->Props();
    const auto&  phys  = host_->Physics();
    const Prop&  p     = props[prop];
    const Xform  pose  = phys.GetPose(p.body);
    const float  top   = pose.pos.y + TopOf(p.def.shape, pose.rot);
    const float  wide  = WideOf(p.def.shape);
    int          best  = -1;
    float        most  = 0.0f;
    for (int i = 0; i < static_cast<int>(props.size()); ++i) {
        const Prop& q = props[i];
        if (i == prop || q.body < 0 || q.heldBy >= 0 || q.inBag) continue;
        const Xform qp     = phys.GetPose(q.body);
        const float bottom = qp.pos.y - TopOf(q.def.shape, qp.rot, true);
        if (bottom < top - 0.04f || bottom > top + 0.04f) continue;
        const float qWide = WideOf(q.def.shape);
        const float over  = wide + qWide - glm::length(Flatten(qp.pos - pose.pos));  // how far the two overlap, seen from above
        if (over > 0.05f && over > most) most = over, best = i;
    }
    return best;
}

float Character::ReachGap() const {
    if (reachProp_ < 0) return 0.0f;
    const Prop& p = host_->Props()[reachProp_];
    if (p.def.carry != CarryKind::TwoHand || p.body < 0) return glm::distance(PalmWorld(reachHand_), reachPoint_);
    // Both hands, each on its side of the crate (SolveHands).
    const glm::quat yaw  = YawQuat(yaw_);
    const glm::quat lies = glm::conjugate(yaw) * host_->Physics().GetPose(p.body).rot;
    float           half = 0.0f;
    const glm::vec3 side = yaw * BoxSide(lies, p.def.shape.half, AcrossAxis(lies), half);
    half += 0.01f;
    return std::max(glm::distance(PalmWorld(kLeft), reachPoint_ + side * half), glm::distance(PalmWorld(kRight), reachPoint_ - side * half));
}

float Character::OffCrosshair(const glm::vec3& point) const {
    if (viewTan_ <= 0.0f) return 1e9f;
    const glm::vec3 to    = point - viewFrom_;
    const float     ahead = glm::dot(to, viewAlong_);
    if (ahead <= 0.05f) return 1e9f;
    return glm::length(to - viewAlong_ * ahead) / ahead;
}

int Character::FindPickup() const {
    const auto& props = host_->Props();
    glm::vec3   feet  = mover_.Feet();
    glm::vec3   fwd   = Forward();
    int         best  = -1;
    float       bestScore = 1e9f;
    for (int i = 0; i < static_cast<int>(props.size()); ++i) {
        const Prop& p = props[i];
        if (p.body < 0 || p.heldBy >= 0 || p.def.carry == CarryKind::None) continue;
        if (p.def.carry == CarryKind::Weapon && WeaponProp(p.def.weapon.kind) >= 0) continue;
        if (p.inBag) continue;
        glm::vec3 pos = host_->Physics().GetPose(p.body).pos;
        glm::vec3 d   = pos - feet;
        float     h   = d.y;
        float     dist = glm::length(Flatten(d));
        if (dist > 1.35f || h < -0.3f || h > sk_->Height() * 0.95f) continue;
        float facing = dist > 0.15f ? glm::dot(Flatten(d) / dist, fwd) : 1.0f;
        if (facing < 0.2f) continue;
        // Out of sight (behind a door, the other side of a wall): not something a hand goes for.
        {
            RayHit          seen;
            const glm::vec3 eye = feet + kUp * (crouched_ ? 0.95f : 1.45f);
            if (host_->Physics().Raycast(eye, pos, seen, Layer::Static) && seen.fraction < 0.93f) continue;
        }
        float score = dist + (1.0f - facing) * 0.8f;
        // What the crosshair is on (within its share of the screen) comes before anything that is
        // merely nearer: with a can and a pistol on one table, the one looked at is the one taken.
        const float off = OffCrosshair(pos);
        if (off <= viewTan_) score = -10.0f + off;
        if (score >= bestScore) continue;
        // Something lying on it (a crate up a pile): that first, as anybody takes a pile from the
        // top. (Pulled out from under, the one on it came down, and the body went into the pile
        // after the one wanted.) Nothing, if what is on it is not to be carried.
        int take = i;
        for (int guard = 0; guard < 4; ++guard) {
            const int above = OnTopOf(take);
            if (above < 0) break;
            take = above;
        }
        if (take != i) {
            const Prop& t = props[take];
            if (t.def.carry == CarryKind::None || (t.def.carry == CarryKind::Weapon && WeaponProp(t.def.weapon.kind) >= 0)) continue;
            const glm::vec3 tp = host_->Physics().GetPose(t.body).pos - feet;
            if (glm::length(Flatten(tp)) > 1.6f || tp.y > sk_->Height() * 0.95f) continue;
        }
        bestScore = score;
        best      = take;
    }
    return best;
}

void Character::StartReach(int prop) {
    const Prop& p = host_->Props()[prop];
    reachProp_    = prop;
    reachT_       = 0.0f;
    reachGrabbed_ = false;
    if (p.def.carry == CarryKind::OneHand) {
        if (equipped_ != WeaponKind::None) reachHand_ = kLeft;
        else reachHand_ = item_[kRight] < 0 ? kRight : kLeft;
    } else {
        reachHand_ = kRight;
    }
    glm::vec3 pos = ReachPointOf(p);
    float     h   = pos.y - mover_.Feet().y;
    reachLow_     = Saturate((0.80f - h) / 0.65f);
    reachPoint_   = pos;
    reachDuration_ = 0.52f + 0.30f * reachLow_;  // (0.62 + 0.38: the key was let go of a second before the thing was in hand)
    reachApproach_  = true;
    reachApproachT_ = 0.0f;
    reachHold_      = 0.0f;
    reachShiftCut_  = 0.0f;
}

bool Character::StartTouch(const glm::vec3& worldPoint) {
    if (Reaching() || sipT_ >= 0.0f || !mover_.Grounded() || state_ != BodyState::Locomotion || twoHand_ >= 0) return false;
    reachTouch_   = true;
    touched_      = false;
    reachT_       = 0.0f;
    reachGrabbed_ = false;
    // The free hand: the right one unless it holds something or a weapon is out.
    reachHand_      = equipped_ == WeaponKind::None && item_[kRight] < 0 ? kRight : kLeft;
    reachPoint_     = worldPoint;
    reachLow_       = Saturate((0.80f - (worldPoint.y - mover_.Feet().y)) / 0.65f);
    reachDuration_  = 0.70f + 0.30f * reachLow_;
    reachApproach_  = false;  // from where the body stands: whoever asks checked the point is in reach
    reachApproachT_ = 0.0f;
    reachHold_      = 0.0f;
    reachShiftCut_  = 0.0f;
    return true;
}

int Character::DrinkInHand() const {
    for (int s = 0; s < 2; ++s) {
        if (item_[s] >= 0 && host_->Props()[item_[s]].def.sips > 0) return item_[s];
    }
    return -1;
}

bool Character::StartSip() {
    const int drink = DrinkInHand();
    if (drink < 0 || host_->Props()[drink].sips <= 0 || sipT_ >= 0.0f || Reaching() || state_ != BodyState::Locomotion || wantAim_) return false;
    sipHand_  = item_[kRight] == drink ? kRight : kLeft;
    sipT_     = 0.0f;
    sipTaken_ = false;
    return true;
}

void Character::GrabProp(int prop) {
    Prop& p = host_->Props()[prop];
    if (p.heldBy >= 0 || p.body < 0) return;
    auto& phys = host_->Physics();
    if (p.def.bag > 0) {
        // A bag goes on the back, not in the hand.
        if (wornBag_ >= 0) return;
        wornBag_     = prop;
        bagOn_       = 0.0f;
        bagFrameSeen_ = false;
        p.heldBy     = id_;
        p.attachFrom = phys.GetPose(p.body);
        p.attachT    = 0.0f;
        phys.SetKinematic(p.body, true);
        phys.SetLayer(p.body, Layer::Held, 0);
        host_->Note(id_, "wore", prop);
        return;
    }
    if (p.def.value > 0 && wornBag_ >= 0 && host_->Props()[wornBag_].stowed < host_->Props()[wornBag_].def.bag) {
        // Loot, with a bag on: into the bag it goes, and out of the world.
        Prop& bag = host_->Props()[wornBag_];
        bag.stowed      += 1;
        bag.stowedValue += p.def.value;
        p.inBag          = true;
        phys.SetKinematic(p.body, true);
        phys.SetLayer(p.body, Layer::Held, 0);
        phys.SetPose(p.body, {glm::vec3(0.0f, -500.0f, 0.0f), kQuatIdentity});
        host_->Note(id_, "looted", prop);
        return;
    }
    switch (p.def.carry) {
        case CarryKind::Weapon:
            if (p.def.weapon.kind == WeaponKind::Pistol) pistolProp_ = prop;
            else rifleProp_ = prop;
            if (p.ammo <= 0 && p.reserve <= 0) p.ammo = p.def.weapon.magazine;  // a weapon picked up is loaded
            if (equipped_ == WeaponKind::None && twoHand_ < 0 && drawT_ < 0.0f) EquipNow(p.def.weapon.kind);
            break;
        case CarryKind::OneHand:
            if (item_[reachHand_] >= 0) ReleaseProp(item_[reachHand_], Forward() * 0.4f, glm::vec3(0.0f));
            item_[reachHand_] = prop;
            host_->Note(id_, "took", prop);
            break;
        case CarryKind::TwoHand:
            for (int s = 0; s < 2; ++s) {
                if (item_[s] >= 0) ReleaseProp(item_[s], Forward() * 0.4f, glm::vec3(0.0f));
            }
            if (equipped_ != WeaponKind::None || drawT_ >= 0.0f) {
                // Both hands are needed right now: the weapon goes straight to its holster.
                int w = WeaponProp(equipped_);
                if (w >= 0) {
                    host_->Props()[w].attachFrom = phys.GetPose(host_->Props()[w].body);
                    host_->Props()[w].attachT    = 0.0f;
                }
                EquipNow(WeaponKind::None);
            }
            twoHand_ = prop;
            TransitionNow(0.14f);
            // Lifted from where it lies, turned as it lies, to the chest (SolveHands): put straight
            // to the chest, it went 0.23 m a tick, ahead of the hands.
            twoHandPick_ = World().Inverse() * phys.GetPose(p.body);
            twoHandChar_ = twoHandPick_;
            twoHandAcross_ = AcrossAxis(twoHandPick_.rot);  // the sides the hands are on
            twoHandPickHold_ = phys.GetPose(p.body).Inverse().Apply(reachPoint_);  // ... and the height they took it at
            twoHandHold_     = twoHandPickHold_;
            CarryWayRound(twoHandPick_.rot, p.def.shape.half, twoHandAcross_, twoHandCarry_.rot, twoHandHalf_);
            // Carried, the hands are half way up its sides and nearer the body than its middle, the
            // way a box is held against the stomach. (Held where they took it, near the top, the
            // crate was carried before the face on straight arms.)
            twoHandCarryHold_ = glm::conjugate(twoHandCarry_.rot) * glm::vec3(0.0f, 0.0f, -0.3f * twoHandHalf_.z);
            break;
        default: return;
    }
    p.heldBy     = id_;
    p.attachFrom = phys.GetPose(p.body);
    p.attachT    = 0.0f;
    phys.SetKinematic(p.body, true);
    phys.SetLayer(p.body, Layer::Held, 0);
}

void Character::ReleaseProp(int prop, const glm::vec3& velocity, const glm::vec3& spin) {
    if (prop < 0) return;
    Prop& p    = host_->Props()[prop];
    auto& phys = host_->Physics();
    if (p.heldBy != id_) return;
    if (prop == rifleProp_ && slingJoint_ >= 0) phys.RemoveConstraint(slingJoint_), slingJoint_ = -1;
    if (reloadRun_.prop == prop) EndReload();
    p.heldBy         = -1;
    p.noCollideTimer = 0.4f;   // the thrower's own capsule is ignored while the object clears the body
    p.ignoreBody     = mover_.BodyId();
    Xform pose       = phys.GetPose(p.body);
    phys.SetKinematic(p.body, false, p.def.mass);
    if (prop == wornBag_) {
        phys.SetLayer(p.body, Layer::Debris, Layer::Static | Layer::Vehicle);  // (Props.h: asideOf)
        p.asideOf = id_;
    } else {
        phys.SetLayer(p.body, Layer::Prop, kPropCollisionMask);
    }
    phys.IgnorePair(p.body, mover_.BodyId(), true);
    for (const auto& part : ragdoll_.Parts()) {
        if (part.body < 0) continue;
        phys.IgnorePair(p.body, part.body, true);
        p.ignoreMore.push_back(part.body);
    }
    phys.SetPose(p.body, pose);
    phys.SetVelocity(p.body, velocity + mover_.Velocity(), spin);
    if (prop == pistolProp_) pistolProp_ = -1;
    if (prop == rifleProp_) rifleProp_ = -1;
    if (prop == twoHand_) twoHand_ = -1;
    if (prop == wornBag_) {
        wornBag_      = -1;
        bagFrameSeen_ = false;
        host_->Note(id_, "dropped_bag", prop);
    }
    for (int s = 0; s < 2; ++s) {
        if (item_[s] == prop) item_[s] = -1;
    }
    if (WeaponProp(equipped_) < 0) equipped_ = WeaponKind::None;
    if (WeaponProp(equipGoal_) < 0) equipGoal_ = equipped_;
    if (drawT_ >= 0.0f && WeaponProp(drawKind_) < 0) drawT_ = -1.0f;
}

// The weapon hand must be free: pass what it holds to the other hand, or let it go.
void Character::FreeWeaponHand() {
    if (item_[kRight] < 0) return;
    if (item_[kLeft] < 0) {
        item_[kLeft]  = item_[kRight];
        item_[kRight] = -1;
        Prop& p       = host_->Props()[item_[kLeft]];
        p.attachFrom  = host_->Physics().GetPose(p.body);
        p.attachT     = 0.0f;
    } else {
        ReleaseProp(item_[kRight], Forward() * 0.4f, glm::vec3(0.0f));
    }
}

void Character::EquipNow(WeaponKind kind) {
    if (kind != WeaponKind::None) FreeWeaponHand();
    equipped_   = kind;
    equipGoal_  = kind;
    drawT_      = -1.0f;
    aimHold_    = hipHold_ = 0.0f;
    shotQueued_ = false;
    TransitionNow(0.13f);
}

// Asks for a weapon (or none). The change itself is a short motion: holster what is in the hand,
// then reach for the new weapon and bring it up.
void Character::Equip(WeaponKind kind) {
    if (kind != WeaponKind::None && (WeaponProp(kind) < 0 || twoHand_ >= 0)) return;
    if (kind == equipGoal_ && (drawT_ >= 0.0f || kind == equipped_)) return;
    if (reloadTime_ >= 0.0f) EndReload();  // putting the weapon away breaks the reload off
    if (kind != WeaponKind::None) FreeWeaponHand();
    equipGoal_  = kind;
    aimHold_    = hipHold_ = 0.0f;
    shotQueued_ = false;
    if (drawT_ < 0.0f) StartDraw();
}

void Character::StartDraw() {
    if (equipped_ == equipGoal_) {
        drawT_ = -1.0f;
        return;
    }
    drawSwapped_ = false;
    drawT_       = 0.0f;
    drawHold_    = 0.0f;
    if (equipped_ != WeaponKind::None) {
        drawOut_      = false;  // put away what is in the hand first
        drawKind_     = equipped_;
        drawDuration_ = equipped_ == WeaponKind::Rifle ? 0.64f : 0.48f;
    } else {
        drawOut_      = true;
        drawKind_     = equipGoal_;
        // (A trained hand: the pistol out of its holster and up in a little over half a second, the
        // rifle off the back in eight tenths: the hand goes round the flank for it, near a metre of
        // way there and back, at no more than some 5 m/s.)
        drawDuration_ = equipGoal_ == WeaponKind::Rifle ? 0.80f : 0.58f;
    }
}

void Character::DropSomething(bool throwIt, const CharacterInput& in) {
    glm::vec3 aim = SafeNormalize(in.aimDir, Forward());
    if (twoHand_ >= 0) {
        glm::vec3 v = throwIt ? Forward() * 5.0f + kUp * 2.2f : Forward() * 0.6f;
        ReleaseProp(twoHand_, v, glm::cross(kUp, Forward()) * (throwIt ? 2.0f : 0.0f));
        TransitionNow(0.16f);
        return;
    }
    if (equipped_ == WeaponKind::None) {
        Side hand = item_[kRight] >= 0 ? kRight : kLeft;
        if (item_[hand] < 0) {
            // Nothing in the hands: the bag comes off the back and is set down behind.
            if (!throwIt && wornBag_ >= 0) ReleaseProp(wornBag_, -Forward() * 0.4f, glm::vec3(0.0f));
            return;
        }
        if (throwIt && hand == kRight && anims_->Get("throw") && throwTime_ < 0.0f) {
            throwTime_ = 0.0f;  // the item leaves the hand at the release frame
            aimHold_   = 1.2f;  // face where the camera looks while throwing
            return;
        }
        glm::vec3 v = throwIt ? BallisticVelocity(HandGripWorld(hand).pos, in.aimPoint, 10.0f) : Forward() * 0.5f;
        ReleaseProp(item_[hand], v, glm::vec3(0.0f));
        return;
    }
    if (item_[kLeft] >= 0) {
        glm::vec3 v = throwIt ? BallisticVelocity(HandGripWorld(kLeft).pos, in.aimPoint, 10.0f) : Forward() * 0.5f;
        ReleaseProp(item_[kLeft], v, glm::vec3(0.0f));
        return;
    }
    if (!throwIt) ReleaseProp(WeaponProp(equipped_), Forward() * 0.8f, glm::vec3(0.0f));  // drop the weapon itself
}

void Character::TryFire(const CharacterInput& in, float dt) {
    // How precise a round is now. Standing still: exactly on the crosshair. Moving: the weapon's
    // own spread, wider the faster the body goes (and wider still for a rifle held in one hand),
    // as it was. Between the two over a few tenths of a second: it opens as the body sets off
    // and closes as it stops, not at the instant of either.
    {
        float want = 0.0f;
        if (const int held = WeaponProp(equipped_); equipped_ != WeaponKind::None && held >= 0) {
            const WeaponDef& def    = host_->Props()[held].def.weapon;
            const float      speed  = glm::length(Flatten(mover_.Velocity()));
            const bool       braced = equipped_ != WeaponKind::Rifle || item_[kLeft] < 0;
            const float      moving = glm::smoothstep(0.15f, 0.9f, speed);  // (a shift of the feet is not moving)
            want = Radians(def.spreadDeg) * (braced ? 1.0f : 2.2f) * (1.0f + speed * 0.12f) * moving;
            // From the hip the weapon is pointed, not sighted: wider on the move, and some of it
            // standing still too.
            const float hip = SmoothStep01(hipAlpha_) * (1.0f - SmoothStep01(aimAlpha_));
            want = want * (1.0f + 0.3f * hip) + Radians(def.spreadDeg) * 0.6f * hip * (1.0f - moving);
        }
        aimSpread_ += (want - aimSpread_) * (1.0f - std::exp(-dt * (want > aimSpread_ ? 9.0f : 5.0f)));
        if (aimSpread_ < 1e-5f && want <= 0.0f) aimSpread_ = 0.0f;
    }
    fireCooldown_   = std::max(0.0f, fireCooldown_ - dt);
    bool pressed    = in.fire && !triggerHeld_;
    triggerHeld_    = in.fire;
    {  // the finger squeezes with the button (once the weapon is up), and at least for each shot
        const bool squeeze = WeaponProp(equipped_) >= 0 && ((in.fire && std::max(aimAlpha_, hipAlpha_) > 0.8f) || (fireAnim_ >= 0.0f && fireAnim_ < 0.09f));
        const float step   = (squeeze ? 30.0f : 12.0f) * dt;
        triggerPull_ += std::clamp((squeeze ? 1.0f : 0.0f) - triggerPull_, -step, step);
    }
    int  weaponProp = WeaponProp(equipped_);
    if (weaponProp < 0) {
        // Unarmed: the fire button throws what is in the hand; with the hands free, a punch.
        if (pressed && twoHand_ < 0 && (item_[kRight] >= 0 || item_[kLeft] >= 0)) DropSomething(true, in);
        else if (pressed) QueuePunch(in);
        return;
    }
    // The last round has gone: the reload follows by itself, a moment later.
    if (autoReload_ >= 0.0f) {
        autoReload_ -= dt;
        if (autoReload_ < 0.0f) StartReload();
    }
    if (twoHand_ >= 0 || state_ == BodyState::Action || state_ == BodyState::GetUp || reloadTime_ >= 0.0f || drawT_ >= 0.0f) return;
    Prop&            prop = host_->Props()[weaponProp];
    const WeaponDef& w    = prop.def.weapon;
    if (pressed) shotQueued_ = true;
    bool want = w.automatic ? in.fire : shotQueued_;
    if (!want) return;
    // Raises the weapon and keeps it up for a moment after the last shot: to the eye when aiming
    // (or for a character that only fires aimed), from the hip otherwise.
    if (in.aim || !tuning.hipFire) aimHold_ = 1.1f;
    else hipHold_ = 1.1f;
    // With the muzzle against a wall the weapon is pulled in: no shot until it can point again.
    if (std::max(aimAlpha_, hipAlpha_) < 0.82f || weaponAlpha_ < 0.9f || CarriedLow() > 0.03f || fireCooldown_ > 0.0f || wallBlock_ > 0.35f) return;
    shotQueued_ = false;
    if (prop.ammo <= 0) {
        // Empty: a pull on the trigger only clicks. With rounds to spare the reload starts; without,
        // the hands check the weapon (once a pull).
        if (!pressed) return;
        triggerPull_ = 1.0f;
        if (!StartReload() && dryTime_ < 0.0f) dryTime_ = 0.0f;
        return;
    }
    // Deterministic spread (tests replay exactly).
    auto rnd = [&]() {
        rng_ = rng_ * 1664525u + 1013904223u;
        return static_cast<float>((rng_ >> 8) & 0xFFFF) / 65535.0f * 2.0f - 1.0f;
    };
    glm::vec3 from   = debug_.muzzleWorld;
    glm::vec3 toAim  = in.aimPoint - from;
    // At what the crosshair is on, however near: with the target a hand's width from the muzzle
    // the round still goes from the muzzle to it (it used to go straight ahead, beside the
    // crosshair by as much as the weapon is beside the eye, whenever the target was within a
    // metre). Only a point at the muzzle itself, or level with it or behind, gives no direction: then
    // straight ahead.
    const glm::vec3 ahead = SafeNormalize(in.aimDir, Forward());
    const float     reach = glm::length(toAim);
    glm::vec3 dir    = reach > 0.05f && glm::dot(toAim, ahead) > 0.03f ? toAim / reach : ahead;
    const bool  braced = equipped_ != WeaponKind::Rifle || item_[kLeft] < 0;
    const float spread = aimSpread_;
    glm::vec3 side   = SafeNormalize(glm::cross(kUp, dir), glm::vec3(1, 0, 0));
    glm::vec3 up     = glm::cross(dir, side);
    dir              = glm::normalize(dir + side * (rnd() * spread) + up * (rnd() * spread));
    // A shotgun's pellets each go their own way inside the pattern (spread evenly over its disc).
    const int pellets = w.launchSpeed > 0.0f ? 0 : std::max(1, w.pellets);
    if (w.launchSpeed > 0.0f) {
        // A launcher's round: out of the muzzle towards what the crosshair is on, in a straight line
        // that gravity bends down; aimed higher, it goes further. With lobAssist (NPCs): thrown up by
        // as much as it takes to come down on that spot (the low one of the two arcs that get there),
        // out of its reach at the angle that goes furthest.
        const glm::vec3 to   = in.aimPoint - from;
        const float     flat = glm::length(Flatten(to)), v2 = w.launchSpeed * w.launchSpeed, g = 9.81f;
        glm::vec3       d    = dir;
        if (tuning.lobAssist && flat > 1.0f && glm::dot(to, ahead) > 0.0f) {
            const float     disc = v2 * v2 - g * (g * flat * flat + 2.0f * to.y * v2);
            const float     tanA = disc >= 0.0f ? (v2 - std::sqrt(disc)) / (g * flat) : 1.0f;
            const glm::vec3 lvl  = Flatten(dir) / std::max(glm::length(Flatten(dir)), 1e-4f);
            d                    = glm::normalize(lvl + kUp * tanA);
        }
        host_->Launch({id_, from, d, w});
    }
    for (int i = 0; i < pellets; ++i) {
        glm::vec3 d = dir;
        if (pellets > 1) {
            const float r = std::sqrt(0.5f * (rnd() + 1.0f)) * std::tan(Radians(w.pelletSpreadDeg)), a = rnd() * kPi;
            d             = glm::normalize(dir + side * (r * std::cos(a)) + up * (r * std::sin(a)));
        }
        host_->Fire({id_, from, d, w});
    }
    if (!tuning.endlessAmmo) --prop.ammo;
    ++shots_;
    fireCooldown_ = w.fireInterval;
    fireAnim_     = 0.0f;
    triggerPull_  = 1.0f;
    slideCycle_   = 0.0f;
    if (prop.ammo <= 0 && prop.reserve > 0) autoReload_ = 0.18f;
    // The spent case jumps out of the port to the right, up and a little back.
    if (w.launchSpeed <= 0.0f) {
        const Xform     wpn = host_->Physics().GetPose(prop.body);
        const float     k   = 1.0f + 0.15f * rnd();
        const glm::vec3 out = wpn.rot * (glm::vec3(-2.3f, 1.5f, -0.5f) * k);
        host_->Drop({w.model, true, wpn, out + mover_.Velocity(), wpn.rot * glm::vec3(rnd() * 25.0f, 30.0f + 10.0f * rnd(), rnd() * 8.0f)});
    }
    float kick    = braced ? 1.0f : 2.0f;
    recoilVel_ += w.recoilKick * 30.0f * kick;
    recoilBackVel_ += w.recoilBack * 30.0f * kick;
    // The shoulders take the push: a small rock backwards that the spine spring absorbs.
    hitSpineVel_ += glm::vec3(-1.0f, 0.0f, 0.0f) * (w.recoilKick * 9.0f * kick);
}

bool Character::ReadyToFire() const {
    return WeaponProp(equipped_) >= 0 && twoHand_ < 0 && state_ == BodyState::Locomotion && reloadTime_ < 0.0f && drawT_ < 0.0f && std::max(aimAlpha_, hipAlpha_) >= 0.82f && weaponAlpha_ >= 0.9f && CarriedLow() <= 0.03f &&
           fireCooldown_ <= 0.0f && wallBlock_ <= 0.35f;
}

// --------------------------------------------------------------------------------------------
// Intent
// --------------------------------------------------------------------------------------------
void Character::UpdateIntent(const CharacterInput& in, float dt) {
    bool canAct = state_ == BodyState::Locomotion || state_ == BodyState::Land;
    // Into cover, out of it, along it (CharacterCover.cpp): it says the stance while in it.
    UpdateCoverIntent(in, dt);
    bool crouchWant = in.crouch;
    if (cover_.on) {
        if (cover_.phase == CoverPhase::Peek) crouchWant = cover_.low && cover_.blind;
        // Back down behind something low once the weapon is down: lowered while the body sank,
        // its muzzle went into the top and was pulled out of it (an arm at 9700 rad/s2).
        else if (cover_.phase == CoverPhase::Enter) crouchWant = in.crouch || (cover_.low && aimAlpha_ < 0.3f && glm::length(Flatten(coverSpot_ - mover_.Feet())) < 0.6f);
        else crouchWant = cover_.low;
    }
    // Stance. Crouched behind something only standing aims over, the body stands while it aims
    // (coverRise_, from the weapon's obstacle check) and goes down again after.
    blindFire_        = (in.blindFire && in.crouch) || (cover_.on && cover_.blind);
    const bool crouch = crouchWant && !(coverRise_ && wantAim_);
    if (canAct && crouch != crouched_) {
        if (crouch || mover_.CanStand()) crouched_ = crouch;
    }
    mover_.SetCrouched(crouched_);
    crouched_ = mover_.Crouched();
    mover_.Fit(Forward(), dt);

    if (in.equip >= 0 && canAct) Equip(in.equip == 1 ? WeaponKind::Pistol : in.equip == 2 ? WeaponKind::Rifle : WeaponKind::None);
    if (in.reload) StartReload();  // refused when full, out of spare rounds or the hands are busy
    aimHold_ = in.dropAim && !in.aim ? 0.0f : std::max(0.0f, aimHold_ - dt);
    hipHold_ = in.aim ? 0.0f : std::max(0.0f, hipHold_ - dt);  // (aimed now: to the eye)
    if (in.dropAim && !in.aim) shotQueued_ = false;  // (and a pull not yet answered is let go of)
    wantAim_ = (in.aim || aimHold_ > 0.0f) && twoHand_ < 0 && (equipped_ != WeaponKind::None || throwTime_ >= 0.0f) && state_ != BodyState::Action &&
               state_ != BodyState::GetUp && !(in.sprint && !in.aim && aimHold_ <= 0.0f);
    // Fired without aiming, and not aiming now: up from the hip for a moment after the last shot.
    wantHip_ = !wantAim_ && hipHold_ > 0.0f && twoHand_ < 0 && equipped_ != WeaponKind::None && state_ != BodyState::Action && state_ != BodyState::GetUp;
    // In cover the weapon is up only looking out (peeking: up whether aimed or only fired).
    if (cover_.on) {
        const bool peek = cover_.phase == CoverPhase::Peek && equipped_ != WeaponKind::None && twoHand_ < 0;
        // Round to face the way it aims first, and up over something low, then the weapon up.
        // (The aim is over the wall, behind a body with its back to it: raised while it turned
        // half round, the support arm went at 13000 rad/s2; raised with the body still down, the
        // muzzle went into the top.)
        const bool facing = std::abs(AngleDiff(YawOf(Flatten(in.aimDir)), yaw_)) < Radians(20.0f);
        wantAim_          = peek && facing && (!cover_.low || cover_.blind || crouchAlpha_ < 0.35f);
        wantHip_        = false;
    }

    // Never held by a reach: the stick pushed away from the thing before the hand has it lets the
    // reach go (the arm comes back as its weight fades); pushed towards it, the reach goes on.
    if (reachProp_ >= 0 && !reachGrabbed_) {
        const glm::vec3 push = Flatten(in.move);
        const glm::vec3 to   = SafeNormalize(Flatten(reachPoint_ - mover_.Feet()), Forward());
        if (glm::length(push) > 0.5f && glm::dot(push / glm::length(push), to) < 0.2f) reachProp_ = -1, rehomeFeet_ = true;
    }
    if (canAct && mover_.Grounded() && !Reaching()) {
        if (in.interact) {
            int prop = FindPickup();
            if (prop >= 0) StartReach(prop);
        }
        if (in.drop) DropSomething(false, in);
        if (in.throwItem) DropSomething(true, in);
        if (in.jump && throwTime_ < 0.0f && !cover_.on && coverVault_ <= 0.0f) {
            if (crouched_) {
                if (mover_.CanStand()) crouched_ = false;
            } else if (twoHand_ < 0 && !TryTraverse(true)) {
                // The feet as they are when the jump is asked for: the one on the ground pushes off,
                // the one in the air goes on swinging (a jump off a run is off one leg).
                jumpContact_[0] = contact_[0] > 0.5f, jumpContact_[1] = contact_[1] > 0.5f;
                if (glm::length(simVel_) < 1.0f) jumpContact_[0] = jumpContact_[1] = true;  // standing: off both
                jumpHipsSeen_ = 0;
                SetState(BodyState::JumpStart);
                TransitionNow(0.085f);
            }
        }
    }
    // Jumped in low cover: once round to face it (UpdateMotion turns), over it if a move fits.
    if (coverVault_ > 0.0f) {
        coverVault_ -= dt;
        if (!canAct || !mover_.Grounded() || twoHand_ >= 0 || Reaching()) {
            coverVault_ = 0.0f;
        } else if (!crouched_ && std::abs(AngleDiff(coverVaultYaw_, yaw_)) < Radians(20.0f)) {
            TryTraverse(true);
            coverVault_ = 0.0f;
        }
    }
    // Swimming on top, jump at an edge in reach: up out of the water onto it, a climb as from the
    // ground (the feet's point is the floor it is made from).
    if (state_ == BodyState::Swim && !swim_.under && in.jump && twoHand_ < 0) TryTraverse(true);
    // A jump pressed on the way to something to climb waits a moment for the right distance.
    if (travWant_ > 0.0f) {
        travWant_ -= dt;
        if (canAct && mover_.Grounded() && twoHand_ < 0 && !crouched_ && !Reaching()) TryTraverse(false);
        else travWant_ = 0.0f;
    }
    if (travWant_ <= 0.0f) travBack_ = false;
    TryFire(in, dt);
}

// --------------------------------------------------------------------------------------------
// Motion model
// --------------------------------------------------------------------------------------------
void Character::UpdateMotion(const CharacterInput& in, float dt) {
    if (state_ == BodyState::Swim) {
        UpdateSwim(in, dt);
        simYaw_ = yaw_;
        return;
    }
    glm::vec3 moveIn = Flatten(in.move);
    float     mag    = std::min(glm::length(moveIn), 1.0f);
    glm::vec3 dir    = mag > 1e-3f ? moveIn / glm::length(moveIn) : glm::vec3(0.0f);
    moveHeld_        = mag > 0.15f;
    // Against the wall in cover: the capsule goes along it (CharacterCover.cpp).
    if (cover_.on && state_ == BodyState::Locomotion && (cover_.phase == CoverPhase::Hold || cover_.phase == CoverPhase::Move)) {
        UpdateCoverMotion(in, dt);
        debug_.desiredVelocity = coverVel_;
        if (cover_.on) return;
    }

    // Firing from the hip the body faces the target as it does aiming, and goes on at a run (the
    // strafing one) unless walked.
    bool  strafe = wantAim_ || wantHip_;
    float speed  = in.walk ? tuning.walkSpeed : tuning.jogSpeed;
    if (in.sprint && !crouched_ && !strafe && twoHand_ < 0) speed = tuning.sprintSpeed;
    if (strafe) speed = in.sprint || (!wantAim_ && !in.walk) ? tuning.aimJogSpeed : tuning.aimSpeed;
    if (twoHand_ >= 0) speed = std::min(speed, tuning.carrySpeed);
    // Crouched: a slow, quiet walk; with the sprint key a crouched run, bent low, every way (and
    // with a weapon up: the legs run, the shoulders hold the aim).
    if (crouched_) speed = std::min(speed, in.sprint && twoHand_ < 0 ? tuning.crouchRunSpeed : tuning.crouchSpeed);
    // Once the thing is in hand the body comes up as it steps off: walked, not held still (from
    // most of the way up, so that the legs do not step out of a squat).
    const bool reachFree = reachProp_ >= 0 && reachGrabbed_ && reachT_ >= 0.7f;
    if (reachFree) speed = std::min(speed, tuning.walkSpeed);
    else if (Reaching() || sipT_ >= 0.0f || previewClip_) speed = sipT_ >= 0.0f && !Reaching() && !previewClip_ ? std::min(speed, tuning.walkSpeed) : 0.0f;
    if (reachProp_ >= 0 && reachApproach_) {
        // Out of arm's reach: take the step or two that closes the gap before reaching.
        // Braking to stand where the reach starts from, as a person slows into the last step:
        // walked up at a walk and let stop when the reach began, the body ran on 0.3 m and stood
        // with a ball on the floor at its toes, bent out over it with the hand behind it.
        glm::vec3 to = Flatten(reachPoint_ - mover_.Feet());
        dir   = SafeNormalize(to, Forward());
        mag   = 1.0f;
        speed = std::min(tuning.walkSpeed, 0.25f + std::sqrt(2.0f * 1.6f * std::max(glm::length(to) - ReachStandOff(), 0.0f)));
    }
    // Into cover (and back after a look out), and out to look: to the spot, braking into it.
    bool coverTurn = false;
    // Out to look, not yet aiming: turning round to face the aim (UpdateIntent raises it after).
    const bool peekTurn = cover_.on && cover_.phase == CoverPhase::Peek && !wantAim_;
    if (cover_.on && (cover_.phase == CoverPhase::Enter || cover_.phase == CoverPhase::Peek)) {
        const glm::vec3 to  = Flatten((cover_.phase == CoverPhase::Enter ? coverSpot_ : coverPeek_) - mover_.Feet());
        const float     len = glm::length(to);
        const float     most = cover_.phase == CoverPhase::Peek ? tuning.aimSpeed : tuning.jogSpeed;
        dir                 = SafeNormalize(to, Forward());
        mag                 = len > 0.03f ? 1.0f : 0.0f;
        speed               = std::min(most, 0.2f + std::sqrt(2.0f * 2.0f * std::max(len - 0.02f, 0.0f)));
        // The last of the way in is backed into, facing out.
        coverTurn = cover_.phase == CoverPhase::Enter && len < 0.7f;
    }
    if (coverVault_ > 0.0f) mag = 0.0f;  // (turning round to go over it, on the spot)
    // Steep ground ahead (a flight of stairs, a ramp): nobody takes it at a run. Down a steep
    // flight a body let run goes faster than feet can be put on the steps: they were left two and
    // three steps behind, up by the hips, and the legs folded and snapped out again. The steeper,
    // the nearer a walk: down more than up (one can run up stairs, not down them).
    {
        float grade = 0.0f, tilt = 0.0f;
        if (mag > 0.1f && mover_.Grounded() && state_ == BodyState::Locomotion) {
            // The ground a stride ahead, and half a stride: a flight or a ramp rises (or falls) by
            // about half as much in half the way. A drop that is all in one place is an edge, not
            // a slope: one walks off it, or is pushed off it, at whatever speed one has.
            const glm::vec3 feet = mover_.Feet();
            auto            at   = [&](float ahead, float& h, glm::vec3& n) {
                const glm::vec3 p = feet + dir * ahead;
                RayHit          hit;
                if (!host_->Physics().Raycast({p.x, feet.y + 1.1f, p.z}, {p.x, feet.y - 1.3f, p.z}, hit, Layer::Static) || hit.normal.y <= 0.5f) return false;
                h = hit.point.y - feet.y;
                n = hit.normal;
                return true;
            };
            float     far_ = 0.0f, mid = 0.0f, here = 0.0f;
            glm::vec3 nFar, nMid, nHere;
            const bool okFar = at(0.9f, far_, nFar), okMid = at(0.45f, mid, nMid);
            if (okFar && okMid && std::abs(far_) <= 0.95f && std::abs(mid - 0.5f * far_) <= 0.22f) grade = far_ / 0.9f;
            // The ground's own tilt the way it goes, under the feet and ahead (a ramp's: the treads of
            // a flight are level, and its risers too steep to count).
            auto  along = [&](const glm::vec3& n) { return -(n.x * dir.x + n.z * dir.z) / std::max(n.y, 0.5f); };
            float sum = 0.0f, weight = 0.0f;
            if (at(0.0f, here, nHere)) sum += 0.5f * along(nHere), weight += 0.5f;
            if (okMid) sum += 0.3f * along(nMid), weight += 0.3f;
            if (okFar) sum += 0.2f * along(nFar), weight += 0.2f;
            if (weight > 0.0f) tilt = sum / weight;
        }
        gradeAhead_ += (grade - gradeAhead_) * Damp(8.0f, dt);
        slopeGrade_ += (tilt - slopeGrade_) * Damp(6.0f, dt);
        debug_.slopeGrade = slopeGrade_;
        // Up a ramp one goes slower, as the slope clips go (under 3 degrees nothing: rough ground).
        debug_.slopePace = 1.0f;
        if (tuning.slopePace && slopeGrade_ > 0.0f) {
            const float k     = Saturate((std::atan(slopeGrade_) - Radians(3.0f)) / Radians(27.0f));
            debug_.slopePace  = 1.0f - (1.0f - tuning.slopeUpPace) * k;
            speed *= debug_.slopePace;
        }
        const float steep = Saturate((std::abs(gradeAhead_) - 0.42f) / 0.38f);  // from some 23 degrees, all of it by 39
        if (steep > 0.0f) {
            // (A step of a steep flight is a foot's length deep: at two or three of them a second,
            // which is as fast as feet find steps, that is under a metre a second.)
            const float most = gradeAhead_ < 0.0f ? 0.8f : 1.05f;
            speed            = std::min(speed, glm::mix(speed, most, steep));
        }
    }
    if (state_ == BodyState::Land) speed *= Remap(mover_.LandingSpeed(), 5.0f, 11.0f, 0.85f, 0.25f);
    if (state_ == BodyState::JumpStart) speed *= 0.9f;
    glm::vec3 desired = dir * (mag * speed);
    // Just over an obstacle and the stick let go: the body goes on to where the swinging foot is
    // about to land, then stops over it. (Braked at once, the foot was drawn back in the air.)
    if (mag > 0.1f) followT_ = 0.0f;
    carried_ = followT_ > 0.0f;  // (this tick's way is the carry's, its last tick too)
    if (followT_ > 0.0f) {
        followT_ -= dt;
        desired = followVel_;
    }
    // Jump pressed running at a face met at an angle: turn square to it on the way in.
    if (travWant_ > 0.0f && travSteer_ && glm::length(desired) > 0.1f) desired = DirFromYaw(travSteerYaw_) * glm::length(desired);
    // Jump pressed standing against a face, too near for any climb to begin (a climb starts with a
    // spring towards the wall): a step back first, still facing it, as anyone takes.
    if (travWant_ > 0.0f && travBack_) desired = -DirFromYaw(travSteerYaw_) * (tuning.walkSpeed * 0.8f);
    debug_.desiredVelocity = desired;

    // Matched, moving freely: the spring turns simYaw_, and the body (yaw_) follows the clip's own
    // turn towards it (CharacterMatch.cpp). Otherwise the spring turns the body.
    // Keys swapped to and fro faster than a body turns about (twice running within 0.35 s): it
    // side-steps, facing as it faced, until 0.45 s pass with no swap. (Turned about at every swap,
    // a sprint mashed left and right four times a second began a turning clip each time and its
    // planted feet slid at 1.5 m/s.)
    {
        const glm::vec3 ask = Flatten(desired);
        if (glm::length(ask) > 0.3f) {
            const glm::vec3 d = glm::normalize(ask);
            if (glm::length(ditherDir_) > 0.5f && glm::dot(d, ditherDir_) < -0.5f) {
                ditherFast_  = ditherSince_ < 0.35f ? ditherFast_ + 1 : 0;
                ditherSince_ = 0.0f;
            }
            ditherDir_ = d;
        }
        ditherSince_ += dt;
        if (ditherSince_ > 0.45f) ditherFast_ = 0;
        mmDither_ = tuning.motionMatching && !strafe && ditherFast_ >= 1 && state_ == BodyState::Locomotion;
    }
    // (Not while the facing is held to something else than the way it goes: the step back from a
    // face about to be climbed is taken facing it.)
    mmFaceHeld_           = (travWant_ > 0.0f && travBack_) || mmDither_ || coverTurn || peekTurn || coverVault_ > 0.0f;
    const bool animFacing = tuning.motionMatching && mmOn_ && mmTick_ == animTick_ && !strafe && !mmFaceHeld_ && state_ == BodyState::Locomotion;
    if (!animFacing) simYaw_ = yaw_;
    // Where the facing goes, for the motion matching's prediction (turnTo below says it when it turns).
    faceGoal_    = !strafe && !mmDither_ && glm::length(desired) > 0.05f ? YawOf(desired) : simYaw_;
    mmFree_      = animFacing;
    // The facing follows the view only when something ties it to the view: the camera holds it
    // (strafing), or the stick asks for a way, which is measured against the view. Standing with
    // the stick let go, the mouse turns the camera and nothing else.
    mmFaceView_  = strafe || glm::length(desired) > 0.05f;
    if (glm::length(Flatten(in.aimDir)) > 0.1f) mmViewYaw_ = YawOf(Flatten(in.aimDir));
    faceHl_   = tuning.turnHalflife;
    auto turnTo = [&](float target, float halflife) {
        faceGoal_    = target;
        faceHl_      = halflife;
        float& face  = animFacing ? simYaw_ : yaw_;
        float offset = AngleDiff(face, target);
        SpringDamper(offset, yawVel_, 0.0f, halflife, dt);
        face = WrapAngle(target + offset);
    };

    // A sharp swing of the stick on the move: a turning clip (CharacterTurn.cpp).
    TryTurn(desired, mag, strafe, dt);

    switch (state_) {
        case BodyState::Locomotion:
        case BodyState::Land:
        case BodyState::JumpStart: {
            float           hl     = glm::length(desired) >= glm::length(simVel_) ? tuning.accelHalflife : tuning.decelHalflife;
            const glm::vec3 before = simVel_;
            SpringDamper(simVel_, simAcc_, desired, hl, dt);
            const float push = animFacing ? tuning.mmBackPush : tuning.backPush;
            if (push > 0.0f && dt > 0.0f) {
                const float was = glm::length(before), now = glm::length(simVel_);
                const float most = was + push * dt;
                // (Against the facing: well over a quarter turn from it; matched, a quarter turn.)
                if (now > most && glm::dot(Forward(), simVel_) < (animFacing ? 0.0f : -0.3f) * now) {
                    simVel_ *= most / now;
                    simAcc_ = (simVel_ - before) / dt;  // (the spring goes on from what was done)
                }
            }
            if (Reaching() && !reachGrabbed_) {
                glm::vec3 to = Flatten(reachPoint_ - mover_.Feet());
                if (glm::length(to) > 0.2f) turnTo(YawOf(to), 0.09f);
            } else if (coverTurn) {
                turnTo(YawOf(cover_.normal), 0.14f);
            } else if (coverVault_ > 0.0f) {
                turnTo(coverVaultYaw_, 0.12f);
            } else if (peekTurn) {
                turnTo(YawOf(Flatten(in.aimDir)), 0.12f);
            } else if (strafe) {
                // (Up out of cover round to the aim as a person turns, not as the sights swing.)
                turnTo(YawOf(Flatten(in.aimDir)), cover_.on ? std::max(tuning.aimTurnHalflife, 0.12f) : tuning.aimTurnHalflife);
            } else if (glm::length(simVel_) > 0.25f && mag > 0.05f && !mmDither_) {
                // Face where we are heading; faster movement turns a little slower (momentum).
                const float base   = animFacing ? tuning.mmTurnHalflife : tuning.turnHalflife;
                float       hlTurn = base * (1.0f + 0.35f * Saturate(glm::length(simVel_) / tuning.sprintSpeed));
                turnTo(YawOf(desired), hlTurn);
            } else {
                // Standing with a torch up (in.faceView): a person turns with it. Once the view is
                // 50 degrees off the facing the body comes round, and goes on until it faces it.
                const glm::vec3 view = Flatten(in.aimDir);
                const float     off  = glm::length(view) > 0.1f ? std::abs(AngleDiff(YawOf(view), animFacing ? simYaw_ : yaw_)) : 0.0f;
                viewTurn_            = in.faceView && off > Radians(viewTurn_ ? 6.0f : 50.0f);
                if (viewTurn_) turnTo(YawOf(view), 0.2f);
                else yawVel_ *= std::exp(-dt * 12.0f);
            }
            mover_.Move(simVel_, dt);
            if (state_ == BodyState::JumpStart && dt > 1e-5f) {
                // The hips as shown last tick through the push (the clip blended in from the gait,
                // slower than the clip's own), for the hand-over to the capsule's flight.
                const float hy = BoneWorld(sk_->Map().hips).pos.y;
                const float vy = jumpHipsSeen_ > 0 ? (hy - jumpHipsY_) / dt : 0.0f;
                jumpHipsAy_    = jumpHipsSeen_ > 1 ? (vy - jumpHipsVy_) / dt : 0.0f;
                jumpHipsVy_ = vy, jumpHipsY_ = hy, ++jumpHipsSeen_;
            }
            if (state_ == BodyState::JumpStart && stateTime_ >= tuning.jumpDelay) {
                mover_.Jump(tuning.jumpHeight);
                airVel_      = simVel_;
                fromJump_    = true;
                // The body as shown goes on from where the push left it (laid at the end of the pose).
                jumpHandOver_ = jumpHipsSeen_ > 0;
                jumpOffT_     = -1.0f;
                airPeakY_ = mover_.Feet().y;
                SetState(BodyState::Air);
            } else if (state_ != BodyState::JumpStart && !mover_.Grounded() && mover_.AirTime() > 0.14f) {
                airVel_   = Flatten(mover_.Velocity());
                fromJump_ = false;
                // Stepped off an edge some ticks ago: the drop counts from where the feet were then.
                airPeakY_ = mover_.Feet().y - mover_.VerticalSpeed() * mover_.AirTime() * 0.5f;
                SetState(BodyState::Air);
                TransitionNow(0.12f);
            }
            if (state_ == BodyState::Land) {
                float hold = Remap(mover_.LandingSpeed(), 4.0f, 11.0f, 0.16f, 0.5f);
                if (stateTime_ > hold) {
                    SetState(BodyState::Locomotion);
                    TransitionNow(0.14f);
                }
            }
            break;
        }
        case BodyState::Air: {
            airVel_ += (desired - airVel_) * Damp(tuning.airControl * 3.0f, dt) * (mag > 0.05f ? 1.0f : 0.15f);
            simVel_ = airVel_;
            simAcc_ = glm::vec3(0.0f);
            if (strafe) turnTo(YawOf(Flatten(in.aimDir)), tuning.aimTurnHalflife);
            else if (glm::length(airVel_) > 0.5f && mag > 0.05f) turnTo(YawOf(desired), tuning.turnHalflife * 2.0f);
            mover_.Move(airVel_, dt);
            airPeakY_ = std::max(airPeakY_, mover_.Feet().y);
            if (mover_.Grounded()) {
                SetState(BodyState::Land);
                TransitionNow(0.07f);
                HurtByLanding(std::sqrt(2.0f * 9.81f * std::max(airPeakY_ - mover_.Feet().y, 0.0f)));
                if (!Alive()) EnterRagdoll(nullptr);
            } else if (mover_.VerticalSpeed() < 0.0f && (airPeakY_ - mover_.Feet().y > tuning.bodyFallHeight ||
                                                         (airPeakY_ - mover_.Feet().y > tuning.bodyFallCommit && glm::length(Flatten(airVel_)) < tuning.bodyFallRun &&
                                                          LongDropBelow()))) {
                // A long drop: the body takes over (flails, braces, lands as it can), falling as
                // fast as real gravity has it after this height.
                // (As soon as the ground below is seen to be that far down: taken over only after
                // falling bodyFallHeight, a body dropping 2 m met the floor 0.2 m later, knees
                // already bent by the fall clip, 0.76 m of hips left to stop 6 m/s in. Not before it
                // has fallen bodyFallCommit: a jump across a gap between roofs is over the deep drop
                // too, on its way to the other side. Nor running: the run's stride puts the feet
                // ahead of the body and the trunk upright, as a person running off an edge lands;
                // taken over at the edge, the legs reaching ahead folded the hips in the air and the
                // trunk came down pitched 30 deg forward.)
                float real = -std::sqrt(2.0f * 9.81f * (airPeakY_ - mover_.Feet().y));
                EnterRagdoll(nullptr);
                // (The whole body at one speed, with no turn: the fall clip's moving limbs gave the
                // parts a spin that tipped the body back 60 deg/s in the air, with nothing to stop
                // it, and it came down on its feet leaning back 20 deg, the feet 0.6 m in front.)
                const glm::vec3 v = ragdoll_.ComVelocity();
                ragdoll_.SetVelocity(glm::vec3(v.x, v.y + real - mover_.VerticalSpeed(), v.z));
                body_.ResyncVelocity();
            }
            break;
        }
        case BodyState::Action:
        case BodyState::GetUp: {
            if (travMove_ >= 0) {
                UpdateTraverse(dt);
                break;
            }
            if (action_ == ActionKind::Turn && turn_ >= 0) {
                UpdateTurn(desired, mag, in.aim || in.fire, dt);
                break;
            }
            if (action_ == ActionKind::Punch && UpdatePunch(in, mag, dt)) break;  // the next punch, or the stick's gait
            float t0 = actionTime_;
            actionTime_ += dt * actionRate_;
            float end = actionClip_ ? actionClip_->duration : 0.0f;
            if (actionClip_) {
                Xform delta = actionClip_->RootDelta(std::min(t0, end), std::min(actionTime_, end));
                glm::quat q = YawQuat(yaw_);
                if (action_ == ActionKind::Punch) delta.pos *= punchLunge_;  // the step in fitted to the head punched
                mover_.Move(q * delta.pos / dt, dt);
                yaw_ = WrapAngle(yaw_ + YawOfQuat(delta.rot));
                simVel_ = Flatten(mover_.Velocity());
            }
            simAcc_ = glm::vec3(0.0f);
            // Leave a little before the end so the last pose blends into locomotion while moving.
            float out = state_ == BodyState::GetUp ? 0.12f : 0.18f;
            if (!actionClip_ || actionTime_ >= end - out) {
                if (state_ == BodyState::GetUp) {
                    // Got up off the ground the feet are where getting up left them, split as no
                    // one stands at ease: they come under the body, as after picking something up.
                    rehomeFeet_ = true;
                    // The ALS get-ups end crouched (the head at 0.93 m): handed to the idle there,
                    // the body sprang up the rest in 0.4 s, the head at up to 1.9-3.0 m/s, a hop.
                    // Handed to the crouch, it stands up out of it as out of any crouch.
                    if (actionClip_ && EndsCrouched(*actionClip_)) crouchAlpha_ = 1.0f, crouchVel_ = 0.0f, riseOffGround_ = true;
                }
                action_ = ActionKind::None;
                SetState(BodyState::Locomotion);
                TransitionNow(0.16f);
            }
            break;
        }
        default: break;
    }
    if (!animFacing) simYaw_ = yaw_;
}

// --------------------------------------------------------------------------------------------
// Physical reactions
// --------------------------------------------------------------------------------------------
void Character::OnHit(const HitInfo& hit) {
    if (state_ == BodyState::Vehicle) {
        // Belted in: hurt, but only death takes someone out of the seat.
        Hurt(hit.damage);
        if (health_ <= 0.0f) EjectFromCar(hit.dir * std::max(hit.impulse, 60.0f));
        return;
    }
    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead) {
        if (ragdoll_.Simulated() && !hit.physical) ragdoll_.ApplyHit(hit.part, hit.dir * hit.impulse, hit.point);
        body_.OnHit(hit.part, hit.point, hit.dir * hit.impulse, hit.bullet ? 0.15f : Saturate(hit.impulse / (tuning.ragdollImpulse * 3.0f)),
                    hit.bullet || hit.damage > 0.0f, hit.bullet);
        Hurt(hit.damage);
        if (health_ <= 0.0f) {
            SetState(BodyState::Dead);
            body_.Kill();
        }
        return;
    }
    Hurt(hit.damage);
    if (tuning.hitSprings) {
        // Torque that tips the body along the hit direction, as seen in character space.
        glm::vec3 d    = glm::conjugate(YawQuat(yaw_)) * hit.dir;
        glm::vec3 axis = glm::cross(kUp, SafeNormalize(Flatten(d), kFwd));
        float     k    = hit.impulse * 0.11f * tuning.flinchScale;
        bool      head = hit.part == Ragdoll::Head;
        bool      arm  = Ragdoll::IsArm(hit.part);
        bool      leg  = Ragdoll::IsLeg(hit.part);
        // A hit off the body's axis also twists it.
        glm::vec3 r     = glm::conjugate(YawQuat(yaw_)) * (hit.point - ChestWorld());
        float     twist = glm::cross(Flatten(r), Flatten(d)).y * hit.impulse * 0.35f * tuning.flinchScale;
        hitSpineVel_ += axis * (k * (head ? 0.5f : leg ? 0.35f : 1.0f)) + kUp * twist;
        hitHeadVel_ += axis * (k * (head ? 2.2f : 0.8f));
        if (arm) {
            int s = Ragdoll::SideOf(hit.part);
            hitArmVel_[s] += axis * (k * 2.5f);
        }
        hitHipsVel_ += Flatten(d) * (hit.impulse * 0.012f * tuning.flinchScale * (leg ? 1.8f : 1.0f));
    }
    if (hit.bullet) {
        flinchClip_ = anims_->Get(hit.part == Ragdoll::Head ? "hit_head" : "hit_chest");
        flinchTime_ = flinchClip_ ? 0.0f : -1.0f;
    }
    // A bullet is a small, fast push: it takes a lot to topple someone. A heavy object carries
    // its momentum into the whole body and knocks people over much sooner.
    float threshold = hit.bullet ? tuning.ragdollImpulse : tuning.ragdollImpulse * 0.42f;
    // How much the hit stuns (0..1): a shove or a crate leaves the legs their strength, it is the
    // push itself that has to be stepped out of.
    float severity = hit.bullet ? 0.15f : Saturate(hit.impulse / (tuning.ragdollImpulse * 3.0f));
    if (hit.physical && !hit.bullet) {
        // Seen coming: the body is handed to the physics before the object lands, and the
        // collision does the rest. A light thing is left to bounce off (the flinch above).
        if (hit.impulse >= tuning.physicalImpulse || health_ <= 0.0f) EnterRagdoll(&hit, severity);
        return;
    }
    if (hit.impulse >= threshold || health_ <= 0.0f) EnterRagdoll(&hit, severity);
    else if (!hit.bullet && hit.impulse >= tuning.staggerImpulse) EnterRagdoll(&hit, severity);
    // A bullet does not push anyone over, it wounds: a leg that is shot stops carrying the body, a
    // shot in the trunk staggers it. The body goes physical and deals with that (the wounded
    // part's muscles give, see ActiveBody::OnHit). So does an arm: it is thrown back and then held.
    else if (hit.bullet && hit.part != Ragdoll::Head) {
        if (tuning.bulletShock <= 0.0f) {
            EnterRagdoll(&hit, severity);
        } else {
            // (Someone who is played: one round is flinched at and run on from; a string of them, or
            // a couple in the legs, is what takes the feet from under them.)
            shock_ += hit.impulse * (Ragdoll::IsLeg(hit.part) ? 1.6f : Ragdoll::IsArm(hit.part) ? 0.5f : 1.0f);
            if (shock_ >= tuning.bulletShock) {
                shock_ = 0.0f;
                EnterRagdoll(&hit, severity);
            }
        }
    }
}

void Character::Push(int part, const glm::vec3& impulse, const glm::vec3& point) {
    HitInfo hit;
    hit.part    = part;
    hit.point   = point;
    hit.dir     = SafeNormalize(impulse, Forward());
    hit.impulse = glm::length(impulse);
    hit.bullet  = false;
    hit.damage  = 0.0f;
    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead) {
        OnHit(hit);
        return;
    }
    EnterRagdoll(&hit, Saturate(hit.impulse / (tuning.ragdollImpulse * 3.0f)));
}

void Character::ForceRagdoll(const glm::vec3& impulse) {
    HitInfo hit;
    hit.part    = Ragdoll::Torso;
    hit.point   = ChestWorld();
    hit.dir     = SafeNormalize(impulse, Forward());
    hit.impulse = glm::length(impulse);
    hit.bullet  = false;
    EnterRagdoll(&hit);
}

// The slung gun while the body is down: a rigid body of its own, joined at its rear swivel to the
// chest by a ball joint whose cone (35 degrees each way about its lie, a little twist) is what the
// strap allows. It lands on the ground and on the body (not on the chest it hangs from, which it
// rests against), so a body falling on its back rolls off it, never through it. Up again, it is
// eased from where it lies back onto the strap.
void Character::SlingPhysics(bool on) {
    auto& phys  = host_->Physics();
    if (!on) {
        if (slingJoint_ < 0) return;
        phys.RemoveConstraint(slingJoint_);
        slingJoint_ = -1;
        if (rifleProp_ < 0) return;
        Prop&       p    = host_->Props()[rifleProp_];
        const Xform pose = phys.GetPose(p.body);
        phys.SetKinematic(p.body, true);
        phys.SetLayer(p.body, Layer::Held, 0);
        p.attachFrom = pose;
        p.attachT    = 0.0f;
        return;
    }
    if (slingJoint_ >= 0 || rifleProp_ < 0 || equipped_ == WeaponKind::Rifle || !sling_.Ready() || sling_.For() != sk_) return;
    const int torso = ragdoll_.Parts().size() > Ragdoll::Torso ? ragdoll_.Parts()[Ragdoll::Torso].body : -1;
    if (torso < 0) return;
    Prop&       p   = host_->Props()[rifleProp_];
    const Xform gun = phys.GetPose(p.body);
    // The joint's frames: on the gun at the rear swivel, X along the gun's hang (swivel to its
    // centre of mass); on the chest the same frame where the gun lies at rest.
    const glm::vec3 hang = SafeNormalize(Sling::CentreOfMass() - Sling::RearSwivel(), -kFwd);
    const Xform     onGun{Sling::RearSwivel(), FromTo(glm::vec3(1.0f, 0.0f, 0.0f), hang)};
    const Xform     rest = sling_.Trunk(World(), globals_) * sling_.RestBind();
    const Xform     onChest = phys.GetPose(torso).Inverse() * (rest * onGun);
    phys.SetKinematic(p.body, false, p.def.mass);
    phys.SetLayer(p.body, Layer::Prop, Layer::Static | Layer::Ragdoll | Layer::Vehicle);
    phys.IgnorePair(p.body, torso, true);
    phys.SetPose(p.body, gun);
    phys.SetVelocity(p.body, ragdoll_.ComVelocity(), glm::vec3(0.0f));
    JointDesc d;
    d.swingY = d.swingZ = Radians(35.0f);
    d.twistLo = Radians(-15.0f), d.twistHi = Radians(15.0f);
    slingJoint_ = phys.AddJoint(torso, p.body, onChest, onGun, d);
}

void Character::EnterRagdoll(const HitInfo* hit, float severity) {
    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead) return;
    if (state_ == BodyState::Vehicle) LeaveCar(true);
    carPhase_ = CarPhase::None;
    // Hands let go of everything that is not a weapon; the dead let go of that too.
    if (twoHand_ >= 0) ReleaseProp(twoHand_, glm::vec3(0.0f), glm::vec3(0.0f));
    for (int s = 0; s < 2; ++s) {
        if (item_[s] >= 0) ReleaseProp(item_[s], glm::vec3(0.0f), glm::vec3(0.0f));
    }
    if (health_ <= 0.0f) {
        if (pistolProp_ >= 0) ReleaseProp(pistolProp_, glm::vec3(0.0f), glm::vec3(0.0f));
        if (rifleProp_ >= 0) ReleaseProp(rifleProp_, glm::vec3(0.0f), glm::vec3(0.0f));
    }
    reachProp_  = -1;
    reachTouch_ = false;
    sipT_       = -1.0f;
    drawT_      = -1.0f;
    equipGoal_  = equipped_;
    throwTime_  = -1.0f;
    EndReload();
    dryTime_    = -1.0f;
    autoReload_ = -1.0f;
    action_     = ActionKind::None;
    const bool pullingUp = Traversal().active && Traversal().kind != TraverseKind::Hurdle;
    CancelTraverse();
    // The pose the body was drawn in at the moment of impact (aiming, carrying, reaching: what the
    // physical parts were following): the muscles start from it.
    ragdollTarget_ = pose_;
    for (int b = 0; b < sk_->Count(); ++b) {
        const int p                 = (*sk_)[b].parent;
        ragdollTarget_.local[b].rot = p < 0 ? globals_[b].rot : glm::normalize(glm::conjugate(globals_[p].rot) * globals_[b].rot);
    }
    ComputeGlobals(*sk_, ragdollTarget_, ragdollTargetGlobals_);
    mover_.SetEnabled(false);
    ragdoll_.Activate();
    if (pullingUp) {
        // Hit part of the way up, the arms stop pulling and push off the edge: the body drops back
        // the way it came. (Carried on at the clip's speed it went on up and over the top; dropped
        // straight down it raked its head and chest down the face.)
        const glm::vec3 v    = ragdoll_.ComVelocity();
        const glm::vec3 fwd  = Forward();
        const glm::vec3 side = Flatten(v) - fwd * glm::dot(v, fwd);
        glm::vec3       want = side * 0.3f - fwd * 0.75f;
        want.y               = std::min(v.y, 0.2f);
        // (And no turn: the clip's swinging limbs would roll it over in the air, where nothing
        // can stop a turn.)
        ragdoll_.SetVelocity(want);
    }
    if (hit && !hit->physical) ragdoll_.ApplyHit(hit->part, hit->dir * hit->impulse, hit->point);
    // The nervous system takes the body: it tries to keep its feet, or to fall well.
    body_.Start(yaw_, health_ > 0.0f, &ragdollTarget_);
    lastBodyMode_ = body_.Mode();
    airFall_      = false;
    if (hit) body_.OnHit(hit->part, hit->point, hit->dir * hit->impulse, severity, hit->bullet || hit->damage > 0.0f, hit->bullet);
    ragdollTime_ = 0.0f;
    settleTime_  = 0.0f;
    riseTime_    = -1.0f;
    bodyAsleep_  = false;
    SetState(health_ > 0.0f ? BodyState::Ragdoll : BodyState::Dead);
}

void Character::UpdateRagdoll(float dt) {
    ragdollTime_ += dt;
    // The dead lie still for good: once the body has come to rest it sleeps (no muscles, nothing
    // solved) until something touches it. Eight bodies left awake on the floor cost three times
    // the whole rest of a simulation step.
    if (bodyAsleep_) {
        if (ragdoll_.Asleep()) return;
        bodyAsleep_ = false;  // shot, hit, run over: it moves again
        ragdoll_.KeepAwake();
        settleTime_ = 0.0f;
    }
    if (state_ == BodyState::Dead && ragdollTime_ > 2.5f && settleTime_ > 1.5f) {
        ragdoll_.Sleep();
        bodyAsleep_ = true;
        return;
    }
    if (!body_.Active()) body_.Start(yaw_, health_ > 0.0f);
    body_.tuning.tone = tuning.muscleStrength;  // (it was kept in a number nothing read: the slider did nothing)
    body_.Update(dt);
    // Touch-down after a long fall: the landing hurts by how fast it was. (At the first touch, not
    // as the body leaves the airborne behaviour: one about to come down pitched over puts its hands
    // out a quarter of a second early, and hurt then, at the speed it had then, a shove off the 10 m
    // tower left 33 hp.)
    if (body_.Mode() == BodyMode::Airborne) airFall_ = true;
    bool touched = false;
    for (int p = 0; p < Ragdoll::PartCount; ++p) touched = touched || body_.State().touching[p] || body_.State().supported[p];
    if (airFall_ && body_.Mode() != BodyMode::Airborne && (touched || body_.Mode() == BodyMode::Balance) && Alive()) {
        airFall_ = false;
        HurtByLanding(body_.State().impactSpeed);
        if (!Alive()) {
            SetState(BodyState::Dead);
            body_.Kill();
        }
    }
    lastBodyMode_ = body_.Mode();
    ragdoll_.ClampSpeeds(14.0f, 22.0f);
    ragdoll_.ReadPose(*sk_, World(), pose_);
    if (state_ == BodyState::Dead) RelaxFingers(dt);
    ComputeGlobals(*sk_, pose_, globals_);
    debug_.muscle = body_.State().strength;
    settleTime_   = ragdoll_.MaxSpeed() < 0.4f ? settleTime_ + dt : 0.0f;
    if (state_ != BodyState::Ragdoll) return;
    // Limp in water too deep to stand in: once the worst is over, swimming again (there is no
    // bottom to get up off).
    if (RecoverIntoWater()) return;
    if (body_.WantsAnimation() || (body_.Mode() == BodyMode::Balance && ragdollTime_ > 9.0f)) {
        RecoverFromPhysics();
        return;
    }
    if (riseTime_ < 0.0f && ((ragdollTime_ > 1.0f && body_.Resting(tuning.getUpDelay)) || ragdollTime_ > 9.0f)) {
        // Lying still: get ready. The body first takes, physically, the pose the get-up clip starts
        // in: the clip for how it lies (on its back, face down), laid over it.
        glm::vec3   at(0.0f);
        const Clip* clip = ChooseGetUp(riseYaw_, at);
        if (!clip || body_.Mode() != BodyMode::Ground) {
            StartGetUp();
            return;
        }
        Pose first;
        clip->Sample(0.0f, first, *sk_);
        ComputeGlobals(*sk_, first, riseGlobals_);
        riseClip_ = clip;
        riseTime_ = 0.0f;
    }
    if (riseTime_ >= 0.0f) {
        if (body_.Mode() != BodyMode::Ground) {
            riseTime_ = -1.0f;  // knocked about again
            riseClip_ = nullptr;
            return;
        }
        riseTime_ += dt;
        float off = body_.MatchPose(YawQuat(riseYaw_), riseGlobals_);
        if ((riseTime_ > 0.4f && off < 0.30f && ragdoll_.MaxSpeed() < 1.0f) || riseTime_ > 1.8f) StartGetUp();
    }
}

bool Character::LongDropBelow() const {
    // The ground under the feet (what a body lands on: the level, props, vehicles), and how far it
    // is below the highest point of the jump or the edge stepped off.
    const glm::vec3 feet = mover_.Feet();
    RayHit          g;
    if (!host_->Physics().Raycast(feet + kUp * 0.1f, feet - kUp * 40.0f, g, Layer::Static | Layer::Prop | Layer::Vehicle)) return true;
    return airPeakY_ - g.point.y > tuning.bodyFallHeight;
}

void Character::HurtByLanding(float speed) {
    float k = Saturate((speed - tuning.fallHurtSpeed) / std::max(tuning.fallDeathSpeed - tuning.fallHurtSpeed, 0.1f));
    if (k <= 0.0f) return;
    Hurt(k >= 1.0f ? std::max(health_, tuning.maxHealth) : tuning.maxHealth * k * std::sqrt(k));
}

void Character::Hurt(float amount) {
    if (tuning.god && amount > 0.0f) return;
    if (amount > 0.0f) sinceHurt_ = 0.0f;
    health_ -= amount;
    if (tuning.immortal) health_ = std::max(health_, kImmortalFloor);
}

// An immortal on its feet heals back to full, a while after the last hit.
void Character::Heal(float dt) {
    sinceHurt_ += dt;
    shock_ *= std::exp(-dt / 1.0f);
    if (!tuning.immortal || health_ >= tuning.maxHealth || sinceHurt_ < tuning.healDelay) return;
    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead || state_ == BodyState::GetUp) return;
    health_ = std::min(health_ + tuning.healRate * dt, tuning.maxHealth);
}

namespace {

// The joints two get-up poses are compared by, and how much each counts. (The trunk counts most:
// how it lies is what the clip must start from; the limbs are taken to their places physically
// before the clip begins, the hands and feet the most loosely.)
std::vector<std::pair<int, float>> GetUpJoints(const HumanoidMap& m) {
    std::vector<std::pair<int, float>> j = {{m.hips, 3.0f},        {m.chest, 3.0f},       {m.head, 1.5f},    {m.upperArm[0], 1.0f}, {m.upperArm[1], 1.0f},
                                            {m.lowerArm[0], 0.7f}, {m.lowerArm[1], 0.7f}, {m.hand[0], 0.4f}, {m.hand[1], 0.4f},     {m.thigh[0], 1.0f},
                                            {m.thigh[1], 1.0f},    {m.calf[0], 0.7f},     {m.calf[1], 0.7f}, {m.foot[0], 0.4f},     {m.foot[1], 0.4f}};
    j.erase(std::remove_if(j.begin(), j.end(), [](const auto& e) { return e.first < 0; }), j.end());
    return j;
}

// The turn about the vertical and the shift along the ground that lay the points a over b best
// (R a + shift near b), by weighted least squares; returns how near they come (m, root mean
// square). Each set about its weighted centre, the turn has a closed form: the one maximising the
// sum of w b.Ra over the ground plane.
float LayOver(const std::vector<glm::vec3>& a, const std::vector<glm::vec3>& b, const std::vector<float>& w, float& yaw, glm::vec3& shift) {
    float     wsum = 0.0f;
    glm::vec3 ca(0.0f), cb(0.0f);
    for (size_t i = 0; i < a.size(); ++i) ca += w[i] * a[i], cb += w[i] * b[i], wsum += w[i];
    if (wsum <= 0.0f) return -1.0f;
    ca /= wsum;
    cb /= wsum;
    float C = 0.0f, S = 0.0f;
    for (size_t i = 0; i < a.size(); ++i) {
        const glm::vec3 p = a[i] - ca, d = b[i] - cb;
        C += w[i] * (d.x * p.x + d.z * p.z);
        S += w[i] * (d.x * p.z - d.z * p.x);
    }
    // (Both signs tried: whichever way YawQuat turns, the right one fits better.)
    float best = 1e30f;
    for (float th : {std::atan2(S, C), -std::atan2(S, C)}) {
        const glm::quat R = YawQuat(th);
        const glm::vec3 s = cb - R * ca;
        float           err = 0.0f;
        for (size_t i = 0; i < a.size(); ++i) {
            const glm::vec3 e = R * a[i] + s - b[i];
            err += w[i] * glm::dot(e, e);
        }
        if (err < best) best = err, yaw = WrapAngle(th), shift = s;
    }
    return std::sqrt(best / wsum);
}

}  // namespace

float Character::FitGetUp(const Clip& clip, float& yaw, glm::vec3& at) const {
    const auto         joints = GetUpJoints(sk_->Map());
    Pose               first;
    std::vector<Xform> g;
    clip.Sample(0.0f, first, *sk_);
    ComputeGlobals(*sk_, first, g);
    const Xform            W = World();
    std::vector<glm::vec3> a, b;
    std::vector<float>     w;
    for (const auto& [j, k] : joints) {
        a.push_back(g[static_cast<size_t>(j)].pos);
        b.push_back(W.Apply(globals_[static_cast<size_t>(j)].pos));
        w.push_back(k);
    }
    glm::vec3   shift(0.0f);
    const float rms = LayOver(a, b, w, yaw, shift);
    if (rms >= 0.0f) at = glm::vec3(shift.x, at.y, shift.z);
    return rms;
}

const Clip* Character::ChooseGetUp(float& yaw, glm::vec3& at, float* fit) const {
    const Clip* chosen = nullptr;
    float       nearest = 1e30f;
    // Every get-up the set has ("getup", "getup_back", "getup_front", "getup_left", ...).
    for (const AnimSlot& slot : anims_->Slots()) {
        if (slot.name != "getup" && slot.name.rfind("getup_", 0) != 0) continue;
        const Clip* c = slot.clip.get();
        if (!c) continue;
        float     y = yaw;
        glm::vec3 p = at;
        const float f = FitGetUp(*c, y, p);
        if (f >= 0.0f && f < nearest) nearest = f, chosen = c, yaw = y, at = p;
    }
    if (fit) *fit = chosen ? nearest : -1.0f;
    return chosen;
}

// Whether a clip ends with the head lower than a crouch leaves it, or near: no one stands so.
bool Character::EndsCrouched(const Clip& clip) const {
    const int head = sk_->Map().head;
    if (head < 0) return false;
    Pose               last;
    std::vector<Xform> g;
    clip.Sample(clip.duration, last, *sk_);
    ComputeGlobals(*sk_, last, g);
    // (Standing, the head is at about 0.95 of its height in the bind pose; crouched, about 0.7.)
    return g[static_cast<size_t>(head)].pos.y < 0.8f * (*sk_)[head].bindGlobal.pos.y;
}

glm::vec3 Character::RoomToStand(const glm::vec3& feet, const glm::vec3& from) const {
    // A capsule put back inside a wall, a crate or a car is pushed out of it by the mover over the
    // next ticks, the body seen to slide across, and the props it was put into are shoved away. The
    // spot itself first, then rings round it 5 cm apart, nearest first: the body is then drawn from
    // where it lies to the capsule over the blend, whatever the distance.
    const auto& phys = host_->Physics();
    float       best = mover_.Penetration(feet);
    if (best < 0.01f) return feet;
    glm::vec3   at = feet;
    for (int ring = 1; ring <= 12; ++ring) {
        const float r = 0.05f * static_cast<float>(ring);
        for (int k = 0; k < 16; ++k) {
            const float a = kTwoPi * static_cast<float>(k) / 16.0f;
            glm::vec3   p = feet + glm::vec3(std::sin(a), 0.0f, std::cos(a)) * r;
            // On the same ground (not up on the crate beside it) ...
            RayHit g;
            if (!phys.Raycast(p + kUp * 0.5f, p - kUp * 1.0f, g, Layer::Static | Layer::Walkway) || g.normal.y < 0.7f || std::abs(g.point.y - feet.y) > 0.25f) continue;
            p.y = g.point.y;
            // ... and not through a wall from where the body is.
            RayHit wall;
            if (phys.Raycast(from, glm::vec3(p.x, from.y, p.z), wall, Layer::Static | Layer::Vehicle)) continue;
            const float pen = mover_.Penetration(p);
            if (pen < 0.01f) return p;
            if (pen < best) best = pen, at = p;
        }
    }
    return at;
}

void Character::RecoverFromPhysics() {
    auto&     phys = host_->Physics();
    glm::vec3 feet = 0.5f * (ragdoll_.PartPose(Ragdoll::FootL).pos + ragdoll_.PartPose(Ragdoll::FootR).pos);
    RayHit    ground;
    if (phys.Raycast(feet + kUp * 0.5f, feet - kUp * 1.5f, ground, Layer::Static | Layer::Prop | Layer::Vehicle)) feet = ground.point;
    feet = RoomToStand(feet, ragdoll_.BoneWorld(Ragdoll::Pelvis).pos);
    mover_.SetEnabled(true);
    mover_.Teleport(feet);
    yaw_    = body_.FacingYaw();
    yawVel_ = 0.0f;
    simVel_ = simAcc_ = glm::vec3(0.0f);
    // The pose the body is in, seen from where the character now stands: the animation blends from it.
    ragdoll_.ReadPose(*sk_, World(), pose_);
    prevPose_     = pose_;
    prevPrevPose_ = pose_;
    ragdoll_.Deactivate();
    body_.Stop();
    for (auto& f : foot_) f = FootState{};
    pelvisOffset_ = pelvisVel_ = 0.0f;
    hitSpine_ = hitSpineVel_ = hitHead_ = hitHeadVel_ = hitHips_ = hitHipsVel_ = glm::vec3(0.0f);
    SetState(BodyState::Locomotion);
    TransitionNow(0.5f);
}

void Character::StartGetUp() {
    auto& phys = host_->Physics();
    Xform pelvis = ragdoll_.BoneWorld(Ragdoll::Pelvis);
    Xform head   = ragdoll_.BoneWorld(Ragdoll::Head);
    RayHit ground;
    riseTime_ = -1.0f;

    // The clip chosen as the body got ready (or chosen now), laid over the body as it lies now:
    // the character turned and stood so that the clip's first pose comes over the body's (the
    // blend then neither drags it across the floor nor turns it about).
    float       yaw  = yaw_;
    glm::vec3   feet = pelvis.pos;
    const Clip* clip = riseClip_;
    float       fit  = -1.0f;
    if (clip) fit = FitGetUp(*clip, yaw, feet);
    else clip = ChooseGetUp(yaw, feet, &fit);
    riseClip_         = nullptr;
    debug_.getUpClip = clip ? clip->name : "";
    debug_.getUpFit  = fit;
    feet.y           = pelvis.pos.y;
    (void)head;
    if (phys.Raycast(feet + kUp * 0.3f, feet - kUp * 2.0f, ground, Layer::Static)) feet = ground.point;
    feet = RoomToStand(feet, pelvis.pos);
    mover_.SetEnabled(true);
    mover_.Teleport(feet);
    yaw_    = yaw;
    yawVel_ = 0.0f;
    // Re-express the ragdoll pose in the new character frame so the blend starts from it.
    ragdoll_.ReadPose(*sk_, World(), pose_);
    prevPose_     = pose_;
    prevPrevPose_ = pose_;
    ragdoll_.Deactivate();
    body_.Stop();
    for (auto& f : foot_) f = FootState{};
    pelvisOffset_ = pelvisVel_ = 0.0f;
    footIKWeight_ = 0.0f;
    hitSpine_ = hitSpineVel_ = hitHead_ = hitHeadVel_ = hitHips_ = hitHipsVel_ = glm::vec3(0.0f);
    if (clip) {
        actionClip_ = clip;
        actionTime_ = 0.0f;
        actionRate_ = 1.0f;
        action_     = ActionKind::None;
        SetState(BodyState::GetUp);
        TransitionNow(0.26f);
    } else {
        SetState(BodyState::Locomotion);
        TransitionNow(0.3f);
    }
}

// --------------------------------------------------------------------------------------------
// Update
// --------------------------------------------------------------------------------------------
void Character::Update(const CharacterInput& inRaw, float dt) {
    if (dt <= 0.0f) return;
    if (anims_->Version() != animVersion_) Rebind();
    stateTime_ += dt;
    prevGlobals_ = globals_;
    Heal(dt);
    // Dead on its feet (its health taken by something that was not a blow: a rule of the game, a
    // test): it falls. Nobody stands there dead.
    if (health_ <= 0.0f && state_ != BodyState::Ragdoll && state_ != BodyState::Dead) EnterRagdoll(nullptr, 1.0f);

    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead) {
        UpdateRagdoll(dt);
        if (state_ != BodyState::GetUp) {
            UpdateAttachments(dt);
            UpdateMetrics(dt);
            return;
        }
    }

    if (state_ == BodyState::Vehicle) {
        UpdateVehicle(inRaw, dt);
        if (state_ == BodyState::Vehicle) {
            ragdoll_.DriveKinematic(World(), globals_, dt);
            UpdateAttachments(dt);
        }
        return;
    }
    // Getting into a car starts as a walk to its door, with the stick taken over.
    if (inRaw.vehicle && carPhase_ == CarPhase::None && (state_ == BodyState::Locomotion || state_ == BodyState::Land)) StartEnterCar();
    const CharacterInput steered = carPhase_ == CarPhase::Approach ? ApproachCar(inRaw, dt) : inRaw;
    if (state_ == BodyState::Vehicle) return;  // arrived this tick: the sequence starts on the next one
    // Into the water and out of it (CharacterSwim.cpp). Swimming, the hands are for swimming: no
    // weapon up, nothing fired or picked up, no crouch, no cover.
    UpdateWater(steered, dt);
    CharacterInput in = steered;
    if (state_ == BodyState::Swim) {
        in.aim = in.fire = in.blindFire = in.crouch = in.dropAim = false;
        in.interact = in.drop = in.throwItem = in.reload = in.cover = false;
        in.equip     = -1;
        in.coverHold = -1;
    }

    UpdateIntent(in, dt);
    if (state_ == BodyState::Ragdoll || state_ == BodyState::Dead) return;  // a hit can arrive through input-driven events
    UpdateMotion(in, dt);

    Pose& anim = scratch_;
    EvaluateBase(dt, anim);
    // The upper-body layers are masked from the spine up: whatever they do, the legs must come
    // out exactly as the locomotion left them (measured, so a wrong mask shows up in the tests).
    const auto& hm          = sk_->Map();
    const int   legBones[7] = {hm.hips, hm.thigh[kLeft], hm.calf[kLeft], hm.foot[kLeft], hm.thigh[kRight], hm.calf[kRight], hm.foot[kRight]};
    glm::quat   legsBefore[7];
    for (int i = 0; i < 7; ++i) legsBefore[i] = anim.local[static_cast<size_t>(legBones[i])].rot;
    EvaluateUpper(in, dt, anim);
    metrics_.upperLeak = 0.0f;
    if (reachWeight_ <= 0.01f) {  // reaching down folds the whole body on purpose
        for (int i = 0; i < 7; ++i) {
            float d            = std::min(1.0f, std::abs(glm::dot(legsBefore[i], anim.local[static_cast<size_t>(legBones[i])].rot)));
            metrics_.upperLeak = std::max(metrics_.upperLeak, Degrees(2.0f * std::acos(d)));
        }
    }
    // The gun arm's own swing (a pistol by the side, freeArm_) is the base clip's arm, laid on after
    // the inertializer: over a switch it is eased here, as the pose is. (Matched, the base is one
    // clip and then another, not a blend sliding over: the arm went 74 degrees in the tick a jog
    // became its stop.)
    if (freeArmShown_.size() != freeArm_.size()) {
        freeArmOff_.assign(freeArm_.size(), kQuatIdentity);
    } else {
        const float keep = std::exp(-0.69314718f * dt / std::max(freeArmHl_, 1e-3f));
        for (size_t i = 0; i < freeArm_.size(); ++i) {
            if (pendingTransition_ > 0.0f) freeArmOff_[i] = glm::normalize(freeArmShown_[i] * glm::conjugate(freeArm_[i].second));
            else freeArmOff_[i] = glm::slerp(kQuatIdentity, freeArmOff_[i].w < 0.0f ? -freeArmOff_[i] : freeArmOff_[i], keep);
        }
        if (pendingTransition_ > 0.0f) freeArmHl_ = pendingTransition_;
    }
    freeArmShown_.resize(freeArm_.size());
    for (size_t i = 0; i < freeArm_.size(); ++i) freeArmShown_[i] = freeArm_[i].second = glm::normalize(freeArmOff_[i] * freeArm_[i].second);
    if (pendingTransition_ > 0.0f) {
        inertial_.Transition(prevPose_, prevPrevPose_, anim, dt, pendingTransition_);
        pendingTransition_ = 0.0f;
    }
    inertial_.Apply(anim, dt);
    CoverClear(anim);
    prevPrevPose_ = prevPose_;
    prevPose_     = anim;

    pose_ = anim;
    ApplyProcedural(in, dt);
    JumpHandOver(dt);
    PunchAim(dt);
    ragdoll_.DriveKinematic(World(), globals_, dt);
    PunchContact();
    UpdateAttachments(dt);
    UpdateMetrics(dt);
}

}  // namespace loco
