// CharacterSwim.cpp - swimming: into deep water and out of it, the body floating, diving and coming
// up, and the swimming clips (the swim_* slots).
//
// The capsule feels the water (ICharacterHost::WaterAt) as a body in water does:
//   - On top it floats with the head out, its feet's point swimFloat under the surface: there a
//     body treading water weighs nothing. Higher, less of it is held up (the shoulders come out)
//     and it sinks back; lower, the head goes under and its own lift brings it up again.
//   - All under, it is a little lighter than the water (swimLift, the air in the chest): let go of,
//     it comes up, slowly.
//   - The water's drag grows with the square of the speed: a fall into it is braked hard, goes on
//     under for a while and comes up again; a body let go of glides and stops.
//   - The strokes take it where the stick asks: on top along the surface, under where the camera
//     points, and up or down with the keys (CharacterInput::swimUp / swimDown).
#include "character/Character.h"

namespace loco {

namespace {

// m/s^2 up (+) on a body whose feet's point is `d` under the surface, floating at `floatAt`. Over
// the float depth the shoulders come out: what is no longer held up pulls it back down (80 kg with
// some 0.1 m^2 of itself across the surface there: 12 m/s^2 a metre). Under it, the head going
// under adds its own lift (some 4.5 l) over the 0.2 m it takes to go under, and then the whole
// body's spare lift is all there is.
float Buoyancy(float d, float floatAt, float lift) {
    const float off = d - floatAt;
    if (off >= 0.0f) return std::min(lift, off * lift / 0.2f);
    return std::max(-9.81f, 12.0f * off);
}

constexpr float kDragLin     = 1.2f;   // 1/s: the water's drag on a body going slowly
constexpr float kDragSq      = 0.5f;   // 1/m: ... and as its speed's square (a fall braked)
constexpr float kSurfaceDamp = 3.0f;   // 1/s more at the surface: the bob makes waves
constexpr float kStroke      = 0.35f;  // s: the strokes bring the speed to the one asked for
constexpr float kGlide       = 0.7f;   // s: let go of, it glides on and slows
constexpr float kEnterDepth  = 0.95f;  // m of water over the feet (the hips under) where it starts to swim
constexpr float kPelvis      = 1.0f;   // m: the hips over the feet's point in the swimming clips

// The swimming clips by gait: on top idle (treading water), slow, swimming, sprinting; under, still
// and moving.
const char* const kSwimSlots[6] = {"swim_idle", "swim_walk", "swim_run", "swim_sprint", "swim_dive_idle", "swim_dive_run"};

// The whole body tipped about its hips by `pitch` (rad, up +): the root's own frame turned about
// them, the rest follows.
void TipBody(const Skeleton& sk, Pose& p, float pitch, std::vector<Xform>& g) {
    if (std::abs(pitch) < 1e-3f) return;
    ComputeGlobals(sk, p, g);
    const glm::vec3 pivot = g[static_cast<size_t>(sk.Map().hips)].pos;
    const glm::quat q     = glm::angleAxis(-pitch, glm::vec3(1.0f, 0.0f, 0.0f));
    Xform&          r     = p.local[static_cast<size_t>(sk.Root())];
    r.pos                 = pivot + q * (r.pos - pivot);
    r.rot                 = glm::normalize(q * r.rot);
}

}  // namespace

void Character::UpdateWater(const CharacterInput& in, float dt) {
    (void)in;
    (void)dt;
    waterOn_ = false;
    if (!tuning.swimming || !host_) return;
    const bool afloat = state_ == BodyState::Locomotion || state_ == BodyState::Land || state_ == BodyState::Air || state_ == BodyState::JumpStart || state_ == BodyState::Swim;
    if (!afloat) return;
    const glm::vec3 feet    = mover_.Feet();
    float           surface = 0.0f, bottom = -1e9f;
    // (Swimming, the bottom is looked for from the hips down: from over the surface, a pier over
    // the body was the bottom, and it stood up on it.)
    waterOn_ = host_->WaterAt(feet + kUp * (state_ == BodyState::Swim ? kPelvis : 0.3f), surface, bottom);
    if (!waterOn_) {
        if (state_ == BodyState::Swim) LeaveSwim("out of the water", false);
        return;
    }
    waterSurface_    = surface;
    waterBottom_     = bottom;
    const float deep = surface - bottom;   // how deep the water is there
    const float d    = surface - feet.y;   // the feet's point under the surface
    if (state_ != BodyState::Swim) {
        // In where the bottom is too deep to stand on with the head out, once the hips are under:
        // jumped or fallen in, or walked out until the bottom went that deep.
        if (deep >= tuning.swimDeep && d >= kEnterDepth) EnterSwim(state_ == BodyState::Air ? "fell in" : "walked in");
        return;
    }
    // Out where it can stand with the head out: on top, or under and down on that bottom.
    if (deep < tuning.swimStand && (!swim_.under || mover_.TouchedBelow() || d < tuning.swimFloat + 0.3f)) LeaveSwim("stood up", true);
}

void Character::EnterSwim(const char* how) {
    const bool fell = state_ == BodyState::Air;
    // The speed it comes in at. A fall: what real gravity gives for the drop, not the game's
    // snappier one the capsule falls by, so that the water brakes it as it would a body.
    glm::vec3 v = mover_.Velocity();
    if (fell) v = glm::vec3(airVel_.x, v.y * std::sqrt(9.81f / std::max(-mover_.Config().gravity, 1.0f)), airVel_.z);
    else v = glm::vec3(simVel_.x, std::min(v.y, 0.0f), simVel_.z);
    // The hands are for swimming: what is carried in both is let go of, a weapon goes away.
    if (twoHand_ >= 0) ReleaseProp(twoHand_, Flatten(v), glm::vec3(0.0f));
    if (reloadTime_ >= 0.0f) EndReload();
    if (equipped_ != WeaponKind::None || drawT_ >= 0.0f) EquipNow(WeaponKind::None);
    reachProp_ = -1;
    crouched_  = false;
    mover_.SetCrouched(false);
    travWant_ = 0.0f, travBack_ = false, travSteer_ = false;
    followT_  = 0.0f;

    const float d = waterSurface_ - mover_.Feet().y;
    swimVel_      = v;
    swimSince_    = 0.0f;
    swimGait_     = -1;
    swimClipT_    = 0.0f;
    swimPitch_    = swimPitchVel_ = 0.0f;
    swimDived_    = false;
    swim_.on      = true;
    swim_.under   = d > tuning.swimFloat + 0.35f;
    swim_.why     = how;
    swim_.time    = 0.0f;
    ++swim_.entered;
    // Fallen in from high up: the plunge plays (in and under), and the body comes up as it will.
    // (A step off an edge at the water goes under too, by the same physics, without it.)
    swimOnce_  = nullptr;
    swimOnceT_ = 0.0f;
    if (fell && -v.y > 2.5f && airPeakY_ - waterSurface_ > 1.5f) {
        swimOnce_   = anims_->Get("swim_fall_in");
        swim_.under = true;
    }
    const bool wasFalling = fell;
    SetState(BodyState::Swim);
    mover_.SetSwimming(true);
    TransitionNow(wasFalling ? 0.12f : 0.3f);
}

void Character::LeaveSwim(const char* why, bool stand) {
    swim_.why = why;
    ++swim_.left;
    const glm::vec3 feet = mover_.Feet();
    const glm::vec3 v    = swimVel_;
    SetState(stand ? BodyState::Locomotion : BodyState::Air);  // (the capsule stands again: SetState)
    if (stand) {
        // On the bottom under the feet's point.
        mover_.Teleport(glm::vec3(feet.x, std::max(waterBottom_, feet.y - 0.6f), feet.z));
        simVel_ = Flatten(v);
    } else {
        airVel_    = Flatten(v);
        fromJump_  = false;
        airPeakY_  = feet.y;
        simVel_    = airVel_;
    }
    simAcc_ = glm::vec3(0.0f);
    TransitionNow(0.3f);
}

bool Character::RecoverIntoWater() {
    if (!tuning.swimming || !Alive() || ragdollTime_ < 1.2f || !host_) return false;
    const glm::vec3 hips    = ragdoll_.BoneWorld(Ragdoll::Pelvis).pos;
    float           surface = 0.0f, bottom = -1e9f;
    if (!host_->WaterAt(hips, surface, bottom) || surface - bottom < tuning.swimDeep || hips.y > surface + 0.3f) return false;
    // The feet's point where the swimming clips have it under the hips, the body as it lies.
    const glm::vec3 feet = hips - kUp * kPelvis;
    mover_.SetEnabled(true);
    mover_.Teleport(feet);
    yaw_    = body_.FacingYaw();
    yawVel_ = 0.0f;
    simVel_ = simAcc_ = glm::vec3(0.0f);
    ragdoll_.ReadPose(*sk_, World(), pose_);
    prevPose_     = pose_;
    prevPrevPose_ = pose_;
    const glm::vec3 v = ragdoll_.ComVelocity();
    ragdoll_.Deactivate();
    body_.Stop();
    for (auto& f : foot_) f = FootState{};
    pelvisOffset_ = pelvisVel_ = 0.0f;
    hitSpine_ = hitSpineVel_ = hitHead_ = hitHeadVel_ = hitHips_ = hitHipsVel_ = glm::vec3(0.0f);
    waterSurface_ = surface;
    waterBottom_  = bottom;
    simVel_       = Flatten(v);
    EnterSwim("came to in the water");
    swimVel_ = glm::clamp(v, glm::vec3(-3.0f), glm::vec3(3.0f));
    TransitionNow(0.5f);
    return true;
}

void Character::UpdateSwim(const CharacterInput& in, float dt) {
    swimSince_ += dt;
    swim_.time            = swimSince_;
    const glm::vec3 feet  = mover_.Feet();
    const float     d     = waterSurface_ - feet.y;
    const float     D0    = tuning.swimFloat;
    // The stick, as on land: a way on the ground plan, measured against the view.
    const glm::vec3 moveIn = Flatten(in.move);
    float           mag    = std::min(glm::length(moveIn), 1.0f);
    const glm::vec3 dir    = mag > 1e-3f ? moveIn / glm::length(moveIn) : glm::vec3(0.0f);
    if (mag < 0.1f) mag = 0.0f;
    moveHeld_       = mag > 0.15f;
    const bool fast = in.sprint, slow = in.walk && !in.sprint;
    const bool up = in.swimUp, down = in.swimDown;

    // Under or on top. Down from the top is a dive; on top again once it has come up to where it
    // floats, unless it is still being taken down.
    const bool plunging = swimOnce_ && swimOnce_ == anims_->Get("swim_fall_in");
    if (!swim_.under && (down || d > D0 + 0.45f)) {
        swim_.under = true;
        if (down) ++swim_.dives;
    }
    if (swim_.under && !down && !plunging && d <= D0 + 0.12f && swimVel_.y > -0.2f) {
        swim_.under = false;
        swimDived_  = false;
        ++swim_.surfaced;
    }

    // What the strokes go for.
    glm::vec3 want(0.0f);
    bool      wantY  = false;  // ... up or down too (else the water alone takes it up or down)
    float     kickUp = 0.0f;   // m/s up kicked for, unasked (under without meaning to be)
    if (!swim_.under) {
        const float speed = slow ? tuning.swimSlow : fast ? tuning.swimSprint : tuning.swimSpeed;
        want              = dir * (mag * speed);
    } else {
        const float speed = fast ? tuning.diveSprint : tuning.diveSpeed;
        // Forward on the stick goes where the camera looks, up or down. A little either side of
        // level is level: a camera held a little down over the body would take every swim along
        // the bottom.
        const glm::vec3 view     = SafeNormalize(in.aimDir, Forward());
        const glm::vec3 flatView = SafeNormalize(Flatten(view), Forward());
        float           pitch    = std::asin(std::clamp(view.y, -1.0f, 1.0f));
        const float     dead     = Radians(10.0f);
        pitch                    = std::abs(pitch) < dead ? 0.0f : pitch - std::copysign(dead, pitch);
        const float     along    = glm::dot(dir, flatView) * mag;
        const glm::vec3 side     = dir * mag - flatView * along;
        want                     = (flatView * (along * std::cos(pitch)) + kUp * (along * std::sin(pitch)) + side) * speed;
        const float keys         = (up ? 1.0f : 0.0f) - (down ? 1.0f : 0.0f);
        want.y += keys * tuning.swimVertical;
        // (Swimming along, the strokes hold the depth too: level is level, not a slow rise.)
        wantY = mag > 0.0f || keys != 0.0f;
        if (down || want.y < -0.3f) swimDived_ = true;
        // Under without having meant to be (fallen or thrown in), and the stick let go of: it
        // kicks up for air once the plunge is over. Dived, it is let float up on its own.
        // (Only its speed up: the body as when let be, its clip coming up for air.)
        if (!wantY && !swimDived_ && !plunging) kickUp = 0.9f, wantY = true;
    }

    // Up and down. Left to the water: its lift and its drag (implicit: a fall in at 11 m/s is braked
    // at some 60 m/s^2). Swum: the strokes bring it to the speed asked for, as along, the lift
    // still felt a little; what is over that (a fall in) the water takes out as its speed's square.
    {
        float vy   = swimVel_.y;
        float lift = Buoyancy(d, D0, tuning.swimLift);
        // On top the legs tread water: the head held out where it floats, not left to its own
        // small lift to bring it back up (seconds).
        if (!swim_.under && d > D0) lift += std::min(8.0f * (d - D0), 3.0f);
        if (wantY) {
            const float wy   = want.y + kickUp;
            const float over = std::max(std::abs(vy) - std::abs(wy) - 1.0f, 0.0f);
            vy               = (vy + dt * (wy / kStroke + 0.3f * lift)) / (1.0f + dt * (1.0f / kStroke + kDragSq * over));
        } else {
            const float damp = kDragLin + kDragSq * std::abs(vy) + (std::abs(d - D0) < 0.4f ? kSurfaceDamp : 0.0f);
            vy               = (vy + dt * lift) / (1.0f + dt * damp);
        }
        swimVel_.y = vy;
    }
    // Along: the strokes bring it to the way asked for; let go of, it glides on and slows. What is
    // over the fastest stroke (a run off an edge, a fall in) the water takes out as its speed's
    // square.
    {
        glm::vec3       vh    = Flatten(swimVel_);
        const glm::vec3 wantH = Flatten(want);
        const float     tau   = glm::length(wantH) > 0.05f ? kStroke : kGlide;
        const float     over  = std::max(glm::length(vh) - std::max(glm::length(wantH), tuning.swimSprint), 0.0f);
        vh                    = (vh + dt * wantH / tau) / (1.0f + dt * (1.0f / tau + kDragSq * over));
        swimVel_.x = vh.x, swimVel_.z = vh.z;
    }
    // The capsule is the trunk only: what hangs under it (the legs of a body upright in the water,
    // the head of one diving) is kept off the bottom by its lowest joint in the last pose, pushed up
    // at most 2 m/s (a clip turning the body upright does not throw it up).
    glm::vec3 move = swimVel_;
    float     low  = 1e9f;
    for (const Xform& x : globals_) low = std::min(low, x.pos.y);
    const float under = low < 1e8f ? waterBottom_ + 0.04f - (feet.y + low) : 0.0f;
    if (under > 0.0f) move.y = std::max(move.y, std::min(under / dt, 2.0f));
    mover_.MoveFree(move, dt);
    if (under > 0.0f) swimVel_.y = std::max(swimVel_.y, 0.0f);
    // What a wall or the bottom stopped is stopped (and what it slid along goes on along it).
    if (mover_.BlockedFraction() > 0.01f) swimVel_ = mover_.Velocity();
    simVel_ = Flatten(swimVel_);
    simAcc_ = glm::vec3(0.0f);

    // The body turns to the way it swims, slower than on its feet (a stroke turns it).
    const glm::vec3 wantFlat = Flatten(want);
    if (glm::length(wantFlat) > 0.2f) {
        const float goal   = YawOf(wantFlat);
        float       offset = AngleDiff(yaw_, goal);
        SpringDamper(offset, yawVel_, 0.0f, 0.22f, dt);
        yaw_ = WrapAngle(goal + offset);
    } else {
        yawVel_ *= std::exp(-dt * 6.0f);
        yaw_ = WrapAngle(yaw_ + yawVel_ * dt);
    }
    // Under, the body lies along the way it swims: tipped down into a dive, up to come up. Straight
    // down or up, as far as a body goes head first (70 degrees).
    float pitchWant = 0.0f;
    if (swim_.under && glm::length(want) > 0.3f) pitchWant = std::clamp(std::atan2(want.y, std::max(glm::length(wantFlat), 1e-3f)), Radians(-70.0f), Radians(70.0f));
    SpringDamper(swimPitch_, swimPitchVel_, pitchWant, 0.25f, dt);

    debug_.desiredVelocity = want;
    swim_.surface          = waterSurface_;
    swim_.bottom           = waterBottom_;
    swim_.depth            = waterSurface_ - mover_.Feet().y;
    swim_.vel              = swimVel_;
    swim_.pitch            = swimPitch_;
}

void Character::EvaluateSwim(float dt, Pose& out) {
    contact_[0] = contact_[1] = 0.0f;
    std::vector<Xform>& g     = warpGlobals_;  // (scratch)
    const glm::vec3     want  = debug_.desiredVelocity;
    const bool          asked = glm::length(want) > 0.2f;
    // Coming up from under at an easy pace, near the top: the clip of a body coming up for air (its
    // head comes up in it as the body itself rises).
    if (!swimOnce_ && swim_.under && !asked && swimVel_.y > 0.05f && swim_.depth < tuning.swimFloat + 0.7f && swim_.depth > tuning.swimFloat + 0.25f) {
        if (const Clip* c = anims_->Get("swim_surfacing")) {
            swimOnce_  = c;
            swimOnceT_ = 0.0f;
            TransitionNow(0.3f);
        }
    }
    // A clip played once over the swimming: to its end, or until the stick asks for a way.
    if (swimOnce_) {
        swimOnceT_ += dt;
        if (swimOnceT_ >= swimOnce_->duration - 0.05f || (asked && swimOnceT_ > 0.4f)) {
            swimOnce_ = nullptr;
            swimGait_ = -1;
            TransitionNow(0.3f);
        } else {
            swimOnce_->Sample(swimOnceT_, out, *sk_);
            TipBody(*sk_, out, swimPitch_, g);
            debug_.clipName = swim_.clip = swimOnce_->name;
            return;
        }
    }
    // Which: on top the idle (treading water) or the stroke for the pace asked; under, the dive's.
    int gait = 0;
    if (!swim_.under) {
        const float w = glm::length(Flatten(want));
        gait          = w < 0.2f ? 0 : w >= 0.9f * tuning.swimSprint ? 3 : w >= 0.9f * tuning.swimSpeed ? 2 : 1;
    } else {
        gait = asked ? 5 : 4;
    }
    const Clip* clip = anims_->Get(kSwimSlots[gait]);
    if (!clip) clip = anims_->Get(kSwimSlots[0]);
    if (!clip) clip = anims_->Get(idleSlot_.c_str());
    if (!clip) {
        out.SetBind(*sk_);
        return;
    }
    if (gait != swimGait_) {
        if (swimGait_ >= 0) TransitionNow(0.25f);
        swimGait_  = gait;
        swimClipT_ = 0.0f;
    }
    // The strokes at the pace it goes, within what still looks like the same stroke.
    const float v    = gait >= 4 ? glm::length(swimVel_) : glm::length(Flatten(swimVel_));
    float       rate = 1.0f;
    if (gait != 0 && gait != 4 && clip->speed > 0.1f) rate = std::clamp(v / clip->speed, 0.6f, 1.2f);
    swimClipT_ += dt * rate;
    clip->Sample(swimClipT_, out, *sk_);
    TipBody(*sk_, out, swimPitch_, g);
    debug_.clipName = swim_.clip = clip->name;
    playRate_       = rate;
}

}  // namespace loco
