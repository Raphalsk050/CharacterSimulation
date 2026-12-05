// CharacterMatch.cpp - motion matching for the standing locomotion (tuning.motionMatching).
//
// The capsule goes where the stick says, on its springs, as it always does. What the body plays is
// looked up: every tenth of a second (and at once when the stick swings) the capsule's own
// prediction of the next second, with the pose playing now, is compared against every frame of the
// locomotion clips (anim/MotionMatcher.h), and the nearest one is played from there, the switch
// inertialized like any other. The turning clips are frames like the rest: a turn about is
// matched when the trajectory turns about, not started as an action.
#include <algorithm>
#include <cstdio>
#include <cstdlib>

#include "character/Character.h"

namespace loco {

namespace {
using DB = MotionDatabase;
}  // namespace

void Character::BuildMotionDatabase() {
    // What plays goes on playing if the new database has it (a weapon drawn changes only the
    // aiming legs: begun afresh at every draw and holster, the gait was looked for again from the
    // feet alone and its step jumped, the hand with the gun 0.4 m in a tick).
    const Clip* wasClip = mmDb_ && mmEntry_ >= 0 ? mmDb_->Entries()[static_cast<size_t>(mmEntry_)].clip : nullptr;
    const float wasBend = wasClip ? mmDb_->Entries()[static_cast<size_t>(mmEntry_)].bend : 0.0f;
    const uint32_t wasTags = wasClip ? mmDb_->Entries()[static_cast<size_t>(mmEntry_)].tags : 0u;
    mmDb_.reset();
    mmEntry_ = -1;
    if (!tuning.motionMatching || !anims_ || !sk_) return;
    const CharacterTuning& t = tuning;
    // Aiming a weapon at a jog, the legs are the weapon's own (Lyra's): its four ways, and its starts,
    // stops and pivots. Lyra's walk goes 3 m/s and its jog 6 (a fast game): its walk is the aimed jog
    // here (3 m/s), the aimed walk (1.6) stays Epic's neutral strafing, and Lyra's jog is not played
    // (at half its pace a stride in slow motion; at its own, twice the aimed jog). Only where the set
    // has all four ways; otherwise the neutral ones.
    mmWeapon_            = equipped_;
    std::string weapon   = equipped_ == WeaponKind::Rifle ? "rifle" : equipped_ == WeaponKind::Pistol ? "pistol" : "";
    if (!weapon.empty())
        for (const char* s : {"_walk_f", "_walk_b", "_walk_l", "_walk_r"})
            if (!anims_->Get((weapon + s).c_str())) weapon.clear();
    char                   key[320];
    std::snprintf(key, sizeof(key), "%p/%d/%s/%.3f/%.3f/%.3f/%.3f/%.3f/bent/%s", static_cast<const void*>(anims_), anims_->Version(), idleSlot_.c_str(), t.walkSpeed, t.jogSpeed,
                  t.sprintSpeed, t.aimSpeed, t.aimJogSpeed, weapon.c_str());
    std::shared_ptr<DB> db = DB::Shared(key);
    if (db->Empty()) {
        db->Clear();
        const char* idle = anims_->Get(idleSlot_.c_str()) ? idleSlot_.c_str() : "idle";
        db->Add(anims_->Get(idle), idle, anims_->Rate(idle), DB::kFree | DB::kAim | DB::kIdle);
        // The cycles at the rates the blend plays them (the tuned speeds), the strafing ones only
        // with the facing held; the turns at their own pace, only moving freely.
        const bool     armed  = !weapon.empty();
        const uint32_t aimJog = armed ? 0u : DB::kAim;  // (the neutral jog, aimed, only unarmed)
        db->Add(anims_->Get("walk_f"), "walk_f", FitRate("walk_f", {t.walkSpeed, t.jogSpeed, t.sprintSpeed}), DB::kFree | DB::kAim | DB::kCycle);
        for (const char* slot : {"jog_f", "run_f"}) db->Add(anims_->Get(slot), slot, FitRate(slot, {t.walkSpeed, t.jogSpeed, t.sprintSpeed}), DB::kFree | aimJog | DB::kCycle);
        db->Add(anims_->Get("sprint_f"), "sprint_f", FitRate("sprint_f", {t.walkSpeed, t.jogSpeed, t.sprintSpeed}), DB::kFree | DB::kCycle);
        for (const char* slot : {"walk_b", "walk_l", "walk_r", "run_b", "run_l", "run_r"})
            if (anims_->Get(slot) && (!armed || slot[0] == 'w')) db->Add(anims_->Get(slot), slot, FitRate(slot, {t.aimSpeed, t.aimJogSpeed}), DB::kAim | DB::kCycle);
        // (The diagonals, the weapon's set has none: the neutral ones, armed or not.)
        for (const char* slot : {"walk_fl", "walk_fr", "walk_bl", "walk_br", "run_fl", "run_fr", "run_bl", "run_br"})
            if (anims_->Get(slot)) db->Add(anims_->Get(slot), slot, FitRate(slot, {t.aimSpeed, t.aimJogSpeed}), DB::kAim | DB::kCycle);
        // Epic's strafing starts, stops and pivots: walking, all; jogging with a weapon, only those
        // the weapon has none of, the diagonals (a stop from forward-left, a pivot from back-right).
        for (const AnimSlot& slot : anims_->Slots()) {
            if (slot.name.rfind("mma_", 0) != 0 || !slot.clip) continue;
            const bool diagonal = slot.name.find("_fl_") != std::string::npos || slot.name.find("_fr_") != std::string::npos || slot.name.find("_bl_") != std::string::npos ||
                                  slot.name.find("_br_") != std::string::npos;
            if (armed && !diagonal && slot.name.rfind("mma_run_", 0) == 0) continue;
            const char*    gait = slot.name.find("_walk_") != std::string::npos ? "walk_b" : "run_b";
            const uint32_t kind = slot.name.find("_start_") != std::string::npos ? DB::kStart : slot.name.find("_stop_") != std::string::npos ? DB::kStop : DB::kPivot;
            db->Add(slot.clip.get(), slot.name, FitRate(gait, {t.aimSpeed, t.aimJogSpeed}), DB::kAim | kind);
        }
        if (armed) {
            for (const char* s : {"_walk_f", "_walk_b", "_walk_l", "_walk_r"}) {
                const std::string slot = weapon + s;
                db->Add(anims_->Get(slot.c_str()), slot, FitRate(slot.c_str(), {t.aimJogSpeed}), DB::kAim | DB::kCycle);
            }
            const std::string prefix = "wmm_" + weapon + "_walk_", gait = weapon + "_walk_f";
            for (const AnimSlot& slot : anims_->Slots()) {
                if (slot.name.rfind(prefix, 0) != 0 || !slot.clip) continue;
                const uint32_t kind = slot.name.find("_start") != std::string::npos ? DB::kStart : slot.name.find("_stop") != std::string::npos ? DB::kStop : DB::kPivot;
                db->Add(slot.clip.get(), slot.name, FitRate(gait.c_str(), {t.aimJogSpeed}), DB::kAim | kind);
            }
        }
        for (const AnimSlot& slot : anims_->Slots())
            if (slot.name.rfind("turn_", 0) == 0 && slot.clip) db->Add(slot.clip.get(), slot.name, slot.rate, DB::kFree | DB::kTurn);
        // Setting off and coming to a stand, as Epic's own matching plays them: without them a
        // stop was the idle blended in under a moving body, a start the cycle blended in under a
        // standing one. Each at its gait's rate, so it ends (or begins) at the speed the cycle has.
        for (const AnimSlot& slot : anims_->Slots()) {
            if (slot.name.rfind("mm_", 0) != 0 || !slot.clip) continue;
            const char* gait = slot.name.find("_walk_") != std::string::npos ? "walk_f" : slot.name.find("_sprint_") != std::string::npos ? "sprint_f" : "jog_f";
            const bool  stop = slot.name.rfind("mm_stop_", 0) == 0 || slot.name.rfind("mm_refacestop_", 0) == 0;
            db->Add(slot.clip.get(), slot.name, FitRate(gait, {t.walkSpeed, t.jogSpeed, t.sprintSpeed}), DB::kFree | (stop ? DB::kStop : DB::kStart));
        }
        // The gaits run round curves, either way: from some 15 to 155 degrees a second, each some
        // 15 to 35 degrees a second from the next (a sprint on the last goes round a circle under
        // 5 m across). Moving freely only: aiming, the facing is the camera's.
        for (const char* slot : {"walk_f", "jog_f", "run_f", "sprint_f"})
            for (float bend : {0.25f, 0.5f, 0.8f, 1.15f, 1.6f, 2.1f, 2.7f})
                for (float side : {1.0f, -1.0f}) db->Add(anims_->Get(slot), slot, FitRate(slot, {t.walkSpeed, t.jogSpeed, t.sprintSpeed}), DB::kFree | DB::kCycle, side * bend);
        db->Build(*sk_);
    }
    mmDb_ = db;
    mmLeftAt_.assign(db->Entries().size(), -1e9f);
    mmLeftTime_.assign(db->Entries().size(), 0.0f);
    mmTurnTo_.clear();  // (per entry: read again)
    for (size_t i = 0; wasClip && i < db->Entries().size(); ++i) {
        const DB::Entry& e = db->Entries()[i];
        if (e.clip == wasClip && e.bend == wasBend && (e.tags & wasTags & (DB::kFree | DB::kAim))) {
            mmEntry_ = static_cast<int>(i);
            break;
        }
    }
}

void Character::PredictPath(int n, const float* times, glm::vec3* pos, float* yaw) const {
    // The velocity spring of UpdateMotion and the facing's spring run on a sixtieth of a second at
    // a time, the way asked for and the facing's goal turning on: as the view turns now (a camera
    // going round keeps going round, and the capsule runs a curve, not a corner), and as the stick
    // sweeps against the view now, fading within a tenth of a second or so (a thumb swings the
    // stick to and fro; it seldom goes round and round). Each held to half a turn a second.
    // (Only while the facing is tied to the view: standing with the stick let go, a camera turned
    // was read as a body about to turn, and the stand was matched as one turn after another.)
    const float tied = mmFaceView_ ? 1.0f : 0.0f;
    const float view = tied * std::clamp(mmViewRate_, -kPi, kPi), askW = tied * std::clamp(mmAskRelRate_, -kPi, kPi), faceW = tied * std::clamp(mmFaceRelRate_, -kPi, kPi);
    constexpr float kFade = 0.12f;
    glm::vec3   goal = Flatten(debug_.desiredVelocity), v = Flatten(simVel_), a = Flatten(simAcc_), p = mover_.Feet();
    // Run into a wall, the capsule goes as fast as the wall lets it, whatever its spring says: the
    // way ahead is that much shorter, as the blend slows its legs (EvaluateBase). (Predicted on the
    // spring alone, a sprint into a wall went on sprinting on the spot, leant 18 cm into it.)
    // (Head on, more than half the way lost: slid along a wall at an angle the gait goes on, as the
    // capsule does; taken from a fifth lost, the way ahead grew and shrank as the wall was grazed and
    // the gait changed with it.)
    if (const float wanted = glm::length(v); wanted > 0.3f && mover_.BlockedFraction() > 0.6f) {
        const float k = std::clamp((glm::length(Flatten(mover_.Velocity())) + 0.25f) / wanted, 0.0f, 1.0f);
        goal *= k, v *= k, a *= k;
    }
    float       face = simYaw_, faceVel = yawVel_, fg = faceGoal_, t = 0.0f;
    float       body = yaw_;  // the body, drawn after the facing as EvaluateMatched draws it (for the back push)
    const float pull = 0.69314718f / std::max(tuning.mmFacingHalflife, 1e-3f);
    for (int k = 0; k < n; ++k) {
        while (t < times[k] - 1e-4f) {
            const float h    = std::min(1.0f / 60.0f, times[k] - t);
            const float fade = std::exp(-(t + 0.5f * h) / kFade);
            goal             = YawQuat((view + askW * fade) * h) * goal;
            fg               = WrapAngle(fg + (view + faceW * fade) * h);
            const float     hl  = glm::length(goal) >= glm::length(v) ? tuning.accelHalflife : tuning.decelHalflife;
            const glm::vec3 was = v;
            SpringDamper(v, a, goal, hl, h);
            // (Held speeding up against the facing, as UpdateMotion holds it.)
            if (const float push = tuning.mmBackPush, now = glm::length(v), most = glm::length(was) + push * h; mmFree_ && push > 0.0f && now > most && glm::dot(DirFromYaw(body), v) < 0.0f) {
                v *= most / now;
                a = (v - was) / h;
            }
            p += 0.5f * (was + v) * h;
            float off = AngleDiff(face, fg);
            SpringDamper(off, faceVel, 0.0f, faceHl_, h);
            face = WrapAngle(fg + off);
            body = WrapAngle(body + AngleDiff(face, body) * Damp(pull, h));
            t += h;
        }
        pos[k] = p;
        yaw[k] = face;
    }
}

glm::vec3 Character::StopPoint() const {
    // The velocity spring of UpdateMotion run to a stand (carried on a step first, out of a climb).
    glm::vec3       v = Flatten(simVel_), a = Flatten(simAcc_), p = mover_.Feet();
    // (The carry's own velocity: the way asked for is a tick old in the tick a climb ends, still
    // none, and the stop begun in that tick was one for a body braking at once.)
    const glm::vec3 carry  = Flatten(followVel_);
    float           follow = moveHeld_ ? 0.0f : followT_;
    const float     h      = 1.0f / 60.0f;
    for (int i = 0; i < 180; ++i) {
        const glm::vec3 goal = follow > 0.0f ? carry : glm::vec3(0.0f);
        follow -= h;
        const glm::vec3 was = v;
        SpringDamper(v, a, goal, glm::length(goal) >= glm::length(v) ? tuning.accelHalflife : tuning.decelHalflife, h);
        p += 0.5f * (was + v) * h;
        if (follow <= 0.0f && glm::length(v) < 0.02f) break;
    }
    return p;
}

bool Character::EvaluateMatched(float dt, Pose& out, float speed, const glm::vec3& local) {
    auto& md = debug_.match;
    if (!tuning.motionMatching || crouchAlpha_ > 0.0f || previewClip_) return false;
    // On its feet and going by its capsule only. Held up by its muscles after a shove or a drop, the
    // capsule goes where the body is thrown: matched to that, the pose handed to the body to stand
    // by was a stop or a stride, and it stepped after it and fell where with the blend's it stood.
    if (state_ != BodyState::Locomotion && state_ != BodyState::Land && state_ != BodyState::JumpStart) return false;
    // Nor while it reaches for something: the step or two that close in on it, at 0.4 m/s, and the
    // body bent over its feet are the blend's, as the crouch is (there is no clip of a step that
    // slow to match; on the idle, the arm reaching for a shelf went at 12600 rad/s^2).
    if (reachProp_ >= 0 || Reaching()) return false;
    if (!mmDb_ || mmWeapon_ != equipped_) BuildMotionDatabase();
    if (!mmDb_ || mmDb_->Empty()) return false;
    DB&         db      = *mmDb_;
    const auto& entries = db.Entries();
    {
        float w[DB::kGroups];
        for (int g = 0; g < DB::kGroups; ++g) w[g] = tuning.mmWeights[g];
        db.SetWeights(w);
        db.SetBias(DB::kTurn, tuning.mmTurnBias);
    }
    const bool fresh = mmTick_ + 1 != animTick_;
    if (fresh) mmEntry_ = -1, mmBend_ = 0.0f, mmCommit_ = mmStop_ = false, mmYawRateWas_ = mmYawOff_ = 0.0f, mmSwitched_ = false, mmStride_ = 1.0f;  // not matched last tick: start afresh
    bool asking = false;  // the stick asks for a way (see below)
    if (mmLeftAt_.size() != entries.size()) mmLeftAt_.assign(entries.size(), -1e9f), mmLeftTime_.assign(entries.size(), 0.0f);
    if (mmTurnTo_.size() != entries.size() || mmTurnsSeen_ != turns_.size()) {
        mmTurnTo_.assign(entries.size(), 0.0f);
        mmTurnSpeed_.assign(entries.size(), 0.0f);
        for (size_t i = 0; i < entries.size(); ++i) {
            if (entries[i].clip->loop) continue;
            mmTurnTo_[i] = 0.6f * entries[i].clip->duration;  // (not read as a turn: most of it)
            for (const TurnClip& tc : turns_)
                if (tc.clip == entries[i].clip) mmTurnTo_[i] = tc.to, mmTurnSpeed_[i] = tc.speedIn * entries[i].rate;  // (played at its rate)
        }
        mmTurnsSeen_ = turns_.size();
    }
    // How fast the view turns, and the way asked for and the facing's goal against it: a camera
    // going round, a stick swept. (A key swapped is a swing, not a turn: over 8 degrees in a tick,
    // 480 a second.)
    {
        const glm::vec3 asked = Flatten(debug_.desiredVelocity);
        const bool      has   = glm::length(asked) > 0.3f;
        auto            track = [&](float now, float& was, float& rate, bool valid) {
            const float d = AngleDiff(now, was);
            if (valid && dt > 0.0f && std::abs(d) < Radians(8.0f)) rate += (d / dt - rate) * Damp(0.69314718f / 0.08f, dt);
            else rate = 0.0f;
            was = now;
        };
        track(mmViewYaw_, mmViewWas_, mmViewRate_, !fresh);
        track(has ? AngleDiff(YawOf(asked), mmViewYaw_) : mmAskRelWas_, mmAskRelWas_, mmAskRelRate_, has && mmAskWas_ && !fresh);
        track(AngleDiff(faceGoal_, mmViewYaw_), mmFaceRelWas_, mmFaceRelRate_, !fresh);
        mmAskWas_ = has;
        // (Carried on a step out of a climb with the stick let go, followT_, is let go: the stop
        // that takes a step and stands is what it asks for. Not matched last tick, a climb or a
        // fall between: let go since before it, for all that is known.)
        asking   = has && (moveHeld_ || !carried_);
        mmLetGo_ = asking ? 0.0f : fresh ? 0.1f : mmLetGo_ + dt;
    }
    mmBlockT_ = mover_.BlockedFraction() > 0.6f ? mmBlockT_ + dt : 0.0f;
    mmClock_ += dt;
    mmSinceSearch_ += dt;
    mmSinceSwitch_ += dt;
    // (The facing held, the legs strafe: stepping back from a face played with the free clips was
    // a start turning about, and the body turned away from the face it was to climb.)
    const uint32_t mask = wantAim_ || mmFaceHeld_ ? DB::kAim : DB::kFree;

    // Play on.
    bool  force = mmEntry_ < 0;
    float rate  = 1.0f, clipTurn = 0.0f;
    if (mmEntry_ >= 0) {
        const DB::Entry& e = entries[static_cast<size_t>(mmEntry_)];
        const Clip&      c = *e.clip;
        rate               = e.rate;
        // A gait at the capsule's speed, within a pace nobody notices (as the blend does).
        if ((e.tags & DB::kCycle) && c.speed * e.rate > 0.3f && speed > 0.3f) rate *= std::clamp(speed / (c.speed * e.rate), 0.85f, 1.2f);
        const float t0 = mmTime_;
        mmTime_ += dt * rate;
        // A stop is played by the way left, not by the clock: on to the frame that has as far to
        // go as the capsule has to where it comes to rest, so the foot the clip plants stays where
        // it is on the ground however hard the capsule brakes. Between a third of the clip's pace
        // and three times it; its last centimetres, the weight settling, at its own pace.
        if (mmStop_ && (asking || !(e.tags & DB::kStop))) mmStop_ = false;
        if (mmStop_ && dt > 0.0f) {
            const float left = glm::length(Flatten(StopPoint() - mover_.Feet()));
            auto        rest = [&](float t) { return glm::length(Flatten(db.Rest(mmEntry_, t).pos)); };
            float pace = 1.0f;  // (of the clip's own)
            if (rest(t0) > 0.03f) {
                const float most = tuning.mmStopPace;
                pace             = 0.35f;
                while (pace < most && rest(t0 + pace * dt * e.rate) > left) pace += 0.1f;
            }
            // (Eased: three times the pace from one tick to the next threw the ankles about.)
            mmStopPace_ += (pace - mmStopPace_) * Damp(0.69314718f / std::max(tuning.mmStopEase, 1e-3f), dt);
            mmTime_ = t0 + mmStopPace_ * dt * e.rate;
            rate    = mmStopPace_ * e.rate;
            // Come to rest with both feet down, the stop is over: the idle from here. (Epic's stops
            // go on a second or two more, the weight settling; played out, the body was still
            // shifting 2 s after the capsule stood, under a rifle being aimed.)
            if (rest(mmTime_) < 0.03f && glm::length(Flatten(simVel_)) < 0.15f && c.ContactAt(kLeft, mmTime_) && c.ContactAt(kRight, mmTime_)) force = true;
        }
        if (!c.loop && mmTime_ >= e.last) force = true;  // it is about to end
        if (!c.loop) mmTime_ = std::min(mmTime_, c.duration);
        // (Bent: the curve's turn too, eased in as the bend changes.)
        mmBend_ += (e.bend - mmBend_) * Damp(0.69314718f / 0.1f, dt);
        clipTurn = YawOfQuat(c.RootDelta(t0, mmTime_).rot) + mmBend_ * dt * rate / e.rate;
        // (Switched last tick: the turning speed the body had goes on, eased off as the pose is.)
        if (dt > 0.0f) {
            const float clipRate = clipTurn / dt;
            if (mmSwitched_) mmYawOff_ = mmYawRateWas_ - clipRate;
            mmSwitched_ = false;
            mmYawOff_ *= std::exp(-0.69314718f / std::max(tuning.mmBlend, 1e-3f) * dt);
            mmYawRateWas_ = clipRate + mmYawOff_;
            clipTurn      = mmYawRateWas_ * dt;
        }
        if (!(e.tags & mask)) force = true;  // aiming now, or no more
    }
    // The stick swung: look again now, not at the next tenth of a second.
    const glm::vec3 asked = Flatten(debug_.desiredVelocity);
    const bool      swung = glm::length(asked - mmAsked_) > 0.8f && mmSinceSearch_ >= 0.05f;

    // Standing: the stick let go and the capsule at rest. A state of its own, as Epic's matching
    // keeps the idles in a database of their own: the only thing to play is the idle (a stop
    // playing is played out first), and on the idle there is nothing to look for. (Looked for
    // among everything, the last frames of a stop, which stand as the idle does, were taken again
    // a second after the stop ended, played out, left for the idle, and taken again.)
    const float going    = glm::length(Flatten(simVel_));
    const bool  standing = glm::length(asked) < 0.05f && going < 0.15f;
    const bool  resting  = standing && !force && mmEntry_ >= 0 && (entries[static_cast<size_t>(mmEntry_)].tags & DB::kIdle);
    md.standing          = standing;
    // The stick let go on the move: a stop, once it has been let go a tenth of a second (a key
    // swapped leaves a tick or two with none held), and till then what plays plays on. (Looked for
    // meanwhile, the way ahead growing shorter was a walk's, and a jog let go went by way of a
    // walking step to its stop.) The stop playing is played to its end.
    // (Not for the step or two that close in on something to pick up: they end as they are, on the
    // idle; a jog's stop begun for them threw the arm that was reaching.)
    const bool wantStop = !asking && !standing && going > 0.3f && mmLetGo_ >= 0.1f && !mmStop_ && reachProp_ < 0;
    const bool waiting  = !force && mmEntry_ >= 0 && ((!asking && !standing && mmLetGo_ < 0.1f) || mmStop_);
    md.stopping         = mmStop_;
    md.sideStep         = mmDither_;

    if (!resting && !waiting && (force || swung || wantStop || mmSinceSearch_ >= tuning.mmSearchEvery)) {
        float          raw[DB::kDims] = {}, query[DB::kDims], now[DB::kDims];
        uint32_t       use            = 0xffu;
        const Xform    W              = World();
        const Xform    inv            = W.Inverse();
        glm::vec3      ps[DB::kTraj];
        float          ys[DB::kTraj];
        PredictPath(DB::kTraj, DB::kTrajTimes, ps, ys);
        for (int k = 0; k < DB::kTraj; ++k) {
            const glm::vec3 lp = inv.Apply(ps[k]);
            const float     d  = AngleDiff(ys[k], yaw_);
            raw[DB::kGroupStart[DB::kTrajPos] + 2 * k]     = lp.x;
            raw[DB::kGroupStart[DB::kTrajPos] + 2 * k + 1] = lp.z;
            raw[DB::kGroupStart[DB::kTrajDir] + 2 * k]     = std::sin(d);
            raw[DB::kGroupStart[DB::kTrajDir] + 2 * k + 1] = std::cos(d);
        }
        // The pose: the frame playing, as the database has it. None yet: the feet where they are
        // (out of a climb, also how they move), the rest not compared.
        const auto& m = sk_->Map();
        if (mmEntry_ >= 0) {
            db.Features(*sk_, mmEntry_, mmTime_, now);
            for (int d = DB::kGroupStart[DB::kFootPos]; d < DB::kDims; ++d) raw[d] = now[d];
        } else if (static_cast<int>(globals_.size()) == sk_->Count()) {
            for (int s = 0; s < 2; ++s) {
                const glm::vec3 at = matchGait_ ? matchFeet_[s] : globals_[static_cast<size_t>(m.foot[s])].pos;
                for (int i = 0; i < 3; ++i) raw[DB::kGroupStart[DB::kFootPos] + 3 * s + i] = at[i];
                if (matchGait_)
                    for (int i = 0; i < 3; ++i) raw[DB::kGroupStart[DB::kFootVel] + 3 * s + i] = matchFootVel_[s][i];
            }
            use &= ~(1u << DB::kHipVel);
            if (!matchGait_) use &= ~(1u << DB::kFootVel);
            matchGait_ = false;
        } else {
            use = (1u << DB::kTrajPos) | (1u << DB::kTrajDir);
        }
        db.Normalize(raw, query);
        // A turning clip left a moment ago is played on from where it was left or not at all, and
        // the one playing is not jumped back on (nor kept, when it is running out).
        thread_local std::vector<float> notBefore;
        notBefore.assign(entries.size(), -1.0f);
        // A turning clip is begun only for a turn (the way asked for far from the facing), and only
        // one run into at about the speed the capsule goes: in its last steps of run-in every
        // turning clip looks much alike, and the one that came round soonest was taken, a jogging
        // turn for a sprint, and swapped a third of a second later for the sprinting one.
        const bool  turnAsked = glm::length(asked) > 0.3f && std::abs(AngleDiff(YawOf(asked), yaw_)) > Radians(tuning.mmTurnAngle);
        // Setting off is looked for only from about a stand, and coming to a stand only with the
        // stick let go, as Epic's matching keeps them in databases of their own, searched in those
        // states alone: looked for everywhere, the run-out of a start turning round, and the first
        // steps of a stop, were taken mid-run whenever the stick swung, 2.7 changes a second in a
        // slalom. (Let go a tenth of a second: a key swapped leaves a tick or two with none held.)
        // (The stops are not looked for here at all: SearchStop below, by the way left.)
        const bool setOff = glm::length(asked) > 0.3f && going < 0.4f * tuning.walkSpeed;
        const bool stopAt = false;
        // Turning round on the move, likewise only when the way asked for is back the way it goes.
        const bool reverse = glm::length(asked) > 0.3f && going > 0.4f * tuning.walkSpeed && glm::dot(glm::normalize(asked), Flatten(simVel_) / going) < -0.3f;
        for (size_t i = 0; i < entries.size(); ++i) {
            if (entries[i].clip->loop) continue;
            const float in     = mmTurnSpeed_[i];
            const bool  paced  = in <= 0.0f || going < 1.0f || (in > going / 1.6f && in < going * 1.6f);
            if ((!turnAsked || !paced) && (entries[i].tags & DB::kTurn) && static_cast<int>(i) != mmEntry_) notBefore[i] = 1e30f;
            if (((entries[i].tags & DB::kStart) && !setOff) || ((entries[i].tags & DB::kStop) && !stopAt) || ((entries[i].tags & DB::kPivot) && !reverse))
                if (static_cast<int>(i) != mmEntry_) notBefore[i] = 1e30f;
            // (Side-stepping to keys swapped four times a second, the strafing gaits alone: a pivot
            // is a second and more of turning the legs about, begun again at every swap.)
            if (mmDither_ && (entries[i].tags & (DB::kPivot | DB::kStart)) && static_cast<int>(i) != mmEntry_) notBefore[i] = 1e30f;
            if (mmClock_ - mmLeftAt_[i] < tuning.mmReselect) notBefore[i] = std::max(notBefore[i], mmLeftTime_[i]);
            if (static_cast<int>(i) == mmEntry_) notBefore[i] = force ? 1e30f : std::max(notBefore[i], mmTime_ - 0.1f * entries[i].rate);
        }
        // The idle is for a body about at rest (or held by a wall), as the starts and stops have
        // their own times: out of a climb at a walk with the stick let go, the way ahead comes to a
        // stand within the second and the idle was the nearest to that, played over a body still
        // going 1.6 m/s, its planted feet sliding a metre.
        const bool atRest = going < 0.6f || mover_.BlockedFraction() > 0.6f;
        // Held by a wall only just (under 0.2 s): the gait playing or a stand, not another gait. A
        // corner grazed at a sprint shortens the way ahead for a tick or two, a walk's worth, and the
        // sprint went to a walking step and back, two changes in a tenth of a second.
        // (Only while it is still asked to go as fast as it goes: down a steep flight the steps hold
        // the capsule for a tick each and the way asked for is cut to a walk; kept on the jog there,
        // the pose went at 1660 rad/s^2.)
        const bool grazed =mmBlockT_ > 0.0f && mmBlockT_ < 0.2f && mmEntry_ >= 0 && (entries[static_cast<size_t>(mmEntry_)].tags & DB::kCycle) && glm::length(asked) > 0.8f * going;
        for (size_t i = 0; i < entries.size(); ++i) {
            if (static_cast<int>(i) == mmEntry_) continue;
            const bool idle = (entries[i].tags & DB::kIdle) != 0;
            if (standing ? !idle : idle && !atRest) notBefore[i] = 1e30f;
            if (grazed && (entries[i].tags & DB::kCycle) && entries[i].clip != entries[static_cast<size_t>(mmEntry_)].clip) notBefore[i] = 1e30f;
        }
        // Coming to a stand: the stop that has as far left to go as the capsule has, the same way,
        // from the step the body is on (the pose, not the way ahead: that is what the way left says).
        DB::Result best;
        bool       stop = false;
        if (wantStop) {
            const glm::vec3 left = inv.rot * Flatten(StopPoint() - mover_.Feet());
            float           miss = 0.0f;
            best                 = db.SearchStop(left, going, raw, mask, use, Radians(20.0f), &miss);
            stop                 = best.frame >= 0;
        }
        // (No stop has that far to go: what plays plays on until the body is slow enough to stand.)
        if (wantStop && !stop)
            for (size_t i = 0; i < entries.size(); ++i)
                if (static_cast<int>(i) != mmEntry_ && !(entries[i].tags & DB::kIdle) && mmEntry_ >= 0) notBefore[i] = 1e30f;
        if (!stop) best = db.Search(query, mask, use, -1, notBefore.data());
        // A turn begun: off the foot the body is on. The same turn is recorded off either foot
        // ("..._rf", "..._lf"), the two go the same way, and the way ahead outweighs the feet: the
        // one nearer by a hair's breadth of path was begun, off the wrong foot as often as not, and
        // swapped for the other 0.3 s on, the feet changed under a body half way round. Of the two,
        // the one whose feet are nearer, unless its way is plainly worse.
        if (!stop && best.frame >= 0 && db.FrameAt(best.frame).entry != mmEntry_ && (entries[static_cast<size_t>(db.FrameAt(best.frame).entry)].tags & DB::kTurn)) {
            std::string other = entries[static_cast<size_t>(db.FrameAt(best.frame).entry)].slot;
            const size_t n    = other.size();
            if (n > 3 && (other.compare(n - 3, 3, "_rf") == 0 || other.compare(n - 3, 3, "_lf") == 0)) {
                other[n - 2] = other[n - 2] == 'r' ? 'l' : 'r';
                for (size_t i = 0; i < entries.size(); ++i) {
                    if (entries[i].slot != other || !(entries[i].tags & mask)) continue;
                    const DB::Result sib  = db.Search(query, mask, use, static_cast<int>(i), notBefore.data());
                    auto             feet = [](const DB::Result& r) { return r.group[DB::kFootPos] + r.group[DB::kFootVel]; };
                    if (sib.frame >= 0 && feet(sib) < feet(best) && sib.cost < best.cost + tuning.mmFootChoice) best = sib;
                    break;
                }
            }
        }
        // Nor jumped along: a turn, start or stop playing is played on (a moment off is the same
        // motion, below), or left. (Skipped to its run-out as a key swapped, then left for another
        // turn the next tick: two changes for one, and the planted foot skated 1.7 cm in a tick.)
        if (best.frame >= 0 && mmEntry_ >= 0 && !force && !stop) {
            const DB::Entry& ce = entries[static_cast<size_t>(mmEntry_)];
            const DB::Frame& bf = db.FrameAt(best.frame);
            if (!ce.clip->loop && entries[static_cast<size_t>(bf.entry)].clip == ce.clip && bf.time > mmTime_ + 0.2f * ce.rate) {
                for (size_t i = 0; i < entries.size(); ++i)
                    if (entries[i].clip == ce.clip) notBefore[i] = 1e30f;
                best = db.Search(query, mask, use, -1, notBefore.data());
            }
        }
        DB::Result cur = mmEntry_ >= 0 ? db.Cost(now, query, use, mmEntry_) : DB::Result{};
        // A gait playing on is also weighed bent the other ways, at the step it is on: when one of
        // those is as near as anything, the bend changes and the step does not (a stick swept to
        // and fro jumped the gait's phase at every sweep).
        if (mmEntry_ >= 0 && (entries[static_cast<size_t>(mmEntry_)].tags & DB::kCycle) && !force) {
            int contEntry = mmEntry_;
            for (size_t i = 0; i < entries.size(); ++i) {
                if (static_cast<int>(i) == mmEntry_ || entries[i].clip != entries[static_cast<size_t>(mmEntry_)].clip || !(entries[i].tags & mask)) continue;
                const DB::Result r = db.Cost(db.RawFrame(db.FrameNear(static_cast<int>(i), mmTime_)), query, use, static_cast<int>(i));
                if (r.cost < cur.cost) cur = r, contEntry = static_cast<int>(i);
            }
            if (contEntry != mmEntry_ && best.cost >= cur.cost - tuning.mmKeep) mmEntry_ = contEntry;
        }
        // LOCO_MM_TRACE: each of the player's searches, said: the way asked for, what plays and what
        // it costs, the three nearest entries, and the nearest frame of each gait (unbent).
        if (static const bool trace = std::getenv("LOCO_MM_TRACE") != nullptr; trace && id_ == 0) {
            auto line = [&](const char* what, int entry, float t, const DB::Result& r) {
                std::printf("##   %-5s %-22s %4.0f @%5.2f  %6.2f = %5.2f %5.2f %5.2f %5.2f %5.2f +%4.2f\n", what, entry >= 0 ? entries[static_cast<size_t>(entry)].slot.c_str() : "-",
                            entry >= 0 ? Degrees(entries[static_cast<size_t>(entry)].bend) : 0.0f, t, r.cost, r.group[0], r.group[1], r.group[2], r.group[3], r.group[4], r.bias);
            };
            std::printf("## mm %.2f s  asked (%.2f %.2f) (%.2f %.2f) (%.2f %.2f)  turning %.0f deg/s  use %x\n", mmClock_, raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], Degrees(mmViewRate_ + mmAskRelRate_), use);
            line("now", mmEntry_, mmTime_, cur);
            std::vector<std::pair<float, int>> each;
            std::vector<DB::Result>            res(entries.size());
            for (size_t i = 0; i < entries.size(); ++i)
                if (entries[i].tags & mask) res[i] = db.Search(query, mask, use, static_cast<int>(i), notBefore.data()), each.push_back({res[i].cost, static_cast<int>(i)});
            std::sort(each.begin(), each.end());
            for (size_t i = 0; i < each.size() && i < 3; ++i) line("cand", each[i].second, db.FrameAt(res[static_cast<size_t>(each[i].second)].frame).time, res[static_cast<size_t>(each[i].second)]);
            for (size_t i = 0; i < entries.size(); ++i)
                if (entries[i].tags & DB::kCycle && entries[i].tags & mask && entries[i].bend == 0.0f && res[i].frame >= 0) line("cyc", static_cast<int>(i), db.FrameAt(res[i].frame).time, res[i]);
        }
        mmSinceSearch_        = 0.0f;
        mmAsked_              = asked;
        ++md.searches;
        md.best = best.cost;
        bool switched = false;
        if (best.frame >= 0) {
            const DB::Frame& bf = db.FrameAt(best.frame);
            const DB::Entry& be = entries[static_cast<size_t>(bf.entry)];
            // The same clip a moment off is the same motion: played on, not jumped to (bent round
            // another curve, if the gait is: the bend eases over, the pose does not change).
            float off = std::abs(bf.time - mmTime_);
            if (be.clip->loop) off = std::min(off, be.clip->duration - off);
            const bool same = mmEntry_ >= 0 && be.clip == entries[static_cast<size_t>(mmEntry_)].clip && off < 0.2f * be.rate;
            if (same && bf.entry != mmEntry_ && best.cost < cur.cost) mmEntry_ = bf.entry;
            // A turn begun is played round while the way asked for is still about the way it turns
            // to, and while nothing is far nearer: cut short for another turn, and that one for a
            // third, it stuttered. (A frame four times as near is no tie: the turn was the wrong
            // one, a walking turn for a sprint, held round while the feet skated.)
            const bool tie       = best.cost > 0.25f * cur.cost;
            bool       committed = false;
            if (mmCommit_ && mmEntry_ >= 0) {
                committed = !force && tie && mmTime_ < mmTurnTo_[static_cast<size_t>(mmEntry_)] - 0.05f && glm::length(asked) > 0.3f &&
                            std::abs(AngleDiff(YawOf(asked), mmCommitYaw_)) < Radians(60.0f);
                mmCommit_ = committed;
            }
            // (The hold keeps near ties from flickering.)
            // (A turn or a start just begun is played that long whatever is nearer: keys swapped four
            // times a second began a turning clip at every swap and another a tenth of a second
            // on, seven changes a second, none of them played past its first step.)
            const bool begun = mmEntry_ >= 0 && (entries[static_cast<size_t>(mmEntry_)].tags & (DB::kTurn | DB::kStart | DB::kPivot)) != 0;
            // (Side-stepping likewise, whatever plays: a jog swapped about went by way of the walk's
            // side step to the jog's at every swap, two changes for one.)
            const bool held  = mmSinceSwitch_ < tuning.mmHold && (tie || begun || mmDither_);
            if (stop && !mmStop_) mmStop_ = true, mmCommit_ = false, mmStopPace_ = 1.0f;
            if (!same && (stop || (!committed && (force || (!held && best.cost < cur.cost - tuning.mmKeep))))) {
                if (mmEntry_ >= 0) {
                    md.history.push_back({be.clip->name, bf.time, best.cost, cur.cost, mmClock_, force});
                    if (md.history.size() > 8) md.history.erase(md.history.begin());
                    ++debug_.switches;
                    mmLeftAt_[static_cast<size_t>(mmEntry_)]   = mmClock_;
                    mmLeftTime_[static_cast<size_t>(mmEntry_)] = mmTime_;
                }
                // (Standing with nothing playing yet, the idle goes on from where the idle's own
                // clock has it, as the blend plays it: matched or not, the same stand.)
                const bool had   = mmEntry_ >= 0;
                const bool first = mmEntry_ < 0 && standing && (be.tags & DB::kIdle) && be.clip->loop;
                mmEntry_         = bf.entry;
                mmTime_          = first ? std::fmod(idleTime_, be.clip->duration) : bf.time;
                mmSinceSwitch_ = 0.0f;
                mmStop_        = stop;
                const float to = mmTurnTo_[static_cast<size_t>(bf.entry)];
                mmCommit_      = (be.tags & DB::kTurn) && bf.time < to - 0.05f;
                if (mmCommit_) mmCommitYaw_ = WrapAngle(yaw_ + YawOfQuat(be.clip->RootDelta(bf.time, to).rot));
                // From one frame to another only. With nothing playing before, whoever left the
                // body here has said how to ease out of it (a climb's end, 0.2 s; the blend left,
                // 0.14 s), and a character's first ticks have no pose to ease from at all: eased
                // from the bind pose, the feet were locked where that has them, side by side, not
                // where the stand has them, one 10 cm behind the other, and the body stood less
                // steadily on them for good.
                if (had) TransitionNow((be.tags & DB::kIdle) ? tuning.mmStopBlend : tuning.mmBlend);
                mmSwitched_ = true;
                switched = true;
            }
        }
        const DB::Result& shown = switched || mmEntry_ < 0 ? best : cur;
        md.cost                 = shown.cost;
        for (int g = 0; g < DB::kGroups; ++g) md.group[g] = shown.group[g];
    }
    if (mmEntry_ < 0) return false;

    // Moving freely, the body turns as the clip's root turns, drawn towards the facing's spring and
    // held within tuning.mmFacingMax of it.
    // (On its feet, going somewhere: a body landing, or caught by its muscles, faces as they have
    // it, and one standing does not turn with the sway of its idle's root.)
    if ((entries[static_cast<size_t>(mmEntry_)].tags & DB::kIdle) || state_ != BodyState::Locomotion) clipTurn = 0.0f;
    if (!(wantAim_ || wantHip_ || mmFaceHeld_) && state_ == BodyState::Locomotion) {
        const float k    = Damp(0.69314718f / std::max(tuning.mmFacingHalflife, 1e-3f), dt);
        float       left = AngleDiff(simYaw_, WrapAngle(yaw_ + clipTurn)) * (1.0f - k);
        // (Held softly: a hard stop passed the spring's swings on to the body whole.)
        const float most = Radians(tuning.mmFacingMax);
        left             = most * std::tanh(left / most);
        yaw_             = WrapAngle(simYaw_ - left);
    }

    const DB::Entry& e = entries[static_cast<size_t>(mmEntry_)];
    const Clip&      c = *e.clip;
    c.Sample(mmTime_, out, *sk_);
    // Stride warping: a gait's stride made as much longer or shorter as the capsule goes faster or
    // slower than the clip covers at the pace it is played (which goes only from 0.85 to 1.2 of its
    // own), up to 0.7 and 1.4. Between a walk's fastest and a jog's slowest there was no stride at
    // all, and at the speeds in between the planted foot was left behind or run over.
    {
        float       want   = 1.0f;
        const float played = c.speed * rate;  // m/s the clip covers as played
        if ((e.tags & DB::kCycle) && played > 0.3f && speed > 0.3f) want = std::clamp(speed / played, 0.7f, 1.4f);
        // (Eased over 0.2 s: at 0.1 s, strafing to keys swapped twice a second, the stride was pulled
        // long and short with the speed and the legs went at 1230 rad/s^2.)
        mmStride_ += (want - mmStride_) * Damp(0.69314718f / 0.2f, dt);
        if (std::abs(mmStride_ - 1.0f) > 0.01f) {
            thread_local std::vector<Xform> g;
            ComputeGlobals(*sk_, out, g);
            const auto&     m    = sk_->Map();
            const glm::vec3 way  = SafeNormalize(Flatten(db.Future(mmEntry_, mmTime_, 0.1f).pos), kFwd);  // the way the clip goes (root's frame)
            const glm::vec3 hips = g[static_cast<size_t>(m.hips)].pos;
            glm::vec3       feet[2];
            for (int s = 0; s < 2; ++s) {
                feet[s] = g[static_cast<size_t>(m.foot[s])].pos;
                feet[s] += way * (glm::dot(Flatten(feet[s] - hips), way) * (mmStride_ - 1.0f));
            }
            PlaceFeet(*sk_, out, feet);
        }
    }
    // (Standing, both feet are down, whatever the idle's own marks say of a foot shifted: read off
    // the clip, a foot was now and then let go of the ground, the hips bobbed on rough ground and
    // the body that lands a drop on its feet had one to stand on.)
    for (int s = 0; s < 2; ++s) contact_[s] = (e.tags & DB::kIdle) || c.ContactAt(static_cast<Side>(s), mmTime_) ? 1.0f : 0.0f;

    // The gait phase the upper layers keep step with (a gait's own; through a turn or the idle, on
    // at the pace it had).
    if ((e.tags & DB::kCycle) && c.strideTime > 0.0f) {
        const float cycles = c.duration / c.strideTime;
        const float x      = (mmTime_ / c.duration - c.phaseOffset) * cycles;
        const float whole  = std::floor(x);
        phase_             = x - whole;
        stride_            = static_cast<int>(whole);
        cycleTime_         = c.strideTime / std::max(rate, 1e-3f);
    } else if (e.tags & DB::kIdle) {
        cycleTime_ = 0.0f;
    } else if (cycleTime_ > 0.0f) {
        phase_ += dt / cycleTime_;
        const float whole = std::floor(phase_);
        stride_ += static_cast<int>(whole);
        phase_ -= whole;
    }
    playRate_ = rate;
    reverse_  = false;

    // Orientation warp: what is left between the way the clip goes and the way the capsule goes.
    const glm::vec3 produced = db.Future(mmEntry_, mmTime_, 0.1f).pos / 0.1f;
    float           warpTarget = 0.0f;
    if (tuning.orientationWarp && speed > 0.25f && glm::length(Flatten(produced)) > 0.15f) {
        const float ang = AngleDiff(std::atan2(local.x, local.z), std::atan2(produced.x, produced.z));
        if (std::abs(ang) <= Radians(100.0f)) warpTarget = std::clamp(ang, -Radians(65.0f), Radians(65.0f)) * Saturate(speed / 0.8f);
    }
    if (mmSinceSwitch_ <= 0.0f) warp_ = warpTarget;  // (switched: the warp goes with the new frame)
    else warp_ += (warpTarget - warp_) * Damp(10.0f, dt);

    // LOCO_MM_TICK: every tick of the player's, said: what plays and at what pace, the step the
    // upper layers keep, the capsule's speed.
    if (static const bool tick = std::getenv("LOCO_MM_TICK") != nullptr; tick && id_ == 0)
        std::printf("## tick %.3f %-24s @%6.3f pace %.2f%s phase %.3f stride %d cycle %.3f v %.2f yaw %.1f warp %.1f blocked %.2f\n", mmClock_, e.slot.c_str(), mmTime_, rate / std::max(e.rate, 1e-3f),
                    mmStop_ ? " stop" : "", phase_, stride_, cycleTime_, going, Degrees(yaw_), Degrees(warp_), mover_.BlockedFraction());

    metrics_.speedError = std::abs(glm::length(Flatten(produced)) * rate / std::max(e.rate, 1e-3f) - speed);
    debug_.clipName     = c.name;
    debug_.blend.clear();
    debug_.blend.push_back({c.name, 1.0f});
    debug_.strideTime     = c.strideTime;
    debug_.footPlanIn[0]  = debug_.footPlanIn[1] = -1.0f;
    debug_.gaitReversed   = false;
    md.on          = true;
    md.bend        = mmBend_;
    md.turnRate    = mmViewRate_ + mmAskRelRate_;
    md.clip        = c.name;
    md.time        = mmTime_;
    md.rate        = rate;
    md.entry       = mmEntry_;
    md.frames      = db.FrameCount();
    md.sinceSearch = mmSinceSearch_;
    md.sinceSwitch = mmSinceSwitch_;
    if (mmDraw_) {
        const Xform W = World();
        glm::vec3 ps[DB::kTraj];
        float     ys[DB::kTraj];
        PredictPath(DB::kTraj, DB::kTrajTimes, ps, ys);
        for (int k = 0; k < DB::kTraj; ++k) {
            md.query[k]    = ps[k];
            md.queryDir[k] = DirFromYaw(ys[k]);
            const Xform f  = db.Future(mmEntry_, mmTime_, DB::kTrajTimes[k]);
            md.playing[k]  = W.Apply(f.pos);
            md.playingDir[k] = W.rot * (f.rot * kFwd);
        }
        float times[12], yaws[12];
        for (int i = 0; i < 12; ++i) times[i] = static_cast<float>(i + 1) / 12.0f;
        PredictPath(12, times, md.path, yaws);
        float now[DB::kDims];
        db.Features(*sk_, mmEntry_, mmTime_, now);
        for (int s = 0; s < 2; ++s) {
            const int a = DB::kGroupStart[DB::kFootPos] + 3 * s, v = DB::kGroupStart[DB::kFootVel] + 3 * s;
            md.feet[s]    = W.Apply({now[a], now[a + 1], now[a + 2]});
            md.footVel[s] = W.rot * glm::vec3(now[v], now[v + 1], now[v + 2]);
        }
    }
    return true;
}

}  // namespace loco
