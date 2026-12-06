// Turning on the move.
//
// Running one way and the stick swung round to another, a body does not swing round on its feet
// as it runs: it slows, plants a foot, turns over it and runs on. The animation set has that
// recorded (the turn_* slots: walking, jogging, running and sprinting, 45 to 180 degrees either
// way, off either foot). Each clip runs in straight, turns, and runs on.
//
// BuildTurns reads off each clip's root when the turn begins (the body slows or swings), when it is
// done, the speed it runs in at and where its steps fall in the run-in. A swing of the stick of 130
// degrees or more on the move (a turn about) picks the clip nearest in angle, speed and step, and
// plays it from the point just before its turn that is in step with the gait being played (no foot
// is put somewhere else to start it). Less than that, the body bends round on the move.
// The capsule goes where the stick says throughout, on the same spring as on the run: the player
// keeps the body under control. The clip only poses it: its time is kept to how far the capsule's
// velocity has come round, its turn bent to where the stick points. A stick swung on elsewhere
// ends it. Once round, the gait takes over from where the clip has the feet.
#include <algorithm>
#include <cmath>

#include "character/Character.h"
#include "core/Math.h"

namespace loco {

namespace {
// The stick this far from the facing, on the move: a turn about. (At 65 every sharp corner played a
// clip whose root carried the body on the old way for up to a stride, and the stick did nothing
// meanwhile: the player felt the body taken from them.)
constexpr float kSwingDeg  = 130.0f;
constexpr float kMinSpeed  = 0.9f;   // m/s: slower, the body just turns on its feet
constexpr float kMostBend  = 1.5f, kLeastBend = 0.6f;   // a clip's turn bent at most this much
// ... its speed (the clip played faster or slower). No clip far off the body's own speed: a jogger
// at 3.2 m/s turned on a run recorded at 5 (0.64 of it) went up to 4.8 m/s for the turn and took two
// seconds to come round.
constexpr float kMostPace  = 1.25f, kLeastPace = 0.8f;
// The clip played at the speed the body comes in at, within these: a little faster or slower is not
// seen, more is. (Not slower than 0.95: a jogging body on a running clip turned at the clip's own
// speed less 15%, a turn about taking a fifth of a second longer than the recorded one.)
constexpr float kMostRate = 1.2f, kLeastRate = 0.95f;
}  // namespace

float Character::TurnClip::YawAt(float t) const {
    if (yaw.empty() || !clip) return 0.0f;
    const float f  = std::clamp(t * clip->sampleRate, 0.0f, static_cast<float>(yaw.size() - 1));
    const int   f0 = static_cast<int>(f);
    const int   f1 = std::min(f0 + 1, static_cast<int>(yaw.size()) - 1);
    return Lerp(yaw[static_cast<size_t>(f0)], yaw[static_cast<size_t>(f1)], f - static_cast<float>(f0));
}

void Character::BuildTurns() {
    turns_.clear();
    if (!anims_ || !sk_) return;
    const auto&        m = sk_->Map();
    Pose               pose;
    std::vector<Xform> g;
    for (const AnimSlot& slot : anims_->Slots()) {
        if (slot.name.rfind("turn_", 0) != 0 || !slot.clip) continue;
        const Clip& c = *slot.clip;
        const int   n = static_cast<int>(c.motion.size());
        if (n < 20 || c.sampleRate <= 0.0f) continue;
        TurnClip tc;
        tc.clip   = &c;
        tc.family = slot.name.rfind("turn_walk", 0) == 0 ? 0.0f : slot.name.rfind("turn_jog", 0) == 0 ? 1.0f : slot.name.rfind("turn_sprint", 0) == 0 ? 2.0f : 1.5f;
        tc.yaw.resize(static_cast<size_t>(n));
        tc.yaw[0] = c.motion[0].yaw;
        for (int f = 1; f < n; ++f) tc.yaw[static_cast<size_t>(f)] = tc.yaw[static_cast<size_t>(f - 1)] + AngleDiff(c.motion[static_cast<size_t>(f)].yaw, c.motion[static_cast<size_t>(f - 1)].yaw);
        tc.angle = tc.yaw.back() - tc.yaw.front();
        if (std::abs(tc.angle) < Radians(30.0f)) continue;
        auto speed  = [&](int f) {
            const int a = std::max(f - 2, 0), b = std::min(f + 2, n - 1);
            return glm::length(Flatten(c.motion[static_cast<size_t>(b)].pos - c.motion[static_cast<size_t>(a)].pos)) * c.sampleRate / static_cast<float>(std::max(b - a, 1));
        };
        // The turn proper: the stretch round the fastest swing of the root where it swings at a
        // quarter of that rate or more. (Six per cent of the angle, as before, found a slow drift of
        // the run-in a second ahead of the turn: the body ran on straight for a second first.)
        std::vector<float> rate(static_cast<size_t>(n), 0.0f);
        int                peak = 0;
        for (int f = 0; f < n; ++f) {
            const int a = std::max(f - 2, 0), b = std::min(f + 2, n - 1);
            rate[static_cast<size_t>(f)] = (tc.yaw[static_cast<size_t>(b)] - tc.yaw[static_cast<size_t>(a)]) * c.sampleRate / static_cast<float>(std::max(b - a, 1)) * (tc.angle > 0.0f ? 1.0f : -1.0f);
            if (rate[static_cast<size_t>(f)] > rate[static_cast<size_t>(peak)]) peak = f;
        }
        const float top   = rate[static_cast<size_t>(peak)];
        int         swing = peak, done = peak;
        while (swing > 0 && rate[static_cast<size_t>(swing - 1)] >= 0.25f * top) --swing;
        while (done < n - 1 && rate[static_cast<size_t>(done + 1)] >= 0.2f * top) ++done;
        // The speed it runs in at: before it slows or swings (the first 0.4 s at most).
        const int inEnd = std::max(std::min(swing, static_cast<int>(0.4f * c.sampleRate)), 3);
        float     sum   = 0.0f;
        for (int f = 0; f < inEnd; ++f) sum += speed(f);
        tc.speedIn = sum / static_cast<float>(inEnd);
        if (tc.speedIn < 0.3f) continue;
        // ... and the turn begins where the body slows down, if it does before it swings round
        // (a turn about is mostly a stop on the leading foot first).
        int slow = swing;
        for (int f = inEnd; f < swing; ++f) {
            if (speed(f) < 0.8f * tc.speedIn) {
                slow = f;
                break;
            }
        }
        tc.from = static_cast<float>(std::min(swing, slow)) / c.sampleRate;
        tc.to   = static_cast<float>(done) / c.sampleRate;
        // How far the root's velocity has come round, frame by frame: from the run-in's (as above)
        // to the run-out's (the last 0.2 s), along the way it runs out.
        {
            auto rootVel = [&](int f) {
                const int a = std::max(f - 2, 0), b = std::min(f + 2, n - 1);
                return Flatten(c.motion[static_cast<size_t>(b)].pos - c.motion[static_cast<size_t>(a)].pos) * (c.sampleRate / static_cast<float>(std::max(b - a, 1)));
            };
            glm::vec3 vIn(0.0f), vOut(0.0f);
            for (int f = 0; f < inEnd; ++f) vIn += rootVel(f) / static_cast<float>(inEnd);
            const int outFrom = std::max(n - 1 - static_cast<int>(0.2f * c.sampleRate), done);
            for (int f = outFrom; f < n; ++f) vOut += rootVel(f) / static_cast<float>(n - outFrom);
            const glm::vec3 d1    = SafeNormalize(vOut, glm::vec3(std::sin(tc.yaw.back()), 0.0f, std::cos(tc.yaw.back())));
            const float     a0    = glm::dot(vIn, d1), a1 = glm::dot(vOut, d1);
            const int       begin = static_cast<int>(tc.from * c.sampleRate);
            float           most  = 0.0f;
            tc.accel = a1 - a0 > 0.3f ? (a1 - a0) / std::max(tc.to - tc.from, 0.1f) : 0.0f;
            // ... or its quickest tenth of a second, if quicker: the root comes round fastest as the
            // weight goes over the turning foot, and a capsule held to the mean came round later
            // than the clip on its own (walking turned about, by 0.05 s).
            if (tc.accel > 0.0f) {
                const int w = std::max(1, static_cast<int>(0.05f * c.sampleRate + 0.5f));
                for (int f = begin + w; f + w < std::min(done + w, n); ++f)
                    tc.accel = std::max(tc.accel, (glm::dot(rootVel(f + w), d1) - glm::dot(rootVel(f - w), d1)) * c.sampleRate / static_cast<float>(2 * w));
            }
            tc.prog.assign(static_cast<size_t>(n), 0.0f);
            for (int f = begin; f < n; ++f) {
                // (A clip that ends standing has no run-out to come round to: the clock instead.)
                const float u = a1 - a0 > 0.3f ? Saturate((glm::dot(rootVel(f), d1) - a0) / (a1 - a0))
                                               : Saturate(static_cast<float>(f - begin) / static_cast<float>(std::max(done - begin, 1)));
                most                            = std::max(most, u);
                tc.prog[static_cast<size_t>(f)] = most;
            }
        }
        // The run-in's feet, frame by frame (what StartTurn matches the body's against), and its
        // steps: the instants the left foot is furthest ahead of the right along the way the body
        // goes (the gait's phase 0, as in the locomotion clips).
        if (m.foot[kLeft] >= 0 && m.foot[kRight] >= 0) {
            const int last = static_cast<int>(tc.from * c.sampleRate);
            float     prev2 = -1e9f, prev = -1e9f;
            float     plants[2] = {-1.0f, -1.0f};  // the last two
            for (int f = 0; f <= last + 1 && f < n; ++f) {
                c.Sample(static_cast<float>(f) / c.sampleRate, pose, *sk_);
                ComputeGlobals(*sk_, pose, g);
                tc.feet.push_back(g[static_cast<size_t>(m.foot[kLeft])].pos);
                tc.feet.push_back(g[static_cast<size_t>(m.foot[kRight])].pos);
                if (f % 2) continue;
                // (Pose space: the root frame of that instant, facing +Z.)
                const float ahead = g[static_cast<size_t>(m.foot[kLeft])].pos.z - g[static_cast<size_t>(m.foot[kRight])].pos.z;
                if (prev > prev2 && prev >= ahead && prev > 0.08f && f >= 4) {
                    const float at = static_cast<float>(f - 2) / c.sampleRate;
                    if (at <= tc.from + 1e-3f) plants[0] = plants[1], plants[1] = at;
                }
                prev2 = prev;
                prev  = ahead;
            }
            tc.leftPlant = plants[1];
            if (plants[0] >= 0.0f && plants[1] > plants[0]) tc.stride = plants[1] - plants[0];
        }
        turns_.push_back(std::move(tc));
    }
}

void Character::TryTurn(const glm::vec3& desired, float mag, bool strafe, float dt) {
    turnRest_ = std::max(turnRest_ - dt, 0.0f);
    const bool able = tuning.turnClips && !turns_.empty() && state_ == BodyState::Locomotion && !strafe && !crouched_ && twoHand_ < 0 && !Reaching() &&
                      sipT_ < 0.0f && mover_.Grounded() && travWant_ <= 0.0f && followT_ <= 0.0f && !previewClip_ && turnRest_ <= 0.0f &&
                      !tuning.motionMatching && !cover_.on;  // (matched, the turning clips are frames like any other)
    // On the move means going the way the body faces: from a standstill (or a body still coming
    // round on its feet, already going the new way) there is nothing to turn out of.
    const glm::vec3 vel    = Flatten(simVel_);
    const float     speed  = glm::length(vel);
    const bool      onward = speed > kMinSpeed && glm::dot(vel / std::max(speed, 1e-4f), DirFromYaw(yaw_)) > std::cos(Radians(35.0f));
    float           swing  = 0.0f;
    if (able && mag > 0.5f && onward && glm::length(desired) > 0.3f) swing = AngleDiff(YawOf(desired), yaw_);
    if (std::abs(swing) < Radians(kSwingDeg)) {
        turnSeen_      = -1.0f;
        turnSeenAngle_ = swing;
        return;
    }
    // A stick swung round passes the angles in between on the way: the turn is chosen once it has
    // stopped (or after a few ticks). A key is there at once.
    turnSeen_ = turnSeen_ < 0.0f ? 0.0f : turnSeen_ + dt;
    const bool settled = std::abs(AngleDiff(swing, turnSeenAngle_)) < Radians(4.0f) || turnSeen_ >= 0.06f;
    turnSeenAngle_     = swing;
    if (settled) StartTurn(desired);
}

bool Character::StartTurn(const glm::vec3& desired) {
    const float speedNow = glm::length(Flatten(simVel_));
    const float swing    = AngleDiff(YawOf(desired), yaw_);
    int         best     = -1;
    float       bestCost = 1e9f, bestStart = 0.0f, bestBend = 1.0f, bestPace = 1.0f;
    // The body's feet now and how they go (pose space), to be met by the clip's run-in.
    glm::vec3 feetNow[2]{}, feetVel[2]{};
    bool      haveFeet = false;
    if (static_cast<int>(prevPose_.local.size()) == sk_->Count() && static_cast<int>(prevPrevPose_.local.size()) == sk_->Count()) {
        std::vector<Xform> now, before;
        ComputeGlobals(*sk_, prevPose_, now);
        ComputeGlobals(*sk_, prevPrevPose_, before);
        for (int s = 0; s < 2; ++s) {
            const size_t f = static_cast<size_t>(sk_->Map().foot[s]);
            feetNow[s]     = now[f].pos;
            feetVel[s]     = (now[f].pos - before[f].pos) * 60.0f;
        }
        haveFeet = true;
    }
    // The gait the body is in, on the same scale as the clips' (0 walking, 1 jogging, 2 sprinting).
    const float gait = speedNow < tuning.jogSpeed ? Saturate((speedNow - tuning.walkSpeed) / std::max(tuning.jogSpeed - tuning.walkSpeed, 0.1f))
                                                  : 1.0f + Saturate((speedNow - tuning.jogSpeed) / std::max(tuning.sprintSpeed - tuning.jogSpeed, 0.1f));
    for (size_t i = 0; i < turns_.size(); ++i) {
        const TurnClip& tc = turns_[i];
        // Round the way the stick went, or, for one swung straight back, either way.
        float want = swing;
        if (tc.angle * swing < 0.0f) {
            if (std::abs(swing) < Radians(160.0f)) continue;
            want = swing > 0.0f ? swing - 2.0f * kPi : swing + 2.0f * kPi;
        }
        const float bend = want / tc.angle, pace = speedNow / tc.speedIn;
        if (bend < kLeastBend || bend > kMostBend || pace < kLeastPace || pace > kMostPace) continue;
        // In step: the point of the run-in, up to a stride before the turn begins, where its feet
        // are where the body's are and going the same way (the blend into it, 0.12 s, then has
        // nothing to swing; a foot put somewhere else to start the clip is seen). The later the
        // better: the turn comes sooner.
        const float rateIn = std::clamp(pace, kLeastRate, kMostRate);
        const float lead   = 0.12f;
        const int   frames = static_cast<int>(tc.feet.size() / 2);
        float       start = std::max(tc.from - lead, 0.0f), wait = lead / rateIn, apart = 0.6f;  // (none to match: as far off as a stride)
        if (haveFeet && frames >= 3) {
            const float sr    = tc.clip->sampleRate;
            // (Not from further back than a quarter second: the capsule brakes from the swing on, and a
            // run-in played on meanwhile has the body running the old way while it stops.)
            const int   first = std::max(1, static_cast<int>((tc.from - 0.25f) * sr));
            const int   last  = std::min(frames - 2, std::max(static_cast<int>((tc.from - lead) * sr), 1));
            float       found = 1e9f;
            for (int f = std::min(first, last); f <= last; ++f) {
                float d = 0.0f;
                for (int s = 0; s < 2; ++s) {
                    const glm::vec3 at  = tc.feet[static_cast<size_t>(f * 2 + s)];
                    const glm::vec3 vel = (tc.feet[static_cast<size_t>((f + 1) * 2 + s)] - tc.feet[static_cast<size_t>((f - 1) * 2 + s)]) * (0.5f * sr * rateIn);
                    d += glm::length(at - feetNow[s]) + 0.08f * glm::length(vel - feetVel[s]);
                }
                const float t = static_cast<float>(f) / sr;
                d += 0.3f * (tc.from - t) / rateIn;  // (sooner is better)
                if (d < found) found = d, start = t;
            }
            wait  = (tc.from - start) / rateIn;
            apart = found - 0.3f * wait;
        }
        // Nearest in speed and gait first (a sprinter turning on a jogging clip is seen at once;
        // an angle a little off is bent in as it turns), then in angle; then in step, and the one
        // that turns soonest (the foot that is coming down now is the one to turn on).
        const float cost = 2.0f * std::abs(std::log(bend)) + 3.0f * std::abs(std::log(pace)) + 1.2f * std::abs(tc.family - gait) + 0.8f * wait + 1.5f * apart;
        if (cost < bestCost) bestCost = cost, best = static_cast<int>(i), bestStart = start, bestBend = bend, bestPace = pace;
    }
    if (best < 0) return false;
    turn_        = best;
    turnScale_   = bestBend;
    yawVel_      = 0.0f;
    turnV0_      = Flatten(simVel_);
    turnGoalYaw_ = YawOf(desired);
    turnTime_    = 0.0f;
    turnWarp_    = 1.0f;
    StartAction(ActionKind::Turn, turns_[static_cast<size_t>(best)].clip, 0.12f);
    actionTime_ = bestStart;
    actionRate_ = std::clamp(bestPace, kLeastRate, kMostRate);
    ++debug_.turns;
    return true;
}

bool Character::UpdateTurn(const glm::vec3& desired, float mag, bool aim, float dt) {
    const TurnClip& tc = turns_[static_cast<size_t>(turn_)];
    const Clip&     c  = *tc.clip;
    // Aiming or shooting: the weapon comes up at once, the legs strafe.
    if (aim) {
        EndTurn(0.12f);
        return false;
    }
    // The stick swung on somewhere else (well off where it pointed as the turn began, or back the
    // way the body was going): not this turn any more. The gait takes the body the new way.
    if (mag > 0.5f && std::abs(AngleDiff(YawOf(desired), turnGoalYaw_)) > Radians(60.0f)) {
        EndTurn(0.15f);
        return false;
    }
    turnTime_ += dt;
    // The capsule goes where the stick says, on the same spring as on the run, no quicker than
    // the clip can be played to keep up (tuning.turnWarpMax).
    {
        const float     hl     = glm::length(desired) >= glm::length(simVel_) ? tuning.accelHalflife : tuning.decelHalflife;
        const glm::vec3 before = simVel_;
        SpringDamper(simVel_, simAcc_, desired, hl, dt);
        const glm::vec3 dv   = simVel_ - before;
        const float     most = tc.accel * actionRate_ * tuning.turnWarpMax;
        if (most > 0.0f && dt > 0.0f && glm::length(dv) > most * dt) {
            simVel_ = before + dv * (most * dt / glm::length(dv));
            simAcc_ = (simVel_ - before) / dt;  // (the spring goes on from what was done)
        }
        mover_.Move(simVel_, dt);
    }
    // How far its velocity has come round: from what it was as the turn began to what the stick
    // asks, along the way the stick points.
    const float     want = glm::length(desired);
    const glm::vec3 goal = want > 0.3f ? desired / want : DirFromYaw(turnGoalYaw_);
    const float     a0   = glm::dot(turnV0_, goal);
    const float     u    = Saturate((glm::dot(simVel_, goal) - a0) / std::max(want - a0, 0.3f));
    // The clip kept to it: up to the turn at its own pace (faster once the capsule is well into
    // braking), then making for the frame where its root has come round as far, a tenth of a
    // second ahead; round, on through its run-out to where it runs as fast as the capsule goes
    // (hurried while it runs slower). The rate eases from one to the next: a rate that jumped
    // jolted the limbs. (Between a third of its pace and a little over tuning.turnWarpMax, to
    // catch up: the pose neither stops nor leaps.)
    const float t0        = actionTime_;
    const float capSpeed  = glm::length(simVel_);
    const float clipSpeed = glm::length(Flatten(c.RootDelta(std::max(t0 - 0.05f, 0.0f), t0).pos)) / 0.05f * actionRate_;
    float       wantWarp  = u > 0.15f && t0 < tc.from ? 1.6f : 1.0f;
    if (t0 >= tc.from && t0 < tc.to && !tc.prog.empty()) {
        int f = std::clamp(static_cast<int>(t0 * c.sampleRate), 0, static_cast<int>(tc.prog.size()) - 1);
        while (f + 1 < static_cast<int>(tc.prog.size()) && tc.prog[static_cast<size_t>(f)] < u) ++f;
        wantWarp = std::clamp((static_cast<float>(f) / c.sampleRate - t0) / (0.1f * actionRate_), 0.35f, 1.2f * tuning.turnWarpMax);
    } else if (t0 >= tc.to && capSpeed > 1.15f * clipSpeed) {
        wantWarp = tuning.turnWarpMax;
    }
    turnWarp_ += (wantWarp - turnWarp_) * Damp(12.0f, dt);
    actionTime_ = std::min(t0 + dt * actionRate_ * turnWarp_, c.duration);
    // What is left of the turn bent to where the stick points now: it may have gone on round, or
    // come back a little. (Let go, the clip's own turn is finished.)
    if (mag > 0.3f && t0 < tc.to) {
        float left = AngleDiff(YawOf(desired), yaw_);
        if (left * tc.angle < 0.0f && std::abs(left) > Radians(100.0f)) left += tc.angle > 0.0f ? 2.0f * kPi : -2.0f * kPi;
        const float clipLeft = tc.YawAt(tc.to) - tc.YawAt(t0);
        if (std::abs(clipLeft) > Radians(8.0f)) turnScale_ += (std::clamp(left / clipLeft, kLeastBend, kMostBend) - turnScale_) * Damp(10.0f, dt);
    }
    yaw_ = WrapAngle(yaw_ + (tc.YawAt(actionTime_) - tc.YawAt(t0)) * turnScale_);
    // Round, running on out of it: a little more or less round, as the stick has it.
    if (t0 >= tc.to && mag > 0.3f) yaw_ = WrapAngle(yaw_ + std::clamp(AngleDiff(YawOf(desired), yaw_), -Radians(120.0f) * dt, Radians(120.0f) * dt));
    // Over: round and the clip running as fast as the capsule goes (the gait takes it from there,
    // in its own stride: handed over while the clip still ran a jog, a sprint took its legs with a
    // jolt), or let go of once round.
    const bool upToSpeed = clipSpeed >= 0.85f * capSpeed;
    const bool round     = (actionTime_ >= tc.to + 0.08f && upToSpeed) || actionTime_ >= c.duration - 0.2f || turnTime_ > 2.0f;
    if (round || (mag < 0.1f && actionTime_ >= tc.to - 0.15f)) {
        EndTurn(0.2f);
        return false;
    }
    // Not begun yet and let go of: the body stops instead.
    if (t0 < tc.from && mag < 0.1f) {
        EndTurn(0.15f);
        return false;
    }
    if (!mover_.Grounded() && mover_.AirTime() > 0.14f) {  // ran off an edge while turning
        EndTurn(0.12f);
        return false;
    }
    return true;
}

void Character::EndTurn(float halflife) {
    // Where the clip has the feet and which way they are going: the gait carries on from there.
    // (Started at whatever phase it was left in, a foot was flung ahead and drawn back.)
    if (static_cast<int>(prevPose_.local.size()) == sk_->Count() && static_cast<int>(prevPrevPose_.local.size()) == sk_->Count()) {
        std::vector<Xform> now, before;
        ComputeGlobals(*sk_, prevPose_, now);
        ComputeGlobals(*sk_, prevPrevPose_, before);
        for (int s = 0; s < 2; ++s) {
            const size_t f   = static_cast<size_t>(sk_->Map().foot[s]);
            matchFeet_[s]    = now[f].pos;
            matchFootVel_[s] = (now[f].pos - before[f].pos) * 60.0f;
        }
        matchGait_ = glm::length(simVel_) > 0.8f;
    }
    turn_      = -1;
    turnRest_  = 0.25f;
    turnSeen_  = -1.0f;
    yawVel_    = 0.0f;
    action_    = ActionKind::None;
    SetState(BodyState::Locomotion);
    TransitionNow(halflife);
}

}  // namespace loco
