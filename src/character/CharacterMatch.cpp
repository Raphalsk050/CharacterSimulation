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
}

void Character::PredictPath(int n, const float* times, glm::vec3* pos, float* yaw) const {
    // The velocity spring of UpdateMotion and the facing's spring run on a sixtieth of a second at
    // a time, the way asked for and the facing's goal turning on: as the view turns now (a camera
    // going round keeps going round, and the capsule runs a curve, not a corner), and as the stick
    // sweeps against the view now, fading within a tenth of a second or so (a thumb swings the
    // stick to and fro; it seldom goes round and round). Each held to half a turn a second.
    const float view = std::clamp(mmViewRate_, -kPi, kPi), askW = std::clamp(mmAskRelRate_, -kPi, kPi), faceW = std::clamp(mmFaceRelRate_, -kPi, kPi);
    constexpr float kFade = 0.12f;
    glm::vec3   goal = Flatten(debug_.desiredVelocity), v = Flatten(simVel_), a = Flatten(simAcc_), p = mover_.Feet();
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

bool Character::EvaluateMatched(float dt, Pose& out, float speed, const glm::vec3& local) {
    auto& md = debug_.match;
    if (!tuning.motionMatching || crouchAlpha_ > 0.0f || previewClip_) return false;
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
    if (fresh) mmEntry_ = -1, mmBend_ = 0.0f, mmCommit_ = false, mmYawRateWas_ = mmYawOff_ = 0.0f, mmSwitched_ = false;  // not matched last tick: start afresh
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
        mmLetGo_  = has ? 0.0f : mmLetGo_ + dt;
    }
    mmClock_ += dt;
    mmSinceSearch_ += dt;
    mmSinceSwitch_ += dt;
    const uint32_t mask = wantAim_ ? DB::kAim : DB::kFree;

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

    if (force || swung || mmSinceSearch_ >= tuning.mmSearchEvery) {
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
        const float going     = glm::length(Flatten(simVel_));
        // Setting off is looked for only from about a stand, and coming to a stand only with the
        // stick let go, as Epic's matching keeps them in databases of their own, searched in those
        // states alone: looked for everywhere, the run-out of a start turning round, and the first
        // steps of a stop, were taken mid-run whenever the stick swung, 2.7 changes a second in a
        // slalom. (Let go a tenth of a second: a key swapped leaves a tick or two with none held.)
        const bool setOff = glm::length(asked) > 0.3f && going < 0.4f * tuning.walkSpeed;
        const bool stopAt = mmLetGo_ >= 0.1f;
        // Turning round on the move, likewise only when the way asked for is back the way it goes.
        const bool reverse = glm::length(asked) > 0.3f && going > 0.4f * tuning.walkSpeed && glm::dot(glm::normalize(asked), Flatten(simVel_) / going) < -0.3f;
        for (size_t i = 0; i < entries.size(); ++i) {
            if (entries[i].clip->loop) continue;
            const float in     = mmTurnSpeed_[i];
            const bool  paced  = in <= 0.0f || going < 1.0f || (in > going / 1.6f && in < going * 1.6f);
            if ((!turnAsked || !paced) && (entries[i].tags & DB::kTurn) && static_cast<int>(i) != mmEntry_) notBefore[i] = 1e30f;
            if (((entries[i].tags & DB::kStart) && !setOff) || ((entries[i].tags & DB::kStop) && !stopAt) || ((entries[i].tags & DB::kPivot) && !reverse))
                if (static_cast<int>(i) != mmEntry_) notBefore[i] = 1e30f;
            if (mmClock_ - mmLeftAt_[i] < tuning.mmReselect) notBefore[i] = std::max(notBefore[i], mmLeftTime_[i]);
            if (static_cast<int>(i) == mmEntry_) notBefore[i] = force ? 1e30f : std::max(notBefore[i], mmTime_ - 0.1f * entries[i].rate);
        }
        DB::Result best = db.Search(query, mask, use, -1, notBefore.data());
        // Nor jumped along: a turn, start or stop playing is played on (a moment off is the same
        // motion, below), or left. (Skipped to its run-out as a key swapped, then left for another
        // turn the next tick: two changes for one, and the planted foot skated 1.7 cm in a tick.)
        if (best.frame >= 0 && mmEntry_ >= 0 && !force) {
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
            const bool held = mmSinceSwitch_ < tuning.mmHold && tie;
            if (!same && !committed && (force || (!held && best.cost < cur.cost - tuning.mmKeep))) {
                if (mmEntry_ >= 0) {
                    md.history.push_back({be.clip->name, bf.time, best.cost, cur.cost, mmClock_, force});
                    if (md.history.size() > 8) md.history.erase(md.history.begin());
                    ++debug_.switches;
                    mmLeftAt_[static_cast<size_t>(mmEntry_)]   = mmClock_;
                    mmLeftTime_[static_cast<size_t>(mmEntry_)] = mmTime_;
                }
                mmEntry_       = bf.entry;
                mmTime_        = bf.time;
                mmSinceSwitch_ = 0.0f;
                const float to = mmTurnTo_[static_cast<size_t>(bf.entry)];
                mmCommit_      = (be.tags & DB::kTurn) && bf.time < to - 0.05f;
                if (mmCommit_) mmCommitYaw_ = WrapAngle(yaw_ + YawOfQuat(be.clip->RootDelta(bf.time, to).rot));
                TransitionNow((be.tags & DB::kIdle) ? tuning.mmStopBlend : tuning.mmBlend);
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
    if (!(wantAim_ || wantHip_)) {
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
    for (int s = 0; s < 2; ++s) contact_[s] = c.ContactAt(static_cast<Side>(s), mmTime_) ? 1.0f : 0.0f;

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
