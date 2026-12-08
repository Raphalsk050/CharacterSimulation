// CharacterMelee.cpp - punching with bare fists. With nothing in the hands the fire button throws a
// punch; pressed again in time it throws the next of the pack's three (heavy_punch_a, b, c), and
// after the third the first again. A punch lands only where the fist really goes: each tick of its
// window the knuckles' sphere is swept from where it was to where it is, and the world looks for a
// head's hitbox on that path (Simulation::Strike). A fist that meets a chest, an arm or the air
// lands nothing. What the clip does is read off the clip itself (which hand, when it strikes, from
// when it is on its way), so another set of punches needs no numbers here. Aimed at someone, the
// punch is fitted to their head the way a person fits one: the step in made longer or shorter, the
// body turned, the arm bent a little towards the head; past what that can make up, it misses.
#include <algorithm>

#include "character/Character.h"

namespace loco {

namespace {

constexpr float kSampleRate = 60.0f;

// The knuckles of a fist in a pose (character space): halfway along the middle finger's first
// bone, the face of a closed fist; without finger bones, a hand's length on from the wrist.
glm::vec3 Knuckles(const Skeleton& sk, const std::vector<Xform>& g, Side s) {
    const auto& m  = sk.Map();
    const int   f0 = m.finger[s][2][0], f1 = m.finger[s][2][1];
    if (f0 >= 0 && f1 >= 0) return 0.5f * (g[static_cast<size_t>(f0)].pos + g[static_cast<size_t>(f1)].pos);
    const glm::vec3 hand = g[static_cast<size_t>(m.hand[s])].pos;
    if (f0 >= 0) return g[static_cast<size_t>(f0)].pos + 0.4f * (g[static_cast<size_t>(f0)].pos - hand);
    const glm::vec3 arm = hand - g[static_cast<size_t>(m.lowerArm[s])].pos;
    return hand + SafeNormalize(arm, kFwd) * (0.09f * sk.Height() / 1.8f);
}

glm::vec3 Capped(const glm::vec3& v, float most) {
    const float l = glm::length(v);
    return l > most && l > 1e-6f ? v * (most / l) : v;
}

glm::vec3 NearestOnSegment(const glm::vec3& p, const glm::vec3& a, const glm::vec3& b) {
    const glm::vec3 ab = b - a;
    const float     l2 = glm::dot(ab, ab);
    return l2 < 1e-12f ? a : a + ab * std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f);
}

}  // namespace

// --------------------------------------------------------------------------------------------
// The clips
// --------------------------------------------------------------------------------------------
void Character::BuildMeleeClips() {
    // The head as the skin has it: the skin points the head bone (or one below it: a jaw, the eyes)
    // carries most, in the head bone's frame, held by a capsule up the head (the way up at rest)
    // round their middle, wide enough for all but the furthest twentieth of them and from the chin
    // to the crown.
    {
        const auto&            m    = sk_->Map();
        const Xform            bind = (*sk_)[m.head].bindGlobal;
        const Xform            inv  = bind.Inverse();
        const glm::vec3        up   = SafeNormalize(glm::conjugate(bind.rot) * kUp, kUp);
        std::vector<glm::vec3> pts;
        for (const SkinVertex& v : sk_->BodySkin()) {
            int k = 0;
            for (int i = 1; i < 4; ++i) if (v.weight[i] > v.weight[k]) k = i;
            if (v.bone[k] == m.head || (v.bone[k] >= 0 && sk_->IsDescendant(v.bone[k], m.head))) pts.push_back(inv.Apply(v.bind));
        }
        headR_ = 0.0f;
        if (pts.size() >= 12) {
            glm::vec3          mid(0.0f);
            std::vector<float> along;
            for (const glm::vec3& q : pts) mid += q - up * glm::dot(q, up), along.push_back(glm::dot(q, up));
            mid /= static_cast<float>(pts.size());
            std::vector<float> off;
            for (const glm::vec3& q : pts) off.push_back(glm::length(q - up * glm::dot(q, up) - mid));
            std::sort(off.begin(), off.end());
            std::sort(along.begin(), along.end());
            const float r  = std::clamp(off[off.size() * 95 / 100], 0.05f, 0.14f);
            const float lo = along[along.size() / 50] + r, hi = along[along.size() - 1 - along.size() / 50] - r;
            headA_         = mid + up * std::min(lo, 0.5f * (lo + hi));
            headB_         = mid + up * std::max(hi, 0.5f * (lo + hi));
            headR_         = r;
        } else if (ragdoll_.Parts().size() > static_cast<size_t>(Ragdoll::Head)) {
            // (No skin to go by: the ragdoll's head sphere.)
            const RagdollPart& h = ragdoll_.Parts()[Ragdoll::Head];
            headA_ = headB_ = h.boneToBody.pos;
            headR_          = h.shape.type == ShapeDesc::Sphere ? h.shape.radius : 0.1f;
        }
    }
    static const char* const kMoves[3] = {"punch_a", "punch_b", "punch_c"};
    Pose                     p;
    std::vector<Xform>       g;
    for (int i = 0; i < 3; ++i) {
        PunchMove& pm = punchMoves_[i];
        pm            = PunchMove{};
        const Clip* c = anims_->Get(kMoves[i]);
        if (!c || c->duration <= 0.1f) continue;
        // Each fist through the clip in the root's own frame at the time, and in the frame the clip
        // starts in (the root's own way added).
        const int              n = std::max(2, static_cast<int>(c->duration * kSampleRate));
        std::vector<glm::vec3> fist[2], own[2];
        std::vector<Xform>     root;
        for (int k = 0; k <= n; ++k) {
            const float t = c->duration * static_cast<float>(k) / static_cast<float>(n);
            c->Sample(t, p, *sk_);
            ComputeGlobals(*sk_, p, g);
            root.push_back(c->RootDelta(0.0f, t));
            for (int s = 0; s < 2; ++s) {
                own[s].push_back(Knuckles(*sk_, g, static_cast<Side>(s)));
                fist[s].push_back(root.back().Apply(own[s].back()));
            }
        }
        const float dt    = c->duration / static_cast<float>(n);
        auto        speed = [&](int s, int k) { return glm::distance(fist[s][static_cast<size_t>(k) + 1], fist[s][static_cast<size_t>(k)]) / dt; };
        // The hand that strikes: the one whose fist goes fastest.
        float top = -1.0f;
        int   kp  = 0;
        for (int s = 0; s < 2; ++s) {
            for (int k = 0; k < n; ++k) {
                if (speed(s, k) > top) top = speed(s, k), kp = k, pm.hand = s;
            }
        }
        const auto& f = fist[pm.hand];
        // The blow is that fast stretch (two fifths of the top speed or more). It strikes where the
        // arm is furthest out from the body (level) while the fist is still at the height it was
        // thrown at (within 6 cm of its highest there). (The furthest the fist went of all was the
        // follow-through, 30 cm lower, the arm falling: 0.1 s after a straight right had landed.)
        int k0 = kp, k1 = kp + 1;
        while (k0 > 0 && speed(pm.hand, k0 - 1) >= 0.4f * top) --k0;
        while (k1 < n && speed(pm.hand, k1) >= 0.4f * top) ++k1;
        float high = -1e9f;
        for (int k = k0; k <= k1; ++k) high = std::max(high, f[static_cast<size_t>(k)].y);
        float out = -1.0f;
        int   at  = kp;
        for (int k = k0; k <= k1; ++k) {
            if (f[static_cast<size_t>(k)].y < high - 0.06f) continue;
            const float o = glm::length(Flatten(f[static_cast<size_t>(k)] - root[static_cast<size_t>(k)].pos));
            if (o > out) out = o, at = k;
        }
        pm.clip   = c;
        pm.strike = static_cast<float>(at) * dt;
        // Live from when the fist is on its way (a tenth to a quarter of a second before the strike)
        // to a moment after it.
        pm.from = std::clamp(static_cast<float>(k0) * dt, std::max(pm.strike - 0.25f, 0.0f), std::max(pm.strike - 0.1f, 0.0f));
        pm.to   = std::min(pm.strike + 0.08f, c->duration);
        pm.at   = f[static_cast<size_t>(at)];
        pm.step = root[static_cast<size_t>(at)].pos;
        pm.fist = own[pm.hand][static_cast<size_t>(at)];
        const glm::vec3 v = f[static_cast<size_t>(std::min(at + 1, n))] - f[static_cast<size_t>(std::max(at - 1, 0))];
        pm.way  = SafeNormalize(glm::conjugate(root[static_cast<size_t>(at)].rot) * v, kFwd);
        pm.track   = own[pm.hand];
        pm.trackDt = dt;
    }

    // The one punched: a blow from in front for each punch, and from the left, the right, behind.
    static const char* const kHits[kPunchHits] = {"punch_hit_a", "punch_hit_b", "punch_hit_c", "punch_hit_left", "punch_hit_right", "punch_hit_back"};
    for (int i = 0; i < kPunchHits; ++i) {
        punchHit_[i]    = nullptr;
        punchHitAt_[i]  = 0.0f;
        punchHitWay_[i] = glm::vec3(0.0f);
        const Clip* c   = anims_->Get(kHits[i]);
        if (!c || c->duration <= 0.2f) continue;
        // Where the head is through the first part of the clip (start frame): the blow lands where
        // it goes fastest, and the way it goes then is the way the blow pushed it.
        const int              n = std::max(2, static_cast<int>(c->duration * kSampleRate));
        std::vector<glm::vec3> head;
        for (int k = 0; k <= n; ++k) {
            const float t = c->duration * static_cast<float>(k) / static_cast<float>(n);
            c->Sample(t, p, *sk_);
            ComputeGlobals(*sk_, p, g);
            head.push_back(c->RootDelta(0.0f, t).Apply(g[static_cast<size_t>(sk_->Map().head)].pos));
        }
        const float dt   = c->duration / static_cast<float>(n);
        float       fast = -1.0f;
        int         k0   = 0;
        for (int k = 1; k <= n * 6 / 10; ++k) {
            const float v = glm::length(head[static_cast<size_t>(k)] - head[static_cast<size_t>(k - 1)]) / dt;
            if (v > fast) fast = v, k0 = k - 1;
        }
        const int k1    = std::min(n, k0 + static_cast<int>(0.25f * kSampleRate));
        punchHit_[i]    = c;
        punchHitAt_[i]  = static_cast<float>(k0) * dt;
        punchHitWay_[i] = SafeNormalize(Flatten(head[static_cast<size_t>(k1)] - head[static_cast<size_t>(k0)]), -kFwd);
    }
}

// --------------------------------------------------------------------------------------------
// Throwing punches
// --------------------------------------------------------------------------------------------
bool Character::CanPunch() const {
    if (!tuning.punches || !punchMoves_[0].clip) return false;
    // Bare hands: no weapon out (nor one on its way out or back), nothing held, standing on the
    // ground, not in cover, a car or a reach; a punch already playing goes on into the next.
    if (equipped_ != WeaponKind::None || drawT_ >= 0.0f || twoHand_ >= 0 || item_[kLeft] >= 0 || item_[kRight] >= 0) return false;
    if (crouched_ || cover_.on || carPhase_ != CarPhase::None || throwTime_ >= 0.0f || Reaching() || !mover_.Grounded()) return false;
    return state_ == BodyState::Locomotion || state_ == BodyState::Land || (state_ == BodyState::Action && action_ == ActionKind::Punch);
}

void Character::QueuePunch(const CharacterInput& in) {
    if (!CanPunch()) return;
    if (state_ == BodyState::Action && action_ == ActionKind::Punch && punchStep_ >= 0) {
        // Pressed during a punch: the next follows once this one is out and coming back.
        punchQueued_ = true;
        return;
    }
    StartPunch(0, in);
}

void Character::StartPunch(int step, const CharacterInput& in) {
    // (Only the moves there are: a set with one punch throws that one each time.)
    while (step > 0 && !punchMoves_[step].clip) --step;
    const PunchMove& pm = punchMoves_[step];
    if (!pm.clip) return;
    // Aimed at: the nearest head in the cone about the aim that the punch can be fitted to (its step
    // in stretched as far as it goes, the arm bent as far as it goes), the one most in line counting
    // most; else the aim itself.
    const glm::vec3 aim     = SafeNormalize(Flatten(in.aimDir), Forward());
    const glm::vec3 step0   = Flatten(pm.step), arm = Flatten(pm.at - pm.step);
    const float     longest = std::min(tuning.punchReach, glm::length(step0 * tuning.punchLungeMax + arm) + tuning.punchAimMax);
    glm::vec3       to      = aim;
    int             target  = -1;
    float           score = 1e9f, dist = 0.0f, radius = 0.1f;
    for (int id = 0;; ++id) {
        Character* c = host_->GetCharacter(id);
        if (!c) break;
        glm::vec3 ha, hb;
        float     hr = 0.0f;
        if (c == this || c->State() == BodyState::Vehicle || c->State() == BodyState::Dead || c->State() == BodyState::Ragdoll) continue;
        if (!c->HeadVolume(ha, hb, hr)) continue;
        const glm::vec3 d = Flatten(0.5f * (ha + hb) - mover_.Feet());
        const float     l = glm::length(d);
        if (l < 0.2f || l > longest) continue;
        const float off = std::acos(std::clamp(glm::dot(d / l, aim), -1.0f, 1.0f));
        if (off > Radians(tuning.punchCone)) continue;
        const float sc = off / Radians(tuning.punchCone) + l / longest;
        if (sc < score) score = sc, target = id, to = d / l, dist = l, radius = hr;
    }
    punchLunge_    = 1.0f;
    punchYawLeft_  = 0.0f;
    punchTarget_   = target;
    if (target >= 0) {
        FitPunch(pm, 0.0f, mover_.Feet() + to * dist, radius);
    } else if (tuning.punchTurn) {
        // (No one to punch: the fist at the strike on the line of the aim.)
        punchYawLeft_ = AngleDiff(YawOf(to) - YawOf(step0 + arm), yaw_);
    }
    punchAimWant_  = glm::vec3(0.0f);
    StartAction(ActionKind::Punch, pm.clip, 0.1f);
    punchStep_          = step;
    punchQueued_        = false;
    punchLanded_        = false;
    debug_.punchTarget  = target;
    debug_.punchLanded  = -1;
    debug_.punchDepth   = 0.0f;
}

// The punch fitted to a head (world, its middle) from `t` into the clip on: the step in as long as
// takes the fist at the strike to the head's face (level), within what a step can be stretched or
// cut to, and the body turned so that the fist then is on the line from the feet to the head (the
// clip's own turn and step to the strike counted).
void Character::FitPunch(const PunchMove& pm, float t, const glm::vec3& head, float radius) {
    const Xform     d    = pm.clip->RootDelta(t, pm.strike);
    const glm::vec3 step = Flatten(d.pos), arm = Flatten(d.rot * pm.fist);
    const glm::vec3 to   = Flatten(head - mover_.Feet());
    const float     dist = glm::length(to);
    const float     want = std::max(dist - 0.5f * (radius + tuning.punchFist), 0.0f);
    const float     a2 = glm::dot(step, step), b = glm::dot(step, arm), c2 = glm::dot(arm, arm) - want * want;
    if (a2 > 1e-3f) {
        const float disc = b * b - a2 * c2;
        punchLunge_      = std::clamp(disc < 0.0f ? -b / a2 : (-b + std::sqrt(disc)) / a2, 0.0f, tuning.punchLungeMax);
    }
    if (tuning.punchTurn && dist > 0.05f) punchYawLeft_ = AngleDiff(YawOf(to) - YawOf(step * punchLunge_ + arm), yaw_);
}

// In the Action state, before the clip's root moves the body: the punch fitted again to the head
// as it is now (someone punched a moment ago is still reeling) and the turn to it, over the wind-up;
// the next punch when one is asked for; the stick taking the body back once this one is done with.
bool Character::UpdatePunch(const CharacterInput& in, float mag, float dt) {
    if (punchStep_ < 0) return false;
    const PunchMove& pm = punchMoves_[punchStep_];
    if (punchTarget_ >= 0 && actionTime_ < pm.strike - 0.08f) {
        const Character* who = host_->GetCharacter(punchTarget_);
        glm::vec3        ha, hb;
        float            hr = 0.0f;
        if (who && who->State() != BodyState::Ragdoll && who->State() != BodyState::Dead && who->State() != BodyState::Vehicle && who->HeadVolume(ha, hb, hr))
            FitPunch(pm, actionTime_, 0.5f * (ha + hb), hr);
    }
    // The turn, spread over the time left until a little before the strike.
    if (std::abs(punchYawLeft_) > 1e-5f) {
        const float left = pm.strike - 0.08f - actionTime_;
        const float step = left > dt ? punchYawLeft_ * (dt / left) : punchYawLeft_;
        yaw_             = WrapAngle(yaw_ + step);
        punchYawLeft_ -= step;
    }
    // The next punch: once this one's fist has had its window and a moment more.
    const float next = pm.to + 0.1f;
    if (punchQueued_ && actionTime_ >= next) {
        StartPunch((punchStep_ + 1) % 3, in);
        return true;
    }
    // The stick pushed after the window: the body leaves the punch's recovery for the gait.
    if (mag > 0.3f && actionTime_ >= pm.to + 0.25f) {
        action_    = ActionKind::None;
        punchStep_ = -1;
        SetState(BodyState::Locomotion);
        TransitionNow(0.2f);
        return true;
    }
    return false;
}

// After the pose is final: the fist's sweep for this tick, while it is in its window.
void Character::PunchContact() {
    debug_.punchLive = false;
    debug_.punchStep = -1;
    if (state_ != BodyState::Action || action_ != ActionKind::Punch || punchStep_ < 0) {
        punchStep_  = -1;
        fistPrevOk_ = false;
        return;
    }
    const PunchMove& pm   = punchMoves_[punchStep_];
    const glm::vec3  fist = FistWorld(static_cast<Side>(pm.hand));
    const bool       live = !punchLanded_ && actionTime_ >= pm.from && actionTime_ <= pm.to;
    debug_.punchStep      = punchStep_;
    debug_.punchLive      = live;
    debug_.fistWorld      = fist;
    if (live && fistPrevOk_) {
        MeleeStrike s;
        s.striker              = id_;
        s.from                 = fistPrev_;
        s.to                   = fist;
        s.radius               = tuning.punchFist;
        s.move                 = punchStep_;
        s.impulse              = tuning.punchImpulse[punchStep_];
        s.damage               = tuning.punchDamage[punchStep_];
        const MeleeResult r    = host_->Strike(s);
        if (r.target >= 0) {
            punchLanded_       = true;
            debug_.punchLanded = r.target;
            debug_.punchDepth  = r.depth;
        }
    }
    fistPrev_   = fist;
    fistPrevOk_ = true;
}

// After the procedural layers: the striking arm bent towards the head it is aimed at. Up to the
// strike, where the fist will be then as the clip goes (the step fitted, the turn finished) is
// set against where it is to be: 4 cm into the head, coming the way it comes, at the part of the
// head nearest it. The difference, up to punchAimMax, is laid on the hand by the arm's IK, none of
// it before the run-up to the window, all of it at the strike, and out again after the window.
// From the strike on (or once it has landed) it is held: the fist does not chase a head knocked
// away. What lands is still only what the fist's sweep meets (PunchContact).
void Character::PunchAim(float dt) {
    debug_.punchAim   = 0.0f;
    debug_.punchLunge = punchLunge_;
    glm::vec3  want[2] = {glm::vec3(0.0f), glm::vec3(0.0f)};
    const bool on      = state_ == BodyState::Action && action_ == ActionKind::Punch && punchStep_ >= 0;
    if (on && punchTarget_ >= 0) {
        const PunchMove& pm  = punchMoves_[punchStep_];
        const float      t   = actionTime_;
        const Character* who = host_->GetCharacter(punchTarget_);
        glm::vec3        ha, hb;
        float            hr = 0.0f;
        const bool       up = who && who->State() != BodyState::Ragdoll && who->State() != BodyState::Dead && who->State() != BodyState::Vehicle;
        if (t < pm.strike && !punchLanded_ && up && !pm.track.empty() && !globals_.empty() && who->HeadVolume(ha, hb, hr)) {
            // Where the fist is now (as the layers left it, before this bend) and the clip's way
            // for it from here to the strike: so what the layers do to the fist is counted, and
            // at the strike the guess is the fist itself.
            const Xform     d    = pm.clip->RootDelta(t, pm.strike);
            const Xform     here = World();
            const glm::quat q    = YawQuat(yaw_ + punchYawLeft_);
            const glm::quat qs   = q * d.rot;
            const float     u    = std::clamp(t / std::max(pm.trackDt, 1e-4f), 0.0f, static_cast<float>(pm.track.size() - 1));
            const size_t    i0   = static_cast<size_t>(u), i1 = std::min(i0 + 1, pm.track.size() - 1);
            const glm::vec3 then = glm::mix(pm.track[i0], pm.track[i1], u - static_cast<float>(i0));
            const glm::vec3 now  = here.Apply(Knuckles(*sk_, globals_, static_cast<Side>(pm.hand)));
            const glm::vec3 fist = now + (here.pos + q * (d.pos * punchLunge_) + qs * pm.fist) - here.Apply(then);
            const glm::vec3 way  = qs * pm.way;
            // (The near side of the head as the fist comes: from below, the jaw; straight on, the
            // face. Never the far side of a head the fist would go past.)
            const glm::vec3 core = NearestOnSegment(fist, ha, hb);
            const glm::vec3 off  = fist - core;
            const glm::vec3 lean = off - way * glm::dot(off, way) - way * std::max(-glm::dot(off, way), 0.06f);
            const glm::vec3 meet = core + SafeNormalize(lean, -way) * (hr + tuning.punchFist - 0.04f);
            punchAimWant_        = Capped(meet - fist, tuning.punchAimMax);
        }
        const float rise = std::max(pm.from - 0.2f, 0.0f);
        const float w    = t <= pm.strike ? SmoothStep01(std::clamp((t - rise) / std::max(pm.strike - rise, 1e-3f), 0.0f, 1.0f))
                                          : 1.0f - SmoothStep01(std::clamp((t - pm.to) / 0.3f, 0.0f, 1.0f));
        want[pm.hand] = punchAimWant_ * w;
    }
    // (Eased: a punch cut off, or the next one with the other hand, lets the arm go back smoothly.)
    const float     k   = 1.0f - std::exp(-dt / 0.03f);
    const auto&     m   = sk_->Map();
    const glm::quat inv = glm::conjugate(YawQuat(yaw_));
    for (int s = 0; s < 2; ++s) {
        punchAimOff_[s] += (want[s] - punchAimOff_[s]) * k;
        const float len = glm::length(punchAimOff_[s]);
        if (len < 1e-4f && glm::length(want[s]) < 1e-4f) {
            punchAimOff_[s] = glm::vec3(0.0f);
            continue;
        }
        if (globals_.empty() || carWorldOn_) continue;
        const int       ua = m.upperArm[s], la = m.lowerArm[s], hand = m.hand[s];
        const glm::vec3 pole = CurrentPole(globals_, ua, la, hand, -kUp);
        const glm::quat rot  = globals_[static_cast<size_t>(hand)].rot;
        SolveTwoBone(*sk_, pose_, globals_, ua, la, hand, globals_[static_cast<size_t>(hand)].pos + inv * punchAimOff_[s], pole, 1.0f, &rot);
        debug_.punchAim = std::max(debug_.punchAim, len);
    }
}

// --------------------------------------------------------------------------------------------
// Being punched
// --------------------------------------------------------------------------------------------
bool Character::HeadVolume(glm::vec3& a, glm::vec3& b, float& radius) const {
    if (headR_ <= 0.0f || globals_.empty()) return false;
    const Xform head = BoneWorld(sk_->Map().head);
    a                = head.Apply(headA_);
    b                = head.Apply(headB_);
    radius           = headR_;
    return true;
}

glm::vec3 Character::FistWorld(Side s) const {
    if (globals_.empty()) return mover_.Feet();
    return World().Apply(Knuckles(*sk_, globals_, s));
}

void Character::OnPunched(const HitInfo& hit, int move) {
    OnHit(hit);  // the head snaps away (the hit springs); a heavy enough blow staggers the body
    if (!Alive()) return;
    const bool free = state_ == BodyState::Locomotion || state_ == BodyState::Land ||
                      (state_ == BodyState::Action && (action_ == ActionKind::Knockback || action_ == ActionKind::Punch));
    if (!free || carPhase_ != CarPhase::None || cover_.on) return;
    // The reaction whose head goes most the way the blow went (level, in the body's frame); from in
    // front, the one made for that punch first.
    const glm::vec3 way  = SafeNormalize(Flatten(glm::conjugate(YawQuat(yaw_)) * hit.dir), -kFwd);
    int             pick = -1;
    float           best = -2.0f;
    for (int i = 0; i < kPunchHits; ++i) {
        if (!punchHit_[i]) continue;
        const float s = glm::dot(punchHitWay_[i], way) + (i == move ? 0.25f : 0.0f);
        if (s > best) best = s, pick = i;
    }
    if (pick < 0) return;
    punchStep_ = -1;  // (its own punch, if it was throwing one, is cut off)
    StartAction(ActionKind::Knockback, punchHit_[pick], 0.05f);
    actionTime_ = std::max(punchHitAt_[pick] - 0.02f, 0.0f);
}

}  // namespace loco
