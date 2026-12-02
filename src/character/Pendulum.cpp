#include "character/Pendulum.h"

#include <algorithm>
#include <cmath>

namespace loco {

namespace {

glm::vec3 ClosestOnSegment(const glm::vec3& a, const glm::vec3& b, const glm::vec3& p) {
    const glm::vec3 ab = b - a;
    const float     l2 = glm::dot(ab, ab);
    if (l2 < 1e-12f) return a;
    return a + ab * std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f);
}

glm::vec3 ClampLen(const glm::vec3& v, float most) {
    const float l = glm::length(v);
    return l > most && l > 0.0f ? v * (most / l) : v;
}

// What it feels of the carrying point's movement: its speed smoothed over some 45 ms (a body's
// soft tissue, the strap, the clothes in between), and the change of that, never more than 15
// m/s2. (Felt as the second difference of the animated point, a millimetre of jitter in a tick
// was 4 m/s2 and a pose fixed up by the feet 30: the gun hung at its stops at a jog.)
constexpr float kFeltTau   = 0.045f;
constexpr float kAccelMost = 15.0f;

}  // namespace

void Pendulum::Setup(const Skeleton& sk, const PendulumDesc& desc) {
    sk_       = &sk;
    d_        = desc;
    ready_    = false;
    swinging_ = false;
    pivotSeen_ = 0;
    if (d_.bone < 0 || d_.bone >= static_cast<int>(sk.Count())) return;
    boneBind_            = sk[d_.bone].bindGlobal;
    pivotBind_           = d_.restBind.Apply(d_.pivot);
    const glm::vec3 com  = d_.restBind.Apply(d_.centre);
    arm_                 = std::max(0.03f, glm::distance(com, pivotBind_));
    restDir_             = SafeNormalize(com - pivotBind_, -kUp);
    outDir_              = SafeNormalize(d_.away - restDir_ * glm::dot(d_.away, restDir_), -kFwd);
    sideDir_             = glm::cross(restDir_, outDir_);
    ready_               = true;
}

Xform Pendulum::Frame(const Xform& world, const std::vector<Xform>& globals) const {
    if (d_.bone < 0 || d_.bone >= static_cast<int>(globals.size())) return world;
    return world * globals[static_cast<size_t>(d_.bone)] * boneBind_.Inverse();
}

void Pendulum::Step(float dt, const Xform& world, const std::vector<Xform>& globals, bool hung, bool hold) {
    if (!ready_ || !(dt > 0.0f)) return;
    if (!hung) {
        swinging_ = false, pivotSeen_ = 0;
        give_ = giveVel_ = glm::vec3(0.0f);
        out_ = side_ = 0.0f;
        return;
    }
    const Xform     F      = Frame(world, globals);
    const glm::vec3 pivot0 = F.Apply(pivotBind_);
    if (!std::isfinite(pivot0.x + pivot0.y + pivot0.z + F.rot.w)) return;
    // Moved far in a tick (a teleport): taken along as it was, nothing felt.
    if (pivotSeen_ >= 1 && glm::distance(pivot0, pivotWas_[0]) > 1.0f) pivotSeen_ = 0;
    glm::vec3 accW(0.0f);
    rawAccel_ = pivotSeen_ >= 2 ? glm::length((pivot0 - 2.0f * pivotWas_[0] + pivotWas_[1]) / (dt * dt)) : 0.0f;
    if (pivotSeen_ >= 1) {
        const glm::vec3 vRaw = (pivot0 - pivotWas_[0]) / dt;
        const glm::vec3 was  = velFelt_;
        velFelt_             = pivotSeen_ == 1 ? vRaw : glm::mix(velFelt_, vRaw, 1.0f - std::exp(-dt / kFeltTau));
        if (pivotSeen_ >= 2) accW = ClampLen((velFelt_ - was) / dt, kAccelMost);
    }
    feltAccel_   = glm::length(accW);
    pivotWas_[1] = pivotWas_[0], pivotWas_[0] = pivot0;
    pivotSeen_   = std::min(pivotSeen_ + 1, 2);
    const glm::quat inv  = glm::conjugate(F.rot);
    const glm::vec3 accL = inv * accW;
    if (!swinging_) {
        c_ = cPrev_ = restDir_ * arm_;
        give_ = giveVel_ = glm::vec3(0.0f);
        frameWas_ = F;
        swinging_ = true;
    }
    // The frame turned this tick: it turns with most of it, lags the rest.
    {
        const glm::quat turn = glm::normalize(glm::conjugate(frameWas_.rot) * F.rot);  // in last tick's frame
        frameTurn_           = Degrees(2.0f * std::acos(std::clamp(std::abs(turn.w), 0.0f, 1.0f)));
        const glm::quat lag  = glm::slerp(kQuatIdentity, glm::conjugate(turn), 1.0f - d_.turnFollow);
        c_ = lag * c_, cPrev_ = lag * cPrev_;
        frameWas_ = F;
    }
    // The hanging point on its give: shaken by the frame's acceleration.
    {
        const float w = 2.0f * kPi * d_.giveHz;
        giveVel_ += (-w * w * give_ - 2.0f * d_.giveRatio * w * giveVel_ - accL * d_.inertia) * dt;
        give_ += giveVel_ * dt;
        if (glm::length(give_) > d_.giveMost) {
            const glm::vec3 n = glm::normalize(give_);
            give_             = n * d_.giveMost;
            if (glm::dot(giveVel_, n) > 0.0f) giveVel_ -= n * glm::dot(giveVel_, n);
        }
    }
    const glm::vec3 pivotW = pivot0 + F.rot * give_;
    // What knocks it, in the frame about the hanging point.
    struct Cap {
        glm::vec3 a, b;
        float     r;
    };
    Cap knock[8];
    int nKnock = 0;
    for (const BoneCapsule& b : d_.knock) {
        if (nKnock >= 8 || b.bone < 0 || b.bone >= static_cast<int>(globals.size())) continue;
        const Xform bw  = world * globals[static_cast<size_t>(b.bone)];
        knock[nKnock++] = {inv * (bw.Apply(b.a) - pivotW), inv * (bw.Apply(b.b) - pivotW), b.radius};
    }
    // Gravity as the frame feels it beyond its upright.
    const glm::vec3 gL    = (inv * glm::vec3(0.0f, -9.81f, 0.0f) - glm::vec3(0.0f, -9.81f, 0.0f)) * d_.gravity;
    const glm::vec3 pullL = -accL * d_.inertia;
    const float     lieW  = 2.0f * kPi * d_.lieHz;
    const float     sideW = 2.0f * kPi * (d_.sideHz >= 0.0f ? d_.sideHz : d_.lieHz);
    feltL_                = {glm::dot(pullL, restDir_), glm::dot(pullL, outDir_), glm::dot(pullL, sideDir_)};
    gravL_                = {glm::dot(gL, restDir_), glm::dot(gL, outDir_), glm::dot(gL, sideDir_)};
    const int       sub   = 4;
    const float     h     = dt / static_cast<float>(sub);
    const float     keep  = std::exp(-d_.damping * h);
    const glm::vec3 rest  = restDir_ * arm_;
    stops_                = 0;
    // A stop: the point put back where it may be, its speed into the stop turned back (a little).
    auto stop = [&](const glm::vec3& was, const glm::vec3& now) {
        const glm::vec3 push = now - was;
        const float     len  = glm::length(push);
        c_                   = now;
        if (len < 1e-7f) return;
        const glm::vec3 n  = push / len;
        glm::vec3       v  = was - cPrev_;
        const float     vn = glm::dot(v, n);
        if (vn < 0.0f) v -= (1.0f + d_.bounce) * vn * n;
        cPrev_ = c_ - v;
        ++stops_;
    };
    for (int k = 0; k < sub; ++k) {
        if (hold) {
            // A hand on its way: brought to its lie, still.
            c_     = glm::mix(c_, rest, Damp(10.0f, h));
            cPrev_ = c_;
        } else {
            const glm::vec3 v = (c_ - cPrev_) * keep;
            cPrev_            = c_;
            // The pull back to the lie: stiffer to the side than off the body.
            const glm::vec3 off    = rest - c_;
            const float     across = glm::dot(off, sideDir_);
            const glm::vec3 spring = (off - sideDir_ * across) * (lieW * lieW) + sideDir_ * (across * sideW * sideW);
            c_ += v + (gL + pullL + spring) * (h * h);
        }
        c_ = SafeNormalize(c_, restDir_) * arm_;
        // What it lies on, and how far off it and to the side it may go.
        {
            const float a = glm::dot(c_, restDir_), b = glm::dot(c_, outDir_), s = glm::dot(c_, sideDir_);
            const float out = std::atan2(b, a), side = std::atan2(s, a);
            const float o2 = std::clamp(out, d_.outMin, d_.outMax), s2 = std::clamp(side, -d_.sideMax, d_.sideMax);
            if (o2 != out || s2 != side || a <= 0.0f) {
                const glm::vec3 dir = glm::normalize(restDir_ + outDir_ * std::tan(o2) + sideDir_ * std::tan(s2));
                stop(c_, dir * arm_);
            }
        }
        // Knocked out of the way: its points off what knocks them by its half thickness, turned
        // about the hanging point.
        for (int j = 0; j < nKnock; ++j) {
            const Cap&      cap   = knock[j];
            const glm::quat swing = FromTo(restDir_, SafeNormalize(c_, restDir_));
            for (const glm::vec3& at : d_.knockAt) {
                const glm::vec3 p     = swing * (d_.restBind.rot * (at - d_.pivot));
                const glm::vec3 on    = ClosestOnSegment(cap.a, cap.b, p);
                const float     dist  = glm::length(p - on);
                const float     depth = cap.r + d_.halfWidth - dist;
                if (depth <= 0.0f || dist < 1e-5f) continue;
                const float lever = glm::length(p);
                if (lever < 0.03f) continue;
                glm::vec3       n   = (p - on) / dist;
                const glm::vec3 dir = SafeNormalize(c_, restDir_);
                n -= dir * glm::dot(n, dir);  // a turn about the hanging point
                if (glm::length(n) < 1e-4f) continue;
                stop(c_, SafeNormalize(c_ + n * (depth * arm_ / lever), restDir_) * arm_);
            }
        }
    }
    if (!std::isfinite(c_.x + c_.y + c_.z + cPrev_.x + cPrev_.y + cPrev_.z)) {
        c_ = cPrev_ = rest;
        ++resets_;
    }
    const float a = glm::dot(c_, restDir_);
    out_          = std::atan2(glm::dot(c_, outDir_), a);
    side_         = std::atan2(glm::dot(c_, sideDir_), a);
}

Xform Pendulum::Hung(const Xform& world, const std::vector<Xform>& globals) const {
    const Xform F = Frame(world, globals);
    if (!swinging_) return F * d_.restBind;
    const glm::quat swing = FromTo(restDir_, SafeNormalize(c_, restDir_));  // in the frame
    const glm::quat rot   = glm::normalize(F.rot * swing * d_.restBind.rot);
    const glm::vec3 pivot = F.Apply(pivotBind_) + F.rot * give_;
    return {pivot - rot * d_.pivot, rot};
}

}  // namespace loco
