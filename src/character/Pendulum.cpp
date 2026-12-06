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

void ShapeDepth::Build(const std::vector<glm::vec3>& triangles, const glm::vec3& inDir) {
    in = SafeNormalize(inDir, glm::vec3(1.0f, 0.0f, 0.0f));
    u  = SafeNormalize(glm::cross(in, std::abs(in.y) < 0.9f ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f)), glm::vec3(0.0f, 0.0f, 1.0f));
    v  = glm::cross(in, u);
    nu = nv = 0;
    hi.clear();
    if (triangles.size() < 3) return;
    float ul = 1e9f, uh = -1e9f, vl = 1e9f, vh = -1e9f;
    for (const glm::vec3& p : triangles) {
        ul = std::min(ul, glm::dot(p, u)), uh = std::max(uh, glm::dot(p, u));
        vl = std::min(vl, glm::dot(p, v)), vh = std::max(vh, glm::dot(p, v));
    }
    u0 = ul, v0 = vl;
    nu = static_cast<int>(std::ceil((uh - ul) / cell)) + 1;
    nv = static_cast<int>(std::ceil((vh - vl) / cell)) + 1;
    if (nu <= 0 || nv <= 0 || nu * nv > 4000000) {
        nu = nv = 0;
        return;
    }
    hi.assign(static_cast<size_t>(nu) * static_cast<size_t>(nv), -1e9f);
    for (size_t t = 0; t + 2 < triangles.size(); t += 3) {
        const glm::vec3 a = triangles[t], b = triangles[t + 1], c = triangles[t + 2];
        const float     edge = std::max({glm::distance(a, b), glm::distance(b, c), glm::distance(c, a)});
        const int       n    = std::clamp(static_cast<int>(std::ceil(edge / (0.4f * cell))), 1, 400);
        for (int i = 0; i <= n; ++i)
            for (int j = 0; i + j <= n; ++j) {
                const glm::vec3 p  = a + (b - a) * (static_cast<float>(i) / n) + (c - a) * (static_cast<float>(j) / n);
                const int       iu = static_cast<int>((glm::dot(p, u) - u0) / cell), iv = static_cast<int>((glm::dot(p, v) - v0) / cell);
                if (iu < 0 || iv < 0 || iu >= nu || iv >= nv) continue;
                float& h = hi[static_cast<size_t>(iu) * static_cast<size_t>(nv) + static_cast<size_t>(iv)];
                h        = std::max(h, glm::dot(p, in));
            }
    }
    // Its edges rounded off, out to 3 cm (a centimetre lower for each away): a skin point coming
    // in under a square edge went from nothing to 2 cm deep in a tick, and the gun was kicked out
    // 5 to 7 degrees.
    const std::vector<float> sharp = hi;
    constexpr int            kR    = 3;
    for (int a = 0; a < nu; ++a)
        for (int b = 0; b < nv; ++b) {
            float& h = hi[static_cast<size_t>(a) * static_cast<size_t>(nv) + static_cast<size_t>(b)];
            for (int da = -kR; da <= kR; ++da)
                for (int db = -kR; db <= kR; ++db) {
                    const int na = a + da, nb = b + db;
                    if (na < 0 || nb < 0 || na >= nu || nb >= nv || (da == 0 && db == 0)) continue;
                    const float d = std::sqrt(static_cast<float>(da * da + db * db));
                    if (d > kR + 0.01f) continue;
                    const float s = sharp[static_cast<size_t>(na) * static_cast<size_t>(nv) + static_cast<size_t>(nb)];
                    if (s > -1e8f) h = std::max(h, s - d * cell);
                }
        }
}

bool ShapeDepth::Into(const glm::vec3& p, float& depth, glm::vec3& face) const {
    if (nu == 0) return false;
    const float pu = glm::dot(p, u), pv = glm::dot(p, v);
    const int   iu = static_cast<int>(std::floor((pu - u0) / cell)), iv = static_cast<int>(std::floor((pv - v0) / cell));
    if (iu < 0 || iv < 0 || iu >= nu || iv >= nv) return false;
    const float h = hi[static_cast<size_t>(iu) * static_cast<size_t>(nv) + static_cast<size_t>(iv)];
    if (h < -1e8f) return false;
    depth = h - glm::dot(p, in);
    face  = u * pu + v * pv + in * h;
    return true;
}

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
    // The skin it may lie on: the points of those bones near its outline at its lie (out to how
    // far it swings to the side), not far behind its face (the front of the body is not).
    depth_.Build(d_.shape, d_.shapeIn);
    skin_.clear();
    restInto_ = -1.0f;
    if (!depth_.Empty() && !d_.skinBones.empty()) {
        const Xform toItem = d_.restBind.Inverse();
        const float reach  = 0.08f;
        // The body standing, carried into the carrying bone's bind frame (where the lie is).
        const bool  fit    = static_cast<int>(d_.fitPose.size()) == sk.Count();
        const Xform toBind = fit ? boneBind_ * d_.fitPose[static_cast<size_t>(d_.bone)].Inverse() : Xform{};
        for (const SkinVertex& v : sk.BodySkin()) {
            int k = 0;
            for (int w = 1; w < 4; ++w)
                if (v.weight[w] > v.weight[k]) k = w;
            if (std::find(d_.skinBones.begin(), d_.skinBones.end(), v.bone[k]) == d_.skinBones.end()) continue;
            const glm::vec3 q  = toItem.Apply(fit ? toBind.Apply(sk.Skinned(v, d_.fitPose)) : v.bind);
            const float     pu = glm::dot(q, depth_.u), pv = glm::dot(q, depth_.v);
            if (pu < depth_.u0 - reach || pv < depth_.v0 - reach || pu > depth_.u0 + depth_.nu * depth_.cell + reach || pv > depth_.v0 + depth_.nv * depth_.cell + reach) continue;
            float     dIn;
            glm::vec3 face;
            const bool over = depth_.Into(q, dIn, face);
            if (over && dIn < -0.15f) continue;  // well past it: the far side of the body
            skin_.push_back(v);
            if (over) restInto_ = std::max(restInto_, dIn + d_.skinGap);
        }
    }
    ready_ = true;
}

Xform Pendulum::Frame(const Xform& world, const std::vector<Xform>& globals) const {
    if (d_.bone < 0 || d_.bone >= static_cast<int>(globals.size())) return world;
    return world * globals[static_cast<size_t>(d_.bone)] * boneBind_.Inverse();
}

void Pendulum::Step(float dt, const Xform& world, const std::vector<Xform>& globals, bool hung, bool hold) {
    if (!ready_ || !(dt > 0.0f)) return;
    if (!hung) {
        swinging_ = false, pivotSeen_ = 0;
        give_ = giveVel_ = lift_ = glm::vec3(0.0f);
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
        give_ = giveVel_ = lift_ = glm::vec3(0.0f);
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
    // Held off the skin by the hanging point (below), let back as the skin goes.
    lift_ *= std::exp(-dt * 8.0f);
    const glm::vec3 pivotW = pivot0 + F.rot * (give_ + lift_);
    // The skin it may lie on as skinned now, in the frame about the hanging point.
    skinNow_.resize(skin_.size());
    for (size_t i = 0; i < skin_.size(); ++i) skinNow_[i] = inv * (world.Apply(sk_->Skinned(skin_[i], globals)) - pivotW);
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
    // Lying on the skin: the point of it deepest under its face (its gap kept), the way a turn
    // about the hanging point takes that point off it, how much of it a turn can take. (Held off
    // the back by an angle about the chest alone, it went 1 to 2 cm into a lower back and hips
    // that bend under the chest, 4 cm on a thicker body.)
    struct Touch {
        float     depth = 0.0f, lever = 0.0f, turned = 0.0f;
        glm::vec3 n{0.0f}, outN{0.0f};
    };
    auto touch = [&]() {
        Touch t;
        if (skinNow_.empty()) return t;
        const glm::quat R  = FromTo(restDir_, SafeNormalize(c_, restDir_)) * d_.restBind.rot;
        const glm::quat Ri = glm::conjugate(R);
        glm::vec3       at(0.0f);
        for (const glm::vec3& q : skinNow_) {
            float     dIn;
            glm::vec3 face;
            if (!depth_.Into(Ri * q + d_.pivot, dIn, face)) continue;
            dIn += d_.skinGap;
            if (dIn > t.depth && dIn < 0.12f) t.depth = dIn, at = face;
        }
        if (t.depth <= 0.0f) return t;
        // (Turned by 7 cm of lever, 2 mm in the skin was a 2 degree kick a tick.)
        t.lever             = glm::length(R * (at - d_.pivot));
        t.turned            = std::clamp((t.lever - 0.06f) / 0.14f, 0.0f, 1.0f);
        t.outN              = R * -depth_.in;
        const glm::vec3 dir = SafeNormalize(c_, restDir_);
        const glm::vec3 n   = t.outN - dir * glm::dot(t.outN, dir);
        t.n                 = glm::length(n) > 1e-4f ? glm::normalize(n) : glm::vec3(0.0f);
        return t;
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
            // The skin under it pushes it out as a soft stop does (10 Hz, its way in damped): put
            // out in a step, it was kicked 4 to 7 degrees in a tick.
            glm::vec3 skinA(0.0f);
            if (const Touch t = touch(); t.depth > 0.0f && t.turned > 0.0f && t.lever > 0.03f) {
                constexpr float kW = 2.0f * kPi * 10.0f;
                const float     vn = glm::dot(v, t.n) / h;
                skinA              = t.n * (t.turned * kW * kW * t.depth * arm_ / t.lever - 2.0f * kW * std::min(vn, 0.0f));
            }
            // Near its farthest off the body, what holds it there (a strap round the hip) goes
            // tight by degrees: it is slowed into the stop, not knocked back off it in a tick.
            glm::vec3 tightA(0.0f);
            if (d_.outSoft > 0.0f) {
                const float a = glm::dot(c_, restDir_), b = glm::dot(c_, outDir_);
                if (const float over = std::atan2(b, a) - (d_.outMax - d_.outSoft); over > 0.0f) {
                    const glm::vec3 dir = SafeNormalize(c_, restDir_);
                    glm::vec3       n   = outDir_ - dir * glm::dot(outDir_, dir);
                    if (glm::length(n) > 1e-4f) {
                        n                   = glm::normalize(n);
                        constexpr float kW  = 2.0f * kPi * 6.0f;
                        const float     how = over / d_.outSoft;
                        const float     vn  = glm::dot(v, n) / h;
                        tightA              = -n * (how * (kW * kW * over * arm_ + 2.0f * kW * std::max(vn, 0.0f)));
                    }
                }
            }
            c_ += v + (gL + pullL + spring + skinA + tightA) * (h * h);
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
        // Past what the soft touch holds (a body bent fast into it): put out at once the rest of
        // the way. Near the hanging point, where a turn hardly moves it, the strap gives instead.
        if (const Touch t = touch(); t.depth > 0.0f) {
            const float hard = t.depth - 0.012f;
            if (hard > 0.0f && t.turned > 0.0f && t.lever > 0.03f) stop(c_, SafeNormalize(c_ + t.n * (t.turned * hard * arm_ / t.lever), restDir_) * arm_);
            if (t.turned < 1.0f && glm::length(lift_) < 0.05f) {
                const glm::vec3 shift = t.outN * ((1.0f - t.turned) * std::min(0.5f * t.depth, 0.0025f));
                lift_ += shift;
                for (glm::vec3& q : skinNow_) q -= shift;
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
    const glm::vec3 pivot = F.Apply(pivotBind_) + F.rot * (give_ + lift_);
    return {pivot - rot * d_.pivot, rot};
}

}  // namespace loco
