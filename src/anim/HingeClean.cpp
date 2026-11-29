#include "anim/HingeClean.h"

#include <algorithm>
#include <cmath>

namespace loco {

namespace {

struct Limb {
    int upper, lower, end;
};

Limb LimbOf(const Skeleton& sk, int kind, int side) {
    const auto& m = sk.Map();
    return kind == 0 ? Limb{m.upperArm[side], m.lowerArm[side], m.hand[side]} : Limb{m.thigh[side], m.calf[side], m.foot[side]};
}

// The lower bone must hang directly from the upper one, and the end from the lower.
bool Usable(const Skeleton& sk, const Limb& l) {
    return l.upper >= 0 && l.lower >= 0 && l.end >= 0 && sk[l.lower].parent == l.upper && sk[l.end].parent == l.lower &&
           glm::length(sk[l.lower].bindLocal.pos) > 1e-5f && glm::length(sk[l.end].bindLocal.pos) > 1e-5f;
}

// The limb at one frame, in the frame of the upper bone's parent.
struct Bend {
    glm::quat U, F;      // upper and lower bone rotations
    glm::vec3 u, f, n;   // their directions and the fold axis (u x f)
    float     angle;     // rad between u and f
};

Bend BendAt(const Clip& c, const Skeleton& sk, const Limb& l, int frame) {
    const glm::quat* r = &c.rot[static_cast<size_t>(frame) * c.boneCount];
    Bend             b;
    b.U     = glm::normalize(r[l.upper]);
    b.F     = glm::normalize(b.U * r[l.lower]);
    b.u     = b.U * glm::normalize(sk[l.lower].bindLocal.pos);
    b.f     = b.F * glm::normalize(sk[l.end].bindLocal.pos);
    glm::vec3 x = glm::cross(b.u, b.f);
    b.angle = std::atan2(glm::length(x), glm::dot(b.u, b.f));
    b.n     = SafeNormalize(x, glm::vec3(0.0f));
    return b;
}

// Angle that turns `from` onto `to` about `axis` (both taken across the axis).
float TwistTo(const glm::vec3& from, const glm::vec3& to, const glm::vec3& axis) {
    glm::vec3 a = from - axis * glm::dot(from, axis), b = to - axis * glm::dot(to, axis);
    if (glm::length(a) < 1e-5f || glm::length(b) < 1e-5f) return 0.0f;
    return std::atan2(glm::dot(axis, glm::cross(a, b)), glm::dot(a, b));
}

float Smooth(float x, float lo, float hi) {
    float t = std::clamp((x - lo) / (hi - lo), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// Fills the frames where the angle is not known (w < 1) from the known frames around them, along
// the shorter way round, so that a limb that straightens keeps the roll it had and meets the next
// bend without a spin.
void FillGaps(std::vector<float>& angle, const std::vector<float>& w, bool loop) {
    const int n = static_cast<int>(angle.size());
    std::vector<int> known;
    for (int i = 0; i < n; ++i) {
        if (w[i] >= 0.999f) known.push_back(i);
    }
    if (known.empty()) {
        // Never clearly bent: one roll for the whole clip, the mean of what the slight bends say.
        float s = 0.0f, co = 0.0f;
        for (int i = 0; i < n; ++i) s += std::sin(angle[i]) * w[i], co += std::cos(angle[i]) * w[i];
        std::fill(angle.begin(), angle.end(), (std::abs(s) + std::abs(co)) > 1e-4f ? std::atan2(s, co) : 0.0f);
        return;
    }
    auto wrap = [](float a) { return a - kTwoPi * std::round(a / kTwoPi); };
    std::vector<float> out(angle);
    size_t             next = 0;
    for (int i = 0; i < n; ++i) {
        if (w[i] >= 0.999f) continue;
        while (next < known.size() && known[next] < i) ++next;
        const bool hasPrev = next > 0, hasNext = next < known.size();
        // The frame index and the angle of the known frame before and after (a loop wraps round;
        // its last frame is its first, hence n - 1).
        int   ia = hasPrev ? known[next - 1] : known.back() - (n - 1);
        int   ib = hasNext ? known[next] : known.front() + (n - 1);
        float va = angle[hasPrev ? known[next - 1] : known.back()], vb = angle[hasNext ? known[next] : known.front()];
        float filled;
        if (!hasPrev && !loop) filled = vb;
        else if (!hasNext && !loop) filled = va;
        else filled = va + wrap(vb - va) * (static_cast<float>(i - ia) / static_cast<float>(std::max(ib - ia, 1)));
        // A frame bent enough to say something still counts, by its weight.
        out[i] = filled + wrap(angle[i] - filled) * w[i];
    }
    angle = out;
}

}  // namespace

HingeAxes MeasureHinges(const Skeleton& sk, const std::vector<const Clip*>& clips) {
    HingeAxes ax;
    for (int kind = 0; kind < 2; ++kind) {
        for (int side = 0; side < 2; ++side) {
            const Limb l = LimbOf(sk, kind, side);
            if (!Usable(sk, l)) continue;
            // Two passes: the mean of every clearly bent frame, then the mean of those near it.
            glm::vec3 meanU(0.0f), meanL(0.0f);
            int       used = 0;
            for (int pass = 0; pass < 2; ++pass) {
                glm::vec3 sumU(0.0f), sumL(0.0f);
                used = 0;
                for (const Clip* c : clips) {
                    if (!c || c->boneCount != sk.Count()) continue;
                    for (int f = 0; f < c->frames; f += 2) {
                        Bend b = BendAt(*c, sk, l, f);
                        if (b.angle < 0.5f || b.angle > 2.3f) continue;
                        glm::vec3 au = glm::conjugate(b.U) * b.n, al = glm::conjugate(b.F) * b.n;
                        if (pass == 1 && glm::dot(au, meanU) < 0.87f) continue;  // 30 degrees
                        sumU += au;
                        sumL += al;
                        ++used;
                    }
                }
                if (used < 30) break;
                meanU = glm::normalize(sumU);
                meanL = glm::normalize(sumL);
            }
            if (used < 30) continue;
            // Exactly across the bones.
            glm::vec3 du = glm::normalize(sk[l.lower].bindLocal.pos), dl = glm::normalize(sk[l.end].bindLocal.pos);
            ax.upper[kind][side]   = SafeNormalize(meanU - du * glm::dot(meanU, du), meanU);
            ax.lower[kind][side]   = SafeNormalize(meanL - dl * glm::dot(meanL, dl), meanL);
            ax.samples[kind][side] = used;
            ax.valid[kind][side]   = true;
        }
    }
    return ax;
}

float CleanHinges(Clip& c, const Skeleton& sk, const HingeAxes& ax) {
    float worst = 0.0f;
    if (c.boneCount != sk.Count() || c.frames < 1) return worst;
    const size_t nb = static_cast<size_t>(c.boneCount);
    for (int kind = 0; kind < 2; ++kind) {
        for (int side = 0; side < 2; ++side) {
            const Limb l = LimbOf(sk, kind, side);
            if (!ax.valid[kind][side] || !Usable(sk, l)) continue;
            const glm::vec3    au = ax.upper[kind][side], al = ax.lower[kind][side];
            std::vector<float> rollU(static_cast<size_t>(c.frames)), w(rollU.size());
            auto               wrap = [](float a) { return a - kTwoPi * std::round(a / kTwoPi); };
            for (int f = 0; f < c.frames; ++f) {
                Bend b = BendAt(c, sk, l, f);
                // Below some 12 degrees the plane of the bend is noise; from 30 on it is the truth.
                w[f]         = Smooth(b.angle, 0.21f, 0.52f);
                float toFold = w[f] > 0.0f ? TwistTo(b.U * au, b.n, b.u) : 0.0f;
                if (kind == 1) {
                    // A straight leg: which way the knee and the foot point is the hip's doing (a shin
                    // hardly turns on its thigh), so the thigh takes the roll the clip gave the shin.
                    float toShin = TwistTo(b.U * au, b.F * al, b.u);
                    rollU[f]     = toShin + wrap(toFold - toShin) * w[f];
                } else {
                    rollU[f] = toFold;
                }
            }
            // A straight arm keeps the roll its upper arm had at the bends around it.
            if (kind == 0) FillGaps(rollU, w, c.loop);
            for (int f = 0; f < c.frames; ++f) {
                glm::quat* r = &c.rot[static_cast<size_t>(f) * nb];
                Bend       b = BendAt(c, sk, l, f);
                glm::quat  H = glm::normalize(b.F * r[l.end]);  // the hand or foot stays as it is
                glm::quat  U = glm::normalize(glm::angleAxis(rollU[f], b.u) * b.U);
                // The lower bone never rolls on the upper one: its hinge axis is the upper bone's
                // (the plane of the bend when there is one). What it turned goes to the wrist or
                // ankle, since the hand or foot stays where it was.
                glm::quat  F = glm::normalize(glm::angleAxis(TwistTo(b.F * al, U * au, b.f), b.f) * b.F);
                r[l.upper]   = U;
                r[l.lower]   = glm::normalize(glm::conjugate(U) * F);
                r[l.end]     = glm::normalize(glm::conjugate(F) * H);
                worst        = std::max(worst, std::abs(rollU[f]));
            }
        }
    }
    return worst;
}

void CleanHingePose(Pose& pose, const Skeleton& sk, const HingeAxes& ax, int kind, int side) {
    const Limb l = LimbOf(sk, kind, side);
    if (!ax.valid[kind][side] || !Usable(sk, l)) return;
    glm::quat U = glm::normalize(pose.local[l.upper].rot), F = glm::normalize(U * pose.local[l.lower].rot);
    glm::quat H = glm::normalize(F * pose.local[l.end].rot);
    glm::vec3 u = U * glm::normalize(sk[l.lower].bindLocal.pos), f = F * glm::normalize(sk[l.end].bindLocal.pos);
    glm::vec3 x = glm::cross(u, f);
    float     w = Smooth(std::atan2(glm::length(x), glm::dot(u, f)), 0.21f, 0.52f);
    if (w > 0.0f) U = glm::normalize(glm::angleAxis(TwistTo(U * ax.upper[kind][side], glm::normalize(x), u) * w, u) * U);
    F = glm::normalize(glm::angleAxis(TwistTo(F * ax.lower[kind][side], U * ax.upper[kind][side], f), f) * F);
    pose.local[l.upper].rot = U;
    pose.local[l.lower].rot = glm::normalize(glm::conjugate(U) * F);
    pose.local[l.end].rot   = glm::normalize(glm::conjugate(F) * H);
}

}  // namespace loco
