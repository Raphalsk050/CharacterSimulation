#include "anim/IK.h"

namespace loco {

glm::vec3 CurrentPole(const std::vector<Xform>& g, int upper, int mid, int end, const glm::vec3& fallback) {
    glm::vec3 a = g[upper].pos, b = g[mid].pos, c = g[end].pos;
    glm::vec3 ac   = c - a;
    float     len2 = glm::dot(ac, ac);
    if (len2 < 1e-8f) return fallback;
    glm::vec3 proj = a + ac * (glm::dot(b - a, ac) / len2);
    glm::vec3 pole = b - proj;
    return glm::length(pole) > 1e-4f ? glm::normalize(pole) : fallback;
}

glm::vec3 LimbPole(const Skeleton& sk, const std::vector<Xform>& g, int upper, int mid, int end, const glm::vec3& front) {
    const glm::vec3 a = g[upper].pos, b = g[mid].pos, c = g[end].pos;
    const glm::vec3 ac   = c - a;
    const float     len2 = glm::dot(ac, ac);
    // The upper bone's own front, across the limb's line.
    glm::vec3 own = g[upper].rot * (glm::conjugate(sk[upper].bindGlobal.rot) * front);
    if (len2 > 1e-8f) own -= ac * (glm::dot(own, ac) / len2);
    own = glm::length(own) > 1e-4f ? glm::normalize(own) : front;
    if (len2 < 1e-8f) return own;
    const glm::vec3 off = b - (a + ac * (glm::dot(b - a, ac) / len2));
    const float     d   = glm::length(off);
    if (d < 1e-5f) return own;
    // (All the pose's from four centimetres off the line, none of it under one.)
    const float     t = std::clamp((d - 0.01f) / 0.03f, 0.0f, 1.0f), w = t * t * (3.0f - 2.0f * t);
    const glm::vec3 pole = own * (1.0f - w) + (off / d) * w;
    return glm::length(pole) > 1e-4f ? glm::normalize(pole) : own;
}

TwoBoneResult SolveTwoBone(const Skeleton& sk, Pose& pose, std::vector<Xform>& g, int upper, int mid, int end, const glm::vec3& target,
                           const glm::vec3& poleDir, float weight, const glm::quat* endRotation, float maxStretch, const glm::vec3* hinge, TwoBoneKeep* keep) {
    TwoBoneResult res;
    if (weight <= 0.0f || upper < 0 || mid < 0 || end < 0) return res;
    const glm::vec3 a  = g[upper].pos;
    const glm::vec3 b0 = g[mid].pos;
    const glm::vec3 c0 = g[end].pos;
    const float     l1 = glm::length(b0 - a), l2 = glm::length(c0 - b0);
    if (l1 < 1e-5f || l2 < 1e-5f) return res;

    glm::vec3 toT  = target - a;
    float     dist = glm::length(toT);
    res.stretch    = dist / (l1 + l2);
    float     d    = std::clamp(dist, std::abs(l1 - l2) + 1e-4f, (l1 + l2) * maxStretch);
    res.reached    = dist <= (l1 + l2) * maxStretch + 1e-4f;
    glm::vec3 dir  = dist > 1e-6f ? toT / dist : SafeNormalize(c0 - a, kFwd);

    // Bend plane: perpendicular part of the pole.
    glm::vec3 pole = poleDir - dir * glm::dot(poleDir, dir);
    if (glm::length(pole) < 1e-4f) pole = CurrentPole(g, upper, mid, end, kFwd) - dir * glm::dot(CurrentPole(g, upper, mid, end, kFwd), dir);
    pole = SafeNormalize(pole, glm::cross(dir, glm::vec3(1, 0, 0)));

    // Law of cosines: where the middle joint sits along and off the root->target line.
    float     along = (l1 * l1 - l2 * l2 + d * d) / (2.0f * d);
    float     off   = std::sqrt(std::max(l1 * l1 - along * along, 0.0f));
    glm::vec3 b1    = a + dir * along + pole * off;
    glm::vec3 c1    = a + dir * d;

    // Upper bone: rotate its current direction onto the new one.
    glm::quat rotUpper = FromTo(b0 - a, b1 - a);
    glm::quat upperG   = glm::normalize(rotUpper * g[upper].rot);
    if (hinge) {
        // ... and roll it about itself until its hinge lies across the bend (the fold's normal,
        // upper x lower, is the hinge's way round). Nearly straight, the fold says little about
        // the plane: rolled in by how far it is bent.
        const glm::vec3 u    = SafeNormalize(b1 - a, dir);
        glm::vec3       want = glm::cross(b1 - a, c1 - b1);
        const float     bent = glm::length(want) / std::max(l1 * l2, 1e-6f);  // sine of the fold
        glm::vec3       now  = upperG * *hinge;
        now -= u * glm::dot(now, u);
        want -= u * glm::dot(want, u);
        if (bent > 0.05f && glm::length(now) > 1e-4f && glm::length(want) > 1e-4f) {
            now               = glm::normalize(now);
            want              = glm::normalize(want);
            const float angle = std::atan2(glm::dot(glm::cross(now, want), u), glm::dot(now, want));
            const float k     = std::clamp((bent - 0.05f) / 0.25f, 0.0f, 1.0f);
            upperG            = glm::normalize(glm::angleAxis(angle * k, u) * upperG);
        }
    }
    const glm::quat turnUpper = glm::normalize(upperG * glm::conjugate(g[upper].rot));
    // Mid bone: after the upper's turn the forearm direction is turnUpper * (c0 - b0).
    glm::quat rotMid = FromTo(turnUpper * (c0 - b0), c1 - b1);
    glm::quat midG   = glm::normalize(rotMid * turnUpper * g[mid].rot);

    // A part weight: from the pose's turn to the solved one, the shortest way, or (kept) each the
    // same way round as last tick.
    // Starting, the upper bone goes the way round that has it further in front half way (an arm:
    // not round behind the shoulder, where a jog had swung it); the middle one the shortest way.
    auto blend = [&](int k, const glm::quat& from, const glm::quat& to) {
        if (!keep) return NLerp(from, to, weight);
        glm::quat a = from, b = to;
        if (keep->valid) {
            if (glm::dot(a, keep->from[k]) < 0.0f) a = -a;
            if (glm::dot(b, keep->to[k]) < 0.0f) b = -b;
        } else if (k == 0 && sk[upper].parent >= 0 && !(keep->shortNear && std::abs(glm::dot(a, b)) >= 0.7071f)) {
            // (Asked for, only where the two are more than a quarter turn apart; nearer, the short
            // way: half way round the long way the arm can point anywhere, and taken for "in front"
            // it swung the arm right round over the head, 0.9 m in a tick, as the reach for a rifle
            // on the back began close to the pose. Not asked for by every reach: the police's aim
            // and carry, taken the short way, changed their poses 11% faster at the worst.)
            const glm::quat& above = g[sk[upper].parent].rot;
            const glm::vec3  along = SafeNormalize(sk[mid].bindLocal.pos, kFwd);
            auto             front = [&](const glm::quat& q) { return glm::length(q) > 1e-4f ? (above * (glm::normalize(q) * along)).z : -2.0f; };
            if (front(a - b) > front(a + b)) b = -b;
        } else if (glm::dot(a, b) < 0.0f) {
            b = -b;
        }
        keep->from[k]     = a;
        keep->to[k]       = b;
        const glm::quat q = a * (1.0f - weight) + b * weight;
        return glm::length(q) > 1e-4f ? glm::normalize(q) : NLerp(from, to, weight);
    };
    auto setGlobal = [&](int bone, const glm::quat& target_) {
        int       p     = sk[bone].parent;
        glm::quat local = p < 0 ? target_ : glm::normalize(glm::conjugate(g[p].rot) * target_);
        pose.local[bone].rot = weight >= 1.0f ? local : blend(bone == upper ? 0 : 1, pose.local[bone].rot, local);
    };
    setGlobal(upper, upperG);
    // Bones between upper and mid (twist bones) are left alone; recompute globals down the chain.
    UpdateSubtree(sk, pose, g, upper);
    // With partial weight the parent moved less than planned: re-derive the mid target locally.
    if (weight >= 1.0f) {
        setGlobal(mid, midG);
    } else {
        glm::quat fullLocal = glm::normalize(glm::conjugate(upperG) * midG);
        // mid's parent may be upper itself or a chain below it; assume the direct-parent case.
        pose.local[mid].rot = blend(1, pose.local[mid].rot, fullLocal);
    }
    UpdateSubtree(sk, pose, g, mid);
    if (keep) keep->valid = weight < 1.0f;
    if (endRotation) {
        int       p     = sk[end].parent;
        glm::quat local = glm::normalize(glm::conjugate(g[p].rot) * *endRotation);
        pose.local[end].rot = weight >= 1.0f ? local : NLerp(pose.local[end].rot, local, weight);
        UpdateSubtree(sk, pose, g, end);
    }
    return res;
}

void AimChain(const Skeleton& sk, Pose& pose, std::vector<Xform>& g, const std::vector<int>& chain, const std::vector<float>& shares,
              const glm::vec3& currentDir, const glm::vec3& targetDir, float weight, float maxAngle) {
    if (weight <= 0.0f || chain.empty()) return;
    glm::vec3 from = SafeNormalize(currentDir, kFwd), to = SafeNormalize(targetDir, kFwd);
    glm::quat full  = FromTo(from, to);
    glm::vec3 axisAngle = QuatToScaledAxis(full);
    float     angle     = glm::length(axisAngle);
    if (angle < 1e-5f) return;
    float     clamped = std::min(angle, maxAngle) * weight;
    glm::vec3 axis    = axisAngle / angle;
    float     total   = 0.0f;
    for (size_t i = 0; i < chain.size(); ++i) total += i < shares.size() ? shares[i] : 1.0f;
    if (total <= 0.0f) return;
    for (size_t i = 0; i < chain.size(); ++i) {
        float share = (i < shares.size() ? shares[i] : 1.0f) / total;
        RotateGlobal(sk, pose, g, chain[i], glm::angleAxis(clamped * share, axis));
    }
}

}  // namespace loco
