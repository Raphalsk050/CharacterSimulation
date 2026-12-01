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
                           const glm::vec3& poleDir, float weight, const glm::quat* endRotation, float maxStretch) {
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
    // Mid bone: after the upper rotation the forearm direction is rotUpper * (c0 - b0).
    glm::quat rotMid = FromTo(rotUpper * (c0 - b0), c1 - b1);
    glm::quat midG   = glm::normalize(rotMid * rotUpper * g[mid].rot);

    auto setGlobal = [&](int bone, const glm::quat& target_) {
        int       p     = sk[bone].parent;
        glm::quat local = p < 0 ? target_ : glm::normalize(glm::conjugate(g[p].rot) * target_);
        pose.local[bone].rot = weight >= 1.0f ? local : NLerp(pose.local[bone].rot, local, weight);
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
        pose.local[mid].rot = NLerp(pose.local[mid].rot, fullLocal, weight);
    }
    UpdateSubtree(sk, pose, g, mid);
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
