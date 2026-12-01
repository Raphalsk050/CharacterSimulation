#pragma once
// BlendAudit - measures a locomotion blend space on its own, with no simulation around it: for a
// query velocity, what the weights are, what cadence the blend needs, and what the blended cycle
// looks like at the feet. Everything the foot lock and the IK would otherwise hide shows up here.
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "anim/PoseOps.h"

namespace kit {

using namespace loco;

struct BlendRow {
    glm::vec2   query{0.0f};       // (x, z) m/s asked for
    glm::vec2   produced{0.0f};    // what the weighted clips move at
    std::string mix;               // "walk_f 0.60 jog_f 0.40"
    float       weightSum = 0.0f, weightMin = 0.0f, topWeight = 0.0f, idleWeight = 0.0f;
    std::vector<float> weights;  // one per sample of the space
    float       rate      = 1.0f;  // playback rate the game would use (unclamped)
    float       dirError  = 0.0f;  // degrees between asked and produced direction (orientation warp covers it)
    float       stride    = 0.0f;  // seconds per cycle at rate 1 (0: no gait in the mix)
    // The blended cycle, played at `rate` (clamped like the game does):
    float slideP95 = 0.0f, slideMean = 0.0f;  // m/s of a planted foot against the ground
    float plantedLift = 0.0f;                 // m a planted ankle rises above its lowest point, p95
    float ambiguous   = 0.0f;                 // share of the cycle where the clips disagree on a foot being down
    float airborne    = 0.0f;                 // share of the cycle with no foot down
    float wrapRatio   = 0.0f;                 // largest pose step in the cycle / median step (a spike is a pop)
    float legSpeedMax = 0.0f;                 // rad/s, fastest leg bone
    Pose  poseAtRef;                          // pose at phase 0.3, to compare neighbours
};

inline float BoneAngle(const glm::quat& a, const glm::quat& b) {
    float d = std::abs(glm::dot(a, b));
    return 2.0f * std::acos(std::clamp(d, 0.0f, 1.0f));
}

inline std::vector<int> MajorBones(const Skeleton& sk) {
    const auto&      m = sk.Map();
    std::vector<int> bones{m.hips};
    for (int b : m.spineChain) bones.push_back(b);
    for (int s = 0; s < 2; ++s) {
        for (int b : {m.thigh[s], m.calf[s], m.foot[s], m.upperArm[s], m.lowerArm[s]}) bones.push_back(b);
    }
    return bones;
}

// Largest rotation difference between two poses over the major bones, radians.
inline float PoseDistance(const Skeleton& sk, const Pose& a, const Pose& b) {
    float worst = 0.0f;
    if (a.Count() != b.Count()) return 0.0f;
    for (int bone : MajorBones(sk)) worst = std::max(worst, BoneAngle(a.local[bone].rot, b.local[bone].rot));
    return worst;
}

inline BlendRow AuditBlend(BlendSpace2D space, const Skeleton& sk, const glm::vec2& query, float rateMin = 0.55f, float rateMax = 1.65f) {
    BlendRow row;
    row.query     = query;
    row.produced  = space.Evaluate(query);
    row.weightMin = 1.0f;
    for (const auto& s : space.Samples()) {
        row.weightSum += s.weight;
        row.weightMin = std::min(row.weightMin, s.weight);
        row.topWeight = std::max(row.topWeight, s.weight);
        if (s.lane < 0) row.idleWeight += s.weight;
        row.weights.push_back(s.weight);
        if (s.weight > 0.005f && s.clip) {
            char part[96];
            std::snprintf(part, sizeof(part), "%s%s %.2f", row.mix.empty() ? "" : " ", s.clip->name.c_str(), s.weight);
            row.mix += part;
        }
    }
    float speed = glm::length(query), made = glm::length(row.produced);
    row.rate    = made > 0.15f ? speed / made : 1.0f;
    if (speed > 0.25f && made > 0.15f) {
        row.dirError = Degrees(std::abs(AngleDiff(std::atan2(query.x, query.y), std::atan2(row.produced.x, row.produced.y))));
    }
    row.stride = space.StrideTime();

    constexpr int N = 120;
    const auto&   m = sk.Map();
    std::vector<Pose>      poses(N);
    std::vector<glm::vec3> foot[2];
    std::vector<float>     contact[2];
    std::vector<Xform>     g;
    for (int i = 0; i < N; ++i) {
        float c[2];
        space.Sample(static_cast<float>(i) / N, 0.0f, sk, poses[i], c);
        ComputeGlobals(sk, poses[i], g);
        for (int s = 0; s < 2; ++s) {
            foot[s].push_back(g[m.foot[s]].pos);
            contact[s].push_back(c[s]);
        }
    }
    row.poseAtRef = poses[static_cast<size_t>(N * 0.3f)];
    if (row.stride <= 0.0f) return row;  // standing: nothing cycles

    float     rate = std::clamp(row.rate, rateMin, rateMax);
    float     dtp  = row.stride / (rate * N);  // real seconds per phase step
    glm::vec3 ground(row.produced.x * rate, 0.0f, row.produced.y * rate);
    std::vector<float> slides, lifts;
    int                ambiguous = 0, airborne = 0;
    for (int s = 0; s < 2; ++s) {
        float low = 1e9f;
        for (const auto& p : foot[s]) low = std::min(low, p.y);
        for (int i = 0; i < N; ++i) {
            if (contact[s][i] > 0.25f && contact[s][i] < 0.75f) ++ambiguous;
            if (contact[s][i] <= 0.5f) continue;
            glm::vec3 v = (foot[s][(i + 1) % N] - foot[s][(i + N - 1) % N]) / (2.0f * dtp);
            slides.push_back(glm::length(Flatten(v) + ground));
            lifts.push_back(foot[s][i].y - low);
        }
    }
    for (int i = 0; i < N; ++i) {
        if (contact[0][i] <= 0.5f && contact[1][i] <= 0.5f) ++airborne;
    }
    auto pct = [](std::vector<float>& v, float p) {
        if (v.empty()) return 0.0f;
        std::sort(v.begin(), v.end());
        return v[static_cast<size_t>(p * (v.size() - 1))];
    };
    double mean = 0.0;
    for (float x : slides) mean += x;
    row.slideMean   = slides.empty() ? 0.0f : static_cast<float>(mean / slides.size());
    row.slideP95    = pct(slides, 0.95f);
    row.plantedLift = pct(lifts, 0.95f);
    row.ambiguous   = static_cast<float>(ambiguous) / (2.0f * N);
    row.airborne    = static_cast<float>(airborne) / N;

    std::vector<float> steps(N);
    const int          legs[4] = {m.thigh[0], m.calf[0], m.thigh[1], m.calf[1]};
    // After the last pose of a stride comes the first of the next one, as the game plays it: a clip
    // holds two to four strides and is played through them all (BlendSpace2D::Sample, `stride`).
    // (Measured against the first pose of the same stride, as this used to be, every clip showed a
    // jump there that nobody ever sees: two strides of a recording are not alike to the finger.)
    Pose next;
    {
        float c[2];
        space.Sample(0.0f, 0.0f, sk, next, c, nullptr, 1);
    }
    for (int i = 0; i < N; ++i) {
        const Pose& after = i + 1 < N ? poses[i + 1] : next;
        steps[i]          = PoseDistance(sk, poses[i], after);
        for (int b : legs) row.legSpeedMax = std::max(row.legSpeedMax, BoneAngle(poses[i].local[b].rot, after.local[b].rot) / dtp);
    }
    std::vector<float> sorted = steps;
    std::sort(sorted.begin(), sorted.end());
    row.wrapRatio = sorted[N - 1] / std::max(sorted[N / 2], 1e-5f);
    if (std::getenv("LOCO_SPIKE_TRACE") && row.wrapRatio > 4.0f) {
        int worst = 0;
        for (int i = 1; i < N; ++i) worst = steps[i] > steps[worst] ? i : worst;
        int   bone = -1;
        float most = 0.0f;
        for (int b = 0; b < sk.Count(); ++b) {
            const float a2 = BoneAngle(poses[worst].local[b].rot, poses[(worst + 1) % N].local[b].rot);
            if (a2 > most) most = a2, bone = b;
        }
        std::printf("## spike %.1f x at phase %d/%d (%s): step %.4f, before %.4f %.4f, after %.4f %.4f, median %.4f; bone %s turned %.1f deg; hips moved %.3f m%c", row.wrapRatio, worst, N, row.mix.c_str(), steps[worst],
                    steps[(worst + N - 2) % N], steps[(worst + N - 1) % N], steps[(worst + 1) % N], steps[(worst + 2) % N], sorted[N / 2], bone >= 0 ? sk[bone].name.c_str() : "-", Degrees(most),
                    glm::distance(poses[worst].local[sk.Map().hips].pos, poses[(worst + 1) % N].local[sk.Map().hips].pos), 10);
    }
    return row;
}

inline void PrintBlendHeader() {
    std::printf("##  %6s %6s | %5s %5s %5s | %5s %5s %5s %5s %5s %5s | %s\n", "x", "z", "rate", "dir", "strid", "sl95", "lift", "ambig", "air", "spike", "legW", "mix");
}
inline void PrintBlendRow(const BlendRow& r) {
    std::printf("##  %6.2f %6.2f | %5.2f %5.1f %5.2f | %5.2f %5.3f %5.2f %5.2f %5.1f %5.1f | %s\n", r.query.x, r.query.y, r.rate, r.dirError, r.stride, r.slideP95,
                r.plantedLift, r.ambiguous, r.airborne, r.wrapRatio, r.legSpeedMax, r.mix.c_str());
}

}  // namespace kit
