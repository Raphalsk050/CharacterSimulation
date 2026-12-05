#include "anim/PoseOps.h"

#include "anim/IK.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace loco {

BoneMask MaskBelow(const Skeleton& sk, int from, const std::vector<int>& rampChain) {
    BoneMask m(static_cast<size_t>(sk.Count()), 0.0f);
    if (from < 0) return m;
    for (int b : sk.Order()) {
        if (b == from || (sk[b].parent >= 0 && m[sk[b].parent] >= 1.0f)) m[b] = 1.0f;
    }
    const size_t n = rampChain.size();
    for (size_t i = 0; i < n; ++i) {
        if (rampChain[i] >= 0 && m[rampChain[i]] < 1.0f) m[rampChain[i]] = static_cast<float>(i + 1) / static_cast<float>(n + 1);
    }
    return m;
}

BoneMask MaskUpperBody(const Skeleton& sk) {
    const auto& map = sk.Map();
    if (map.spineChain.empty()) return MaskBelow(sk, map.chest);
    // Everything hanging off the spine is fully in the layer; the spine itself ramps up.
    BoneMask m(static_cast<size_t>(sk.Count()), 0.0f);
    int      first = map.spineChain.front();
    for (int b : sk.Order()) {
        if (b == first || (sk[b].parent >= 0 && m[sk[b].parent] > 0.0f)) m[b] = 1.0f;
    }
    const size_t n = map.spineChain.size();
    for (size_t i = 0; i < n; ++i) m[map.spineChain[i]] = static_cast<float>(i + 1) / static_cast<float>(n);
    return m;
}

BoneMask MaskArm(const Skeleton& sk, Side side) { return MaskBelow(sk, sk.Map().clavicle[side]); }

BoneMask MaskCombine(const BoneMask& a, const BoneMask& b) {
    BoneMask m(a.size());
    for (size_t i = 0; i < a.size(); ++i) m[i] = std::max(a[i], b[i]);
    return m;
}

void BlendMasked(Pose& base, const Pose& over, const BoneMask& mask, float weight) {
    if (weight <= 0.0f) return;
    for (int i = 0; i < base.Count(); ++i) {
        float w = mask[i] * weight;
        if (w <= 0.0f) continue;
        base.local[i] = XformLerp(base.local[i], over.local[i], std::min(w, 1.0f));
    }
}

void AddDelta(Pose& base, const Pose& ref, const Pose& src, float weight, const BoneMask* mask) {
    if (weight == 0.0f) return;
    for (int i = 0; i < base.Count(); ++i) {
        float w = weight * (mask ? (*mask)[i] : 1.0f);
        if (w == 0.0f) continue;
        glm::quat delta = glm::normalize(src.local[i].rot * glm::conjugate(ref.local[i].rot));
        base.local[i].rot = glm::normalize(NLerp(kQuatIdentity, delta, w) * base.local[i].rot);
        base.local[i].pos += (src.local[i].pos - ref.local[i].pos) * w;
    }
}

void PlaceFeet(const Skeleton& sk, Pose& pose, const glm::vec3 goal[2]) {
    const auto&        m = sk.Map();
    std::vector<Xform> g;
    ComputeGlobals(sk, pose, g);
    for (int side = 0; side < 2; ++side) {
        const int foot = m.foot[side];
        if (glm::distance(g[static_cast<size_t>(foot)].pos, goal[side]) < 1e-4f) continue;
        glm::quat rot  = g[static_cast<size_t>(foot)].rot;
        glm::vec3 pole = CurrentPole(g, m.thigh[side], m.calf[side], foot, kFwd);
        SolveTwoBone(sk, pose, g, m.thigh[side], m.calf[side], foot, goal[side], pole, 1.0f, &rot);
    }
}

void UpdateSubtree(const Skeleton& sk, const Pose& pose, std::vector<Xform>& globals, int bone) {
    // Order() is parent-first, so one pass from `bone` onward is enough.
    bool started = false;
    for (int b : sk.Order()) {
        if (b == bone) started = true;
        if (!started) continue;
        if (b != bone && !sk.IsDescendant(b, bone)) continue;
        int p      = sk[b].parent;
        globals[b] = p < 0 ? pose.local[b] : globals[p] * pose.local[b];
    }
}

void RotateGlobal(const Skeleton& sk, Pose& pose, std::vector<Xform>& globals, int bone, const glm::quat& delta) {
    int       p         = sk[bone].parent;
    glm::quat newGlobal = glm::normalize(delta * globals[bone].rot);
    pose.local[bone].rot = p < 0 ? newGlobal : glm::normalize(glm::conjugate(globals[p].rot) * newGlobal);
    UpdateSubtree(sk, pose, globals, bone);
}

// ------------------------------------------------------------------------------------------
void BlendSpace2D::Clear() {
    samples_.clear();
    lanes_.clear();
    idle_ = lane_ = gear_ = -1;
    dirty_    = true;
    switched_ = patternOn_ = false;
}

void BlendSpace2D::Add(const Clip* clip, float rate) {
    if (clip) AddAt(clip, glm::vec2(clip->velocity.x, clip->velocity.z) * rate, rate);
}

namespace {

// Reads the step pattern of one gait cycle out of the clip's contact flags. False when the cycle
// is not one stance per foot (then the clip plays on its own phase origin, unwarped).
bool GaitMarks(const Clip& c, float& leftPlant, float duty[2], float& rightPlant) {
    if (c.strideTime <= 0.0f || c.frames < 8) return false;
    const int loop = c.frames - 1;
    const int n    = std::clamp(static_cast<int>(std::lround(c.strideTime * c.sampleRate)), 4, loop);
    const int from = static_cast<int>(std::lround(c.phaseOffset * static_cast<float>(loop)));
    int       plant[2] = {-1, -1};
    for (int side = 0; side < 2; ++side) {
        std::vector<char> down(static_cast<size_t>(n));
        const auto& flags = c.stance[side].size() == c.contact[side].size() ? c.stance[side] : c.contact[side];
        for (int k = 0; k < n; ++k) down[static_cast<size_t>(k)] = flags[static_cast<size_t>((from + k) % loop)] != 0;
        // A foot that is flagged up for a moment in the middle of its stance (a heel roll, a
        // sneaking step) is still the same stance: close gaps shorter than a seventh of the cycle.
        const int gapMax = std::max(1, n / 7);
        for (int k = 0; k < n; ++k) {
            if (down[static_cast<size_t>(k)] || !down[static_cast<size_t>((k + n - 1) % n)]) continue;
            int len = 0;
            while (len < n && !down[static_cast<size_t>((k + len) % n)]) ++len;
            if (len <= gapMax) {
                for (int j = 0; j < len; ++j) down[static_cast<size_t>((k + j) % n)] = 1;
            }
        }
        int count = 0, edges = 0;
        for (int k = 0; k < n; ++k) {
            bool now = down[static_cast<size_t>(k)], before = down[static_cast<size_t>((k + n - 1) % n)];
            count += now ? 1 : 0;
            if (now != before) ++edges;
            if (now && !before) plant[side] = k;
        }
        if (edges != 2 || plant[side] < 0) return false;
        duty[side] = static_cast<float>(count) / static_cast<float>(n);
    }
    leftPlant  = static_cast<float>(plant[kLeft]) / static_cast<float>(n);
    rightPlant = static_cast<float>(((plant[kRight] - plant[kLeft]) % n + n) % n) / static_cast<float>(n);
    return rightPlant > 0.2f && rightPlant < 0.8f;
}

// Maps the blend's phase to a clip's own cycle fraction: both step patterns are (left stance,
// right plant, right stance); events that come in the same order in both are made to coincide.
float WarpPhase(float phase, const float duty[2], float rightPlant, const BlendSample& s) {
    if (!s.marks) return phase;
    struct Knot {
        float blend, clip;
    };
    auto wrap = [](float x) { return x - std::floor(x); };
    Knot knots[5] = {{0.0f, 0.0f},
                     {duty[kLeft], s.duty[kLeft]},
                     {rightPlant, s.rightPlant},
                     {wrap(rightPlant + duty[kRight]), wrap(s.rightPlant + s.duty[kRight])},
                     {1.0f, 1.0f}};
    std::sort(knots + 1, knots + 4, [](const Knot& a, const Knot& b) { return a.blend < b.blend; });
    constexpr float kGap = 0.03f;  // segments shorter than this would play absurdly fast or slow
    bool            ordered = true;
    for (int i = 0; i < 4 && ordered; ++i) ordered = knots[i + 1].blend - knots[i].blend > kGap && knots[i + 1].clip - knots[i].clip > kGap;
    if (!ordered) {
        // A walk (both feet down at times) against a run (both feet up at times): the lift-offs
        // fall on different sides of the other foot's plant. Only the plants can be matched.
        knots[1] = {rightPlant, s.rightPlant};
        knots[2] = {1.0f, 1.0f};
        if (rightPlant <= kGap || rightPlant >= 1.0f - kGap) return phase;
        return phase < knots[1].blend ? phase / knots[1].blend * knots[1].clip
                                      : knots[1].clip + (phase - knots[1].blend) / (1.0f - knots[1].blend) * (1.0f - knots[1].clip);
    }
    for (int i = 0; i < 4; ++i) {
        if (phase <= knots[i + 1].blend) {
            return knots[i].clip + (phase - knots[i].blend) / (knots[i + 1].blend - knots[i].blend) * (knots[i + 1].clip - knots[i].clip);
        }
    }
    return phase;
}

}  // namespace

void BlendSpace2D::AddAt(const Clip* clip, const glm::vec2& vel, float rate) {
    if (!clip) return;
    BlendSample s{clip, vel, rate, 0.0f, 0.0f, -1};
    s.marks = GaitMarks(*clip, s.leftPlant, s.duty, s.rightPlant);
    samples_.push_back(s);
    dirty_ = true;
}

void BlendSpace2D::BuildLanes() {
    dirty_ = false;
    lanes_.clear();
    idle_ = lane_ = gear_ = -1;
    for (size_t i = 0; i < samples_.size(); ++i) {
        BlendSample& s = samples_[i];
        s.lane         = -1;
        if (glm::length(s.vel) < 0.05f) {
            if (idle_ < 0) idle_ = static_cast<int>(i);
            continue;
        }
        float angle = std::atan2(s.vel.x, s.vel.y);
        for (size_t l = 0; l < lanes_.size() && s.lane < 0; ++l) {
            if (std::abs(AngleDiff(angle, lanes_[l].angle)) < Radians(30.0f)) s.lane = static_cast<int>(l);
        }
        if (s.lane < 0) {
            lanes_.push_back({angle, {}, {}});
            s.lane = static_cast<int>(lanes_.size()) - 1;
        }
        lanes_[static_cast<size_t>(s.lane)].members.push_back(static_cast<int>(i));
    }
    for (auto& lane : lanes_) {
        glm::vec2 dir(0.0f);
        for (int i : lane.members) dir += glm::normalize(samples_[static_cast<size_t>(i)].vel);
        lane.angle = std::atan2(dir.x, dir.y);
        std::sort(lane.members.begin(), lane.members.end(),
                  [&](int a, int b) { return glm::length(samples_[static_cast<size_t>(a)].vel) < glm::length(samples_[static_cast<size_t>(b)].vel); });
        lane.mixes.assign(lane.members.size() - 1, 1);
    }
}

void BlendSpace2D::Analyze(const Skeleton& sk) {
    if (dirty_) BuildLanes();
    for (auto& lane : lanes_) {
        for (size_t k = 0; k + 1 < lane.members.size(); ++k) lane.mixes[k] = PairMixes(sk, lane.members[k], lane.members[k + 1]) ? 1 : 0;
    }
    for (auto& s : samples_) s.weight = s.before = 0.0f;
}

// Plays half of each clip over one cycle and looks at the planted feet: on the ground they should
// move back exactly as fast as the mix moves forward. What is left over is skating.
bool BlendSpace2D::PairMixes(const Skeleton& sk, int a, int b) {
    for (auto& s : samples_) s.weight = 0.0f;
    samples_[static_cast<size_t>(a)].weight = samples_[static_cast<size_t>(b)].weight = 0.5f;
    const float stride = StrideTime();
    if (stride <= 0.0f) return true;
    constexpr int      N = 48;
    const glm::vec2    v = 0.5f * (samples_[static_cast<size_t>(a)].vel + samples_[static_cast<size_t>(b)].vel);
    const glm::vec3    ground(v.x, 0.0f, v.y);
    const float        step = stride / static_cast<float>(N);
    glm::vec3          foot[2][N];
    float              down[2][N];
    Pose               pose;
    std::vector<Xform> g;
    for (int i = 0; i < N; ++i) {
        float c[2];
        Sample(static_cast<float>(i) / static_cast<float>(N), 0.0f, sk, pose, c);
        ComputeGlobals(sk, pose, g);
        for (int side = 0; side < 2; ++side) {
            foot[side][i] = g[static_cast<size_t>(sk.Map().foot[side])].pos;
            down[side][i] = c[side];
        }
    }
    std::vector<float> skate;
    for (int side = 0; side < 2; ++side) {
        for (int i = 0; i < N; ++i) {
            if (down[side][i] <= 0.5f) continue;
            glm::vec3 vel = (foot[side][(i + 1) % N] - foot[side][(i + N - 1) % N]) / (2.0f * step);
            skate.push_back(glm::length(Flatten(vel) + ground));
        }
    }
    if (skate.empty()) return true;
    std::sort(skate.begin(), skate.end());
    // A clip on its own already skates a few tenths of a m/s at the edges of a stance.
    return skate[static_cast<size_t>(0.9f * static_cast<float>(skate.size() - 1))] <= 0.25f + 0.30f * glm::length(v);
}

glm::vec2 BlendSpace2D::Evaluate(const glm::vec2& vel) {
    if (dirty_) BuildLanes();
    switched_ = false;
    for (auto& s : samples_) {
        s.before = s.weight;
        s.weight = 0.0f;
    }
    if (samples_.empty()) return glm::vec2(0.0f);
    const float speed = glm::length(vel);
    // More than half of the weight moving in one tick is not a blend any more, it is a switch.
    auto finish = [&] {
        glm::vec2 produced(0.0f);
        float     moved = 0.0f, had = 0.0f;
        for (const auto& s : samples_) {
            produced += s.vel * s.weight;
            moved += std::abs(s.weight - s.before);
            had += s.before;
        }
        switched_ = had > 0.5f && moved > 1.2f;
        return produced;
    };
    if (lanes_.empty() || (speed < 0.02f && idle_ >= 0)) {
        samples_[static_cast<size_t>(idle_ >= 0 ? idle_ : 0)].weight = 1.0f;
        gear_ = -1;
        return finish();
    }
    // Lane: the nearest direction. The current one is kept until another is clearly nearer, so a
    // direction on the boundary does not flick back and forth. Below a crawl the direction is noise.
    if (speed > 0.05f || lane_ < 0) {
        constexpr float kKeep  = 0.28f;  // radians (16 degrees) the current lane may be worse by
        float           angle  = std::atan2(vel.x, vel.y);
        int             best   = 0;
        float           bestBy = 1e9f;
        for (size_t l = 0; l < lanes_.size(); ++l) {
            float d = std::abs(AngleDiff(angle, lanes_[l].angle));
            if (d < bestBy) {
                bestBy = d;
                best   = static_cast<int>(l);
            }
        }
        if (lane_ < 0 || (best != lane_ && std::abs(AngleDiff(angle, lanes_[static_cast<size_t>(lane_)].angle)) - bestBy > kKeep)) {
            lane_ = best;
            gear_ = -1;
        }
    }
    const auto& members = lanes_[static_cast<size_t>(lane_)].members;
    auto        mag     = [&](size_t k) { return glm::length(samples_[static_cast<size_t>(members[k])].vel); };
    auto        weight  = [&](size_t k) -> float& { return samples_[static_cast<size_t>(members[k])].weight; };
    const size_t last   = members.size() - 1;
    if (speed <= mag(0)) {
        // Below the slowest clip: shorter steps at the same cadence, down to standing.
        float k   = idle_ >= 0 ? speed / mag(0) : 1.0f;
        weight(0) = k;
        if (idle_ >= 0) samples_[static_cast<size_t>(idle_)].weight = 1.0f - k;
        gear_ = members[0];
    } else if (speed >= mag(last)) {
        weight(last) = 1.0f;  // faster than the fastest clip: the caller raises the playback rate
        gear_        = members[last];
    } else {
        size_t k = 0;
        while (k + 1 < last && speed > mag(k + 1)) ++k;
        if (lanes_[static_cast<size_t>(lane_)].mixes[k]) {
            float t       = (speed - mag(k)) / std::max(mag(k + 1) - mag(k), 1e-4f);
            // Near a clip's own speed that clip plays alone, a little faster or slower than it was
            // made: a tenth of the next gait mixed into it shortens no stride, it only softens the
            // feet of the one that is playing. The mix is for the speeds between the two.
            constexpr float kAlone = 0.14f;
            t             = Saturate((t - kAlone) / (1.0f - 2.0f * kAlone));
            weight(k)     = 1.0f - t;
            weight(k + 1) = t;
            gear_         = members[t < 0.5f ? k : k + 1];
        } else {
            // These two do not mix: one of them plays, a little faster or slower than authored.
            // The change-over sits where both are equally far from their own speed, and the
            // playing one is kept a little beyond it so that a speed on the line does not flicker.
            constexpr float kKeepGear = 1.07f;
            const float     mid       = std::sqrt(mag(k) * mag(k + 1));
            const int       low = members[k], high = members[k + 1];
            bool            up  = gear_ == high ? speed > mid / kKeepGear : gear_ == low ? speed > mid * kKeepGear : speed > mid;
            const int       now = up ? high : low;
            gear_ = now;  // a cut: the caller inertializes (cross-fading two clips that do not mix measured worse)
            samples_[static_cast<size_t>(gear_)].weight = 1.0f;
        }
    }
    return finish();
}

bool BlendSpace2D::StepPattern(float duty[2], float& rightPlant) const {
    float marked = 0.0f;
    duty[0] = duty[1] = rightPlant = 0.0f;
    for (const auto& s : samples_) {
        if (s.weight <= 1e-4f || !s.marks) continue;
        marked += s.weight;
        duty[0] += s.weight * s.duty[0];
        duty[1] += s.weight * s.duty[1];
        rightPlant += s.weight * s.rightPlant;
    }
    if (marked <= 1e-4f) return false;
    duty[0] /= marked;
    duty[1] /= marked;
    rightPlant /= marked;
    return true;
}

void BlendSpace2D::Advance(float dt, bool snap) {
    float duty[2], rightPlant;
    if (!StepPattern(duty, rightPlant)) {
        patternOn_ = false;  // nothing steps: the next gait starts from its own pattern
        return;
    }
    const float target[3] = {duty[0], duty[1], rightPlant};
    const float k         = (snap || !patternOn_) ? 1.0f : Damp(7.0f, dt);
    for (int i = 0; i < 3; ++i) pattern_[i] += (target[i] - pattern_[i]) * k;
    patternOn_ = true;
}

float BlendSpace2D::StartPhase(const Skeleton& sk, const glm::vec3 feet[2]) const {
    // The stepping clips on their own (the idle would pull every phase towards the stance).
    BlendSpace2D gait  = *this;
    float        total = 0.0f;
    for (auto& s : gait.samples_) {
        if (!s.clip || s.clip->strideTime <= 0.0f) s.weight = 0.0f;
        total += s.weight;
    }
    if (total <= 1e-5f) return 0.0f;
    for (auto& s : gait.samples_) s.weight /= total;
    gait.patternOn_ = false;
    constexpr int      N = 36;
    Pose               pose;
    std::vector<Xform> g;
    int                best   = 0;
    float              bestBy = 1e9f;
    for (int i = 0; i < N; ++i) {
        float c[2];
        gait.Sample(static_cast<float>(i) / static_cast<float>(N), 0.0f, sk, pose, c);
        ComputeGlobals(sk, pose, g);
        float cost = 0.0f;
        for (int side = 0; side < 2; ++side) {
            glm::vec3 d = Flatten(g[static_cast<size_t>(sk.Map().foot[side])].pos - feet[side]);
            cost += (c[side] > 0.5f ? 1.0f : 0.3f) * glm::dot(d, d);  // the foot that stays down is the one that must match
        }
        if (c[0] <= 0.5f && c[1] <= 0.5f) cost += 1.0f;  // both feet in the air is no way to set off
        if (cost < bestBy) {
            bestBy = cost;
            best   = i;
        }
    }
    return static_cast<float>(best) / static_cast<float>(N);
}

float BlendSpace2D::MatchPhase(const Skeleton& sk, const glm::vec3 feet[2], const glm::vec3 velocity[2], int stride) const {
    BlendSpace2D gait  = *this;
    float        total = 0.0f;
    for (auto& s : gait.samples_) {
        if (!s.clip || s.clip->strideTime <= 0.0f) s.weight = 0.0f;
        total += s.weight;
    }
    if (total <= 1e-5f) return 0.0f;
    for (auto& s : gait.samples_) s.weight /= total;
    gait.patternOn_           = false;
    const float period        = gait.StrideTime();
    constexpr int      N      = 48;
    constexpr float    kLead  = 0.10f;  // s: a foot going 1 m/s the wrong way is as bad as one 10 cm off
    Pose               a, b;
    std::vector<Xform> ga, gb;
    int                best   = 0;
    float              bestBy = 1e9f;
    for (int i = 0; i < N; ++i) {
        const float phase = static_cast<float>(i) / static_cast<float>(N);
        float       c[2], c2[2];
        gait.Sample(phase, 0.0f, sk, a, c, nullptr, stride);
        float next = phase + 1.0f / static_cast<float>(N);
        gait.Sample(next >= 1.0f ? next - 1.0f : next, 0.0f, sk, b, c2, nullptr, next >= 1.0f ? stride + 1 : stride);
        ComputeGlobals(sk, a, ga);
        ComputeGlobals(sk, b, gb);
        float cost = 0.0f;
        for (int side = 0; side < 2; ++side) {
            const size_t    f = static_cast<size_t>(sk.Map().foot[side]);
            const glm::vec3 d = ga[f].pos - feet[side];
            const glm::vec3 v = period > 0.0f ? (gb[f].pos - ga[f].pos) / (period / static_cast<float>(N)) : glm::vec3(0.0f);
            const glm::vec3 e = (v - velocity[side]) * kLead;
            cost += glm::dot(d, d) + 0.5f * glm::dot(e, e);
        }
        if (c[0] <= 0.5f && c[1] <= 0.5f) cost += 0.05f;
        if (cost < bestBy) {
            bestBy = cost;
            best   = i;
        }
    }
    return static_cast<float>(best) / static_cast<float>(N);
}

float BlendSpace2D::StrideTime() const {
    // Blend frequencies, not periods, so that the idle (no stride) drops out cleanly.
    float freq = 0.0f, wsum = 0.0f;
    for (const auto& s : samples_) {
        if (s.weight <= 0.0f || !s.clip || s.clip->strideTime <= 0.0f) continue;
        freq += s.weight * s.rate / s.clip->strideTime;
        wsum += s.weight;
    }
    return (wsum > 1e-4f && freq > 1e-4f) ? wsum / freq : 0.0f;
}

void BlendSpace2D::Sample(float phase, float freeTime, const Skeleton& sk, Pose& out, float contact[2], glm::vec3* feet, int stride) const {
    contact[0] = contact[1] = 0.0f;
    Pose  tmp;
    float acc = 0.0f, gait = 0.0f;
    bool  first = true;
    // Foot positions are averaged as positions (see PlaceFeet).
    int active = 0;
    for (const auto& s : samples_) active += (s.weight > 1e-4f && s.clip) ? 1 : 0;
    const bool         needFeet = active > 1 || feet != nullptr;
    glm::vec3          goal[2]  = {glm::vec3(0.0f), glm::vec3(0.0f)};
    std::vector<Xform> g;
    float duty[2], rightPlant;
    bool  marked = StepPattern(duty, rightPlant);
    if (marked && patternOn_) {
        duty[0]    = pattern_[0];
        duty[1]    = pattern_[1];
        rightPlant = pattern_[2];
    }
    for (const auto& s : samples_) {
        if (s.weight <= 1e-4f || !s.clip) continue;
        const Clip& c = *s.clip;
        // Gait clips are aligned on their left-foot-forward instant; others just loop in time.
        float t;
        if (c.strideTime > 0.0f) {
            float cycles = c.duration / c.strideTime;
            float own    = s.marks && marked ? s.leftPlant + WarpPhase(phase, duty, rightPlant, s) : phase;
            const int n  = std::max(1, static_cast<int>(std::lround(cycles)));
            const int k  = ((stride % n) + n) % n;  // which of the clip's strides
            t            = (c.phaseOffset + (own + static_cast<float>(k)) / cycles) * c.duration;
        } else {
            t = freeTime * s.rate;
        }
        c.Sample(t, tmp, sk);
        if (needFeet) {
            ComputeGlobals(sk, tmp, g);
            for (int side = 0; side < 2; ++side) goal[side] += s.weight * g[static_cast<size_t>(sk.Map().foot[side])].pos;
        }
        acc += s.weight;
        if (first) {
            out   = tmp;
            first = false;
        } else {
            float k = s.weight / acc;
            for (int i = 0; i < out.Count(); ++i) out.local[i] = XformLerp(out.local[i], tmp.local[i], k);
        }
        if (c.strideTime > 0.0f) {
            gait += s.weight;
            for (int side = 0; side < 2; ++side) contact[side] += s.weight * (c.ContactAt(static_cast<Side>(side), t) ? 1.0f : 0.0f);
        }
    }
    if (first) out.SetBind(sk);
    if (needFeet && acc > 1e-4f) {
        goal[0] /= acc;
        goal[1] /= acc;
        if (active > 1) PlaceFeet(sk, out, goal);
    } else if (feet) {
        ComputeGlobals(sk, out, g);
        for (int side = 0; side < 2; ++side) goal[side] = g[static_cast<size_t>(sk.Map().foot[side])].pos;
    }
    if (feet) {
        feet[0] = goal[0];
        feet[1] = goal[1];
    }
    // Which foot is down is the stepping clips' call: an idle mixed in makes the steps shorter,
    // it does not hold the feet on the ground. Only when nothing steps are both feet planted.
    float stepping = Saturate(gait / 0.12f);
    for (int side = 0; side < 2; ++side) contact[side] = Lerp(1.0f, gait > 1e-4f ? contact[side] / gait : 1.0f, stepping);
}

// ------------------------------------------------------------------------------------------
void Inertializer::Reset(int boneCount) {
    rotOff_.assign(static_cast<size_t>(boneCount), glm::vec3(0.0f));
    rotVel_.assign(static_cast<size_t>(boneCount), glm::vec3(0.0f));
    posOff_.assign(static_cast<size_t>(boneCount), glm::vec3(0.0f));
    posVel_.assign(static_cast<size_t>(boneCount), glm::vec3(0.0f));
    since_  = 2;
    energy_ = 0.0f;
}

void Inertializer::Transition(const Pose& prev, const Pose& prevPrev, const Pose& next, float dt, float halflife) {
    const int n = next.Count();
    if (static_cast<int>(rotOff_.size()) != n) Reset(n);
    if (prev.Count() != n) return;
    halflife_       = halflife;
    const float inv = dt > 1e-5f ? 1.0f / dt : 0.0f;
    for (int i = 0; i < n; ++i) {
        // Offset that turns the new pose back into the old one (old = offset * new).
        glm::vec3 off = QuatToScaledAxis(prev.local[i].rot * glm::conjugate(next.local[i].rot));
        glm::vec3 vel(0.0f), pvel(0.0f);
        if (prevPrev.Count() == n) {
            vel  = QuatToScaledAxis(prev.local[i].rot * glm::conjugate(prevPrev.local[i].rot)) * inv;
            pvel = (prev.local[i].pos - prevPrev.local[i].pos) * inv;
        }
        // Velocities are clamped: a pop in the previous frames must not be carried forward.
        float vlen = glm::length(vel);
        if (vlen > 12.0f) vel *= 12.0f / vlen;
        rotOff_[i] = off;
        rotVel_[i] = vel;
        posOff_[i] = prev.local[i].pos - next.local[i].pos;
        posVel_[i] = pvel;
        if (static const bool trace = std::getenv("LOCO_INERT_TRACE") != nullptr; trace && (glm::length(posOff_[i]) > 0.2f || glm::length(pvel) > 3.0f || glm::length(off) > 1.5f))
            std::printf("## inert bone %d off %.2f %.2f %.2f vel %.2f %.2f %.2f rot %.2f rad | prev %.2f %.2f %.2f (%.2f %.2f %.2f %.2f) next %.2f %.2f %.2f (%.2f %.2f %.2f %.2f)\n", i, posOff_[i].x,
                        posOff_[i].y, posOff_[i].z, pvel.x, pvel.y, pvel.z, glm::length(off), prev.local[i].pos.x, prev.local[i].pos.y, prev.local[i].pos.z, prev.local[i].rot.w,
                        prev.local[i].rot.x, prev.local[i].rot.y, prev.local[i].rot.z, next.local[i].pos.x, next.local[i].pos.y, next.local[i].pos.z, next.local[i].rot.w, next.local[i].rot.x,
                        next.local[i].rot.y, next.local[i].rot.z);
    }
    nextRot_.resize(static_cast<size_t>(n));
    nextPos_.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) nextRot_[static_cast<size_t>(i)] = next.local[i].rot, nextPos_[static_cast<size_t>(i)] = next.local[i].pos;
    since_  = 0;
    energy_ = 1.0f;
}

void Inertializer::Apply(Pose& pose, float dt) {
    if (energy_ <= 1e-4f || static_cast<int>(rotOff_.size()) != pose.Count()) return;
    // The offset's velocity is the old pose's against the new one's: the output goes on at the old
    // velocity, whatever the new source does. On the switch's own tick the new source's velocity
    // is not known yet (the output goes on at the old one: the offset grows by it); on the next it
    // is, and comes off the offset's. (Left on, the new source's own movement was added to the old
    // one's for the whole decay: a sprinting leg handed over from a turn swung its thigh out
    // 0.48 m to the side, the foot was planted out there, and whipped back in when it lifted.)
    if (since_ == 1 && dt > 1e-5f && static_cast<int>(nextRot_.size()) == pose.Count()) {
        for (int i = 0; i < pose.Count(); ++i) {
            const size_t k  = static_cast<size_t>(i);
            glm::vec3    tv = QuatToScaledAxis(pose.local[i].rot * glm::conjugate(nextRot_[k])) / dt;
            // (Clamped as the old velocity is: a pop in the new source is not carried either.)
            if (const float l = glm::length(tv); l > 12.0f) tv *= 12.0f / l;
            rotVel_[k] -= tv;
            posVel_[k] -= (pose.local[i].pos - nextPos_[k]) / dt;
        }
    }
    since_ = std::min(since_ + 1, 2);
    float sum = 0.0f;
    for (int i = 0; i < pose.Count(); ++i) {
        DecaySpring(rotOff_[i], rotVel_[i], halflife_, dt);
        DecaySpring(posOff_[i], posVel_[i], halflife_, dt);
        pose.local[i].rot = glm::normalize(QuatFromScaledAxis(rotOff_[i]) * pose.local[i].rot);
        pose.local[i].pos += posOff_[i];
        sum += glm::length(rotOff_[i]) + glm::length(posOff_[i]);
    }
    energy_ = sum;
}

}  // namespace loco
