#include "anim/PoseAudit.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace loco {

namespace {

const glm::vec3 kX{1.0f, 0.0f, 0.0f};

struct KindInfo {
    const char* name;
    const char* unit;
    float       limit;
};
const KindInfo kKinds[static_cast<int>(FaultKind::Count)] = {
    {"knee_back", "deg", 10.0f},   {"knee_side", "deg", 60.0f},  {"elbow_back", "deg", 25.0f}, {"elbow_fold", "deg", 155.0f},
    {"wrist_bend", "deg", 95.0f},  {"wrist_twist", "deg", 120.0f}, {"ankle_bend", "deg", 75.0f}, {"spine_bend", "deg", 75.0f},
    {"spine_twist", "deg", 70.0f}, {"neck_bend", "deg", 65.0f},  {"neck_twist", "deg", 95.0f}, {"self_hit", "m", 0.03f},
    {"pop", "rad/s2", 1500.0f},    {"hips_jerk", "m/s2", 120.0f}, {"root_jerk", "m/s2", 80.0f}, {"foot_slide", "m/s", 0.35f},
    {"foot_sink", "m", 0.04f},     {"foot_float", "m", 0.05f},   {"skate", "m/s", 1.0f},       {"world_hit", "m", 0.04f},
    {"car_hit", "m", 0.04f},       {"balance", "m", 0.12f},      {"hand_miss", "m", 0.05f},    {"seat_miss", "m", 0.06f},
    {"bad_number", "", 0.5f},
};

float AngleBetween(const glm::vec3& a, const glm::vec3& b) {
    float la = glm::length(a), lb = glm::length(b);
    if (la < 1e-6f || lb < 1e-6f) return 0.0f;
    return std::acos(std::clamp(glm::dot(a, b) / (la * lb), -1.0f, 1.0f));
}
float QuatAngle(const glm::quat& q) { return 2.0f * std::acos(std::clamp(std::abs(q.w), 0.0f, 1.0f)); }

// How far `child` is turned from its bind pose relative to `parent`, split into the part about
// the line parent -> child (twist) and the rest (swing). Radians.
void SwingTwist(const Skeleton& sk, const std::vector<Xform>& g, int parent, int child, float& swing, float& twist) {
    swing = twist = 0.0f;
    if (parent < 0 || child < 0) return;
    glm::quat rel     = glm::conjugate(g[parent].rot) * g[child].rot;
    glm::quat relBind = glm::conjugate(sk[parent].bindGlobal.rot) * sk[child].bindGlobal.rot;
    glm::quat d       = glm::normalize(glm::conjugate(relBind) * rel);
    glm::vec3 line    = sk[child].bindGlobal.pos - sk[parent].bindGlobal.pos;
    if (glm::length(line) < 1e-5f) {
        swing = QuatAngle(d);
        return;
    }
    glm::vec3 axis = glm::conjugate(sk[child].bindGlobal.rot) * glm::normalize(line);
    glm::quat tw   = TwistAbout(d, axis);
    twist          = QuatAngle(tw);
    swing          = QuatAngle(glm::normalize(d * glm::conjugate(tw)));
}

std::string ShortName(const std::string& bone) {
    size_t colon = bone.find_last_of(":|");
    return colon == std::string::npos ? bone : bone.substr(colon + 1);
}

std::vector<int> MajorBones(const Skeleton& sk) {
    const auto&      m = sk.Map();
    std::vector<int> bones{m.hips};
    for (int b : m.spineChain) bones.push_back(b);
    for (int b : m.neckChain) bones.push_back(b);
    for (int s = 0; s < 2; ++s) {
        for (int b : {m.thigh[s], m.calf[s], m.upperArm[s], m.lowerArm[s]}) bones.push_back(b);
    }
    return bones;
}

}  // namespace

const char* ToString(FaultKind k) { return kKinds[static_cast<int>(k)].name; }
const char* UnitOf(FaultKind k) { return kKinds[static_cast<int>(k)].unit; }
float       LimitOf(FaultKind k) { return kKinds[static_cast<int>(k)].limit; }

float SegmentDistance(const glm::vec3& p1, const glm::vec3& q1, const glm::vec3& p2, const glm::vec3& q2, glm::vec3* c1, glm::vec3* c2) {
    glm::vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
    float     a = glm::dot(d1, d1), e = glm::dot(d2, d2), f = glm::dot(d2, r);
    float     s = 0.0f, t = 0.0f;
    if (a <= 1e-9f && e <= 1e-9f) {
        s = t = 0.0f;
    } else if (a <= 1e-9f) {
        t = std::clamp(f / e, 0.0f, 1.0f);
    } else {
        float c = glm::dot(d1, r);
        if (e <= 1e-9f) {
            s = std::clamp(-c / a, 0.0f, 1.0f);
        } else {
            float b = glm::dot(d1, d2), den = a * e - b * b;
            s = den > 1e-9f ? std::clamp((b * f - c * e) / den, 0.0f, 1.0f) : 0.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = std::clamp(-c / a, 0.0f, 1.0f);
            } else if (t > 1.0f) {
                t = 1.0f;
                s = std::clamp((b - c) / a, 0.0f, 1.0f);
            }
        }
    }
    glm::vec3 a1 = p1 + d1 * s, a2 = p2 + d2 * t;
    if (c1) *c1 = a1;
    if (c2) *c2 = a2;
    return glm::distance(a1, a2);
}

// ------------------------------------------------------------------------------------------
void BodyModel::Build(const Skeleton& sk) {
    capsules.clear();
    pairs.clear();
    const auto& m = sk.Map();
    const float k = sk.Height() / 1.8f;
    auto add = [&](const char* name, int a, int b, float radius, const glm::vec3& offA = glm::vec3(0.0f), const glm::vec3& offB = glm::vec3(0.0f)) {
        if (a < 0 || b < 0) return -1;
        capsules.push_back({name, a, b, offA, offB, radius * k});
        return static_cast<int>(capsules.size()) - 1;
    };
    auto local = [&](int bone, const glm::vec3& charOffset) { return glm::conjugate(sk[bone].bindGlobal.rot) * charOffset; };

    head     = add("head", m.head, m.head, 0.09f, local(m.head, {0.0f, 0.04f * k, 0.0f}), local(m.head, {0.0f, 0.14f * k, 0.0f}));
    trunk[0] = add("belly", m.hips, m.chest, 0.10f);
    trunk[1] = add("chest", m.chest, m.neck >= 0 ? m.neck : m.head, 0.10f);
    static const char* names[2][6] = {{"upper_arm_l", "forearm_l", "hand_l", "thigh_l", "shin_l", "foot_l"},
                                      {"upper_arm_r", "forearm_r", "hand_r", "thigh_r", "shin_r", "foot_r"}};
    for (int s = 0; s < 2; ++s) {
        upperArm[s] = add(names[s][0], m.upperArm[s], m.lowerArm[s], 0.045f);
        foreArm[s]  = add(names[s][1], m.lowerArm[s], m.hand[s], 0.04f);
        if (m.hand[s] >= 0) {
            glm::vec3 reach = SafeNormalize(sk[m.hand[s]].bindGlobal.pos - sk[m.lowerArm[s]].bindGlobal.pos, kX) * (0.09f * k);
            int       mid   = m.finger[s][2][0];
            if (mid >= 0) reach = sk[mid].bindGlobal.pos - sk[m.hand[s]].bindGlobal.pos;
            hand[s] = add(names[s][2], m.hand[s], m.hand[s], 0.035f, glm::vec3(0.0f), local(m.hand[s], reach));
        }
        thigh[s] = add(names[s][3], m.thigh[s], m.calf[s], 0.07f);
        shin[s]  = add(names[s][4], m.calf[s], m.foot[s], 0.05f);
        if (m.toe[s] >= 0) foot[s] = add(names[s][5], m.foot[s], m.toe[s], 0.04f);
        else if (m.foot[s] >= 0) foot[s] = add(names[s][5], m.foot[s], m.foot[s], 0.04f, glm::vec3(0.0f), local(m.foot[s], {0.0f, -0.06f * k, 0.12f * k}));
    }
    auto pair = [&](int a, int b) {
        if (a >= 0 && b >= 0) pairs.push_back({a, b, 0.0f});
    };
    for (int s = 0; s < 2; ++s) {
        int o = 1 - s;
        for (int limb : {foreArm[s], hand[s]}) {
            for (int other : {trunk[0], trunk[1], head, thigh[0], thigh[1], shin[0], shin[1]}) pair(limb, other);
        }
        pair(hand[s], foreArm[o]);
        pair(shin[s], thigh[o]);
        pair(foot[s], shin[o]);
    }
    pair(foreArm[0], foreArm[1]);
    pair(thigh[0], thigh[1]);
    pair(shin[0], shin[1]);
    pair(foot[0], foot[1]);

    // The bind pose is the first rest pose.
    std::vector<Xform> bind(static_cast<size_t>(sk.Count()));
    for (int i = 0; i < sk.Count(); ++i) bind[static_cast<size_t>(i)] = sk[i].bindGlobal;
    Calibrate(sk, bind);
}

void BodyModel::Ends(int capsule, const std::vector<Xform>& g, glm::vec3& p0, glm::vec3& p1) const {
    const BodyCapsule& c = capsules[static_cast<size_t>(capsule)];
    p0                   = g[static_cast<size_t>(c.a)].Apply(c.offA);
    p1                   = g[static_cast<size_t>(c.b)].Apply(c.offB);
}

float BodyModel::PairDepth(int pair, const std::vector<Xform>& g, glm::vec3* at) const {
    const BodyPair& p = pairs[static_cast<size_t>(pair)];
    glm::vec3       a0, a1, b0, b1, ca, cb;
    Ends(p.a, g, a0, a1);
    Ends(p.b, g, b0, b1);
    float d = SegmentDistance(a0, a1, b0, b1, &ca, &cb);
    if (at) *at = (ca + cb) * 0.5f;
    return capsules[static_cast<size_t>(p.a)].radius + capsules[static_cast<size_t>(p.b)].radius - d;
}

void BodyModel::Calibrate(const Skeleton&, const std::vector<Xform>& globals) {
    for (size_t i = 0; i < pairs.size(); ++i) pairs[i].allowance = std::max(pairs[i].allowance, PairDepth(static_cast<int>(i), globals));
}

std::string BodyModel::SubjectName(const Skeleton& sk, FaultKind kind, int subject) const {
    if (kind == FaultKind::SelfHit) {
        if (subject < 0 || subject >= static_cast<int>(pairs.size())) return "?";
        return capsules[static_cast<size_t>(pairs[static_cast<size_t>(subject)].a)].name + " x " + capsules[static_cast<size_t>(pairs[static_cast<size_t>(subject)].b)].name;
    }
    if (subject < 0 || subject >= sk.Count()) return "";
    return ShortName(sk[subject].name);
}

// ------------------------------------------------------------------------------------------
void CheckPose(const Skeleton& sk, const BodyModel& body, const std::vector<Xform>& g, std::vector<PoseFault>& out) {
    const auto& m = sk.Map();
    auto emit = [&](FaultKind kind, int subject, float value, const glm::vec3& at) {
        if (value > LimitOf(kind)) out.push_back({kind, subject, value, at});
    };
    for (int s = 0; s < 2; ++s) {
        // Knee: the shin folds back about the thigh's sideways axis, never forwards or sideways.
        if (m.thigh[s] >= 0 && m.calf[s] >= 0 && m.foot[s] >= 0) {
            glm::vec3 t = g[m.calf[s]].pos - g[m.thigh[s]].pos, sh = g[m.foot[s]].pos - g[m.calf[s]].pos;
            float     flex = Degrees(AngleBetween(t, sh));
            glm::vec3 n    = glm::cross(SafeNormalize(t, -kUp), SafeNormalize(sh, -kUp));
            if (flex > 10.0f && glm::length(n) > 1e-4f) {
                glm::vec3 hinge = (g[m.thigh[s]].rot * glm::conjugate(sk[m.thigh[s]].bindGlobal.rot)) * kX;
                float     along = glm::dot(glm::normalize(n), hinge);
                if (along < -0.2f) emit(FaultKind::KneeBack, m.calf[s], flex, g[m.calf[s]].pos);
                else if (flex > 25.0f) emit(FaultKind::KneeSide, m.calf[s], Degrees(std::acos(std::clamp(along, -1.0f, 1.0f))), g[m.calf[s]].pos);
            }
        }
        // Elbow.
        if (m.upperArm[s] >= 0 && m.lowerArm[s] >= 0 && m.hand[s] >= 0) {
            glm::vec3 u = g[m.lowerArm[s]].pos - g[m.upperArm[s]].pos, f = g[m.hand[s]].pos - g[m.lowerArm[s]].pos;
            float     flex = Degrees(AngleBetween(u, f));
            emit(FaultKind::ElbowFold, m.lowerArm[s], flex, g[m.lowerArm[s]].pos);
            // In the bind pose the forearm folds forwards: the fold's axis is the upper arm's
            // down (left) or up (right). The upper arm can roll a long way, so only a fold
            // clearly on the wrong side counts.
            glm::vec3 ub = sk[m.lowerArm[s]].bindGlobal.pos - sk[m.upperArm[s]].bindGlobal.pos;
            glm::vec3 nb = glm::cross(SafeNormalize(ub, kX), kFwd);
            glm::vec3 n  = glm::cross(SafeNormalize(u, kX), SafeNormalize(f, kX));
            if (flex > 25.0f && glm::length(n) > 1e-4f && glm::length(nb) > 1e-4f) {
                glm::vec3 hinge = (g[m.upperArm[s]].rot * glm::conjugate(sk[m.upperArm[s]].bindGlobal.rot)) * glm::normalize(nb);
                if (glm::dot(glm::normalize(n), hinge) < -0.6f) emit(FaultKind::ElbowBack, m.lowerArm[s], flex, g[m.lowerArm[s]].pos);
            }
            float swing, twist;
            SwingTwist(sk, g, m.lowerArm[s], m.hand[s], swing, twist);
            emit(FaultKind::WristBend, m.hand[s], Degrees(swing), g[m.hand[s]].pos);
            emit(FaultKind::WristTwist, m.hand[s], Degrees(twist), g[m.hand[s]].pos);
        }
        if (m.calf[s] >= 0 && m.foot[s] >= 0) {
            float swing, twist;
            SwingTwist(sk, g, m.calf[s], m.foot[s], swing, twist);
            emit(FaultKind::AnkleBend, m.foot[s], Degrees(std::max(swing, twist)), g[m.foot[s]].pos);
        }
    }
    float swing, twist;
    SwingTwist(sk, g, m.hips, m.chest, swing, twist);
    emit(FaultKind::SpineBend, m.chest, Degrees(swing), g[m.chest].pos);
    emit(FaultKind::SpineTwist, m.chest, Degrees(twist), g[m.chest].pos);
    SwingTwist(sk, g, m.chest, m.head, swing, twist);
    emit(FaultKind::NeckBend, m.head, Degrees(swing), g[m.head].pos);
    emit(FaultKind::NeckTwist, m.head, Degrees(twist), g[m.head].pos);

    for (size_t i = 0; i < body.pairs.size(); ++i) {
        glm::vec3 at;
        float     depth = body.PairDepth(static_cast<int>(i), g, &at) - std::max(body.pairs[i].allowance, 0.0f);
        emit(FaultKind::SelfHit, static_cast<int>(i), depth, at);
    }
}

glm::vec3 CentreOfMass(const Skeleton& sk, const std::vector<Xform>& g) {
    const auto& m = sk.Map();
    glm::vec3   sum(0.0f);
    float       total = 0.0f;
    auto add = [&](int a, int b, float w) {
        if (a < 0 || b < 0) return;
        sum += (g[a].pos + g[b].pos) * (0.5f * w);
        total += w;
    };
    add(m.head, m.head, 0.08f);
    add(m.hips, m.chest, 0.50f);
    for (int s = 0; s < 2; ++s) {
        add(m.upperArm[s], m.lowerArm[s], 0.028f);
        add(m.lowerArm[s], m.hand[s], 0.022f);
        add(m.thigh[s], m.calf[s], 0.10f);
        add(m.calf[s], m.foot[s], 0.045f);
        add(m.foot[s], m.toe[s] >= 0 ? m.toe[s] : m.foot[s], 0.015f);
    }
    return total > 0.0f ? sum / total : glm::vec3(0.0f);
}

// ------------------------------------------------------------------------------------------
std::string AsciiPose(const Skeleton& sk, const std::vector<Xform>& g, const std::vector<AsciiMark>& marks, float groundY) {
    constexpr int   kRows = 25, kCols = 38, kGap = 4;
    constexpr float kCellY = 0.085f, kCellX = 0.0425f;
    const auto&     m = sk.Map();
    const float     top = groundY + kCellY * (kRows - 2);
    std::vector<std::string> rows(kRows, std::string(kCols * 2 + kGap, ' '));
    const glm::vec3 mid = g[m.hips].pos;
    // view 0: side (z to the right); view 1: front, seen from ahead (the character's left to the right)
    auto put = [&](int view, const glm::vec3& p, char ch, bool over) {
        float h   = view == 0 ? p.z - mid.z : p.x - mid.x;
        int   col = static_cast<int>(std::lround(h / kCellX)) + kCols / 2;
        int   row = static_cast<int>(std::lround((top - p.y) / kCellY));
        if (col < 0 || col >= kCols || row < 0 || row >= kRows) return;
        char& c = rows[static_cast<size_t>(row)][static_cast<size_t>(col + view * (kCols + kGap))];
        if (over || c == ' ' || c == '=') c = ch;
    };
    auto line = [&](const glm::vec3& a, const glm::vec3& b, char ch) {
        int n = std::max(2, static_cast<int>(glm::distance(a, b) / 0.02f));
        for (int v = 0; v < 2; ++v) {
            for (int i = 0; i <= n; ++i) put(v, glm::mix(a, b, static_cast<float>(i) / n), ch, false);
        }
    };
    for (int v = 0; v < 2; ++v) {
        for (int c = 0; c < kCols; ++c) put(v, {mid.x + (v ? (c - kCols / 2) * kCellX : 0.0f), groundY - 0.02f, mid.z + (v ? 0.0f : (c - kCols / 2) * kCellX)}, '=', false);
    }
    auto bone = [&](int a, int b, char ch) {
        if (a >= 0 && b >= 0) line(g[a].pos, g[b].pos, ch);
    };
    // Limbs first, trunk after: where they overlap on paper the limb stays visible.
    for (int s = 0; s < 2; ++s) {
        char arm = s == kLeft ? 'l' : 'r', leg = s == kLeft ? 'L' : 'R';
        bone(m.upperArm[s], m.lowerArm[s], arm);
        bone(m.lowerArm[s], m.hand[s], arm);
        bone(m.thigh[s], m.calf[s], leg);
        bone(m.calf[s], m.foot[s], leg);
        if (m.toe[s] >= 0) bone(m.foot[s], m.toe[s], leg);
        if (m.hand[s] >= 0) {
            for (int v = 0; v < 2; ++v) put(v, g[m.hand[s]].pos, s == kLeft ? '(' : ')', true);
        }
    }
    bone(m.hips, m.chest, '#');
    bone(m.chest, m.head, '#');
    for (int s = 0; s < 2; ++s) bone(m.chest, m.upperArm[s], '-');
    bone(m.thigh[0], m.thigh[1], '-');
    {
        glm::vec3 crown = g[m.head].pos + (g[m.head].rot * glm::conjugate(sk[m.head].bindGlobal.rot)) * glm::vec3(0.0f, 0.10f, 0.0f);
        for (int v = 0; v < 2; ++v) put(v, crown, 'O', true);
    }
    for (const auto& mk : marks) {
        for (int v = 0; v < 2; ++v) put(v, mk.pos, mk.symbol, true);
    }
    std::string out = "   side (front ->)                           front (character's left ->)\n";
    for (int r = 0; r < kRows; ++r) {
        size_t end = rows[static_cast<size_t>(r)].find_last_not_of(' ');
        if (end == std::string::npos) continue;  // empty rows cost tokens and say nothing
        char label[16];
        std::snprintf(label, sizeof(label), "%4.1f ", top - r * kCellY - groundY);
        out += label + rows[static_cast<size_t>(r)].substr(0, end + 1) + "\n";
    }
    return out;
}

// ------------------------------------------------------------------------------------------
ClipAudit AuditClip(const Skeleton& sk, const BodyModel& body, const Clip& clip) {
    ClipAudit a;
    if (!clip.Valid()) return a;
    const auto&            m     = sk.Map();
    const std::vector<int> major = MajorBones(sk);
    const float            dt    = 1.0f / clip.sampleRate;
    const int              n     = clip.frames;
    Pose                   pose, first, last, prev;
    std::vector<Xform>     g, gPrev;
    std::vector<glm::vec3> w(static_cast<size_t>(sk.Count()), glm::vec3(0.0f));
    std::vector<float>     steps, moved(major.size(), 0.0f);
    std::vector<PoseFault> faults;
    int                    selfFrames = 0, jointFrames = 0;
    float                  low = 1e9f;
    for (int i = 0; i < n; ++i) {
        float t = std::min(static_cast<float>(i) * dt, clip.duration - 1e-4f);
        clip.Sample(t, pose, sk);
        ComputeGlobals(sk, pose, g);
        if (i == 0) first = pose;
        last = pose;
        if (i > 0) {
            float step = 0.0f;
            for (size_t b = 0; b < major.size(); ++b) {
                int   bone = major[b];
                float ang  = QuatAngle(glm::conjugate(prev.local[static_cast<size_t>(bone)].rot) * pose.local[static_cast<size_t>(bone)].rot);
                step       = std::max(step, ang);
                moved[b]   = std::max(moved[b], QuatAngle(glm::conjugate(first.local[static_cast<size_t>(bone)].rot) * pose.local[static_cast<size_t>(bone)].rot));
                glm::vec3 wNow = QuatToScaledAxis(g[static_cast<size_t>(bone)].rot * glm::conjugate(gPrev[static_cast<size_t>(bone)].rot)) / dt;
                if (i > 1) {
                    float acc = glm::length(wNow - w[static_cast<size_t>(bone)]) / dt;
                    if (acc > a.popMax) {
                        a.popMax  = acc;
                        a.popTime = t;
                        a.popBone = ShortName(sk[bone].name);
                    }
                }
                w[static_cast<size_t>(bone)] = wNow;
            }
            steps.push_back(step);
        }
        faults.clear();
        CheckPose(sk, body, g, faults);
        bool self = false, joint = false;
        for (const auto& f : faults) {
            if (f.kind == FaultKind::SelfHit) {
                self = true;
                if (f.value > a.selfMax) {
                    a.selfMax  = f.value;
                    a.selfPair = body.SubjectName(sk, f.kind, f.subject);
                }
            } else {
                joint                                  = true;
                a.jointMax[static_cast<int>(f.kind)] = std::max(a.jointMax[static_cast<int>(f.kind)], f.value);
                float ratio                            = f.value / LimitOf(f.kind);
                if (ratio > a.jointWorstRatio) {
                    a.jointWorstRatio = ratio;
                    a.jointWorst      = f.kind;
                    a.jointTime       = t;
                    a.jointBone       = body.SubjectName(sk, f.kind, f.subject);
                }
            }
        }
        selfFrames += self;
        jointFrames += joint;
        for (int s = 0; s < 2; ++s) {
            if (m.foot[s] < 0) continue;
            low = std::min(low, g[m.foot[s]].pos.y - sk.AnkleHeight(static_cast<Side>(s)));
            if (m.toe[s] >= 0) low = std::min(low, g[m.toe[s]].pos.y - sk[m.toe[s]].bindGlobal.pos.y);
        }
        prev  = pose;
        gPrev = g;
    }
    a.sinkMax    = std::max(0.0f, -low);
    a.selfShare  = static_cast<float>(selfFrames) / n;
    a.jointShare = static_cast<float>(jointFrames) / n;
    int still = 0;
    for (float mv : moved) still += mv < Radians(0.05f);
    a.still = major.empty() ? 0.0f : static_cast<float>(still) / major.size();
    if (clip.loop && !steps.empty()) {
        float seam = 0.0f;
        for (int bone : major) seam = std::max(seam, QuatAngle(glm::conjugate(last.local[static_cast<size_t>(bone)].rot) * first.local[static_cast<size_t>(bone)].rot));
        std::vector<float> sorted = steps;
        std::sort(sorted.begin(), sorted.end());
        a.seamDeg   = Degrees(seam);
        a.seamRatio = seam / std::max(sorted[sorted.size() / 2], Radians(0.02f));
    }
    return a;
}

}  // namespace loco
