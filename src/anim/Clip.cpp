#include "anim/Clip.h"

namespace loco {

namespace {
Xform ToXform(const RootSample& s) { return {s.pos, YawQuat(s.yaw)}; }
}  // namespace

void Clip::FrameAt(float time, int& f0, int& f1, float& t) const {
    if (frames <= 1 || duration <= 0.0f) {
        f0 = f1 = 0;
        t       = 0.0f;
        return;
    }
    if (loop) {
        time = std::fmod(time, duration);
        if (time < 0.0f) time += duration;
    } else {
        time = std::clamp(time, 0.0f, duration);
    }
    float f = time / duration * static_cast<float>(frames - 1);
    f0      = std::min(static_cast<int>(f), frames - 1);
    f1      = std::min(f0 + 1, frames - 1);
    t       = f - static_cast<float>(f0);
}

void Clip::Sample(float time, Pose& out, const Skeleton& sk) const {
    out.Resize(boneCount);
    int   f0, f1;
    float t;
    FrameAt(time, f0, f1, t);
    const glm::quat* r0 = &rot[static_cast<size_t>(f0) * boneCount];
    const glm::quat* r1 = &rot[static_cast<size_t>(f1) * boneCount];
    for (int b = 0; b < boneCount; ++b) {
        out.local[b].rot = NLerp(r0[b], r1[b], t);
        out.local[b].pos = sk[b].bindLocal.pos;
    }
    const size_t np = posBones.size();
    for (size_t k = 0; k < np; ++k) {
        out.local[posBones[k]].pos = glm::mix(pos[static_cast<size_t>(f0) * np + k], pos[static_cast<size_t>(f1) * np + k], t);
    }
}

RootSample Clip::RootAt(float time) const {
    if (motion.empty()) return {};
    int   f0, f1;
    float t;
    FrameAt(time, f0, f1, t);
    RootSample s;
    s.pos = glm::mix(motion[f0].pos, motion[f1].pos, t);
    s.yaw = motion[f0].yaw + AngleDiff(motion[f1].yaw, motion[f0].yaw) * t;
    return s;
}

Xform Clip::RootDelta(float t0, float t1) const {
    if (motion.empty() || duration <= 0.0f) return {};
    auto at = [&](float time) {
        if (!loop) return ToXform(RootAt(time));
        float cycles = std::floor(time / duration);
        Xform x      = ToXform(RootAt(time - cycles * duration));
        Xform cycle  = ToXform(motion.back());
        int   n      = static_cast<int>(cycles);
        // Compose whole cycles (n is small in practice: playback advances a frame at a time).
        Xform acc;
        for (int i = 0; i < std::abs(n); ++i) acc = acc * (n > 0 ? cycle : cycle.Inverse());
        return acc * x;
    };
    return at(t0).Inverse() * at(t1);
}

bool Clip::SocketAt(float time, glm::quat& out) const {
    if (static_cast<int>(socket.size()) < frames || frames < 1) return false;
    int   f0, f1;
    float t;
    FrameAt(time, f0, f1, t);
    out = NLerp(socket[static_cast<size_t>(f0)], socket[static_cast<size_t>(f1)], t);
    return true;
}

bool Clip::ContactAt(Side s, float time) const {
    if (contact[s].empty()) return false;
    int   f0, f1;
    float t;
    FrameAt(time, f0, f1, t);
    return contact[s][t < 0.5f ? f0 : f1] != 0;
}

}  // namespace loco
