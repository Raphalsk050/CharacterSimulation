#include "anim/ClipImporter.h"

#include "anim/IK.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <mutex>
#include <unordered_map>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include "engine/core/LoadProfile.h"

namespace loco {

namespace {

glm::mat4 ToGlm(const aiMatrix4x4& m) {
    return glm::mat4(m.a1, m.b1, m.c1, m.d1, m.a2, m.b2, m.c2, m.d2, m.a3, m.b3, m.c3, m.d3, m.a4, m.b4, m.c4, m.d4);
}

std::string CleanName(std::string name) {
    size_t pos = name.find("_$AssimpFbx$_");
    if (pos != std::string::npos) name = name.substr(0, pos);
    return name;
}

glm::vec3 SampleVec(const aiVectorKey* keys, unsigned count, double t, const glm::vec3& fallback) {
    if (count == 0) return fallback;
    if (count == 1 || t <= keys[0].mTime) return {keys[0].mValue.x, keys[0].mValue.y, keys[0].mValue.z};
    if (t >= keys[count - 1].mTime) return {keys[count - 1].mValue.x, keys[count - 1].mValue.y, keys[count - 1].mValue.z};
    unsigned lo = 0, hi = count - 1;
    while (hi - lo > 1) {
        unsigned mid = (lo + hi) / 2;
        (keys[mid].mTime <= t ? lo : hi) = mid;
    }
    double    span = keys[hi].mTime - keys[lo].mTime;
    float     k    = span > 1e-9 ? static_cast<float>((t - keys[lo].mTime) / span) : 0.0f;
    glm::vec3 a(keys[lo].mValue.x, keys[lo].mValue.y, keys[lo].mValue.z), b(keys[hi].mValue.x, keys[hi].mValue.y, keys[hi].mValue.z);
    return glm::mix(a, b, k);
}

glm::quat SampleQuat(const aiQuatKey* keys, unsigned count, double t, const glm::quat& fallback) {
    auto q = [](const aiQuatKey& k) { return glm::quat(k.mValue.w, k.mValue.x, k.mValue.y, k.mValue.z); };
    if (count == 0) return fallback;
    if (count == 1 || t <= keys[0].mTime) return glm::normalize(q(keys[0]));
    if (t >= keys[count - 1].mTime) return glm::normalize(q(keys[count - 1]));
    unsigned lo = 0, hi = count - 1;
    while (hi - lo > 1) {
        unsigned mid = (lo + hi) / 2;
        (keys[mid].mTime <= t ? lo : hi) = mid;
    }
    double span = keys[hi].mTime - keys[lo].mTime;
    float  k    = span > 1e-9 ? static_cast<float>((t - keys[lo].mTime) / span) : 0.0f;
    return NLerp(glm::normalize(q(keys[lo])), glm::normalize(q(keys[hi])), k);
}

// Gaussian low-pass with odd reflection at the ends, so trends are kept and endpoints stay put.
template <typename T>
std::vector<T> Smooth(const std::vector<T>& in, float sigmaFrames) {
    const int n = static_cast<int>(in.size());
    if (n < 3 || sigmaFrames < 0.5f) return in;
    const int      radius = static_cast<int>(std::ceil(sigmaFrames * 3.0f));
    std::vector<T> out(in.size());
    auto           at = [&](int i) -> T {
        if (i < 0) return in[0] * 2.0f - in[std::min(-i, n - 1)];
        if (i >= n) return in[n - 1] * 2.0f - in[std::max(2 * (n - 1) - i, 0)];
        return in[i];
    };
    for (int i = 0; i < n; ++i) {
        T     acc  = in[i] * 0.0f;
        float wsum = 0.0f;
        for (int k = -radius; k <= radius; ++k) {
            float w = std::exp(-0.5f * (k * k) / (sigmaFrames * sigmaFrames));
            acc     = acc + at(i + k) * w;
            wsum += w;
        }
        out[i] = acc * (1.0f / wsum);
    }
    return out;
}

Xform RootXform(const RootSample& s) { return {s.pos, YawQuat(s.yaw)}; }

void PoseAtFrame(const Clip& c, const Skeleton& sk, int f, Pose& out) {
    out.Resize(c.boneCount);
    for (int b = 0; b < c.boneCount; ++b) {
        out.local[b].rot = c.rot[static_cast<size_t>(f) * c.boneCount + b];
        out.local[b].pos = sk[b].bindLocal.pos;
    }
    const size_t np = c.posBones.size();
    for (size_t k = 0; k < np; ++k) out.local[c.posBones[k]].pos = c.pos[static_cast<size_t>(f) * np + k];
}

// Removes contact runs and gaps shorter than `minLen` frames.
void CleanRuns(std::vector<uint8_t>& v, int minLen) {
    const int n = static_cast<int>(v.size());
    for (int pass = 0; pass < 2; ++pass) {
        uint8_t target = pass == 0 ? 0 : 1;  // first fill short gaps, then drop short contacts
        int     i      = 0;
        while (i < n) {
            if (v[i] != target) {
                ++i;
                continue;
            }
            int j = i;
            while (j < n && v[j] == target) ++j;
            if (j - i < minLen && i > 0 && j < n) {
                for (int k = i; k < j; ++k) v[k] = static_cast<uint8_t>(1 - target);
            }
            i = j;
        }
    }
}

}  // namespace

bool AppendClip(Clip& c, const Clip& next, const Skeleton& sk, const ClipImportSettings& settings, float obstacle) {
    if (!c.Valid() || !next.Valid() || c.boneCount != next.boneCount || c.posBones != next.posBones || std::abs(c.sampleRate - next.sampleRate) > 1e-3f) return false;
    const size_t nb = static_cast<size_t>(c.boneCount), np = c.posBones.size();
    const int    hips = sk.Map().hips;
    // The hips at the seam, on each clip's ground: c's last frame, next's first.
    Pose               pose;
    std::vector<Xform> g;
    auto               hipsAt = [&](const Clip& k, int f) {
        PoseAtFrame(k, sk, f, pose);
        ComputeGlobals(sk, pose, g);
        return RootXform(k.motion[static_cast<size_t>(f)]) * g[static_cast<size_t>(hips)];
    };
    auto        yawOf = [&](const glm::quat& q) { return YawOf(Flatten((q * glm::conjugate(sk[hips].bindGlobal.rot)) * kFwd)); };
    const Xform end   = hipsAt(c, c.frames - 1);
    const Xform start = hipsAt(next, 0);
    // Turned so the hips face on as they did, unless the parts keep the facing they were saved
    // with (rootYaw off): the pack's climbs end with the hips 24 deg round, and its second part,
    // made to face straight ahead, turned with them walked off at 24 deg to the wall. There the
    // hips' difference fades out over the seam like any other bone's.
    const float turn  = settings.rootYaw ? AngleDiff(yawOf(end.rot), yawOf(start.rot)) : 0.0f;
    const Xform place{Flatten(end.pos - YawQuat(turn) * start.pos), YawQuat(turn)};
    // The seam: a second part made to follow climbs of other heights starts a little off where
    // this one ends (the pack's run exit: the hips 2 cm, a foot 23 cm). What is off, each bone's
    // turn and the body's place, fades out over a fifth of a second of the second part.
    // (Made on a ledge of another height, it is raised or lowered as a whole: its higher foot onto
    // the higher foot of this one's last frame, the top both stand on.)
    std::vector<glm::quat> rot = next.rot;
    std::vector<glm::vec3> pos = next.pos;
    {
        const auto& map  = sk.Map();
        auto        topFoot = [&](const Clip& k, int f) {
            PoseAtFrame(k, sk, f, pose);
            ComputeGlobals(sk, pose, g);
            return std::max(g[static_cast<size_t>(map.foot[0])].pos.y, g[static_cast<size_t>(map.foot[1])].pos.y);
        };
        // (Both carried by the hips, in their parent's frame: a root bone that rises is read by
        // the climbs as the capsule rising, CharacterTraverse.)
        int carrier = -1;
        for (size_t k = 0; k < np && carrier < 0; ++k)
            if (c.posBones[k] == hips) carrier = static_cast<int>(k);
        for (size_t k = 0; k < np && carrier < 0; ++k)
            if (c.posBones[k] == sk.Root()) carrier = static_cast<int>(k);
        const int parent  = carrier >= 0 ? sk[c.posBones[static_cast<size_t>(carrier)]].parent : -1;
        auto      toLocal = [&](int f, const glm::vec3& d) {
            if (parent < 0) return d;
            PoseAtFrame(next, sk, f, pose);
            ComputeGlobals(sk, pose, g);
            return glm::conjugate(g[static_cast<size_t>(parent)].rot) * d;
        };
        // Better, for a climb whose top is known: next stood on it by the highest foot standing
        // still in its first quarter second. The pack's exit starts with one heel 8 cm up as it
        // settles, and the higher foot put it 12 cm under the top. (Stood on the floor instead
        // where c ends with the hips back down: a vault come down the far side.)
        float raise = carrier >= 0 ? topFoot(c, c.frames - 1) - topFoot(next, 0) : 0.0f;
        if (carrier >= 0 && obstacle > 0.0f) {
            const int window = std::max(2, static_cast<int>(0.25f * next.sampleRate));
            const int hold   = std::max(2, static_cast<int>(0.08f * next.sampleRate));
            std::vector<std::array<glm::vec3, 2>> feet(static_cast<size_t>(std::min(next.frames, window + hold + 1)));
            for (int f = 0; f < static_cast<int>(feet.size()); ++f) {
                PoseAtFrame(next, sk, f, pose);
                ComputeGlobals(sk, pose, g);
                for (int s = 0; s < 2; ++s) feet[static_cast<size_t>(f)][static_cast<size_t>(s)] = RootXform(next.motion[static_cast<size_t>(f)]).Apply(g[static_cast<size_t>(map.foot[s])].pos);
            }
            float best = -1e9f;
            int   side = -1;
            for (int f = 0; f + hold < static_cast<int>(feet.size()) && f < window; ++f) {
                for (int s = 0; s < 2; ++s) {
                    bool still = true;
                    for (int k = f; k < f + hold && still; ++k) still = glm::distance(feet[static_cast<size_t>(k)][static_cast<size_t>(s)], feet[static_cast<size_t>(k + 1)][static_cast<size_t>(s)]) * next.sampleRate < 0.4f;
                    if (still && feet[static_cast<size_t>(f)][static_cast<size_t>(s)].y > best) best = feet[static_cast<size_t>(f)][static_cast<size_t>(s)].y, side = s;
                }
            }
            const float level = end.pos.y - obstacle > 0.3f ? obstacle : 0.0f;
            if (side >= 0) {
                raise = level + sk.AnkleHeight(static_cast<Side>(side)) - best;
            } else {
                // Running on: no foot is still that long. The lowest sole of its first half
                // second is on the ground (the higher foot, in the air, put it 10 cm under).
                float lowest = 1e9f;
                for (int f = 0; f < std::min(next.frames, static_cast<int>(0.5f * next.sampleRate)); ++f) {
                    PoseAtFrame(next, sk, f, pose);
                    ComputeGlobals(sk, pose, g);
                    for (int s = 0; s < 2; ++s) lowest = std::min(lowest, g[static_cast<size_t>(map.foot[s])].pos.y - sk.AnkleHeight(static_cast<Side>(s)));
                }
                raise = level - lowest;
            }
        }
        for (int f = 0; f < next.frames && std::abs(raise) > 1e-4f; ++f) pos[static_cast<size_t>(f) * np + static_cast<size_t>(carrier)] += toLocal(f, glm::vec3(0.0f, raise, 0.0f));
        Pose last, first;
        PoseAtFrame(c, sk, c.frames - 1, last);
        PoseAtFrame(next, sk, 0, first);
        const glm::vec3 off  = end.pos - (place.Apply(start.pos) + glm::vec3(0.0f, raise, 0.0f));
        const int       fade = std::max(1, static_cast<int>(0.2f * next.sampleRate));
        for (int f = 0; f < std::min(fade, next.frames); ++f) {
            const float  k  = 1.0f - SmoothStep01(static_cast<float>(f) / static_cast<float>(fade));
            const size_t fr = static_cast<size_t>(f);
            for (size_t b = 0; b < nb; ++b) {
                const glm::quat d = glm::normalize(last.local[b].rot * glm::conjugate(first.local[b].rot));
                rot[fr * nb + b]  = glm::normalize(glm::slerp(kQuatIdentity, d, k) * rot[fr * nb + b]);
            }
            if (carrier >= 0) {
                const Xform m = place * RootXform(next.motion[fr]);
                pos[fr * np + static_cast<size_t>(carrier)] += k * toLocal(f, glm::conjugate(m.rot) * off);
            }
        }
    }
    // Next's first frame takes the place of c's last (the same instant).
    const size_t keep = static_cast<size_t>(c.frames - 1);
    c.rot.resize(keep * nb);
    c.rot.insert(c.rot.end(), rot.begin(), rot.end());
    c.pos.resize(keep * np);
    c.pos.insert(c.pos.end(), pos.begin(), pos.end());
    if (!c.socket.empty() && !next.socket.empty()) {
        c.socket.resize(keep);
        c.socket.insert(c.socket.end(), next.socket.begin(), next.socket.end());
    } else {
        c.socket.clear();
    }
    c.motion.resize(keep);
    for (const RootSample& r : next.motion) c.motion.push_back(RootSample{Flatten(place.Apply(r.pos)), turn + r.yaw});
    c.frames   = static_cast<int>(keep) + next.frames;
    c.duration = static_cast<float>(c.frames - 1) / c.sampleRate;
    c.loop     = false;
    AnalyzeClip(c, sk, settings);
    return true;
}

void AnalyzeClip(Clip& c, const Skeleton& sk, const ClipImportSettings& settings) {
    const int   n   = c.frames;
    const auto& map = sk.Map();
    const float dt  = 1.0f / c.sampleRate;

    std::vector<glm::vec3> local[2], world[2], toeLocal[2], toeWorld[2];
    Pose                   pose;
    std::vector<Xform>     g;
    for (int s = 0; s < 2; ++s) {
        local[s].resize(n);
        world[s].resize(n);
        toeLocal[s].resize(n);
        toeWorld[s].resize(n);
        c.footHeight[s].assign(n, 0.0f);
        c.contact[s].assign(n, 0);
        c.stance[s].assign(n, 0);
    }
    for (int f = 0; f < n; ++f) {
        PoseAtFrame(c, sk, f, pose);
        ComputeGlobals(sk, pose, g);
        Xform m = RootXform(c.motion[f]);
        for (int s = 0; s < 2; ++s) {
            local[s][f] = g[map.foot[s]].pos;
            world[s][f] = m.Apply(local[s][f]);
            toeLocal[s][f] = map.toe[s] >= 0 ? g[map.toe[s]].pos : local[s][f];
            toeWorld[s][f] = m.Apply(toeLocal[s][f]);
            float h     = local[s][f].y - sk.AnkleHeight(static_cast<Side>(s));
            if (map.toe[s] >= 0) h = std::min(h, g[map.toe[s]].pos.y - sk[map.toe[s]].bindGlobal.pos.y);
            c.footHeight[s][f] = h;
        }
    }
    // In a looping clip the last frame is the first one again: the neighbours of the ends are on
    // the other side (for `world` positions, one whole cycle of travel away).
    const glm::vec3 lap = c.loop && n > 2 ? RootXform(c.motion.back()).pos - RootXform(c.motion.front()).pos : glm::vec3(0.0f);
    auto deriv = [&](const std::vector<glm::vec3>& p, int f, bool travels = false) {
        if (settings.positionSpace && c.loop && n > 3 && (f == 0 || f == n - 1)) {
            glm::vec3 shift = travels ? lap : glm::vec3(0.0f);
            return ((p[1] + shift) - p[n - 2]) / (2.0f * dt);
        }
        int a = std::max(f - 1, 0), b = std::min(f + 1, n - 1);
        return (p[b] - p[a]) / (static_cast<float>(b - a) * dt);
    };

    glm::vec3 disp      = c.motion.back().pos;
    float     moveSpeed = c.duration > 0.0f ? glm::length(disp) / c.duration : 0.0f;
    c.turnRate          = c.duration > 0.0f ? c.motion.back().yaw / c.duration : 0.0f;
    c.inPlace           = c.loop && moveSpeed < 0.15f;

    glm::vec3 estimate(0.0f);
    if (c.inPlace) {
        // The body does not travel, so the planted foot slides backwards under it: its mean
        // velocity (negated) is the speed the clip was authored for.
        // While a foot is planted it moves exactly opposite to the body. Frames where the low
        // foot is still decelerating or already lifting move slower, so take the upper part of
        // the speed distribution along the mean direction instead of the plain average.
        std::vector<glm::vec3> samples;
        glm::vec3              acc(0.0f);
        for (int f = 0; f < n; ++f) {
            int s = c.footHeight[kLeft][f] <= c.footHeight[kRight][f] ? kLeft : kRight;
            if (c.footHeight[s][f] > 0.04f) continue;
            samples.push_back(-Flatten(deriv(local[s], f)));
            acc += samples.back();
        }
        if (!samples.empty() && glm::length(acc) > 1e-4f) {
            glm::vec3          dir = glm::normalize(acc);
            std::vector<float> along;
            for (const auto& v : samples) along.push_back(glm::dot(v, dir));
            std::sort(along.begin(), along.end());
            float speed = along[static_cast<size_t>(0.75f * (along.size() - 1))];
            estimate    = dir * std::max(speed, 0.0f);
        }
        if (glm::length(estimate) < 0.25f) estimate = glm::vec3(0.0f);
        if (settings.speedHint > 0.0f) estimate = SafeNormalize(estimate, kFwd) * settings.speedHint;
        c.velocity = estimate;
    } else {
        c.velocity = c.duration > 0.0f ? disp / c.duration : glm::vec3(0.0f);
    }
    c.speed = glm::length(c.velocity);

    float slideSum = 0.0f;
    int   slideN   = 0;
    for (int s = 0; s < 2; ++s) {
        // Captured feet rarely sit exactly on y = 0 (and a forefoot strike keeps the heel up):
        // "low" is measured from the lowest point this foot reaches in the clip.
        float floorH = *std::min_element(c.footHeight[s].begin(), c.footHeight[s].end());
        floorH       = std::clamp(floorH, -0.10f, 0.14f);
        c.footFloor[s] = floorH;
        std::vector<float> spd(n);
        for (int f = 0; f < n; ++f) {
            glm::vec3 v  = c.inPlace ? deriv(local[s], f) + estimate : deriv(world[s], f, true);
            glm::vec3 vt = c.inPlace ? deriv(toeLocal[s], f) + estimate : deriv(toeWorld[s], f, true);
            spd[f]       = glm::length(Flatten(v));
            bool low     = c.footHeight[s][f] - floorH < 0.06f;
            bool slow    = spd[f] < std::max(0.30f, 0.22f * c.speed);
            c.contact[s][f] = (low && slow) ? 1 : 0;
            // A foot on the ground rolls from heel to toe: late in the stance the ankle is already
            // travelling while the ball of the foot still holds. Whichever of the two is stiller
            // says whether the foot carries weight (a swinging foot moves at twice the body's speed).
            float still     = std::min(spd[f], glm::length(Flatten(vt)));
            c.stance[s][f]  = (low && still < std::max(0.5f, 0.45f * c.speed)) ? 1 : 0;
        }
        CleanRuns(c.contact[s], 4);
        CleanRuns(c.stance[s], 4);
        if (!settings.positionSpace) c.stance[s] = c.contact[s];
        for (int f = 0; f < n; ++f) {
            if (c.contact[s][f]) {
                slideSum += spd[f];
                ++slideN;
            }
        }
    }
    c.maxFootSlide = slideN > 0 ? slideSum / static_cast<float>(slideN) : 0.0f;

    // Gait phase from the feet swinging past each other along the travel direction. Phase 0 is
    // the instant the left foot is furthest ahead (about where it strikes the ground), which is
    // the common reference that keeps different gaits in step when they are blended.
    c.strideTime  = 0.0f;
    c.phaseOffset = 0.0f;
    if (c.loop && c.speed > 0.3f && n > 8) {
        glm::vec3          dir = glm::normalize(c.velocity);
        std::vector<float> d(n);
        float              mean = 0.0f;
        for (int f = 0; f < n; ++f) {
            d[f] = glm::dot(local[kLeft][f] - local[kRight][f], dir);
            mean += d[f];
        }
        mean /= static_cast<float>(n);
        int cycles = 0, best = 0;
        for (int f = 0; f < n - 1; ++f) {
            float a0 = d[f] - mean, a1 = d[f + 1] - mean;
            if (a0 <= 0.0f && a1 > 0.0f) ++cycles;
            if (d[f] > d[best]) best = f;
        }
        if (cycles > 0) {
            c.strideTime = c.duration / static_cast<float>(cycles);
            // With several cycles in the clip, the first maximum is the reference.
            if (cycles > 1) {
                int span = (n - 1) / cycles;
                best     = 0;
                for (int f = 0; f < span; ++f) {
                    if (d[f] > d[best]) best = f;
                }
            }
            c.phaseOffset = static_cast<float>(best) / static_cast<float>(n - 1);
        }
    }
}

// ------------------------------------------------------------------------------------------
// AnimFile
// ------------------------------------------------------------------------------------------
struct AnimFile::Impl {
    Assimp::Importer                               importer;
    const aiScene*                                 scene = nullptr;
    uintmax_t                                      size  = 0;  // the file when it was read
    std::filesystem::file_time_type                time{};
    std::unordered_map<std::string, const aiNode*> nodes;  // by normalized bone name

    void Index(const aiNode* node) {
        nodes.emplace(NormalizeBoneName(CleanName(node->mName.C_Str())), node);
        for (unsigned i = 0; i < node->mNumChildren; ++i) Index(node->mChildren[i]);
    }
    const aiNode* Find(const std::string& name) const {
        auto it = nodes.find(NormalizeBoneName(name));
        return it == nodes.end() ? nullptr : it->second;
    }
};

namespace {
std::mutex                                                 g_cacheMutex;
std::unordered_map<std::string, std::shared_ptr<AnimFile>> g_cache;

glm::mat4 ChannelMatrix(const aiNodeAnim* ch, const aiNode* node, double t) {
    aiVector3D   s, p;
    aiQuaternion r;
    node->mTransformation.Decompose(s, r, p);
    glm::vec3 pos = SampleVec(ch->mPositionKeys, ch->mNumPositionKeys, t, {p.x, p.y, p.z});
    glm::vec3 scl = SampleVec(ch->mScalingKeys, ch->mNumScalingKeys, t, {s.x, s.y, s.z});
    glm::quat rot = SampleQuat(ch->mRotationKeys, ch->mNumRotationKeys, t, glm::quat(r.w, r.x, r.y, r.z));
    return glm::translate(glm::mat4(1.0f), pos) * glm::toMat4(rot) * glm::scale(glm::mat4(1.0f), scl);
}
}  // namespace

void AnimFile::ClearCache() {
    std::lock_guard<std::mutex> lock(g_cacheMutex);
    g_cache.clear();
}

std::shared_ptr<AnimFile> AnimFile::Open(const std::string& path, std::string* error) {
    std::string key = std::filesystem::path(path).lexically_normal().generic_string();
    // A file saved again since it was read is read again (the set reloaded while the game runs):
    // else its old clips were imported, and kept in the disk cache as the new file's.
    std::error_code                       ec;
    const std::filesystem::directory_entry entry(path, ec);
    const uintmax_t                       size = ec ? 0 : entry.file_size(ec);
    const std::filesystem::file_time_type time = ec ? std::filesystem::file_time_type{} : entry.last_write_time(ec);
    {
        std::lock_guard<std::mutex> lock(g_cacheMutex);
        auto                        it = g_cache.find(key);
        if (it != g_cache.end() && it->second->impl_->size == size && it->second->impl_->time == time) return it->second;
    }
    auto file   = std::shared_ptr<AnimFile>(new AnimFile());
    file->impl_ = std::make_shared<Impl>();
    file->path_ = path;
    Impl& im    = *file->impl_;
    im.size     = size;
    im.time     = time;
    im.importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_PRESERVE_PIVOTS, false);
    {
        SE_LOAD_SCOPE("anim: files parsed (assimp)");
        im.scene = im.importer.ReadFile(path, 0);
    }
    if (!im.scene || !im.scene->mRootNode) {
        if (error) *error = im.importer.GetErrorString();
        return nullptr;
    }
    im.Index(im.scene->mRootNode);
    for (unsigned i = 0; i < im.scene->mNumAnimations; ++i) {
        const aiAnimation* a   = im.scene->mAnimations[i];
        double             tps = a->mTicksPerSecond > 1.0 ? a->mTicksPerSecond : 30.0;
        file->takes_.push_back({a->mName.C_Str(), static_cast<float>(a->mDuration / tps), static_cast<int>(a->mNumChannels)});
    }
    std::lock_guard<std::mutex> lock(g_cacheMutex);
    g_cache[key] = file;
    return file;
}

bool AnimFile::NodeRelative(const std::string& name, const std::string& base, float seconds, Xform& out) const {
    const aiNode* node = impl_->Find(name);
    const aiNode* root = impl_->Find(base);
    if (!node || !root) return false;
    const aiAnimation* take = nullptr;
    for (unsigned i = 0; i < impl_->scene->mNumAnimations; ++i) {
        const aiAnimation* a = impl_->scene->mAnimations[i];
        if (!take || a->mDuration > take->mDuration) take = a;
    }
    const double ticks  = take ? seconds * (take->mTicksPerSecond > 1.0 ? take->mTicksPerSecond : 30.0) : 0.0;
    auto         global = [&](const aiNode* from) {
        glm::mat4 m(1.0f);
        for (const aiNode* n = from; n; n = n->mParent) {
            const aiNodeAnim* chan = nullptr;
            for (unsigned i = 0; take && i < take->mNumChannels && !chan; ++i)
                if (take->mChannels[i]->mNodeName == n->mName) chan = take->mChannels[i];
            m = (chan ? ChannelMatrix(chan, n, ticks) : ToGlm(n->mTransformation)) * m;
        }
        return m;
    };
    const glm::mat4 rel = glm::inverse(global(root)) * global(node);
    out.pos             = glm::vec3(rel[3]);
    out.rot             = glm::normalize(glm::quat_cast(glm::mat3(glm::normalize(glm::vec3(rel[0])), glm::normalize(glm::vec3(rel[1])), glm::normalize(glm::vec3(rel[2])))));
    return true;
}

bool AnimFile::NodeGlobalBind(const std::string& name, glm::mat4& out) const {
    const aiNode* node = impl_->Find(name);
    if (!node) return false;
    glm::mat4 m(1.0f);
    for (const aiNode* n = node; n; n = n->mParent) m = ToGlm(n->mTransformation) * m;
    out = m;
    return true;
}

namespace {

// ------------------------------------------------------------------------------------------
// Cross-rig retargeting (e.g. a Mixamo clip onto a UE-style skeleton).
//
// Works on global rotations: for every mapped joint, the rotation the source bone has made
// away from its own bind pose is replayed on the target bone. Limb bones get an extra
// alignment so that an A-pose rig and a T-pose rig still end up pointing the same way.
// ------------------------------------------------------------------------------------------
struct SrcNode {
    const aiNode*     node;
    const aiNodeAnim* chan = nullptr;
    int               parent = -1;
    glm::mat4         bindLocal{1.0f}, bindGlobal{1.0f}, global{1.0f};
};

void CollectNodes(const aiNode* node, int parent, std::vector<SrcNode>& out) {
    int index = static_cast<int>(out.size());
    out.push_back({node, nullptr, parent, ToGlm(node->mTransformation)});
    for (unsigned i = 0; i < node->mNumChildren; ++i) CollectNodes(node->mChildren[i], index, out);
}

glm::quat RotOf(const glm::mat4& m) {
    glm::mat3 r(glm::normalize(glm::vec3(m[0])), glm::normalize(glm::vec3(m[1])), glm::normalize(glm::vec3(m[2])));
    return glm::normalize(glm::quat_cast(r));
}

const aiNode* FindNodeNormalized(const aiNode* node, const std::string& normalized) {
    if (NormalizeBoneName(CleanName(node->mName.C_Str())) == normalized) return node;
    for (unsigned i = 0; i < node->mNumChildren; ++i) {
        if (const aiNode* hit = FindNodeNormalized(node->mChildren[i], normalized)) return hit;
    }
    return nullptr;
}

bool RetargetFill(const aiScene* scene, const aiScene* rigScene, const aiAnimation* anim, const Skeleton& sk, double t0, double t1, Clip& c,
                  ClipImportReport& rep, const ClipImportSettings& settings) {
    std::vector<SrcNode> src;
    CollectNodes(scene->mRootNode, -1, src);
    const int                ns = static_cast<int>(src.size());
    std::vector<std::string> names(ns);
    std::vector<int>         parents(ns);
    std::unordered_map<std::string, const aiNodeAnim*> byName;
    for (unsigned i = 0; i < anim->mNumChannels; ++i) byName.emplace(NormalizeBoneName(CleanName(anim->mChannels[i]->mNodeName.C_Str())), anim->mChannels[i]);
    for (int i = 0; i < ns; ++i) {
        names[i]   = CleanName(src[i].node->mName.C_Str());
        parents[i] = src[i].parent;
        auto it    = byName.find(NormalizeBoneName(names[i]));
        if (it != byName.end()) src[i].chan = it->second;
        // The bind pose can come from another file of the same rig (animation-only files do
        // not always store a clean T-pose in their node transforms).
        if (rigScene) {
            if (const aiNode* ref = FindNodeNormalized(rigScene->mRootNode, NormalizeBoneName(names[i]))) src[i].bindLocal = ToGlm(ref->mTransformation);
        }
        src[i].bindGlobal = src[i].parent < 0 ? src[i].bindLocal : src[src[i].parent].bindGlobal * src[i].bindLocal;
    }
    HumanoidMap sm;
    if (!FindHumanoid(names, parents, sm)) {
        rep.error = "animation matches neither the skeleton's bone names nor a known humanoid rig";
        return false;
    }
    const HumanoidMap& tm = sk.Map();

    // --- Reference pose built from the anatomy ------------------------------------------------
    // Raw motion capture has no bind pose to compare with ours: its skeleton rests in whatever
    // pose the solver left it (often every bone along one axis), and the actor never stands in a
    // T-pose inside the take. So the reference is built: one frame is "un-posed" joint by joint,
    // every bone turned back by the rotation that the positions of its joints say separates it
    // from our bind pose. What is left is the source skeleton standing exactly as ours does.
    if (settings.autoReference) {
        struct Reference {
            std::vector<glm::mat4> bind;
            float                  time = 0.0f, score = 0.0f;
        };
        // (Clips are imported on many threads at once, AnimSet::ImportAll: those of one file on one.)
        static std::mutex                                        builtLock;
        static std::unordered_map<const aiAnimation*, Reference> built;  // once per take
        const Reference*                                         made = nullptr;
        {
            std::lock_guard<std::mutex> hold(builtLock);
            auto                        it = built.find(anim);
            if (it != built.end()) made = &it->second;  // (an element stays where it is as others are added)
        }
        if (!made) {
            auto evalAt = [&](double t) {
                for (int i = 0; i < ns; ++i) {
                    glm::mat4 local = src[i].chan ? ChannelMatrix(src[i].chan, src[i].node, t) : src[i].bindLocal;
                    src[i].global   = src[i].parent < 0 ? local : src[src[i].parent].global * local;
                }
            };
            auto P   = [&](int i) { return glm::vec3(src[i].global[3]); };
            auto G   = [&](int i) { return RotOf(src[i].global); };
            auto T   = [&](int b2) { return sk[b2].bindGlobal.pos; };
            auto ang = [](const glm::vec3& a2, const glm::vec3& b2) {
                float la = glm::length(a2), lb = glm::length(b2);
                return (la < 1e-6f || lb < 1e-6f) ? 0.0f : Degrees(std::acos(std::clamp(glm::dot(a2, b2) / (la * lb), -1.0f, 1.0f)));
            };
            // 1. One pass over the take: the least bent frame (kindest to what positions cannot
            //    tell, a limb's twist), how the head usually sits on the chest and the hands on the
            //    forearms, and how high the ankles are when the feet are flat on the ground.
            const glm::vec3    kY(0.0f, 1.0f, 0.0f);
            const double       tps  = anim->mTicksPerSecond > 1.0 ? anim->mTicksPerSecond : 30.0;
            const double       step = tps / 10.0;
            double             bestT = 0.0;
            float              best  = 1e9f;
            glm::quat          handSum[2] = {glm::quat(0.0f, 0.0f, 0.0f, 0.0f), glm::quat(0.0f, 0.0f, 0.0f, 0.0f)}, handFirst[2] = {kQuatIdentity, kQuatIdentity};
            std::vector<float> ankles;
            bool               firstSample = true;
            auto accumulate = [](glm::quat& sum, glm::quat& first, const glm::quat& q, bool isFirst) {
                if (isFirst) first = q;
                sum = sum + (glm::dot(first, q) < 0.0f ? -q : q);
            };
            for (double t = 0.0; t + step <= anim->mDuration; t += step) {
                evalAt(t);
                glm::vec3 hipsNow = P(sm.hips);
                float     torso   = std::max(glm::distance(P(sm.head), hipsNow), 1e-4f);
                const int top     = sm.neck >= 0 ? sm.neck : sm.head;
                // The trunk decides: upright from hips to neck and from neck to head, shoulders
                // square over the hips. (Arms and legs may be anywhere: their joints are the same
                // landmarks on every rig, so they are read off positions. The joints along a spine
                // are not, each rig puts them where it likes, so the trunk has to be seen standing.)
                float score = ang(P(top) - hipsNow, kY) * 4.0f + ang(P(sm.head) - P(top), kY) +
                              ang(Flatten(P(sm.upperArm[kRight]) - P(sm.upperArm[kLeft])), Flatten(P(sm.thigh[kRight]) - P(sm.thigh[kLeft]))) * 2.0f;
                for (int side = 0; side < 2; ++side) {
                    score += 0.3f * ang(P(sm.foot[side]) - P(sm.thigh[side]), -kY);
                    score += 0.3f * ang(P(sm.calf[side]) - P(sm.thigh[side]), P(sm.foot[side]) - P(sm.calf[side]));
                    score += 0.1f * ang(P(sm.hand[side]) - P(sm.upperArm[side]), -kY);
                    accumulate(handSum[side], handFirst[side], glm::conjugate(G(sm.lowerArm[side])) * G(sm.hand[side]), firstSample);
                }
                firstSample = false;
                ankles.push_back(std::min(P(sm.foot[kLeft]).y, P(sm.foot[kRight]).y));
                score += glm::distance(P(sm.foot[kLeft]), P(sm.foot[kRight])) / torso * 20.0f;
                evalAt(t + step);
                score += glm::distance(P(sm.hips), hipsNow) / torso * 400.0f;
                if (score < best) {
                    best  = score;
                    bestT = t;
                }
            }
            std::sort(ankles.begin(), ankles.end());
            const float     ankleStand = ankles.empty() ? 0.0f : ankles[ankles.size() / 20];
            const glm::quat handRel[2] = {glm::normalize(handSum[0]), glm::normalize(handSum[1])};

            // 2. That frame, bone by bone: the rotation from our bind pose to it, read off positions.
            evalAt(bestT);
            std::vector<glm::quat> R(static_cast<size_t>(ns), kQuatIdentity);
            std::vector<char>      has(static_cast<size_t>(ns), 0);
            auto frameRightUp = [](const glm::vec3& right, const glm::vec3& up) {
                glm::vec3 u = glm::normalize(up), r = glm::normalize(right - u * glm::dot(right, u)), left = -r;
                return glm::normalize(glm::quat_cast(glm::mat3(left, u, glm::cross(left, u))));
            };
            auto frameForwardUp = [](const glm::vec3& fwd2, const glm::vec3& up) {
                glm::vec3 f = glm::normalize(fwd2), u = glm::normalize(up - f * glm::dot(up, f));
                return glm::normalize(glm::quat_cast(glm::mat3(glm::cross(u, f), u, f)));
            };
            auto set = [&](int i, const glm::quat& q) {
                if (i < 0) return;
                R[static_cast<size_t>(i)]   = glm::normalize(q);
                has[static_cast<size_t>(i)] = 1;
            };
            // A bone rides on the one it hangs from and is then turned, by the shortest way, to
            // point where its joints say it points.
            auto ride = [&](int bone, int child, int tb, int tc, const glm::quat& parent) {
                if (bone < 0 || child < 0 || tb < 0 || tc < 0) return parent;
                glm::vec3 dT = parent * (T(tc) - T(tb)), dS = P(child) - P(bone);
                glm::quat q  = (glm::length(dT) > 1e-5f && glm::length(dS) > 1e-5f) ? glm::normalize(FromTo(dT, dS) * parent) : parent;
                set(bone, q);
                return q;
            };
            const glm::vec3 hipS = glm::normalize(P(sm.thigh[kRight]) - P(sm.thigh[kLeft])), hipT = glm::normalize(T(tm.thigh[kRight]) - T(tm.thigh[kLeft]));
            const glm::vec3 shS = glm::normalize(P(sm.upperArm[kRight]) - P(sm.upperArm[kLeft])), shT = glm::normalize(T(tm.upperArm[kRight]) - T(tm.upperArm[kLeft]));
            // The trunk (pelvis, spine, neck, head, collar bones) is taken as it stands in that
            // frame: its inner shape there is this skeleton's neutral, whatever its joints' layout.
            const auto& ss      = sm.spineChain;
            const int   topS    = sm.neck >= 0 ? sm.neck : sm.head, topT = tm.neck >= 0 ? tm.neck : tm.head;
            glm::quat   hipsR   = frameRightUp(hipS, P(topS) - P(sm.hips)) * glm::conjugate(frameRightUp(hipT, T(topT) - T(tm.hips)));
            glm::quat   chestR  = frameRightUp(shS, P(topS) - P(sm.hips)) * glm::conjugate(frameRightUp(shT, T(topT) - T(tm.hips)));
            set(sm.hips, hipsR);
            for (size_t j = 0; j < ss.size(); ++j) set(ss[j], NLerp(hipsR, chestR, ss.size() > 1 ? static_cast<float>(j + 1) / static_cast<float>(ss.size()) : 1.0f));
            set(sm.neck, chestR);
            set(sm.head, chestR);
            for (int idx : sm.neckChain) set(idx, chestR);
            for (int side = 0; side < 2; ++side) set(sm.clavicle[side], chestR);
            for (int side = 0; side < 2; ++side) {
                glm::quat u2 = ride(sm.upperArm[side], sm.lowerArm[side], tm.upperArm[side], tm.lowerArm[side], chestR);
                ride(sm.lowerArm[side], sm.hand[side], tm.lowerArm[side], tm.hand[side], u2);
                glm::quat th = ride(sm.thigh[side], sm.calf[side], tm.thigh[side], tm.calf[side], hipsR);
                glm::quat ca = ride(sm.calf[side], sm.foot[side], tm.calf[side], tm.foot[side], th);
                if (sm.toe[side] >= 0 && tm.toe[side] >= 0) {
                    set(sm.foot[side], frameForwardUp(P(sm.toe[side]) - P(sm.foot[side]), P(sm.calf[side]) - P(sm.foot[side])) *
                                           glm::conjugate(frameForwardUp(T(tm.toe[side]) - T(tm.foot[side]), T(tm.calf[side]) - T(tm.foot[side]))));
                } else {
                    set(sm.foot[side], ca);
                }
            }
            // 3. Turn every bone back: what its rotation would be with the body standing like ours.
            std::vector<glm::quat> V(static_cast<size_t>(ns));
            std::vector<glm::vec3> Vp(static_cast<size_t>(ns));
            for (int i = 0; i < ns; ++i) {  // parents come before children
                const size_t k  = static_cast<size_t>(i);
                const int    pa = src[i].parent;
                if (has[k]) V[k] = glm::normalize(glm::conjugate(R[k]) * G(i));
                else if (i == sm.hand[kLeft]) V[k] = glm::normalize(V[static_cast<size_t>(sm.lowerArm[kLeft])] * handRel[kLeft]);
                else if (i == sm.hand[kRight]) V[k] = glm::normalize(V[static_cast<size_t>(sm.lowerArm[kRight])] * handRel[kRight]);
                else if (pa >= 0) V[k] = glm::normalize(V[static_cast<size_t>(pa)] * (glm::conjugate(G(pa)) * G(i)));
                else V[k] = G(i);
                Vp[k] = pa < 0 ? P(i) : Vp[static_cast<size_t>(pa)] + V[static_cast<size_t>(pa)] * (glm::conjugate(G(pa)) * (P(i) - P(pa)));
            }
            // Standing on the ground: the ankles at the height they have when the feet are flat.
            float lift = ankleStand - 0.5f * (Vp[static_cast<size_t>(sm.foot[kLeft])].y + Vp[static_cast<size_t>(sm.foot[kRight])].y);
            Reference ref;
            ref.time  = static_cast<float>(bestT / tps);
            ref.score = best;
            ref.bind.resize(static_cast<size_t>(ns));
            for (int i = 0; i < ns; ++i) {
                const size_t k = static_cast<size_t>(i);
                ref.bind[k]    = glm::translate(glm::mat4(1.0f), Vp[k] + glm::vec3(0.0f, lift, 0.0f)) * glm::toMat4(V[k]);
            }
            std::lock_guard<std::mutex> hold(builtLock);
            made = &built.emplace(anim, std::move(ref)).first->second;
        }
        rep.referenceTime  = made->time;
        rep.referenceScore = made->score;
        for (int i = 0; i < ns; ++i) src[i].bindGlobal = made->bind[static_cast<size_t>(i)];
    }

    auto      sp    = [&](int i) { return glm::vec3(src[i].bindGlobal[3]); };
    glm::vec3 feet  = (sp(sm.foot[kLeft]) + sp(sm.foot[kRight])) * 0.5f;
    // The source's own axes. A rig file stands on one of the scene's axes, but its head is not
    // exactly above its ankles (people stand with the head a few centimetres forward): measured
    // from the joints alone, "up" would lean by a degree or two, and every clip would climb a
    // slope. So each axis snaps to the scene axis it is close to.
    auto snap = [&](const glm::vec3& v) {
        glm::vec3 n = glm::normalize(v), best(0.0f);
        int       k = std::abs(n.x) > std::abs(n.y) ? (std::abs(n.x) > std::abs(n.z) ? 0 : 2) : (std::abs(n.y) > std::abs(n.z) ? 1 : 2);
        best[k]     = n[k] > 0.0f ? 1.0f : -1.0f;
        return (settings.positionSpace && glm::dot(best, n) > 0.966f) ? best : n;  // within 15 degrees of an axis
    };
    glm::vec3 up    = snap(sp(sm.head) - feet);
    glm::vec3 right = (sp(sm.upperArm[kRight]) - sp(sm.upperArm[kLeft])) + (sp(sm.thigh[kRight]) - sp(sm.thigh[kLeft]));
    right           = snap(right - up * glm::dot(right, up));
    glm::vec3 fwd   = glm::cross(up, right);
    glm::mat3 rmat  = glm::mat3(kRightDir, kUp, kFwd) * glm::transpose(glm::mat3(right, up, fwd));
    glm::quat Rm    = glm::normalize(glm::quat_cast(rmat));
    float     srcHipToFeet = glm::dot(sp(sm.hips) - feet, up);
    float     tgtHipToFeet = sk.HipHeight() - sk.AnkleHeight(kLeft);
    float     posScale     = srcHipToFeet > 1e-5f ? tgtHipToFeet / srcHipToFeet : 1.0f;

    struct Pair {
        int       tgt, src;
        glm::quat fix;  // alignment * target bind global rotation
        glm::quat srcBindInv;
    };
    std::vector<Pair> pairs;
    // `align` turns our bind pose into the source's for this bone: a bone with a child is turned
    // until it points the way the source's does. A bone at the end of a chain (hand, toe, last
    // phalanx) has no direction of its own to compare, so it takes the turn of the bone it hangs
    // from: a hand rides on its forearm when an A-pose arm is raised to a T-pose, and leaving it
    // behind would bend every wrist by the difference between the two bind poses.
    auto add = [&](int tgt, int srcIdx, int tgtChild, int srcChild, const glm::quat* inherit = nullptr) {
        glm::quat align = inherit ? *inherit : kQuatIdentity;
        if (tgt < 0 || srcIdx < 0) return align;
        if (tgtChild >= 0 && srcChild >= 0) {
            glm::vec3 sd = rmat * (sp(srcChild) - sp(srcIdx));
            glm::vec3 td = sk[tgtChild].bindGlobal.pos - sk[tgt].bindGlobal.pos;
            if (glm::length(sd) > 1e-5f && glm::length(td) > 1e-5f) align = FromTo(td, sd);
        }
        glm::quat srcBind = glm::normalize(Rm * RotOf(src[srcIdx].bindGlobal));
        pairs.push_back({tgt, srcIdx, glm::normalize(align * sk[tgt].bindGlobal.rot), glm::conjugate(srcBind)});
        return align;
    };
    add(tm.hips, sm.hips, -1, -1);
    // Spine and neck are NOT compared by direction, unlike the limbs. Hip, knee, ankle, shoulder,
    // elbow and wrist are the same landmarks on every rig; the joints along a spine are wherever
    // each rig's author put them along a curve, so "hips to chest" on one rig and on another are
    // different lines even in the same posture. Each bone replays how far the source's has moved
    // from its own standing pose, which is what a posture is.
    auto chain = [&](const std::vector<int>& t, const std::vector<int>& s) {
        for (size_t i = 0; i < t.size(); ++i) {
            if (s.empty()) break;
            size_t j = t.size() > 1 ? static_cast<size_t>(std::lround(static_cast<float>(i) * (s.size() - 1) / (t.size() - 1))) : s.size() - 1;
            add(t[i], s[j], -1, -1);
        }
    };
    chain(tm.spineChain, sm.spineChain);
    chain(tm.neckChain, sm.neckChain);
    for (int s = 0; s < 2; ++s) {
        add(tm.clavicle[s], sm.clavicle[s], tm.upperArm[s], sm.upperArm[s]);
        add(tm.upperArm[s], sm.upperArm[s], tm.lowerArm[s], sm.lowerArm[s]);
        glm::quat forearm = add(tm.lowerArm[s], sm.lowerArm[s], tm.hand[s], sm.hand[s]);
        // The hand is turned until its own anatomy matches: wrist to the middle knuckle, and the
        // line across the knuckles from the little finger to the index. Riding on the forearm
        // alone leaves whatever twist separates the two rigs' bind hands (some 20 degrees between
        // an Unreal A-pose and a glTF T-pose).
        glm::quat  hand = forearm;
        const int* tf = &tm.finger[s][0][0];
        const int* sf = &sm.finger[s][0][0];
        if (tm.hand[s] >= 0 && sm.hand[s] >= 0 && tf[2 * 3] >= 0 && sf[2 * 3] >= 0 && tf[1 * 3] >= 0 && sf[1 * 3] >= 0 && tf[4 * 3] >= 0 &&
            sf[4 * 3] >= 0) {
            auto frame = [](const glm::vec3& along, const glm::vec3& across) {
                glm::vec3 x = glm::normalize(along), z = glm::normalize(glm::cross(x, across)), y = glm::cross(z, x);
                return glm::mat3(x, y, z);
            };
            const glm::vec3 tw = sk[tm.hand[s]].bindGlobal.pos;
            glm::mat3 ft = frame(sk[tf[2 * 3]].bindGlobal.pos - tw, sk[tf[1 * 3]].bindGlobal.pos - sk[tf[4 * 3]].bindGlobal.pos);
            glm::mat3 fs = frame(rmat * (sp(sf[2 * 3]) - sp(sm.hand[s])), rmat * (sp(sf[1 * 3]) - sp(sf[4 * 3])));
            hand         = glm::normalize(glm::quat_cast(fs * glm::transpose(ft)));
            glm::quat srcBind = glm::normalize(Rm * RotOf(src[sm.hand[s]].bindGlobal));
            pairs.push_back({tm.hand[s], sm.hand[s], glm::normalize(hand * sk[tm.hand[s]].bindGlobal.rot), glm::conjugate(srcBind)});
        } else {
            hand = add(tm.hand[s], sm.hand[s], -1, -1, &forearm);
        }
        add(tm.thigh[s], sm.thigh[s], tm.calf[s], sm.calf[s]);
        add(tm.calf[s], sm.calf[s], tm.foot[s], sm.foot[s]);
        glm::quat foot = add(tm.foot[s], sm.foot[s], tm.toe[s], sm.toe[s]);
        add(tm.toe[s], sm.toe[s], -1, -1, &foot);
        for (int f = 0; f < 5; ++f) {
            glm::quat prev = hand;
            for (int k = 0; k < 3; ++k) {
                int tc = k < 2 ? tm.finger[s][f][k + 1] : -1, sc = k < 2 ? sm.finger[s][f][k + 1] : -1;
                prev   = add(tm.finger[s][f][k], sm.finger[s][f][k], tc, sc, &prev);
            }
        }
    }
    rep.matchedBones = static_cast<int>(pairs.size());
    const int nb     = sk.Count();
    std::vector<int> pairOf(nb, -1);
    for (size_t i = 0; i < pairs.size(); ++i) pairOf[pairs[i].tgt] = static_cast<int>(i);

    const int    root = sk.Root(), hips = tm.hips;
    const size_t np   = c.posBones.size();
    std::vector<glm::quat> g(nb);

    // --- Audit: the converted pose against the source pose, joint by joint -----------------
    std::vector<glm::vec3> tp(nb);  // our joint positions (character space)
    auto srcPos = [&](int i) { return rmat * glm::vec3(src[i].global[3]); };
    auto angle  = [](const glm::vec3& a, const glm::vec3& b) {
        float la = glm::length(a), lb = glm::length(b);
        return (la < 1e-6f || lb < 1e-6f) ? 0.0f : Degrees(std::acos(std::clamp(glm::dot(a, b) / (la * lb), -1.0f, 1.0f)));
    };
    auto bindLen = [&](int a, int b) { return glm::distance(sk[a].bindGlobal.pos, sk[b].bindGlobal.pos); };
    auto srcLen  = [&](int a, int b) { return glm::distance(sp(a), sp(b)); };
    float armRatio[2], legRatio[2];
    for (int side = 0; side < 2; ++side) {
        armRatio[side] = (bindLen(tm.upperArm[side], tm.lowerArm[side]) + bindLen(tm.lowerArm[side], tm.hand[side])) /
                         std::max(srcLen(sm.upperArm[side], sm.lowerArm[side]) + srcLen(sm.lowerArm[side], sm.hand[side]), 1e-5f);
        legRatio[side] = (bindLen(tm.thigh[side], tm.calf[side]) + bindLen(tm.calf[side], tm.foot[side])) /
                         std::max(srcLen(sm.thigh[side], sm.calf[side]) + srcLen(sm.calf[side], sm.foot[side]), 1e-5f);
    }
    const float srcUnit = posScale * tgtHipToFeet > 0.0f ? tgtHipToFeet / std::max(srcHipToFeet, 1e-5f) : 1.0f;  // source units -> metres at our size
    double gapSource = 0.0, gapError = 0.0;
    rep.converted    = true;
    // Where the source has each hand, measured from the point between its shoulders and scaled
    // to our stature. Copying directions bone by bone reproduces the pose's angles, but on a
    // body with other shoulder width and arm length the hands end up elsewhere: apart by a
    // different amount (a two-handed grip no longer closes) and further from the body (arms
    // that hang look held out). The hands are therefore put where the source has them.
    std::vector<glm::vec3> handGoal[2];
    handGoal[0].resize(static_cast<size_t>(c.frames));
    handGoal[1].resize(static_cast<size_t>(c.frames));
    // The feet likewise: sideways and fore-aft from the hips, scaled to our stature, and in height
    // exactly as far above standing height as the source foot is. With another thigh-to-shin
    // ratio, copied angles leave a bent stance leg short of the ground (or through it).
    std::vector<glm::vec3> footGoal[2];
    footGoal[0].resize(static_cast<size_t>(c.frames));
    footGoal[1].resize(static_cast<size_t>(c.frames));
    const float srcAnkle[2] = {(rmat * sp(sm.foot[kLeft])).y, (rmat * sp(sm.foot[kRight])).y};
    for (int f = 0; f < c.frames; ++f) {
        double t = t0 + (t1 - t0) * (static_cast<double>(f) / (c.frames - 1));
        for (int i = 0; i < ns; ++i) {
            glm::mat4 local = src[i].chan ? ChannelMatrix(src[i].chan, src[i].node, t) : src[i].bindLocal;
            src[i].global   = src[i].parent < 0 ? local : src[src[i].parent].global * local;
        }
        glm::quat* r = &c.rot[static_cast<size_t>(f) * nb];
        for (int b : sk.Order()) {
            int       p  = sk[b].parent;
            glm::quat pg = p < 0 ? kQuatIdentity : g[p];
            if (pairOf[b] >= 0) {
                const Pair& pr    = pairs[pairOf[b]];
                glm::quat   delta = glm::normalize(Rm * RotOf(src[pr.src].global)) * pr.srcBindInv;
                g[b]              = glm::normalize(delta * pr.fix);
            } else {
                g[b] = glm::normalize(pg * sk[b].bindLocal.rot);
            }
        }
        // The chest where the source has it. Each bone of the spine replays what the source's did,
        // but the two rigs cut a spine into different pieces (three bones there, five here, of
        // other lengths), so the same bends add up to another line from hips to chest: on a back
        // bent double (crouched, knocked back, getting up) the chest came out some twenty degrees
        // from where the source holds it, and the shoulders and the head with it. The bones under
        // the chest are turned, the lower the more, until that line is the source's; the chest
        // itself keeps the way the source's faces, and so do the arms hung on it.
        if (tm.spineChain.size() >= 2 && tm.chest >= 0 && sm.chest >= 0 && tm.spineChain.back() == tm.chest) {
            const glm::vec3 bindT = sk[tm.chest].bindGlobal.pos - sk[hips].bindGlobal.pos, bindS = rmat * (sp(sm.chest) - sp(sm.hips));
            if (glm::length(bindT) > 1e-5f && glm::length(bindS) > 1e-5f) {
                const glm::vec3 want  = FromTo(bindS, bindT) * (rmat * (glm::vec3(src[sm.chest].global[3]) - glm::vec3(src[sm.hips].global[3])));
                const size_t    lower = tm.spineChain.size() - 1;  // the bones under the chest
                for (int pass = 0; pass < 8 && glm::length(want) > 1e-5f; ++pass) {
                    glm::vec3 line(0.0f);
                    for (int b = tm.chest; b != hips && b >= 0; b = sk[b].parent) line += g[sk[b].parent] * sk[b].bindLocal.pos;
                    const float cosine = glm::dot(glm::normalize(line), glm::normalize(want));
                    if (cosine > 0.999999f) break;
                    const glm::quat turn = FromTo(line, want);
                    for (size_t k = 0; k < lower; ++k) {
                        const float w = lower > 1 ? 1.0f - 0.4f * static_cast<float>(k) / static_cast<float>(lower - 1) : 1.0f;
                        g[tm.spineChain[k]] = glm::normalize(glm::slerp(kQuatIdentity, turn, w) * g[tm.spineChain[k]]);
                    }
                }
                // (What hangs off those bones without a bone of the source's to follow goes with them.)
                for (int b : sk.Order()) {
                    if (pairOf[b] < 0 && sk[b].parent >= 0) g[b] = glm::normalize(g[sk[b].parent] * sk[b].bindLocal.rot);
                }
            }
        }
        for (int b : sk.Order()) {
            const int p = sk[b].parent;
            r[b]        = glm::normalize(glm::conjugate(p < 0 ? kQuatIdentity : g[p]) * g[b]);
        }
        // Hips: replay the displacement from the source bind position, scaled to our leg length.
        glm::vec3 disp     = rmat * (glm::vec3(src[sm.hips].global[3]) - sp(sm.hips)) * posScale;
        glm::vec3 hipsChar = sk[hips].bindGlobal.pos + disp;

        // Audit this frame.
        for (int b : sk.Order()) {
            int p2 = sk[b].parent;
            tp[b]  = b == hips ? hipsChar : p2 < 0 ? sk[b].bindGlobal.pos : tp[p2] + g[p2] * sk[b].bindLocal.pos;
        }
        {
            // How each trunk line has moved from where it is when its own rig stands (see above).
            auto moved = [&](int ta, int tb, int sa, int sb) {
                glm::vec3 bindT = sk[tb].bindGlobal.pos - sk[ta].bindGlobal.pos, bindS = rmat * (sp(sb) - sp(sa));
                if (glm::length(bindT) < 1e-5f || glm::length(bindS) < 1e-5f) return 0.0f;
                return angle(tp[tb] - tp[ta], FromTo(bindS, bindT) * (srcPos(sb) - srcPos(sa)));
            };
            rep.torsoDirError = std::max(rep.torsoDirError, moved(tm.hips, tm.chest, sm.hips, sm.chest));
            rep.torsoDirError = std::max(rep.torsoDirError, moved(tm.chest, tm.head, sm.chest, sm.head));
            {
                const float lo = moved(tm.hips, tm.chest, sm.hips, sm.chest), hi = moved(tm.chest, tm.head, sm.chest, sm.head);
                rep.torsoLow[0] = std::min(rep.torsoLow[0], lo), rep.torsoLow[1] = std::max(rep.torsoLow[1], lo);
                rep.torsoHigh[0] = std::min(rep.torsoHigh[0], hi), rep.torsoHigh[1] = std::max(rep.torsoHigh[1], hi);
            }
        }
        rep.hipHeightError = std::max(rep.hipHeightError, std::abs((tp[tm.hips].y - sk.AnkleHeight(kLeft)) - (srcPos(sm.hips).y - 0.5f * (srcAnkle[0] + srcAnkle[1])) * srcUnit));
        for (int side = 0; side < 2; ++side) {
            const int tl[5] = {tm.upperArm[side], tm.lowerArm[side], tm.hand[side], tm.thigh[side], tm.calf[side]};
            const int sl[5] = {sm.upperArm[side], sm.lowerArm[side], sm.hand[side], sm.thigh[side], sm.calf[side]};
            rep.limbDirError = std::max(rep.limbDirError, angle(tp[tl[1]] - tp[tl[0]], srcPos(sl[1]) - srcPos(sl[0])));
            rep.limbDirError = std::max(rep.limbDirError, angle(tp[tl[2]] - tp[tl[1]], srcPos(sl[2]) - srcPos(sl[1])));
            rep.limbDirError = std::max(rep.limbDirError, angle(tp[tl[4]] - tp[tl[3]], srcPos(sl[4]) - srcPos(sl[3])));
            rep.limbDirError = std::max(rep.limbDirError, angle(tp[tm.foot[side]] - tp[tl[4]], srcPos(sm.foot[side]) - srcPos(sl[4])));
            // The hand's orientation, read off the anatomy rather than off the bones' own axes
            // (which every rig lays out differently): where it points (wrist to the middle
            // knuckle) and which way the palm faces (the plane through wrist, index and little
            // finger knuckles).
            {
                const int* tf = &tm.finger[side][0][0];
                const int* sf = &sm.finger[side][0][0];
                int ti = tf[1 * 3], tmid = tf[2 * 3], tpk = tf[4 * 3], si = sf[1 * 3], smid = sf[2 * 3], spk = sf[4 * 3];
                glm::vec3 wt = tp[tm.hand[side]], ws = srcPos(sm.hand[side]);
                if (tmid >= 0 && smid >= 0) rep.handTwistError = std::max(rep.handTwistError, angle(tp[tmid] - wt, srcPos(smid) - ws));
                if (ti >= 0 && tpk >= 0 && si >= 0 && spk >= 0) {
                    rep.handTwistError = std::max(rep.handTwistError, angle(glm::cross(tp[ti] - wt, tp[tpk] - wt), glm::cross(srcPos(si) - ws, srcPos(spk) - ws)));
                }
            }
            if (tm.toe[side] >= 0 && sm.toe[side] >= 0) {
                rep.footTwistError = std::max(rep.footTwistError, angle(tp[tm.toe[side]] - tp[tm.foot[side]], srcPos(sm.toe[side]) - srcPos(sm.foot[side])));
            }
            glm::vec3 handT = tp[tm.hand[side]] - tp[tm.upperArm[side]], handS = (srcPos(sm.hand[side]) - srcPos(sm.upperArm[side])) * srcUnit;
            glm::vec3 footT = tp[tm.foot[side]] - tp[tm.thigh[side]], footS = (srcPos(sm.foot[side]) - srcPos(sm.thigh[side])) * srcUnit;
            rep.handShapeError = std::max(rep.handShapeError, glm::length(handT - handS * (armRatio[side] / std::max(posScale, 1e-5f))));
            rep.footShapeError = std::max(rep.footShapeError, glm::length(footT - footS * (legRatio[side] / std::max(posScale, 1e-5f))));
        }
        {
            glm::vec3 between = 0.5f * (srcPos(sm.upperArm[kLeft]) + srcPos(sm.upperArm[kRight]));
            for (int side = 0; side < 2; ++side) {
                handGoal[side][static_cast<size_t>(f)] = (srcPos(sm.hand[side]) - between) * srcUnit;
                glm::vec3 rel = (srcPos(sm.foot[side]) - srcPos(sm.hips)) * srcUnit;
                rel.y         = (srcPos(sm.foot[side]).y - srcAnkle[side]) * srcUnit;  // above standing height
                footGoal[side][static_cast<size_t>(f)] = rel;
            }
            gapSource += glm::distance(srcPos(sm.hand[kLeft]), srcPos(sm.hand[kRight])) * srcUnit;
        }
        if (hips == root) {
            c.pos[static_cast<size_t>(f) * np] = hipsChar;
        } else {
            // Bones above the hips stay in their bind pose, so their global is the bind global.
            c.pos[static_cast<size_t>(f) * np]     = sk[root].bindLocal.pos;
            Xform parentBind                       = sk[sk[hips].parent].bindGlobal;
            c.pos[static_cast<size_t>(f) * np + 1] = parentBind.Inverse().Apply(hipsChar);
        }
    }
    // --- Hands: second pass, in position space ----------------------------------------------
    {
        Pose               pose;
        std::vector<Xform> gl;
        for (int f = 0; f < c.frames; ++f) {
            PoseAtFrame(c, sk, f, pose);
            ComputeGlobals(sk, pose, gl);
            glm::vec3 between = 0.5f * (gl[tm.upperArm[kLeft]].pos + gl[tm.upperArm[kRight]].pos);
            for (int side = 0; side < 2; ++side) {
                const int upper = tm.upperArm[side], lower = tm.lowerArm[side], hand = tm.hand[side];
                glm::vec3 was[3] = {gl[upper].pos, gl[lower].pos, gl[hand].pos};
                glm::quat rot    = gl[hand].rot;  // the hand keeps the orientation it was given
                glm::vec3 pole   = CurrentPole(gl, upper, lower, hand, -kFwd);
                if (!settings.positionSpace) continue;  // audit only
                SolveTwoBone(sk, pose, gl, upper, lower, hand, between + handGoal[side][static_cast<size_t>(f)], pole, 1.0f, &rot);
                rep.armAdjust = std::max(rep.armAdjust, angle(gl[lower].pos - gl[upper].pos, was[1] - was[0]));
                rep.armAdjust = std::max(rep.armAdjust, angle(gl[hand].pos - gl[lower].pos, was[2] - was[1]));
                for (int b : {upper, lower, hand}) c.rot[static_cast<size_t>(f) * nb + b] = pose.local[b].rot;
            }
            gapError += std::abs(glm::distance(gl[tm.hand[kLeft]].pos, gl[tm.hand[kRight]].pos) - glm::length(handGoal[kLeft][static_cast<size_t>(f)] - handGoal[kRight][static_cast<size_t>(f)]));
            for (int side = 0; side < 2; ++side) {
                const int thigh = tm.thigh[side], calf = tm.calf[side], foot = tm.foot[side];
                glm::vec3 rel  = footGoal[side][static_cast<size_t>(f)];
                glm::vec3 goal(gl[hips].pos.x + rel.x, sk.AnkleHeight(static_cast<Side>(side)) + rel.y, gl[hips].pos.z + rel.z);
                glm::vec3 was[3] = {gl[thigh].pos, gl[calf].pos, gl[foot].pos};
                rep.footHeightFix = std::max(rep.footHeightFix, std::abs(was[2].y - goal.y));
                glm::quat rot  = gl[foot].rot;
                glm::vec3 pole = CurrentPole(gl, thigh, calf, foot, kFwd);
                if (!settings.positionSpace) continue;
                SolveTwoBone(sk, pose, gl, thigh, calf, foot, goal, pole, 1.0f, &rot);
                rep.legAdjust = std::max(rep.legAdjust, angle(gl[calf].pos - gl[thigh].pos, was[1] - was[0]));
                rep.legAdjust = std::max(rep.legAdjust, angle(gl[foot].pos - gl[calf].pos, was[2] - was[1]));
                for (int b : {thigh, calf, foot}) c.rot[static_cast<size_t>(f) * nb + b] = pose.local[b].rot;
            }
        }
    }
    rep.handGapSource = static_cast<float>(gapSource / c.frames);
    rep.handGapError  = static_cast<float>(gapError / c.frames);

    // --- Loop closing ------------------------------------------------------------------------
    if (settings.loop && settings.closeLoop && c.frames > 2) {
        const int    last = c.frames - 1;
        const size_t hk   = hips == root ? 0 : 1;  // where the hips' position lives in c.pos
        // Rotations: turn every frame by a growing share of (first * last^-1).
        for (int b = 0; b < nb; ++b) {
            glm::quat delta = glm::normalize(c.rot[b] * glm::conjugate(c.rot[static_cast<size_t>(last) * nb + b]));
            for (int f = 1; f <= last; ++f) {
                float      w = static_cast<float>(f) / static_cast<float>(last);
                glm::quat& q = c.rot[static_cast<size_t>(f) * nb + b];
                q            = glm::normalize(NLerp(kQuatIdentity, delta, w) * q);
            }
        }
        // Hips: close the height and the sideways drift; the travel along the path stays.
        // (The hips' position is stored in their parent's frame, whose axes need not be the
        // character's: the gap is worked out in character space and turned back.)
        const glm::quat toChar = hips == root ? kQuatIdentity : sk[sk[hips].parent].bindGlobal.rot;
        glm::vec3       first = toChar * c.pos[hk], end = toChar * c.pos[static_cast<size_t>(last) * np + hk];
        glm::vec3       gap   = first - end;
        glm::vec3       along = SafeNormalize(Flatten(end - first), kFwd);
        gap -= along * glm::dot(gap, along);
        gap = glm::conjugate(toChar) * gap;
        for (int f = 1; f <= last; ++f) c.pos[static_cast<size_t>(f) * np + hk] += gap * (static_cast<float>(f) / static_cast<float>(last));
    }
    return true;
}

}  // namespace

std::shared_ptr<Clip> AnimFile::Import(const std::string& take, const Skeleton& sk, const ClipImportSettings& settings,
                                       ClipImportReport* report) const {
    SE_LOAD_SCOPE("anim: takes baked onto the skeleton");
    ClipImportReport  local;
    ClipImportReport& rep = report ? *report : local;
    rep                   = ClipImportReport{};
    const aiScene* scene  = impl_->scene;
    if (scene->mNumAnimations == 0) {
        rep.error = "file has no animation";
        return nullptr;
    }
    const aiAnimation* anim = nullptr;
    for (unsigned i = 0; i < scene->mNumAnimations; ++i) {
        const aiAnimation* a = scene->mAnimations[i];
        if (take.empty() ? (!anim || a->mDuration > anim->mDuration) : take == a->mName.C_Str()) anim = a;
    }
    if (!anim) {
        rep.error = "take '" + take + "' not found";
        return nullptr;
    }
    double tps = anim->mTicksPerSecond > 1.0 ? anim->mTicksPerSecond : 30.0;

    const int                                          nb = sk.Count();
    std::vector<const aiNodeAnim*>                     chan(nb, nullptr);
    std::unordered_map<std::string, const aiNodeAnim*> byName;
    rep.channels = static_cast<int>(anim->mNumChannels);
    for (unsigned i = 0; i < anim->mNumChannels; ++i) {
        std::string clean = CleanName(anim->mChannels[i]->mNodeName.C_Str());
        byName.emplace(NormalizeBoneName(clean), anim->mChannels[i]);
        int b = sk.Find(clean);
        if (b >= 0 && !chan[b]) {
            chan[b] = anim->mChannels[i];
            ++rep.matchedBones;
        }
    }
    // Different rig family: go through the humanoid retargeter instead of copying rotations. The
    // same bone names are not enough: a rig exported by another tool keeps the names but may lay
    // each bone along another axis of its frame (Unreal along X, a glTF from Blender along Y), and
    // then a local rotation copied over turns the bone somewhere else. The rest offsets of the
    // bones from their parents tell: on the same rig they point the same way.
    bool retarget = rep.matchedBones < (nb * 2) / 3;
    if (!retarget) {
        float sum = 0.0f;
        int   n   = 0;
        for (int b = 0; b < nb; ++b) {
            int pa = sk[b].parent;
            if (pa < 0 || sk[pa].parent < 0) continue;
            glm::mat4 gb, gp;
            if (!NodeGlobalBind(sk[b].name, gb) || !NodeGlobalBind(sk[pa].name, gp)) continue;
            glm::vec3 lp = glm::vec3(glm::inverse(gp) * gb[3]), tp = sk[b].bindLocal.pos;
            if (glm::length(lp) < 1e-6f || glm::length(tp) < 1e-6f) continue;
            sum += Degrees(std::acos(std::clamp(glm::dot(glm::normalize(lp), glm::normalize(tp)), -1.0f, 1.0f)));
            ++n;
        }
        if (n > 0 && sum / n > 10.0f) retarget = true;
    }

    // Many exporters start the take at a non-zero time: measure from the first key.
    double first = anim->mDuration, last = 0.0;
    for (unsigned i = 0; i < anim->mNumChannels; ++i) {
        const aiNodeAnim* ch = anim->mChannels[i];
        if (ch->mNumRotationKeys < 2) continue;
        first = std::min(first, ch->mRotationKeys[0].mTime);
        last  = std::max(last, ch->mRotationKeys[ch->mNumRotationKeys - 1].mTime);
    }
    if (last <= first) {
        first = 0.0;
        last  = anim->mDuration;
    }
    rep.sourceDuration = static_cast<float>((last - first) / tps);
    double t0          = first + settings.trimStart * tps;
    double t1          = last - settings.trimEnd * tps;
    if (t1 - t0 < tps / 60.0) {
        rep.error = "clip is empty after trimming";
        return nullptr;
    }

    auto  clip     = std::make_shared<Clip>();
    Clip& c        = *clip;
    c.name         = take.empty() ? std::filesystem::path(path_).stem().string() : take;
    c.path         = path_;
    c.loop         = settings.loop;
    c.sampleRate   = 60.0f;
    c.duration     = static_cast<float>((t1 - t0) / tps);
    c.frames       = std::max(2, static_cast<int>(std::lround(c.duration * c.sampleRate)) + 1);
    c.boneCount    = nb;
    const int root = sk.Root();
    const int hips = sk.Map().hips;
    c.posBones.push_back(root);
    if (hips != root) c.posBones.push_back(hips);
    const size_t np = c.posBones.size();
    c.rot.resize(static_cast<size_t>(c.frames) * nb);
    c.pos.resize(static_cast<size_t>(c.frames) * np);

    // The parentless skeleton bone is evaluated in scene space: every ancestor node counts,
    // animated or not (packs with root motion animate a "root" node above the pelvis).
    const aiNode*              rootNode = impl_->Find(sk[root].name);
    std::vector<const aiNode*> ancestors;  // scene root first
    for (const aiNode* n = rootNode ? rootNode->mParent : nullptr; n; n = n->mParent) ancestors.insert(ancestors.begin(), n);
    std::vector<const aiNodeAnim*> ancestorChan(ancestors.size(), nullptr);
    for (size_t i = 0; i < ancestors.size(); ++i) {
        auto it = byName.find(NormalizeBoneName(CleanName(ancestors[i]->mName.C_Str())));
        if (it != byName.end()) ancestorChan[i] = it->second;
    }
    glm::mat4 sceneToChar = sk.SourceToChar();
    bool      foreignAxes = false;
    // The same rig saved on another up axis (Blender writes Y up, Unreal Z up): the file's root
    // rests turned by the swap of axes, and its scene maps onto ours through that rest, not the
    // model's. (A file whose root rests as the model's keeps the model's map unchanged.)
    if (!retarget && rootNode) {
        glm::mat4 fileBind;
        if (NodeGlobalBind(sk[root].name, fileBind)) {
            const glm::mat3& mb = glm::mat3(sk.SourceRootBind());
            const glm::mat3  fb = glm::mat3(fileBind);
            float            off = 0.0f;
            for (int a = 0; a < 3; ++a) off = std::max(off, glm::length(glm::normalize(mb[a]) - glm::normalize(fb[a])));
            if (off > 0.05f) {
                sceneToChar = sk.SourceToChar() * sk.SourceRootBind() * glm::inverse(fileBind);
                foreignAxes = true;
            }
        }
    }

    if (retarget) {
        const aiScene* rigScene = nullptr;
        std::shared_ptr<AnimFile> rigFile;
        if (!settings.sourceRig.empty()) {
            rigFile = AnimFile::Open(settings.sourceRig);
            if (rigFile) rigScene = rigFile->impl_->scene;
        }
        if (!RetargetFill(scene, rigScene, anim, sk, t0, t1, c, rep, settings)) return nullptr;
    } else
    for (int f = 0; f < c.frames; ++f) {
        double     t = t0 + (t1 - t0) * (static_cast<double>(f) / (c.frames - 1));
        glm::quat* r = &c.rot[static_cast<size_t>(f) * nb];
        for (int b = 0; b < nb; ++b) {
            if (b == root) continue;
            r[b] = chan[b] ? SampleQuat(chan[b]->mRotationKeys, chan[b]->mNumRotationKeys, t, sk[b].bindLocal.rot) : sk[b].bindLocal.rot;
        }
        // Root bone: scene-space matrix -> character space.
        glm::mat4 m(1.0f);
        for (size_t i = 0; i < ancestors.size(); ++i) {
            m = m * (ancestorChan[i] ? ChannelMatrix(ancestorChan[i], ancestors[i], t) : ToGlm(ancestors[i]->mTransformation));
        }
        if (rootNode) m = m * (chan[root] ? ChannelMatrix(chan[root], rootNode, t) : ToGlm(rootNode->mTransformation));
        glm::mat4 cm = sceneToChar * m;
        glm::mat3 rm(glm::normalize(glm::vec3(cm[0])), glm::normalize(glm::vec3(cm[1])), glm::normalize(glm::vec3(cm[2])));
        r[root]                            = glm::normalize(glm::quat_cast(rm));
        c.pos[static_cast<size_t>(f) * np] = glm::vec3(cm[3]);
        for (size_t k = 1; k < np; ++k) {
            int       b = c.posBones[k];
            glm::vec3 p = sk[b].bindLocal.pos;
            if (chan[b] && chan[b]->mNumPositionKeys > 0) {
                p = SampleVec(chan[b]->mPositionKeys, chan[b]->mNumPositionKeys, t, glm::vec3(0.0f)) * sk.UnitScale();
            }
            c.pos[static_cast<size_t>(f) * np + k] = p;
        }
    }

    // A loop that does not come back to where it began. Some packs write a cycle with its first
    // pose again at the end; others stop one frame short of it, and leave the step from the last
    // frame back to the first to whoever plays it. Played as the first kind, such a clip made
    // that step in no time at all: a frame's worth of motion at once, every cycle (the fingers
    // and the hips most of all). Where the last pose is as far from the first as one frame is from
    // the next, the cycle is closed: the first pose is put again at the end, a frame's travel on.
    const int takeFrames = c.frames;  // the frames the take itself has (a closed loop gets one more)
    if (settings.loop && !retarget && c.frames > 6) {
        auto apart = [&](int fa, int fb) {
            float sum = 0.0f;
            for (int b = 0; b < nb; ++b) {
                if (b == root) continue;
                const float d = std::abs(glm::dot(c.rot[static_cast<size_t>(fa) * nb + b], c.rot[static_cast<size_t>(fb) * nb + b]));
                sum += 2.0f * std::acos(std::min(d, 1.0f));
            }
            return sum;
        };
        std::vector<float> steps;
        for (int f = 0; f + 1 < c.frames; ++f) steps.push_back(apart(f, f + 1));
        std::sort(steps.begin(), steps.end());
        const float usual = steps[steps.size() / 2];
        if (usual > 1e-4f && apart(c.frames - 1, 0) > 0.5f * usual) {
            const int last = c.frames - 1;
            c.rot.resize(static_cast<size_t>(c.frames + 1) * nb);
            c.pos.resize(static_cast<size_t>(c.frames + 1) * np);
            for (int b = 0; b < nb; ++b) c.rot[static_cast<size_t>(c.frames) * nb + b] = c.rot[static_cast<size_t>(b)];
            // (The root goes on as it was going: its turn as the last frame has it, its place one
            // more step along. What else has a position, the hips on their parent, as in the first.)
            c.rot[static_cast<size_t>(c.frames) * nb + root] = c.rot[static_cast<size_t>(last) * nb + root];
            c.pos[static_cast<size_t>(c.frames) * np]        = c.pos[static_cast<size_t>(last) * np] + (c.pos[static_cast<size_t>(last) * np] - c.pos[static_cast<size_t>(last - 1) * np]);
            for (size_t k = 1; k < np; ++k) c.pos[static_cast<size_t>(c.frames) * np + k] = c.pos[k];
            ++c.frames;
            c.duration += 1.0f / c.sampleRate;
            rep.loopClosed = true;
        }
    }

    // A sibling of this rig: the same bones and frames, but some joints sit elsewhere on their
    // parent at rest (UE5's mannequin against this one: the shoulder on the clavicle by 17 degrees,
    // some 5 cm; the knuckles on the metacarpals by 20 to 30). Each such bone is turned so that its
    // child goes where the source has it, and the child turned back, so that it still points as
    // authored. Root to tip: a turn on one bone is undone before the next is looked at.
    if (!retarget) {
        auto match = [&](int bone, int child) {
            glm::mat4 gb, gch;
            if (bone < 0 || child < 0 || sk[child].parent != bone || !NodeGlobalBind(sk[bone].name, gb) || !NodeGlobalBind(sk[child].name, gch)) return;
            const glm::vec3 src = glm::vec3(glm::inverse(gb) * gch[3]), tgt = sk[child].bindLocal.pos;
            if (glm::length(src) < 1e-6f || glm::length(tgt) < 1e-6f) return;
            if (glm::dot(glm::normalize(src), glm::normalize(tgt)) > std::cos(Radians(5.0f))) return;
            const glm::quat turn = FromTo(glm::normalize(tgt), glm::normalize(src));
            for (int f = 0; f < c.frames; ++f) {
                glm::quat* r = &c.rot[static_cast<size_t>(f) * nb];
                r[bone]      = glm::normalize(r[bone] * turn);
                r[child]     = glm::normalize(glm::conjugate(turn) * r[child]);
            }
        };
        const auto& m = sk.Map();
        for (int s = 0; s < 2; ++s) {
            const int ua = m.upperArm[s];
            if (ua >= 0) match(sk[ua].parent, ua);
            for (int f = 0; f < 5; ++f) {
                const int first = m.finger[s][f][0];
                if (first < 0) continue;
                if (sk[first].parent != m.hand[s]) match(sk[first].parent, first);  // the metacarpal
                match(first, m.finger[s][f][1]);
                match(m.finger[s][f][1], m.finger[s][f][2]);
            }
        }
    }

    if (settings.liftToFloor > 0 && !sk.BodySkin().empty()) {
        Pose               pose;
        std::vector<Xform> g;
        int                lowBone = -1;
        auto               lowest = [&](int f) {
            PoseAtFrame(c, sk, f, pose);
            ComputeGlobals(sk, pose, g);
            float low = 1e9f;
            for (const SkinVertex& v : sk.BodySkin()) {
                const float y = sk.Skinned(v, g).y;
                if (y >= low) continue;
                low     = y;
                lowBone = v.bone[0];
                for (int k = 1; k < 4; ++k)
                    if (v.bone[k] >= 0 && (lowBone < 0 || v.weight[k] > v.weight[0])) lowBone = v.bone[k];
            }
            return low;
        };
        const float first = std::max(0.0f, -lowest(0));
        if (lowBone >= 0) rep.liftedBone = sk[lowBone].name;
        if (first > 0.01f) {
            rep.lifted = first;
            for (int f = 0; f < c.frames; ++f) c.pos[static_cast<size_t>(f) * np].y += first;
        }
        if (settings.liftToFloor == 2) {
            // Then each frame on its own: no lower than the floor (the lifts found first, then
            // applied, as each frame's own pose is read from the clip). The first frame's lift
            // above keeps the bounce of a step; only frames still under the floor move.
            std::vector<float> lift(static_cast<size_t>(c.frames), 0.0f);
            for (int f = 0; f < c.frames; ++f) lift[static_cast<size_t>(f)] = std::max(0.0f, -0.01f - lowest(f));
            for (int f = 0; f < c.frames; ++f) {
                c.pos[static_cast<size_t>(f) * np].y += lift[static_cast<size_t>(f)];
                rep.lifted = std::max(rep.lifted, (first > 0.01f ? first : 0.0f) + lift[static_cast<size_t>(f)]);
            }
        }
    }

    // --- Root motion ----------------------------------------------------------------------
    std::vector<glm::vec3> hipsXZ(c.frames);
    std::vector<float>     facing(c.frames);
    {
        Pose               pose;
        std::vector<Xform> g;
        float              prevYaw = 0.0f;
        for (int f = 0; f < c.frames; ++f) {
            PoseAtFrame(c, sk, f, pose);
            ComputeGlobals(sk, pose, g);
            hipsXZ[f]          = Flatten(g[hips].pos);
            const glm::quat turn = g[hips].rot * glm::conjugate(sk[hips].bindGlobal.rot);
            glm::vec3       fwd  = Flatten(turn * kFwd);
            // Lying (face down, on the back), the hips' forward axis points at the floor or the
            // sky, and what is left of it on the level turns every way: the new pack's face-down
            // get-up had a root that swung 178 deg round while the actor did not turn, and the
            // character's facing (and the camera that follows it) spun about the still body. The
            // left-right axis stays level there: past 37 deg of pitch the facing comes from it,
            // all of it past 60 deg. Standing clips keep the forward axis as it was.
            // (On a side it is the left-right axis that stands up: it counts only as far as it is
            // level, and where neither is the facing stays as it was.)
            const glm::vec3 side = Flatten(turn * -kRightDir);
            const float     lean = SmoothStep01((glm::length(fwd) - 0.5f) / 0.3f);
            if (lean < 1.0f) {
                const float     level    = SmoothStep01((glm::length(side) - 0.3f) / 0.4f);
                const glm::vec3 fromSide = level > 0.0f ? glm::normalize(glm::vec3(-side.z, 0.0f, side.x)) : glm::vec3(0.0f);
                const glm::vec3 own      = glm::length(fwd) > 1e-4f ? glm::normalize(fwd) : glm::vec3(0.0f);
                fwd                      = own * lean + fromSide * ((1.0f - lean) * level);
            }
            float yaw = glm::length(fwd) > 0.3f ? YawOf(fwd) : prevYaw;
            if (f > 0) yaw = prevYaw + AngleDiff(yaw, prevYaw);  // unwrap
            facing[f] = yaw;
            prevYaw   = yaw;
            if (f == 0) rep.hipHeightRatio = g[hips].pos.y / std::max(sk.HipHeight(), 1e-3f);
            if (f == c.frames - 1) rep.hipHeightRatioEnd = g[hips].pos.y / std::max(sk.HipHeight(), 1e-3f);
        }
    }

    // A loop saved with its first frame put again at the end, place and all: the body walks its
    // stride and is snapped back where it began on the last frame (the pack's run_fwd_90_loop:
    // 5.4 m back in one frame, and a clip that travels nowhere). That frame goes one step on.
    if (c.loop && c.frames >= 6) {
        const int          n = c.frames;
        std::vector<float> steps;
        for (int f = 1; f < n - 1; ++f) steps.push_back(glm::length(hipsXZ[f] - hipsXZ[f - 1]));
        std::nth_element(steps.begin(), steps.begin() + steps.size() / 2, steps.end());
        const float     typical = steps[steps.size() / 2];
        const glm::vec3 on      = hipsXZ[n - 2] + (hipsXZ[n - 2] - hipsXZ[n - 3]);
        if (glm::length(hipsXZ[n - 1] - hipsXZ[n - 2]) > 8.0f * typical + 0.05f) {
            const glm::vec3 d = on - hipsXZ[n - 1];
            c.pos[static_cast<size_t>(n - 1) * np] += d;
            hipsXZ[n - 1] = on;
            rep.loopSnapped = true;
        }
    }

    // A walk or run on a slope ("grade"): the take climbs (or comes down) in the pose, the hips rising
    // some 0.6 m a metre on the pack's 30-degree ramps while the root stays level. The climb is the
    // straight line fitted to the hips' height against the way gone, and comes out of the root bone,
    // frame by frame: the body then stands over its root as on the level, with the lean, the knees
    // and the shorter steps of the slope. (The pack's up-slope walk puts its last frame back down at
    // the first frame's height, a loop's seam made on the level: that frame is put on the line.)
    if (settings.grade && c.frames >= 6) {
        const int n    = c.frames;
        const int last = c.loop ? n - 2 : n - 1;
        glm::vec3 way  = hipsXZ[static_cast<size_t>(last)] - hipsXZ[0];
        if (glm::length(way) > 0.2f) {
            way = glm::normalize(way);
            std::vector<float> s(static_cast<size_t>(n)), y(static_cast<size_t>(n));
            Pose               pose;
            std::vector<Xform> g;
            for (int f = 0; f < n; ++f) {
                PoseAtFrame(c, sk, f, pose);
                ComputeGlobals(sk, pose, g);
                y[static_cast<size_t>(f)] = g[static_cast<size_t>(hips)].pos.y;
                s[static_cast<size_t>(f)] = glm::dot(hipsXZ[static_cast<size_t>(f)] - hipsXZ[0], way);
            }
            double ms = 0.0, my = 0.0;
            for (int f = 0; f <= last; ++f) ms += s[static_cast<size_t>(f)], my += y[static_cast<size_t>(f)];
            ms /= last + 1, my /= last + 1;
            double sxy = 0.0, sxx = 0.0;
            for (int f = 0; f <= last; ++f) {
                const double ds = s[static_cast<size_t>(f)] - ms;
                sxy += ds * (y[static_cast<size_t>(f)] - my), sxx += ds * ds;
            }
            const float b = sxx > 1e-6 ? static_cast<float>(sxy / sxx) : 0.0f;
            c.grade       = b;
            if (c.loop) {
                const float want = y[0] + b * s[static_cast<size_t>(n - 1)];
                if (std::abs(y[static_cast<size_t>(n - 1)] - want) > 0.05f) c.pos[static_cast<size_t>(n - 1) * np].y += want - y[static_cast<size_t>(n - 1)];
            }
            for (int f = 0; f < n; ++f) c.pos[static_cast<size_t>(f) * np].y -= b * s[static_cast<size_t>(f)];
        }
    }

    RootMotionMode mode = settings.rootMotion;
    if (mode == RootMotionMode::Auto) mode = c.loop ? RootMotionMode::Linear : RootMotionMode::Smooth;
    // A take whose body faces the other way at its first frame (the new pack's idles were saved
    // turned half round, its walks not): the root is turned onto the body, whatever the mode, as
    // Smooth does below. Else the body is drawn backwards on its root, and a blend from a clip that
    // faces ahead swings it half round through itself (the hips thrown 0.4 m in a tick, the body
    // sunk 24 cm into the floor on the way).
    // (Or as the set says: "about".)
    auto        turned = [&](float yaw0) { return settings.turnAbout >= 0 ? settings.turnAbout == 1 : std::abs(WrapAngle(yaw0)) > Radians(135.0f); };
    const float about  = turned(facing[0]) ? kPi : 0.0f;
    rep.turnedAbout    = about != 0.0f;
    std::vector<RootSample> raw(c.frames);
    if (mode == RootMotionMode::Linear) {
        // Cyclic gaits: constant velocity, facing fixed to the file's forward axis. The hips keep
        // their sway and twist; the capsule moves in a straight line.
        // A loop cut out of a longer take travels wherever the actor happened to be heading: its
        // own (mean) facing becomes the forward axis. Authored loops already face the file's.
        float heading = about;
        if (settings.autoReference) {
            for (int f = 0; f < c.frames; ++f) heading += facing[f];
            heading /= static_cast<float>(c.frames);
            // Going (roughly) the way it faces: the path itself is the forward axis, so the clip
            // moves straight ahead and whatever twist the hips carry stays in the pose.
            glm::vec3 path = hipsXZ.back() - hipsXZ.front();
            if (glm::length(path) > 0.3f && std::abs(AngleDiff(YawOf(path), heading)) < Radians(30.0f)) heading = YawOf(path);
        }
        for (int f = 0; f < c.frames; ++f) {
            float k    = static_cast<float>(f) / (c.frames - 1);
            raw[f].pos = glm::mix(hipsXZ.front(), hipsXZ.back(), k);
            raw[f].yaw = heading;
        }
    } else if (mode == RootMotionMode::Smooth) {
        auto sp = Smooth(hipsXZ, 0.20f * c.sampleRate);
        auto sy = Smooth(facing, 0.20f * c.sampleRate);
        // That smoothing rounds a sharp change of way off: in a strafe going left then right the
        // root turned back 0.24 m short of the hips, and the body was drawn that far off its
        // capsule and back (the hips thrown 17 cm in 0.1 s each press of A and D). The hips are
        // kept within a stride's sway of the root, and the root smoothed again lightly.
        constexpr float kHipsOff = 0.10f;
        bool            pulled   = false;
        for (int f = 0; f < c.frames; ++f) {
            const glm::vec3 d = hipsXZ[static_cast<size_t>(f)] - sp[static_cast<size_t>(f)];
            const float     l = glm::length(d);
            if (l <= kHipsOff) continue;
            sp[static_cast<size_t>(f)] += d * ((l - kHipsOff) / l);
            rep.rootPulled = std::max(rep.rootPulled, l - kHipsOff);
            pulled         = true;
        }
        if (pulled) sp = Smooth(sp, 0.05f * c.sampleRate);
        // The root starts facing the file's forward axis, as a clip authored for a game does. A take
        // that starts with the actor facing the other way (turns about recorded going back down the
        // room: the walking and sprinting turn_*_180 clips) gets a root that faces the actor: else
        // root and body are half a turn apart and the body is drawn backwards wherever the root goes.
        const float aboutS = turned(sy[0]) ? kPi : 0.0f;
        rep.turnedAbout    = aboutS != 0.0f;
        for (int f = 0; f < c.frames; ++f) {
            raw[f].pos = sp[f];
            raw[f].yaw = settings.rootYaw ? sy[f] - sy[0] + aboutS : aboutS;
        }
    } else {
        for (int f = 0; f < c.frames; ++f) raw[f] = RootSample{{0.0f, 0.0f, 0.0f}, about};
    }

    // Store the pose relative to the root, and the root relative to its first frame.
    Xform origin = RootXform(raw[0]).Inverse();
    c.motion.resize(c.frames);
    for (int f = 0; f < c.frames; ++f) {
        Xform m     = RootXform(raw[f]);
        Xform rootL = {c.pos[static_cast<size_t>(f) * np], c.rot[static_cast<size_t>(f) * nb + root]};
        Xform rel   = mode == RootMotionMode::None && about == 0.0f ? rootL : m.Inverse() * rootL;
        c.pos[static_cast<size_t>(f) * np]        = rel.pos;
        c.rot[static_cast<size_t>(f) * nb + root] = rel.rot;
        Xform n         = origin * m;
        c.motion[f].pos = Flatten(n.pos);
        c.motion[f].yaw = raw[f].yaw - raw[0].yaw;
    }

    // A file saved on other axes splits the body between the root and its children otherwise:
    // its root rests turned a quarter round and stays where the take began, and the hips carry the
    // travel (7 m of it at a sprint's end), where a clip made on the model's axes keeps its root at
    // rest under the body. Each clip alone stands right; blended or inertialized bone by bone with
    // the other kind, the root swung half round and the hips were thrown 5 m. The root is put at
    // rest on the clip's own root, and its children carried over, where they are.
    if (foreignAxes) {
        const Xform      rest{glm::vec3(0.0f), sk[root].bindLocal.rot};
        const Xform      restInv = rest.Inverse();
        std::vector<int> kids;
        for (int b = 0; b < nb; ++b)
            if (sk[b].parent == root) kids.push_back(b);
        for (int f = 0; f < c.frames; ++f) {
            const size_t fr = static_cast<size_t>(f);
            const Xform  R{c.pos[fr * np], c.rot[fr * nb + root]};
            for (int kid : kids) {
                size_t k = 0;
                while (k < np && c.posBones[k] != kid) ++k;
                const glm::vec3 lp = k < np ? c.pos[fr * np + k] : sk[kid].bindLocal.pos;
                const Xform     L2 = restInv * (R * Xform{lp, c.rot[fr * nb + kid]});
                c.rot[fr * nb + kid] = L2.rot;
                if (k < np) c.pos[fr * np + k] = L2.pos;
            }
            c.rot[fr * nb + root] = rest.rot;
            c.pos[fr * np]        = rest.pos;
        }
    }

    Xform held;
    if (NodeRelative("weapon_r", "hand_r", 0.0f, held)) {
        c.socket.resize(static_cast<size_t>(c.frames), held.rot);
        for (int f = 0; f < c.frames; ++f) {
            const double t = t0 + (t1 - t0) * (static_cast<double>(f < takeFrames ? f : 0) / (takeFrames - 1));
            if (NodeRelative("weapon_r", "hand_r", static_cast<float>(t / tps), held)) c.socket[static_cast<size_t>(f)] = held.rot;
        }
    }

    AnalyzeClip(c, sk, settings);
    rep.ok = true;
    return clip;
}

std::shared_ptr<Clip> ImportClip(const std::string& path, const Skeleton& sk, const ClipImportSettings& settings,
                                 ClipImportReport* report, const std::string& take) {
    std::string error;
    auto        file = AnimFile::Open(path, &error);
    if (!file) {
        if (report) {
            *report       = ClipImportReport{};
            report->error = error;
        }
        return nullptr;
    }
    return file->Import(take, sk, settings, report);
}

}  // namespace loco
