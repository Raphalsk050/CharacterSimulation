#include "anim/MotionMatcher.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>

namespace loco {

namespace {
Xform ToXform(const RootSample& s) { return {s.pos, YawQuat(s.yaw)}; }
}  // namespace

const char* MotionDatabase::GroupName(int g) {
    static const char* kNames[kGroups] = {"traj", "facing", "feet", "foot vel", "hip vel"};
    return g >= 0 && g < kGroups ? kNames[g] : "?";
}

void MotionDatabase::Clear() {
    entries_.clear();
    frames_.clear();
    raw_.clear();
    norm_.clear();
}

void MotionDatabase::Add(const Clip* clip, const std::string& slot, float rate, uint32_t tags, float bend) {
    if (!clip || !clip->Valid() || clip->duration <= 0.05f || rate <= 0.0f) return;
    Entry e;
    e.clip = clip;
    e.slot = slot;
    e.rate = rate;
    e.tags = tags;
    e.bend = clip->loop ? bend : 0.0f;
    entries_.push_back(e);
}

void MotionDatabase::SetBias(uint32_t tags, float bias) {
    for (Entry& e : entries_)
        if (e.tags & tags) e.bias = bias;
}

Xform MotionDatabase::Future(int entry, float t, float ahead) const {
    const Entry& e = entries_[static_cast<size_t>(entry)];
    const Clip&  c = *e.clip;
    const float  d = ahead * e.rate;
    if (e.bend != 0.0f) {
        // Bent: the clip's own way, a sixtieth of a second at a time, each turned by the bend (half
        // before the piece and half after, so the arc is even).
        const int   n    = std::max(1, static_cast<int>(std::ceil(ahead * 60.0f)));
        const float step = ahead / static_cast<float>(n);
        const Xform half{glm::vec3(0.0f), YawQuat(0.5f * e.bend * step)};
        Xform       at;
        for (int i = 0; i < n; ++i) {
            const float t0 = t + static_cast<float>(i) * step * e.rate;
            at             = at * half * c.RootDelta(t0, t0 + step * e.rate) * half;
        }
        return at;
    }
    if (c.loop || t + d <= c.duration) return c.RootDelta(t, t + d);
    // Past the end of a clip that ends: on as it ended, at its last speed, facing the way it
    // faced (a turn ends running straight on).
    const float  h    = std::min(0.1f, c.duration);
    const Xform  end  = c.RootDelta(t, c.duration);
    const Xform  last = ToXform(c.RootAt(c.duration - h)).Inverse() * ToXform(c.RootAt(c.duration));
    const glm::vec3 v = last.pos / h;  // the root's frame at the end (near enough: it is not turning)
    return {end.Apply(v * (t + d - c.duration)), end.rot};
}

void MotionDatabase::Features(const Skeleton& sk, int entry, float t, float out[kDims]) const {
    const Entry& e = entries_[static_cast<size_t>(entry)];
    const Clip&  c = *e.clip;
    for (int k = 0; k < kTraj; ++k) {
        const Xform     f   = Future(entry, t, kTrajTimes[k]);
        const glm::vec3 dir = f.rot * kFwd;
        out[kGroupStart[kTrajPos] + 2 * k]     = f.pos.x;
        out[kGroupStart[kTrajPos] + 2 * k + 1] = f.pos.z;
        out[kGroupStart[kTrajDir] + 2 * k]     = dir.x;
        out[kGroupStart[kTrajDir] + 2 * k + 1] = dir.z;
    }
    // The feet and the hips: where they are now, and how fast they go over the ground (each
    // carried into the root's frame now, so that a planted foot reads still).
    const float h  = 1.0f / 60.0f;
    const float t0 = c.loop ? t - h : std::max(t - h, 0.0f);
    const float t1 = c.loop ? t + h : std::min(t + h, c.duration);
    thread_local Pose               p;
    thread_local std::vector<Xform> g, g0, g1;
    c.Sample(t, p, sk);
    ComputeGlobals(sk, p, g);
    c.Sample(t0, p, sk);
    ComputeGlobals(sk, p, g0);
    c.Sample(t1, p, sk);
    ComputeGlobals(sk, p, g1);
    const Xform d0 = c.RootDelta(t, t0), d1 = c.RootDelta(t, t1);
    const float span = std::max(t1 - t0, 1e-4f) / e.rate;  // game seconds
    const auto& m    = sk.Map();
    auto        vel  = [&](int bone) { return (d1.Apply(g1[static_cast<size_t>(bone)].pos) - d0.Apply(g0[static_cast<size_t>(bone)].pos)) / span; };
    for (int s = 0; s < 2; ++s) {
        const glm::vec3 at = g[static_cast<size_t>(m.foot[s])].pos, v = vel(m.foot[s]);
        for (int i = 0; i < 3; ++i) {
            out[kGroupStart[kFootPos] + 3 * s + i] = at[i];
            out[kGroupStart[kFootVel] + 3 * s + i] = v[i];
        }
    }
    const glm::vec3 hv = vel(m.hips);
    for (int i = 0; i < 3; ++i) out[kGroupStart[kHipVel] + i] = hv[i];
}

int MotionDatabase::FrameNear(int entry, float t) const {
    const Entry& e = entries_[static_cast<size_t>(entry)];
    const float  i = std::round(t / (e.rate / hz_));
    return e.first + std::clamp(static_cast<int>(i), 0, std::max(e.count - 1, 0));
}

void MotionDatabase::Build(const Skeleton& sk, float hz) {
    hz_ = hz;
    frames_.clear();
    raw_.clear();
    for (size_t i = 0; i < entries_.size(); ++i) {
        Entry&      e    = entries_[i];
        const Clip& c    = *e.clip;
        const float step = e.rate / hz;  // clip seconds between frames
        // A clip that ends is not landed on in its last quarter second: it would have to be left
        // again at once.
        e.last  = c.loop ? c.duration : std::max(c.duration - 0.25f * e.rate, 0.0f);
        e.first = static_cast<int>(frames_.size());
        const float end = c.loop ? c.duration - 0.5f * step : e.last;
        for (float t = 0.0f; t <= end; t += step) {
            frames_.push_back({static_cast<int>(i), t});
            raw_.resize(raw_.size() + kDims);
            Features(sk, static_cast<int>(i), t, &raw_[raw_.size() - kDims]);
        }
        e.count = static_cast<int>(frames_.size()) - e.first;
    }
    // Each group's spread: the root-mean-square deviation over its numbers, so a group counts the
    // same whatever its units and however many numbers it has.
    // (Over the frames played moving freely, where there are any: the strafing clips added for
    // aiming, 168 of them, changed the spread and with it which clip running freely was nearest,
    // and moving freely did worse for clips it never plays.)
    std::vector<size_t> over;
    for (size_t f = 0; f < frames_.size(); ++f)
        if (entries_[static_cast<size_t>(frames_[f].entry)].tags & kFree) over.push_back(f);
    if (over.empty())
        for (size_t f = 0; f < frames_.size(); ++f) over.push_back(f);
    const size_t n = over.size();
    for (int d = 0; d < kDims; ++d) {
        double sum = 0.0;
        for (size_t f : over) sum += raw_[f * kDims + static_cast<size_t>(d)];
        mean_[d] = n ? static_cast<float>(sum / static_cast<double>(n)) : 0.0f;
    }
    for (int gr = 0; gr < kGroups; ++gr) {
        double var = 0.0;
        for (int d = kGroupStart[gr]; d < kGroupStart[gr + 1]; ++d) {
            for (size_t f : over) {
                const double x = raw_[f * kDims + static_cast<size_t>(d)] - mean_[d];
                var += x * x;
            }
        }
        const int   dims = kGroupStart[gr + 1] - kGroupStart[gr];
        const float sd   = n ? static_cast<float>(std::sqrt(var / static_cast<double>(n * static_cast<size_t>(dims)))) : 1.0f;
        for (int d = kGroupStart[gr]; d < kGroupStart[gr + 1]; ++d) spread_[d] = std::max(sd, 1e-3f);
    }
    Rescale();
}

void MotionDatabase::Normalize(const float raw[kDims], float out[kDims]) const {
    for (int gr = 0; gr < kGroups; ++gr)
        for (int d = kGroupStart[gr]; d < kGroupStart[gr + 1]; ++d) out[d] = (raw[d] - mean_[d]) / spread_[d] * weights_[gr];
}

void MotionDatabase::Rescale() {
    norm_.resize(raw_.size());
    for (size_t f = 0; f < frames_.size(); ++f) Normalize(&raw_[f * kDims], &norm_[f * kDims]);
}

void MotionDatabase::SetWeights(const float w[kGroups]) {
    bool same = true;
    for (int g = 0; g < kGroups; ++g) same &= weights_[g] == w[g];
    if (same) return;
    for (int g = 0; g < kGroups; ++g) weights_[g] = std::max(w[g], 0.0f);
    Rescale();
}

MotionDatabase::Result MotionDatabase::Search(const float query[kDims], uint32_t mask, uint32_t use, int onlyEntry, const float* notBefore) const {
    Result best;
    for (size_t i = 0; i < entries_.size(); ++i) {
        const Entry& e = entries_[i];
        if (!(e.tags & mask) || (onlyEntry >= 0 && static_cast<int>(i) != onlyEntry)) continue;
        const float from = notBefore ? notBefore[i] : -1.0f;
        for (int f = e.first; f < e.first + e.count; ++f) {
            if (frames_[static_cast<size_t>(f)].time < from) continue;
            const float* x    = &norm_[static_cast<size_t>(f) * kDims];
            float        cost = e.bias;
            for (int gr = 0; gr < kGroups && cost < best.cost; ++gr) {
                if (!(use & (1u << gr))) continue;
                for (int d = kGroupStart[gr]; d < kGroupStart[gr + 1]; ++d) {
                    const float k = query[d] - x[d];
                    cost += k * k;
                }
            }
            if (cost < best.cost) {
                best.cost  = cost;
                best.frame = f;
            }
        }
    }
    if (best.frame < 0) return best;
    const int f = best.frame;
    best        = Cost(&raw_[static_cast<size_t>(f) * kDims], query, use, frames_[static_cast<size_t>(f)].entry);
    best.frame  = f;
    return best;
}

Xform MotionDatabase::Rest(int entry, float t) const {
    const Clip& c = *entries_[static_cast<size_t>(entry)].clip;
    return c.RootDelta(std::min(t, c.duration), c.duration);
}

MotionDatabase::Result MotionDatabase::SearchStop(const glm::vec3& left, float speed, const float pose[kDims], uint32_t mask, uint32_t use, float maxTurn, float* miss) const {
    Result best;
    float  bestMiss = 0.0f;
    auto   sq       = [](float x) { return x * x; };
    for (size_t i = 0; i < entries_.size(); ++i) {
        const Entry& e = entries_[i];
        if (!(e.tags & mask) || !(e.tags & kStop) || e.clip->loop) continue;
        for (int f = e.first; f < e.first + e.count; ++f) {
            const float t    = frames_[static_cast<size_t>(f)].time;
            const Xform rest = Rest(static_cast<int>(i), t);
            if (std::abs(YawOfQuat(rest.rot)) > maxTurn) continue;
            // The step the body is on comes first: each foot to 8 cm and to 1 m/s. The way left
            // only to 20 cm, and the pace to 2 m/s: played by the way left, a stop begun a little
            // early or late is played a little faster or slower, and nothing shows; a stop begun
            // on the other foot draws a foot back half a stride.
            const float  off = glm::length(Flatten(rest.pos - left));
            // (Within 35 cm at all: past that the pace could not make it up. Left to the cost, the
            // nearest feet were now and then a frame a metre out, no stop was taken that tick, a
            // walking step was, and the stop the tick after: two changes, the arms thrown.)
            if (off > 0.35f) continue;
            // (And not short of it by more than a hand: a stop with further to go than the capsule
            // is played faster, and nothing shows; one with less waits at a third of its pace while
            // the capsule goes on over its planted feet, 0.36 m out of a vault at a walk.)
            if (glm::length(Flatten(left)) - glm::length(Flatten(rest.pos)) > 0.12f) continue;
            const float* raw = &raw_[static_cast<size_t>(f) * kDims];
            const float  pace = glm::length(glm::vec2(raw[kGroupStart[kTrajPos]], raw[kGroupStart[kTrajPos] + 1])) / kTrajTimes[0];
            float        cost = sq(off / 0.2f) + sq((pace - speed) / 2.0f);
            if (use & (1u << kFootPos))
                for (int d = kGroupStart[kFootPos]; d < kGroupStart[kFootPos + 1] && cost < best.cost; ++d) cost += sq((raw[d] - pose[d]) / 0.08f);
            if (use & (1u << kFootVel))
                for (int d = kGroupStart[kFootVel]; d < kGroupStart[kFootVel + 1] && cost < best.cost; ++d) cost += sq(raw[d] - pose[d]);
            if (cost < best.cost) best.cost = cost, best.frame = f, bestMiss = off;
        }
    }
    if (miss) *miss = bestMiss;
    return best;
}

MotionDatabase::Result MotionDatabase::Cost(const float raw[kDims], const float query[kDims], uint32_t use, int entry) const {
    float x[kDims];
    Normalize(raw, x);
    Result r;
    r.bias = entry >= 0 ? entries_[static_cast<size_t>(entry)].bias : 0.0f;
    r.cost = r.bias;
    for (int gr = 0; gr < kGroups; ++gr) {
        float c = 0.0f;
        if (use & (1u << gr)) {
            for (int d = kGroupStart[gr]; d < kGroupStart[gr + 1]; ++d) {
                const float k = query[d] - x[d];
                c += k * k;
            }
        }
        r.group[gr] = c;
        r.cost += c;
    }
    return r;
}

std::shared_ptr<MotionDatabase> MotionDatabase::Shared(const std::string& key) {
    static std::mutex                                            lock;
    static std::map<std::string, std::shared_ptr<MotionDatabase>> all;
    std::lock_guard<std::mutex>                                  hold(lock);
    // (Those of another set of clips, the key's first two parts, that no character holds any more
    // are let go: their clips may be gone with their level. This set's own stay, a weapon put away
    // and drawn again finds its database built.)
    const std::string set = key.substr(0, key.find('/', key.find('/') + 1));
    for (auto it = all.begin(); it != all.end();) it = it->second.use_count() == 1 && it->first.compare(0, set.size(), set) != 0 ? all.erase(it) : std::next(it);
    auto&                                                        db = all[key];
    if (!db) db = std::make_shared<MotionDatabase>();
    return db;
}

}  // namespace loco
