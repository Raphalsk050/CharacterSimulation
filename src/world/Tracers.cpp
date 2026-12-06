#include "world/Tracers.h"

#include <algorithm>
#include <cmath>

namespace loco {

using PD = se::SceneRenderer;

glm::vec3 Tracers::Trail::Along(float s) const {
    if (points.size() < 2) return points.empty() ? glm::vec3(0.0f) : points[0];
    s = std::clamp(s, 0.0f, at.back());
    size_t k = 1;
    while (k + 1 < at.size() && at[k] < s) ++k;
    const float span = at[k] - at[k - 1];
    return span > 1e-6f ? glm::mix(points[k - 1], points[k], (s - at[k - 1]) / span) : points[k];
}

void Tracers::Add(const std::vector<glm::vec3>& path, float speed, bool tracer) {
    if (path.size() < 2 || speed < 1.0f) return;
    Trail t;
    t.speed  = speed;
    t.tracer = tracer;
    t.life   = tracer ? kTracerLife : kLife;
    float s  = 0.0f;
    for (size_t i = 0; i < path.size(); ++i) {
        if (i > 0) s += glm::distance(path[i - 1], path[i]);
        t.points.push_back(path[i]);
        t.at.push_back(s);
    }
    if (s < kStarts + 0.3f) return;
    if (trails_.size() >= kMost) trails_.erase(trails_.begin());
    trails_.push_back(std::move(t));
}

void Tracers::Update(float dt) {
    for (Trail& t : trails_) t.age += dt;
    trails_.erase(std::remove_if(trails_.begin(), trails_.end(), [](const Trail& t) { return t.age >= t.Gone(); }), trails_.end());
}

float Tracers::Strength(const Trail& t, float s) {
    if (s < kStarts || s > t.Length()) return 0.0f;
    const float since = t.age - s / t.speed;  // s since the round passed here
    if (since < 0.0f) return 0.0f;
    // Each part takes the trail's life plus the round's flight to fade: the part by the muzzle is
    // still there (half as bright, or more) when the round strikes at the far end of a long way.
    const float x = since / (t.life + t.Flight());
    return x >= 1.0f ? 0.0f : (1.0f - x) * (1.0f - x);
}

int Tracers::Pieces(const Trail& t) {
    const float len = t.Length(), step = std::max(kPiece, (len - kStarts) / static_cast<float>(kMostPieces));
    int         n   = 0;
    for (size_t k = 1; k < t.at.size(); ++k) {
        const float from = std::max(t.at[k - 1], kStarts), to = t.at[k];
        if (to - from >= 0.02f) n += static_cast<int>(std::ceil((to - from - 0.02f) / step));
    }
    return n;
}

void Tracers::Fill(std::vector<PD::ParticleData>& out) const {
    for (const Trail& t : trails_) {
        const float len = t.Length(), head = std::min(t.age * t.speed, len);
        if (head <= kStarts) continue;
        // The smoke behind the round: each leg (the way between two places it went into or out of
        // something) in pieces of even length laid from the leg's start, so that a piece stays
        // where it is as the round goes on (bar its drift up); each as thick as the trail is at its
        // middle, and as wide as it has spread there. A piece is a streak from its far end back to
        // its near end: the engine draws it along the way.
        const float step = std::max(kPiece, (len - kStarts) / static_cast<float>(kMostPieces));
        for (size_t k = 1; k < t.at.size(); ++k) {
            const float from = std::max(t.at[k - 1], kStarts), to = std::min(t.at[k], head);
            if (to - from < 0.02f) continue;
            for (float s0 = from; s0 < to - 0.02f; s0 += step) {
                const float s1 = std::min(s0 + step, to);
                const float a  = Strength(t, 0.5f * (s0 + s1));
                if (a <= 0.004f) continue;
                // (How far through its life this part is: 0 just passed, 1 gone.)
                const float     since = std::max(t.age - 0.5f * (s0 + s1) / t.speed, 0.0f);
                const float     x     = std::clamp(since / (t.life + t.Flight()), 0.0f, 1.0f);
                const glm::vec3 rise  = glm::vec3(0.0f, kRise * since, 0.0f);
                const glm::vec3 p0 = t.Along(s0) + rise, p1 = t.Along(s1) + rise;
                const float     l  = glm::distance(p0, p1);
                if (l < 1e-3f) continue;
                PD::ParticleData q;
                q.Position = p1;
                // (Wide enough to be seen as smoke from where the shooter stands: a thread 2 cm
                // across, as thin as the round, was a pixel wide at 20 m and showed nothing.)
                q.Size     = (t.tracer ? 0.03f : 0.022f) + kSpread * x;
                q.Color    = glm::vec4(glm::vec3(0.9f, 0.9f, 0.88f), (t.tracer ? 1.0f : 0.9f) * a);
                q.Light    = glm::vec3(0.0f);
                q.Glow     = 0.0f;
                q.Velocity = (p1 - p0) / l * t.speed;
                q.Kind     = static_cast<float>(PD::kParticleTrail);
                q.Rotation = 0.0f;
                q.Age      = std::clamp(t.age / t.Gone(), 0.0f, 1.0f);
                q.Seed     = 0.0f;
                q.Streak   = l / t.speed;
                out.push_back(q);
            }
        }
        // The round itself while it flies: the streak a shutter's time long behind where it is,
        // along the leg it is on.
        if (t.age * t.speed < len) {
            const float tail = std::max(head - kShutter * t.speed, kStarts);
            float       from = tail;
            for (size_t k = 1; k + 1 < t.at.size(); ++k) {
                if (t.at[k] > from && t.at[k] < head) from = t.at[k];
            }
            const glm::vec3 p0 = t.Along(from), p1 = t.Along(head);
            const float     l  = glm::distance(p0, p1);
            if (l > 0.05f) {
                PD::ParticleData q;
                q.Position = p1;
                q.Size     = t.tracer ? 0.028f : 0.022f;
                q.Color    = glm::vec4(1.0f, 0.84f, 0.60f, 1.0f);
                q.Light    = glm::vec3(0.0f);
                q.Glow     = t.tracer ? 16.0f : 9.0f;
                q.Velocity = (p1 - p0) / l * t.speed;
                q.Kind     = static_cast<float>(PD::kParticleTracer);
                q.Age      = std::clamp(t.age / std::max(t.Flight(), 1e-3f), 0.0f, 1.0f);
                q.Streak   = l / t.speed;
                out.push_back(q);
            }
        }
    }
}

}  // namespace loco
