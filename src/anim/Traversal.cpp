#include "anim/Traversal.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "core/Math.h"

namespace loco {

const char* ToString(TraverseKind k) {
    switch (k) {
        case TraverseKind::Mantle: return "Mantle";
        case TraverseKind::Hurdle: return "Hurdle";
        case TraverseKind::Climb: return "Climb";
    }
    return "?";
}

namespace {
struct Part {
    int   a, b;  // a sausage from bone a to bone b
    float r;
    int   foot;  // -1, or the side: the bottom is the sole, not the bone
};
}  // namespace

TraverseClip AnalyzeTraverse(const Clip& c, const Skeleton& sk, TraverseKind kind, float H) {
    TraverseClip r;
    r.kind   = kind;
    r.height = H;
    const HumanoidMap& m = sk.Map();
    const int          N = c.frames;
    if (N < 20 || c.duration <= 0.3f || m.hips < 0 || m.foot[0] < 0 || m.foot[1] < 0 || m.hand[0] < 0 || m.hand[1] < 0) {
        r.problem = "clip too short or skeleton without hips, feet and hands";
        return r;
    }
    const bool over = kind == TraverseKind::Hurdle;
    auto       T    = [&](int f) { return c.duration * static_cast<float>(f) / static_cast<float>(N - 1); };

    // Every frame in clip space.
    std::vector<std::vector<Xform>> G(static_cast<size_t>(N));
    Pose                            pose;
    for (int f = 0; f < N; ++f) {
        c.Sample(T(f), pose, sk);
        std::vector<Xform>& g = G[static_cast<size_t>(f)];
        ComputeGlobals(sk, pose, g);
        RootSample rs = c.RootAt(T(f));
        Xform      root{rs.pos, YawQuat(rs.yaw)};
        for (auto& x : g) x = root * x;
    }
    auto P   = [&](int f, int b) { return G[static_cast<size_t>(f)][static_cast<size_t>(b)].pos; };
    auto vel = [&](int f, int b) {
        int a = std::max(0, f - 1), z = std::min(N - 1, f + 1);
        return (P(z, b) - P(a, b)) / std::max(T(z) - T(a), 1e-4f);
    };
    // Soles: from the ankle and from the ball of the foot (the heel comes up when pushing off).
    float toeRest[2] = {0.0f, 0.0f};
    for (int s = 0; s < 2; ++s) {
        if (m.toe[s] >= 0) toeRest[s] = sk[m.toe[s]].bindGlobal.pos.y - sk[m.foot[s]].bindGlobal.pos.y + sk.AnkleHeight(static_cast<Side>(s));
    }
    auto ankleSole = [&](int f, int s) { return P(f, m.foot[s]).y - sk.AnkleHeight(static_cast<Side>(s)); };
    auto toeSole   = [&](int f, int s) { return m.toe[s] >= 0 ? P(f, m.toe[s]).y - toeRest[s] : ankleSole(f, s); };
    auto downAt    = [&](int f, int s, float level) {
        bool heel = std::abs(ankleSole(f, s) - level) < 0.05f && glm::length(vel(f, m.foot[s])) < 0.6f;
        bool ball = m.toe[s] >= 0 && std::abs(toeSole(f, s) - level) < 0.04f && glm::length(vel(f, m.toe[s])) < 0.6f;
        return heel || ball;
    };

    // --- When the feet leave and come down ------------------------------------------------------
    int apex = 0;
    for (int f = 0; f < N; ++f) {
        if (P(f, m.hips).y > P(apex, m.hips).y) apex = f;
    }
    int land = -1;
    if (over) {
        for (int f = apex; f < N && land < 0; ++f) {
            if (downAt(f, 0, 0.0f) || downAt(f, 1, 0.0f)) land = f;
        }
    } else {
        // First foot on top, after both have been in the air for a moment.
        int airborne = 0;
        for (int f = 0; f < N && land < 0; ++f) {
            bool floor = downAt(f, 0, 0.0f) || downAt(f, 1, 0.0f);
            airborne   = floor ? 0 : airborne + 1;
            if (T(airborne) >= 0.05f && (downAt(f, 0, H) || downAt(f, 1, H))) land = f;
        }
    }
    if (land < 0) {
        r.problem = over ? "never comes back down on the floor" : "never stands on the top";
        return r;
    }
    int lastFloor[2] = {-1, -1};
    int limit        = over ? apex : land;
    for (int s = 0; s < 2; ++s) {
        for (int f = 0; f < limit; ++f) {
            if (downAt(f, s, 0.0f)) lastFloor[s] = f;
        }
    }
    // A clip cut right at the start of the move (the pack's): a foot already lifting at the first
    // frame, its heel a few centimetres up, leaves the floor there.
    for (int s = 0; s < 2; ++s) {
        if (lastFloor[s] < 0 && ankleSole(0, s) < 0.16f) lastFloor[s] = 0;
    }
    // One foot on the floor and the other still in its stride at the first frame (or already up
    // on the wall, a running climb cut at its first step): that one left before the clip began.
    if ((lastFloor[0] < 0) != (lastFloor[1] < 0)) {
        for (int s = 0; s < 2; ++s) lastFloor[s] = std::max(lastFloor[s], 0);
    }
    if (lastFloor[0] < 0 || lastFloor[1] < 0) {
        r.problem = "a foot is never on the floor before the take-off";
        return r;
    }
    r.firstOff = T(std::min(lastFloor[0], lastFloor[1]) + 1);
    r.lastOff  = T(std::max(lastFloor[0], lastFloor[1]) + 1);
    r.land     = T(land);
    r.apex     = T(apex);

    // --- The obstacle: the free gap in z no part of the body below the top ever entered ----------
    std::vector<Part> parts = {{m.hips, m.chest, 0.13f, -1}, {m.chest, m.head, 0.12f, -1}};
    for (int s = 0; s < 2; ++s) {
        parts.push_back({m.thigh[s], m.calf[s], 0.08f, -1});
        parts.push_back({m.calf[s], m.foot[s], 0.06f, -1});
        parts.push_back({m.foot[s], m.toe[s] >= 0 ? m.toe[s] : m.foot[s], 0.05f, s});
        // (Not the arms: a forearm resting on the top sinks a few centimetres into it, and a
        // hand hanging from the edge has its wrist under the top and its fingers over it. Read
        // as body under the top, the pack's 2.2 m climb put the face 20 cm past the edge.)
    }
    float zLo = 1e9f, zHi = -1e9f;
    for (int f = 0; f < N; ++f) {
        zLo = std::min(zLo, P(f, m.hips).z);
        zHi = std::max(zHi, P(f, m.hips).z);
    }
    const float          bin = 0.01f, z0 = zLo - 1.0f;
    const int            bins = static_cast<int>((zHi + 1.5f - z0) / bin) + 1;
    std::vector<uint8_t> used(static_cast<size_t>(bins), 0);
    // Up to the landing: what the body does after is on the top (or past the wall). A clip put
    // together from two parts blends the second leg up while the next part already walks on,
    // and the leg still under the top was carried 40 cm past the edge.
    for (int f = 0; f <= land; ++f) {
        for (const Part& p : parts) {
            if (p.a < 0 || p.b < 0) continue;
            for (int k = 0; k <= 4; ++k) {
                float     u  = static_cast<float>(k) / 4.0f;
                glm::vec3 q  = glm::mix(P(f, p.a), P(f, p.b), u);
                float     lo = p.foot >= 0 ? glm::mix(ankleSole(f, p.foot), toeSole(f, p.foot), u) : q.y - p.r;
                if (lo > H - 0.06f) continue;  // a sole resting on the top sinks a few cm into it
                int i0 = std::max(0, static_cast<int>((q.z - p.r - z0) / bin));
                int i1 = std::min(bins - 1, static_cast<int>((q.z + p.r - z0) / bin));
                for (int i = i0; i <= i1; ++i) used[static_cast<size_t>(i)] = 1;
            }
        }
    }
    if (over) {
        int i = std::clamp(static_cast<int>((P(apex, m.hips).z - z0) / bin), 0, bins - 1);
        // The legs can hang below the top right under the hips: take the nearest free bin.
        int best = -1;
        for (int d = 0; d < 50 && best < 0; ++d) {
            if (i + d < bins && !used[static_cast<size_t>(i + d)]) best = i + d;
            else if (i - d >= 0 && !used[static_cast<size_t>(i - d)]) best = i - d;
        }
        if (best < 0) {
            r.problem = "the body is below the top all around the hips at the apex";
            return r;
        }
        int a = best, b = best;
        while (a > 0 && !used[static_cast<size_t>(a - 1)]) --a;
        while (b + 1 < bins && !used[static_cast<size_t>(b + 1)]) ++b;
        if (a == 0 || b == bins - 1) {
            r.problem = "nothing in front of or behind the obstacle";
            return r;
        }
        r.face = z0 + static_cast<float>(a) * bin;
        r.back = z0 + static_cast<float>(b + 1) * bin;
    } else {
        int last = -1;
        for (int i = 0; i < bins; ++i) {
            if (used[static_cast<size_t>(i)]) last = i;
        }
        r.face = z0 + static_cast<float>(last + 1) * bin;
    }

    // --- Hands resting on the top, near the edge --------------------------------------------------
    float handFirst = 1e9f;
    for (int s = 0; s < 2; ++s) {
        int run = 0, best = 0, bestEnd = -1;
        for (int f = 0; f < N; ++f) {
            glm::vec3 w   = P(f, m.hand[s]);
            bool      on  = w.y > H - 0.12f && w.y < H + 0.16f && w.z > r.face - 0.15f && w.z < (over ? r.back + 0.15f : r.face + 0.6f) &&
                       glm::length(vel(f, m.hand[s])) < 0.5f && T(f) < r.land + 0.5f && T(f) > r.firstOff - 0.4f;
            run = on ? run + 1 : 0;
            if (run > best) best = run, bestEnd = f;
        }
        if (T(best) < 0.05f) continue;
        int f0 = bestEnd - best + 1;
        r.hand[s].t0 = T(f0);
        r.hand[s].t1 = T(bestEnd);
        glm::vec3 sum(0.0f);
        for (int f = f0; f <= bestEnd; ++f) sum += P(f, m.hand[s]);
        r.hand[s].wrist = sum / static_cast<float>(best);
        handFirst       = std::min(handFirst, r.hand[s].t0);
    }

    // --- Timing for the warp ------------------------------------------------------------------
    r.align = std::max(0.15f, std::min(r.lastOff, handFirst));
    if (over) {
        // Up by the apex, or sooner if a foot gets to the top's height first: a vault that steps
        // onto the top (the new pack's) puts the foot down on it at a third of the way up.
        r.rise = r.apex;
        for (int f = std::min(lastFloor[0], lastFloor[1]) + 1; f < apex; ++f) {
            bool up = false;
            for (int s = 0; s < 2; ++s) up |= std::min(ankleSole(f, s), toeSole(f, s)) > H - 0.1f;
            if (up) {
                r.rise = std::max(T(f), r.firstOff + 0.1f);
                break;
            }
        }
        r.rise = std::min(r.rise, r.apex);
    } else {
        r.rise = r.land;
        for (int s = 0; s < 2; ++s) {
            if (r.hand[s].t0 > r.lastOff && r.hand[s].t0 < r.rise) r.rise = r.hand[s].t0;
        }
        r.rise = std::clamp(r.rise, std::min(r.lastOff + 0.12f, r.land), r.land);
    }
    auto rootSpeed = [&](float a, float b) {
        a = std::clamp(a, 0.0f, c.duration);
        b = std::clamp(b, 0.0f, c.duration);
        return b > a ? glm::length(Flatten(c.RootAt(b).pos - c.RootAt(a).pos)) / (b - a) : 0.0f;
    };
    // Both feet down again, then the hips at the height they end at and steady. (Not the height
    // they start at: the new pack's running climbs begin mid-stride, 12 cm higher than any run,
    // and were played to their last frame, 4 m past the edge.) A move that ends standing still
    // also waits for the last step in on the top: handed over while it is still being taken, the
    // body stopped 6 cm from the edge.
    const float level   = over ? 0.0f : H;
    int         downed  = 0;
    int         both    = -1;
    for (int f = land; f < N && both < 0; ++f) {
        for (int s = 0; s < 2; ++s) {
            if (downAt(f, s, level)) downed |= 1 << s;
        }
        if (downed == 3) both = f;
    }
    if (both < 0) both = N - 1;
    const float stand     = P(N - 1, m.hips).y;
    const bool  endsStill = rootSpeed(c.duration - 0.2f, c.duration) < 0.5f;
    int         exit      = N - 1;
    for (int f = both; f < N; ++f) {
        if (T(f) < T(both) + 0.1f) continue;
        if (endsStill && rootSpeed(T(f) - 0.1f, T(f) + 0.1f) > 0.3f) continue;
        if (std::abs(P(f, m.hips).y - stand) < 0.06f && std::abs(vel(f, m.hips).y) < 0.3f) {
            exit = f;
            break;
        }
    }
    r.exit = std::min(T(exit), c.duration - 0.15f);
    r.exit = std::max(r.exit, r.land + 0.2f);
    // Where the toes reach, for the end of a short top (the leading foot of a stride is 0.6 m
    // ahead of the root).
    for (float t = 0.0f; t <= c.duration + 1e-4f; t += 1.0f / 60.0f) {
        const int f    = std::min(N - 1, static_cast<int>(std::lround(t / std::max(c.duration, 1e-4f) * static_cast<float>(N - 1))));
        float     most = -1e9f;
        for (int s = 0; s < 2; ++s) most = std::max(most, P(f, m.toe[s] >= 0 ? m.toe[s] : m.foot[s]).z + (m.toe[s] >= 0 ? 0.05f : 0.15f));
        r.toes.push_back(most);
    }
    r.startSpeed = rootSpeed(0.0f, 0.3f);
    r.exitSpeed  = rootSpeed(r.exit - 0.1f, r.exit + 0.1f);

    if (r.face <= 0.05f) r.problem = "the face is behind the start";
    else if (r.lastOff <= 0.0f || r.land <= r.lastOff) r.problem = "the take-off is not before the landing";
    else r.ok = true;
    return r;
}

}  // namespace loco
