#include "sim/ClimbSurvey.h"

#include <algorithm>
#include <cmath>

#include "anim/Traversal.h"
#include "character/Character.h"
#include "physics/PhysicsWorld.h"

namespace loco {

namespace {
constexpr float kStep  = 0.5f;   // m between probes along an edge
constexpr float kOut   = 0.9f;   // m out from the face the probe stands
constexpr float kOutNear = 0.6f; // ... or this close, on a step too narrow for that
constexpr float kInset = 0.25f;  // m kept off the corners (the probe square to a face near its end meets the side)
constexpr float kBody  = 0.15f;  // m to either side the move must hold: half a body's width

// Whether a standing body (the mover's 0.3 m capsule, above the height it steps over) fits here.
// The physics sweeps miss what the sweep starts inside; this asks the level's boxes directly.
bool BodyFits(const Level& level, const glm::vec3& feet) {
    for (const LevelBox& b : level.boxes) {
        if (!b.collide || b.walkway) continue;
        const glm::vec3 d = feet - b.center;
        if (glm::dot(d, d) > glm::dot(b.half, b.half) + 9.0f) continue;  // far off (3 m past its corner)
        for (float y : {0.6f, 1.0f, 1.4f}) {
            const glm::vec3 l = glm::conjugate(b.rot) * (feet + kUp * y - b.center);
            const glm::vec3 q = glm::clamp(l, -b.half, b.half);
            if (glm::length(l - q) < 0.29f) return false;
        }
    }
    return true;
}
}  // namespace

const char* ClimbKindName(int kind) {
    switch (kind) {
        case static_cast<int>(TraverseKind::Mantle): return "mantle";
        case static_cast<int>(TraverseKind::Hurdle): return "vault";
        case static_cast<int>(TraverseKind::Climb): return "climb";
        default: return "none";
    }
}

std::vector<ClimbEdge> SurveyClimbEdges(const Level& level, PhysicsWorld& pw) {
    std::vector<ClimbEdge> edges;
    for (size_t bi = 0; bi < level.boxes.size(); ++bi) {
        const LevelBox& box = level.boxes[bi];
        if (!box.collide || box.walkway || !box.climbable) continue;
        const glm::vec3 up = box.rot * kUp;
        if (up.y < 0.9995f) continue;  // tipped (a ramp, even a gentle one): no level top edge
        const float topY = box.center.y + box.half.y * up.y;
        if (topY < 0.45f && box.center.y - box.half.y < 0.05f) continue;  // a tile, a kerb: stepped onto
        for (int f = 0; f < 4; ++f) {
            const int       axisN = f < 2 ? 0 : 2, axisT = f < 2 ? 2 : 0;
            const float     sign  = f % 2 ? -1.0f : 1.0f;
            glm::vec3       nl(0.0f), tl(0.0f);
            nl[axisN]             = sign;
            tl[axisT]             = 1.0f;
            const glm::vec3 n     = SafeNormalize(Flatten(box.rot * nl), kFwd);
            const glm::vec3 t     = SafeNormalize(Flatten(box.rot * tl), glm::vec3(1.0f, 0.0f, 0.0f));
            const float     halfN = box.half[axisN], halfT = box.half[axisT];
            const glm::vec3 mid   = box.center + box.rot * (nl * halfN) + up * box.half.y;  // middle of the top edge
            // Probe points along the edge, off the corners.
            std::vector<float> at;
            const float        span = halfT - kInset;
            if (span <= 0.05f) at.push_back(0.0f);
            else {
                const int k = std::max(1, static_cast<int>(std::floor(2.0f * span / kStep)));
                for (int i = 0; i <= k; ++i) at.push_back(-span + 2.0f * span * static_cast<float>(i) / static_cast<float>(k));
            }
            struct Sample {
                float     s;
                int       kind;
                float     height;
                glm::vec3 feet;
            };
            std::vector<Sample> got;
            for (float s : at) {
                const glm::vec3 e = mid + t * s;
                // Standing kOut in front, or closer where that is off the step it stands on.
                for (float out : {kOut, kOutNear}) {
                    const glm::vec3 p = e + n * out;
                    // Somewhere to stand in front: a floor below the edge, and room for a body on it.
                    RayHit ground;
                    if (!pw.Raycast({p.x, e.y + 0.3f, p.z}, {p.x, e.y - 4.0f, p.z}, ground, Layer::Static | Layer::Walkway) || ground.normal.y < 0.7f) continue;
                    const glm::vec3 feet = ground.point;
                    RayHit          hit;
                    if (pw.SweepSphere(feet + kUp * 0.4f, feet + kUp * 1.6f, 0.25f, hit, Layer::Static)) continue;
                    float     height = 0.0f;
                    glm::vec3 face{0.0f};
                    const int kind = Character::ProbeEdge(pw, feet, -n, &height, &face);
                    // It must be this face the probe met, not something else in front of it.
                    if (std::abs(glm::dot(face - e, n)) > 0.06f || std::abs(glm::dot(face - e, t)) > 0.3f) continue;
                    // And the same a few centimetres to either side, nearer and further: a move
                    // that one spot allows and the next does not is one the level gives by chance
                    // (a probe landing on the very line where two boxes meet), not an edge to mark.
                    // Across half a body's width too: a face narrower than a body (the side of a
                    // chair's back) is gone round, not over.
                    bool steady = kind >= 0;
                    for (const glm::vec3& d : {t * 0.03f, t * -0.03f, n * 0.05f, n * -0.05f, t * kBody, t * -kBody}) {
                        if (!steady) break;
                        steady = Character::ProbeEdge(pw, feet + d, -n) == kind;
                    }
                    // And a body standing there, not pushed off it by the furniture beside.
                    if (steady && !BodyFits(level, feet)) {
                        steady = false;
                        continue;  // try standing nearer
                    }
                    if (steady) got.push_back({s, kind, height, feet});
                    break;  // this face, judged: climbable or not
                }
            }
            // Neighbours with the same move are one segment.
            for (size_t i = 0; i < got.size();) {
                size_t j = i;
                while (j + 1 < got.size() && got[j + 1].kind == got[i].kind && got[j + 1].s - got[j].s < kStep * 1.6f) ++j;
                const float s0 = std::max(-halfT + 0.05f, got[i].s - (span <= 0.05f ? halfT - 0.05f : kStep * 0.5f));
                const float s1 = std::min(halfT - 0.05f, got[j].s + (span <= 0.05f ? halfT - 0.05f : kStep * 0.5f));
                ClimbEdge   ce;
                ce.a      = mid + t * s0;
                ce.b      = mid + t * s1;
                ce.normal = n;
                ce.kind   = got[i].kind;
                ce.box    = static_cast<int>(bi);
                float  h = 0.0f;
                size_t c = i;
                for (size_t k = i; k <= j; ++k) {
                    h += got[k].height;
                    if (std::abs(got[k].s - 0.5f * (s0 + s1)) < std::abs(got[c].s - 0.5f * (s0 + s1))) c = k;
                }
                ce.height = h / static_cast<float>(j - i + 1);
                ce.stand  = got[c].feet;
                edges.push_back(ce);
                i = j + 1;
            }
        }
    }
    return edges;
}

LevelBox ClimbEdgeMark(const ClimbEdge& e) {
    LevelBox        m;
    const glm::vec3 x   = SafeNormalize(e.b - e.a, glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::vec3 z   = e.normal;
    const glm::vec3 y   = glm::cross(z, x);
    m.rot               = glm::normalize(glm::quat_cast(glm::mat3(x, y, z)));
    m.center            = 0.5f * (e.a + e.b) + e.normal * 0.006f - kUp * 0.035f;
    m.half              = {0.5f * glm::length(e.b - e.a), 0.035f, 0.004f};
    m.collide           = false;
    m.climbable         = false;
    m.surface           = Surface::Paint;
    switch (e.kind) {
        case static_cast<int>(TraverseKind::Hurdle): m.color = {0.25f, 0.80f, 0.30f}; break;
        case static_cast<int>(TraverseKind::Climb): m.color = {0.95f, 0.45f, 0.10f}; break;
        default: m.color = {0.95f, 0.80f, 0.15f}; break;
    }
    return m;
}

}  // namespace loco
