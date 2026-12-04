// The archipelago as a level (world/Islands.h): what stands on the map made of boxes. The ground,
// the water, the roads' asphalt on land and the plants are drawn from the map itself
// (app/IslandsRender); the boxes are what a box is good for: bridges, buildings, quays, piles.
#include <algorithm>
#include <cmath>

#include "world/Islands.h"

namespace loco {

namespace {

struct Rng {
    uint32_t s;
    float    operator()() {
        s ^= s << 13, s ^= s >> 17, s ^= s << 5;
        return static_cast<float>(s & 0xffffffU) / 16777216.0f;
    }
    float Range(float a, float b) { return a + (b - a) * (*this)(); }
};

inline float Smooth(float a, float b, float x) {
    const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

// A box laid from p0 to p1 (the middle of its top face at each end), `halfWidth` across, `thick` deep.
glm::quat AlongQuat(const glm::vec3& dir) {
    const float yaw   = std::atan2(dir.x, dir.z);
    const float pitch = -std::asin(std::clamp(dir.y, -1.0f, 1.0f));
    return YawQuat(yaw) * glm::angleAxis(pitch, glm::vec3(1.0f, 0.0f, 0.0f));
}

struct Kit {
    Level& L;
    LevelBox& Box(const glm::vec3& c, const glm::vec3& half, const glm::vec3& color, Surface s, const glm::quat& rot, bool collide) {
        LevelBox b;
        b.center = c, b.half = half, b.rot = rot, b.color = color, b.surface = s, b.collide = collide;
        L.boxes.push_back(b);
        return L.boxes.back();
    }
    // Along a line: from a to b, its top's middle `up` over the line, `side` to the right of it.
    LevelBox& Along(const glm::vec3& a, const glm::vec3& b, float halfWidth, float thick, float side, float up, const glm::vec3& color, Surface s, bool collide,
                    float extend = 0.0f) {
        const glm::vec3 d     = b - a;
        const float     len   = glm::length(d);
        const glm::vec3 dir   = d / std::max(len, 1e-4f);
        const glm::quat q     = AlongQuat(dir);
        const glm::vec3 right = q * glm::vec3(-1.0f, 0.0f, 0.0f);  // (+z forward, so -x is the right hand)
        const glm::vec3 upv   = q * glm::vec3(0.0f, 1.0f, 0.0f);
        const glm::vec3 c     = 0.5f * (a + b) + right * side + upv * (up - 0.5f * thick);
        return Box(c, {halfWidth, 0.5f * thick, 0.5f * len + extend}, color, s, q, collide);
    }
    LevelBox& Post(const glm::vec3& foot, float radius, float height, const glm::vec3& color, Surface s, bool collide) {
        LevelBox& b = Box(foot + glm::vec3(0.0f, 0.5f * height, 0.0f), {radius, 0.5f * height, radius}, color, s, kQuatIdentity, collide);
        b.shape     = BoxShape::Cylinder;
        if (!collide) b.shade = true;
        return b;
    }
};

const glm::vec3 kConcrete{0.66f, 0.65f, 0.62f}, kConcreteDark{0.50f, 0.49f, 0.47f}, kAsphalt{0.115f, 0.115f, 0.12f};
const glm::vec3 kLineWhite{0.80f, 0.80f, 0.77f}, kLineYellow{0.80f, 0.60f, 0.10f}, kSteel{0.30f, 0.31f, 0.32f};
const glm::vec3 kWoodPier{0.46f, 0.36f, 0.26f}, kWoodPole{0.33f, 0.25f, 0.17f};

// The way along a bridge: its deck's height at s metres from a (a hump where boats pass under).
struct BridgeProfile {
    glm::vec3 a, b;
    float     len, cruise, ramp, humpAt = -1.0f, hump = 0.0f, humpHalf = 160.0f;
    float     Y(float s) const {
        const float base = glm::mix(a.y, b.y, s / len);
        float       y    = glm::mix(base, std::max(base, cruise), Smooth(0.0f, ramp, s) * Smooth(0.0f, ramp, len - s));
        if (humpAt >= 0.0f) {
            const float u = std::clamp(1.0f - std::abs(s - humpAt) / humpHalf, 0.0f, 1.0f);
            y += hump * u * u * (3.0f - 2.0f * u);
        }
        return y;
    }
    glm::vec3 At(float s) const {
        const glm::vec3 p = glm::mix(a, b, s / len);
        return {p.x, Y(s), p.z};
    }
};

void Bridges(Kit& k, const IslandMap& m) {
    for (const IslandBridge& br : m.bridges) {
        BridgeProfile pr;
        // A stretch into the land at each end, over the road there.
        const glm::vec3 along = glm::normalize(glm::vec3(br.b.x - br.a.x, 0.0f, br.b.z - br.a.z));
        pr.a      = br.a - along * 6.0f;
        pr.b      = br.b + along * 6.0f;
        pr.a.y    = br.a.y + 0.05f, pr.b.y = br.b.y + 0.05f;
        pr.len    = glm::length(glm::vec2(pr.b.x - pr.a.x, pr.b.z - pr.a.z));
        pr.cruise = br.old ? 2.4f : 4.6f;
        pr.ramp   = std::min(br.old ? 30.0f : 80.0f, 0.3f * pr.len);
        // Where the channel crosses it: the deck rises for the boats.
        if (!br.old && m.channel.size() >= 2) {
            float best = 1e9f;
            for (float s = 0.0f; s <= pr.len; s += 8.0f) {
                const glm::vec3 p = glm::mix(pr.a, pr.b, s / pr.len);
                for (size_t i = 0; i + 1 < m.channel.size(); ++i) {
                    const glm::vec2 A = m.channel[i], B = m.channel[i + 1], P{p.x, p.z};
                    const glm::vec2 ab = B - A;
                    const float     t  = std::clamp(glm::dot(P - A, ab) / glm::dot(ab, ab), 0.0f, 1.0f);
                    const float     d  = glm::length(P - (A + ab * t));
                    if (d < best) best = d, pr.humpAt = s;
                }
            }
            if (best > 40.0f || pr.humpAt < 200.0f || pr.humpAt > pr.len - 200.0f) pr.humpAt = -1.0f;
            else pr.hump = 9.0f;
        }
        const float     piece = br.old ? 15.0f : 24.0f;
        const int       n     = std::max(1, static_cast<int>(std::ceil(pr.len / piece)));
        const float     hw    = 0.5f * br.width;
        for (int i = 0; i < n; ++i) {
            const float     s0 = pr.len * static_cast<float>(i) / static_cast<float>(n), s1 = pr.len * static_cast<float>(i + 1) / static_cast<float>(n);
            const glm::vec3 p0 = pr.At(s0), p1 = pr.At(s1);
            // The road (asphalt, what wheels run on), the girder under it, the parapets.
            k.Along(p0, p1, hw - 0.5f, 0.35f, 0.0f, 0.0f, kAsphalt, Surface::Asphalt, true, 0.02f).friction = 0.9f;
            k.Along(p0, p1, hw, br.old ? 0.6f : 1.3f, 0.0f, -0.3f, br.old ? kConcreteDark : kConcrete, Surface::Cast, false, 0.02f).shade = true;
            for (float side : {-1.0f, 1.0f}) {
                LevelBox& w = k.Along(p0, p1, br.old ? 0.18f : 0.25f, br.old ? 0.75f : 0.95f, side * (hw - (br.old ? 0.18f : 0.25f)), br.old ? 0.75f : 0.95f,
                                      br.old ? kConcreteDark * 1.1f : kConcrete * 1.05f, Surface::Cast, true, 0.01f);
                w.climbable = false;
                // The edge line.
                k.Along(p0, p1, 0.07f, 0.02f, side * (hw - 1.15f), 0.012f, kLineWhite, Surface::Paint, false);
            }
            if (!br.old) {
                k.Along(p0, p1, 0.06f, 0.02f, -0.12f, 0.012f, kLineYellow, Surface::Paint, false);
                k.Along(p0, p1, 0.06f, 0.02f, 0.12f, 0.012f, kLineYellow, Surface::Paint, false);
            }
            // A pier under each joint where there is water under it.
            if (i == 0) continue;
            const float sea = m.Height(p0.x, p0.z);
            if (sea > 0.2f) continue;
            const glm::vec3 right{-along.z, 0.0f, along.x};
            const float     under = p0.y - (br.old ? 0.65f : 1.65f);
            if (br.old) {
                LevelBox& wall = k.Box({p0.x, 0.5f * (under + sea - 0.5f), p0.z}, {hw * 0.85f, 0.5f * (under - sea + 0.5f), 0.45f}, kConcreteDark, Surface::Cast,
                                       YawQuat(std::atan2(along.x, along.z)), false);
                wall.shade = true;
            } else {
                for (float side : {-1.0f, 1.0f}) k.Post(glm::vec3(p0.x, sea - 0.5f, p0.z) + right * (side * hw * 0.42f), 0.62f, under - sea + 0.5f, kConcrete * 0.95f, Surface::Cast, false);
                k.Box({p0.x, under - 0.45f, p0.z}, {hw * 0.75f, 0.45f, 0.7f}, kConcrete * 0.92f, Surface::Cast, YawQuat(std::atan2(along.x, along.z)), false).shade = true;
            }
        }
        // Lamps along the highway's bridges (by day: a pole, an arm, a head).
        if (!br.old) {
            const glm::vec3 right{-along.z, 0.0f, along.x};
            int             count = 0;
            for (float s = 40.0f; s < pr.len - 40.0f; s += 64.0f, ++count) {
                const float     side = count % 2 ? 1.0f : -1.0f;
                const glm::vec3 base = pr.At(s) + right * (side * (hw - 0.25f)) + glm::vec3(0.0f, 0.95f, 0.0f);
                k.Post(base, 0.09f, 9.0f, kSteel, Surface::Metal, false);
                const glm::vec3 arm = base + glm::vec3(0.0f, 9.0f, 0.0f) - right * (side * 1.1f);
                k.Box(arm, glm::vec3(0.05f, 0.05f, 0.05f) + glm::abs(right) * 1.05f, kSteel, Surface::Metal, kQuatIdentity, false).shade = true;
                k.Box(arm - right * (side * 1.0f) - glm::vec3(0.0f, 0.08f, 0.0f), glm::vec3(0.16f, 0.07f, 0.16f) + glm::abs(right) * 0.2f, kSteel * 1.3f, Surface::Metal,
                      kQuatIdentity, false)
                    .shade = true;
            }
        }
    }
}

void Roads(Kit& k, const IslandMap& m) {
    for (const IslandRoad& r : m.roads) {
        const float hw = 0.5f * r.width;
        for (size_t i = 0; i + 1 < r.pts.size(); i += 2) {
            const size_t    j  = std::min(i + 2, r.pts.size() - 1);
            const glm::vec3 p0 = r.pts[i] + glm::vec3(0.0f, 0.06f, 0.0f), p1 = r.pts[j] + glm::vec3(0.0f, 0.06f, 0.0f);
            k.Along(p0, p1, hw, 0.7f, 0.0f, 0.0f, kAsphalt, Surface::Asphalt, true, 0.25f).friction = 0.9f;
            if (r.highway) {
                for (float side : {-1.0f, 1.0f}) k.Along(p0, p1, 0.07f, 0.02f, side * (hw - 0.6f), 0.012f, kLineWhite, Surface::Paint, false, 0.02f);
                k.Along(p0, p1, 0.06f, 0.02f, -0.12f, 0.012f, kLineYellow, Surface::Paint, false, 0.02f);
                k.Along(p0, p1, 0.06f, 0.02f, 0.12f, 0.012f, kLineYellow, Surface::Paint, false, 0.02f);
            } else if ((i / 2) % 2 == 0) {
                k.Along(p0, p1, 0.06f, 0.02f, 0.0f, 0.012f, kLineWhite * 0.95f, Surface::Paint, false, -1.5f);  // dashed down the middle
            }
        }
    }
}

// Poles and the wires between them, along the highway on land.
void PowerLine(Kit& k, const IslandMap& m) {
    for (const IslandRoad& r : m.roads) {
        if (!r.highway || r.pts.size() < 2) continue;
        std::vector<glm::vec3> poles;
        float                  carried = 30.0f;
        for (size_t i = 0; i + 1 < r.pts.size(); ++i) {
            const glm::vec3 a = r.pts[i], b = r.pts[i + 1];
            const float     l = glm::length(b - a);
            carried += l;
            if (carried < 48.0f) continue;
            carried = 0.0f;
            const glm::vec3 dir = (b - a) / std::max(l, 1e-3f);
            const glm::vec3 right{-dir.z, 0.0f, dir.x};
            glm::vec3       p = a + right * (0.5f * r.width + 5.5f);
            p.y               = m.Height(p.x, p.z);
            if (p.y < 0.4f) continue;
            poles.push_back(p);
            k.Post(p - glm::vec3(0.0f, 0.5f, 0.0f), 0.14f, 10.5f, kWoodPole, Surface::Grain, false);
            k.Box(p + glm::vec3(0.0f, 9.2f, 0.0f), glm::vec3(0.06f, 0.06f, 0.06f) + glm::abs(right) * 1.15f, kWoodPole, Surface::Grain, kQuatIdentity, false).shade = true;
        }
        for (size_t i = 0; i + 1 < poles.size(); ++i) {
            const glm::vec3 a = poles[i], b = poles[i + 1];
            if (glm::length(b - a) > 80.0f) continue;
            const glm::vec3 dir = glm::normalize(b - a);
            const glm::vec3 right{-dir.z, 0.0f, dir.x};
            for (float side : {-1.0f, 0.0f, 1.0f}) {
                const glm::vec3 o = right * (side * 1.0f) + glm::vec3(0.0f, side == 0.0f ? 10.0f : 9.32f, 0.0f);
                k.Along(a + o, b + o, 0.012f, 0.024f, 0.0f, 0.0f, glm::vec3(0.05f), Surface::Metal, false);
            }
        }
    }
}

void Town(Kit& k, const IslandMap& m, float density, Rng& rng) {
    static const glm::vec3 kWalls[] = {{0.93f, 0.82f, 0.62f}, {0.95f, 0.74f, 0.68f}, {0.70f, 0.86f, 0.85f}, {0.97f, 0.95f, 0.88f}, {0.80f, 0.88f, 0.72f},
                                       {0.96f, 0.88f, 0.70f}, {0.76f, 0.81f, 0.92f}, {0.98f, 0.97f, 0.94f}, {0.90f, 0.70f, 0.55f}};
    static const glm::vec3 kAwnings[] = {{0.10f, 0.45f, 0.55f}, {0.70f, 0.18f, 0.16f}, {0.20f, 0.50f, 0.30f}, {0.85f, 0.65f, 0.20f}};
    const float            street = 96.0f;
    const glm::vec2        T      = m.townCentre;
    auto                   world  = [&](const glm::vec2& local) { const float c = std::cos(m.townAngle), s = std::sin(m.townAngle); return T + glm::vec2(c * local.x - s * local.y, s * local.x + c * local.y); };
    const float            yaw0   = -m.townAngle;  // a building's local x along the town's x
    // A building: footprint centre (town frame), w along x, d along y (town frame), its street side.
    auto building = [&](glm::vec2 c, float w, float d, glm::vec2 streetDir) {
        const glm::vec2 corners[4] = {c + glm::vec2(-w, -d) * 0.5f, c + glm::vec2(w, -d) * 0.5f, c + glm::vec2(-w, d) * 0.5f, c + glm::vec2(w, d) * 0.5f};
        float           lo = 1e9f, hi = -1e9f;
        for (const glm::vec2& q : corners) {
            const glm::vec2 p = world(q);
            if (m.LandMetres(p.x, p.y) < 30.0f) return;
            const float h = m.Height(p.x, p.y);
            if (h < 0.9f) return;
            lo = std::min(lo, h), hi = std::max(hi, h);
            if (m.RoadDistance(p.x, p.y) < 1.0f) return;
        }
        if (hi - lo > 2.5f) return;
        const float     centre = glm::length(c) / (3.0f * street);
        const int       floors = std::clamp(1 + static_cast<int>(rng() * (centre < 0.45f ? 3.2f : 2.2f)), 1, 4);
        const float     storey = 3.3f, top = hi + 0.15f + storey * static_cast<float>(floors);
        const glm::vec3 wall   = kWalls[static_cast<size_t>(rng() * 8.99f)];
        const glm::vec2 wc     = world(c);
        const glm::quat q      = YawQuat(yaw0);
        const float     base   = lo - 0.6f;
        k.Box({wc.x, 0.5f * (base + top), wc.y}, {0.5f * w, 0.5f * (top - base), 0.5f * d}, wall, Surface::Plaster, q, true);
        // The roof's edge (a cornice), a parapet's thickness over the walls.
        k.Box({wc.x, top + 0.25f, wc.y}, {0.5f * w + 0.18f, 0.25f, 0.5f * d + 0.18f}, glm::mix(wall, glm::vec3(0.95f), 0.6f), Surface::Cast, q, false).shade = true;
        if (rng() < 0.5f) {  // something on the roof: a water tank, an air conditioner
            const glm::vec2 o = world(c + glm::vec2(rng.Range(-0.25f, 0.25f) * w, rng.Range(-0.25f, 0.25f) * d));
            k.Box({o.x, top + 0.5f + 0.5f, o.y}, {0.7f, 0.5f, 0.6f}, glm::vec3(0.75f), Surface::Metal, q, false).shade = true;
        }
        // The windows of each face, floor by floor, and a door on the street's.
        const glm::vec3 glass{0.05f, 0.07f, 0.09f}, sill = glm::mix(wall, glm::vec3(1.0f), 0.7f);
        for (int face = 0; face < 4; ++face) {
            const glm::vec2 n    = face == 0 ? glm::vec2(0, -1) : face == 1 ? glm::vec2(0, 1) : face == 2 ? glm::vec2(-1, 0) : glm::vec2(1, 0);
            const float     span = face < 2 ? w : d, depth = face < 2 ? d : w;
            const glm::vec2 t{-n.y, n.x};
            const int       count = std::max(1, static_cast<int>((span - 2.0f) / 3.4f));
            const bool      front = glm::dot(n, streetDir) > 0.7f;
            for (int f = 0; f < floors; ++f) {
                const float y = hi + 0.15f + storey * static_cast<float>(f) + 1.65f;
                for (int i = 0; i < count; ++i) {
                    const float along = (static_cast<float>(i) + 0.5f) / static_cast<float>(count) * (span - 2.0f) - 0.5f * (span - 2.0f);
                    if (front && f == 0 && i == count / 2) {  // the door
                        const glm::vec2 p = world(c + n * (0.5f * depth + 0.03f) + t * along);
                        const glm::vec3 half = face < 2 ? glm::vec3(0.6f, 1.15f, 0.05f) : glm::vec3(0.05f, 1.15f, 0.6f);
                        k.Box({p.x, hi + 0.15f + 1.15f, p.y}, half, {0.22f, 0.15f, 0.10f}, Surface::Grain, q, false);
                        if (rng() < 0.45f) {
                            const glm::vec2 a = world(c + n * (0.5f * depth + 0.7f) + t * along);
                            const glm::vec3 ah = face < 2 ? glm::vec3(1.6f, 0.06f, 0.7f) : glm::vec3(0.7f, 0.06f, 1.6f);
                            k.Box({a.x, hi + 0.15f + 2.7f, a.y}, ah, kAwnings[static_cast<size_t>(rng() * 3.99f)], Surface::Fabric, q, false).shade = true;
                        }
                        continue;
                    }
                    const glm::vec2 p    = world(c + n * (0.5f * depth + 0.03f) + t * along);
                    const glm::vec3 half = face < 2 ? glm::vec3(0.55f, 0.72f, 0.05f) : glm::vec3(0.05f, 0.72f, 0.55f);
                    LevelBox&       g    = k.Box({p.x, y, p.y}, half, glass, Surface::Paint, q, false);
                    g.roughness          = 0.08f, g.metallic = 0.0f;
                    const glm::vec2 s    = world(c + n * (0.5f * depth + 0.09f) + t * along);
                    const glm::vec3 sh   = face < 2 ? glm::vec3(0.68f, 0.05f, 0.1f) : glm::vec3(0.1f, 0.05f, 0.68f);
                    k.Box({s.x, y - 0.78f, s.y}, sh, sill, Surface::Cast, q, false);
                }
            }
        }
    };
    const float keep = std::min(1.0f, 0.88f * std::max(density, 0.15f));
    for (int bx = -3; bx < 3; ++bx) {
        for (int bz = -3; bz < 3; ++bz) {
            const glm::vec2 c{(static_cast<float>(bx) + 0.5f) * street, (static_cast<float>(bz) + 0.5f) * street};
            const float     inner = 0.5f * street - 3.5f - 3.0f;  // the street's half and a pavement
            if (rng() < 0.08f) continue;                           // a square, a car park: open ground
            // Along the two sides facing z (full length), then the two facing x (between them).
            for (int side = 0; side < 4; ++side) {
                const bool      zSide = side < 2;
                const float     sgn   = side % 2 ? 1.0f : -1.0f;
                const glm::vec2 out   = zSide ? glm::vec2(0.0f, sgn) : glm::vec2(sgn, 0.0f);
                float           a     = zSide ? -inner : -inner + 19.0f;
                const float     end   = zSide ? inner : inner - 19.0f;
                while (a < end - 8.0f) {
                    const float w = std::min(rng.Range(11.0f, 21.0f), end - a), d = rng.Range(12.0f, 17.0f);
                    if (w < 8.0f) break;
                    const float     mid = a + 0.5f * w;
                    const glm::vec2 at  = c + out * (inner - 0.5f * d) + (zSide ? glm::vec2(mid, 0.0f) : glm::vec2(0.0f, mid));
                    if (rng() < keep) {
                        if (zSide) building(at, w - 1.2f, d, out);
                        else building(at, d, w - 1.2f, out);
                    }
                    a += w;
                }
            }
        }
    }
}

void Harbour(Kit& k, const IslandMap& m) {
    const glm::vec2 dir = m.marinaDir, side{dir.y, -dir.x};
    const float     yaw = std::atan2(dir.x, dir.y);
    const glm::quat q   = YawQuat(yaw);
    // The quay: a concrete edge along the shore.
    {
        const glm::vec2 c   = m.marina - dir * 5.0f;
        const float     sea = std::min(m.Height(c.x, c.y), -1.0f);
        for (int piece = -1; piece <= 1; ++piece) {  // (in pieces: no solid box longer than 36 m)
            const glm::vec2 pc = c + side * (25.4f * static_cast<float>(piece));
            k.Box({pc.x, 0.5f * (1.35f + sea - 1.0f), pc.y}, {12.7f, 0.5f * (1.35f - sea + 1.0f), 7.0f}, kConcrete * 0.92f, Surface::Cast, q, true);
        }
        for (int i = -6; i <= 6; ++i) {  // bollards
            const glm::vec2 b = c + dir * 6.4f + side * (static_cast<float>(i) * 5.5f);
            k.Post({b.x, 1.35f, b.y}, 0.16f, 0.5f, glm::vec3(0.12f), Surface::Metal, false);
        }
    }
    // The pier: out from the quay, fingers to each side, the boats tied between them.
    const float     length = 92.0f, deckY = 1.15f;
    for (float s = 2.0f; s < length; s += 12.0f) {
        const glm::vec2 a = m.marina + dir * s, b = m.marina + dir * std::min(s + 12.0f, length);
        k.Along({a.x, deckY, a.y}, {b.x, deckY, b.y}, 1.5f, 0.18f, 0.0f, 0.0f, kWoodPier, Surface::Grain, true, 0.01f);
    }
    for (float s = 4.0f; s < length; s += 4.0f) {
        for (float sd : {-1.0f, 1.0f}) {
            const glm::vec2 p   = m.marina + dir * s + side * (sd * 1.55f);
            const float     sea = m.Height(p.x, p.y);
            k.Post({p.x, sea - 0.3f, p.y}, 0.13f, deckY + 0.55f - sea + 0.3f, kWoodPole, Surface::Grain, false);
        }
    }
    for (int i = 0; i < 6; ++i) {
        const float s = 21.0f + 14.0f * static_cast<float>(i);
        if (s > length - 4.0f) break;
        for (float sd : {-1.0f, 1.0f}) {
            const glm::vec2 a = m.marina + dir * s + side * (sd * 1.5f), b = a + side * (sd * 9.0f);
            k.Along({a.x, deckY, a.y}, {b.x, deckY, b.y}, 0.7f, 0.16f, 0.0f, 0.0f, kWoodPier, Surface::Grain, true, 0.01f);
            const float sea = m.Height(b.x, b.y);
            k.Post({b.x, sea - 0.3f, b.y}, 0.12f, deckY + 0.5f - sea + 0.3f, kWoodPole, Surface::Grain, false);
        }
    }
    (void)q;
}

void Lighthouse(Kit& k, const IslandMap& m) {
    const glm::vec2 p = m.lighthouse;
    const float     h = m.Height(p.x, p.y);
    if (h < 0.3f) return;
    const glm::vec3 white{0.92f, 0.91f, 0.88f}, red{0.68f, 0.10f, 0.08f};
    const glm::vec3 foot{p.x, h - 0.5f, p.y};
    k.Box(foot + glm::vec3(0.0f, 0.6f, 0.0f), {4.2f, 0.6f, 4.2f}, kConcrete, Surface::Cast, kQuatIdentity, true);  // the plinth
    for (int i = 0; i < 6; ++i) {  // the tower in bands, a little narrower as it rises
        const float y0 = 1.2f + 4.0f * static_cast<float>(i), r = 2.5f - 0.12f * static_cast<float>(i);
        LevelBox&   b  = k.Post(foot + glm::vec3(0.0f, y0, 0.0f), r, 4.0f, i % 2 ? red : white, Surface::Plaster, i == 0);
        b.shade        = true;
    }
    k.Post(foot + glm::vec3(0.0f, 25.2f, 0.0f), 2.6f, 0.3f, glm::vec3(0.15f), Surface::Metal, false);  // the gallery
    LevelBox& lantern = k.Post(foot + glm::vec3(0.0f, 25.5f, 0.0f), 1.3f, 2.4f, glm::vec3(0.08f, 0.1f, 0.1f), Surface::Paint, false);
    lantern.roughness = 0.05f, lantern.metallic = 0.0f;
    k.Post(foot + glm::vec3(0.0f, 27.9f, 0.0f), 1.5f, 0.5f, red * 0.7f, Surface::Metal, false);
    // The keeper's house beside it.
    const glm::vec2 hp = p + glm::normalize(m.townCentre - p) * 12.0f;
    const float     hh = m.Height(hp.x, hp.y);
    k.Box({hp.x, hh + 1.6f, hp.y}, {4.5f, 2.2f, 3.5f}, white, Surface::Plaster, YawQuat(0.4f), true);
    k.Box({hp.x, hh + 3.95f, hp.y}, {4.8f, 0.2f, 3.8f}, red * 0.8f, Surface::Cast, YawQuat(0.4f), false).shade = true;
}

// The channel's marks: red to one hand, green to the other, a pile each with a board on top.
void ChannelMarks(Kit& k, const IslandMap& m) {
    float carried = 0.0f;
    for (size_t i = 0; i + 1 < m.channel.size(); ++i) {
        const glm::vec2 a = m.channel[i], b = m.channel[i + 1];
        const float     l = glm::length(b - a);
        const glm::vec2 dir = (b - a) / std::max(l, 1e-3f), n{-dir.y, dir.x};
        for (float s = 0.0f; s < l; s += 20.0f) {
            carried += 20.0f;
            if (carried < 230.0f) continue;
            carried = 0.0f;
            for (float side : {-1.0f, 1.0f}) {
                const glm::vec2 p   = a + dir * s + n * (side * 36.0f);
                const float     sea = m.Height(p.x, p.y);
                if (sea > -0.8f || sea < -14.0f) continue;
                const glm::vec3 col = side > 0.0f ? glm::vec3(0.72f, 0.07f, 0.05f) : glm::vec3(0.05f, 0.46f, 0.18f);
                k.Post({p.x, sea - 0.3f, p.y}, 0.16f, 4.8f - sea, kWoodPole * 0.9f, Surface::Grain, false);
                k.Box({p.x, 4.3f, p.y}, {0.5f, 0.5f, 0.04f}, col, Surface::Paint, YawQuat(std::atan2(dir.x, dir.y)), false).shade = true;
            }
        }
    }
}

}  // namespace

Level BuildIslandsLevel() { return BuildIslandsLevel(IslandParams::FromEnv()); }

Level BuildIslandsLevel(const IslandParams& p) {
    Level L;
    L.finished = true;
    auto  map  = IslandMap::Make(p);
    const IslandMap& m = *map;
    {
        LevelZone zone{"islands", {-m.half - 4000.0f, -80.0f, -m.half - 4000.0f}, {m.half + 4000.0f, 5000.0f, m.half + 4000.0f}};
        zone.bands      = false;
        zone.openSky    = true;
        // A sea haze: thin, lying low, summed out to the horizon.
        zone.fogDensity = 0.00009f;
        zone.fogFalloff = 0.0012f;
        zone.fogBase    = 0.0f;
        zone.fogFar     = 22000.0f;
        L.zones.push_back(zone);
        LevelClouds c;  // trade-wind cumulus
        c.min.y    = 1000.0f;
        c.max.y    = 2200.0f;
        c.coverage = 0.40f;
        c.wind     = {7.0f, 0.0f, 2.0f};
        L.clouds.push_back(c);
    }
    Kit k{L};
    Rng rng{p.seed * 747796405u + 2891336453u};
    Roads(k, m);
    Bridges(k, m);
    PowerLine(k, m);
    Town(k, m, p.density, rng);
    Harbour(k, m);
    Lighthouse(k, m);
    ChannelMarks(k, m);

    // ---- Where one starts, and the named spots ----
    auto ground = [&](const glm::vec2& q) { return glm::vec3(q.x, m.Height(q.x, q.y), q.y); };
    {
        // The street nearest the harbour, facing the water.
        glm::vec3 best{0.0f};
        glm::vec3 dir{0.0f, 0.0f, 1.0f};
        float     bestD = 1e9f;
        for (const IslandRoad& r : m.roads) {
            if (r.highway) continue;
            for (size_t i = 0; i + 1 < r.pts.size(); ++i) {
                const float d = glm::length(glm::vec2(r.pts[i].x, r.pts[i].z) - m.marina);
                if (d < bestD) bestD = d, best = r.pts[i], dir = glm::normalize(r.pts[i + 1] - r.pts[i]);
            }
        }
        if (bestD > 1e8f) best = ground(m.townCentre);
        L.playerSpawn = best + glm::vec3(0.0f, 0.1f, 0.0f);
        L.playerYaw   = std::atan2(m.marina.x - best.x, m.marina.y - best.z);
        L.markers.push_back({"spawn", L.playerSpawn, L.playerYaw});
        // Cars parked along that street, ahead of where one starts.
        const glm::vec3 right{-dir.z, 0.0f, dir.x};
        const char*     cars[] = {"sports", "pickup", "hatchback"};
        for (int i = 0; i < 3; ++i) {
            const glm::vec3 at = best + dir * (9.0f + 8.0f * static_cast<float>(i)) + right * 2.1f;
            L.cars.push_back({cars[i], {at.x, m.Height(at.x, at.z) + 0.08f, at.z}, std::atan2(dir.x, dir.z)});
        }
    }
    L.markers.push_back({"ilhas_cidade", ground(m.townCentre) + glm::vec3(0.0f, 0.1f, 0.0f), m.townAngle});
    L.markers.push_back({"ilhas_marina", glm::vec3(m.marina.x + m.marinaDir.x * 10.0f, 1.25f, m.marina.y + m.marinaDir.y * 10.0f), std::atan2(m.marinaDir.x, m.marinaDir.y)});
    {
        // A beach on the ocean side of a key in the middle of the chain.
        const IslandInfo* key = nullptr;
        int               keys = 0;
        for (const IslandInfo& i : m.islands) keys += i.kind == IslandKind::Key;
        int seen = 0;
        for (const IslandInfo& i : m.islands) {
            if (i.kind != IslandKind::Key) continue;
            if (seen++ == keys / 2) key = &i;
        }
        if (key) {
            const float sgn  = m.Coarse(m.sideField, key->c.x, key->c.y);
            glm::vec2   step = glm::vec2(0.0f);
            // Towards the ocean: the side field grows that way.
            const float e  = 16.0f;
            glm::vec2   gr = {m.Coarse(m.sideField, key->c.x + e, key->c.y) - m.Coarse(m.sideField, key->c.x - e, key->c.y),
                              m.Coarse(m.sideField, key->c.x, key->c.y + e) - m.Coarse(m.sideField, key->c.x, key->c.y - e)};
            step           = glm::length(gr) > 1e-4f ? glm::normalize(gr) : glm::vec2(1.0f, 0.0f);
            (void)sgn;
            glm::vec2 q = key->c;
            for (int i = 0; i < 400 && m.LandMetres(q.x, q.y) > 7.0f; ++i) q += step * 2.0f;
            L.markers.push_back({"ilhas_praia", ground(q) + glm::vec3(0.0f, 0.1f, 0.0f), std::atan2(step.x, step.y)});
        }
    }
    {
        const IslandBridge* longest = nullptr;
        for (const IslandBridge& b : m.bridges) {
            if (!b.old && (!longest || glm::length(b.b - b.a) > glm::length(longest->b - longest->a))) longest = &b;
        }
        if (longest) {
            // On the deck, in the right lane, a quarter of the way along (before the hump).
            const glm::vec3 along = glm::normalize(glm::vec3(longest->b.x - longest->a.x, 0.0f, longest->b.z - longest->a.z));
            const glm::vec3 p     = glm::mix(longest->a, longest->b, 0.25f) + glm::vec3(-along.z, 0.0f, along.x) * 2.0f;
            L.markers.push_back({"ilhas_ponte", {p.x, 4.6f + 0.15f, p.z}, std::atan2(along.x, along.z)});
        }
    }
    {
        const glm::vec2 q = m.lighthouse + glm::normalize(m.townCentre - m.lighthouse) * 22.0f;
        L.markers.push_back({"ilhas_farol", ground(q) + glm::vec3(0.0f, 0.1f, 0.0f), std::atan2(m.lighthouse.x - q.x, m.lighthouse.y - q.y)});
    }
    L.islands = map;
    return L;
}

}  // namespace loco
