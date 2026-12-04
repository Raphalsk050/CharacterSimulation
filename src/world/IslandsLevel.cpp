// The archipelago as a level (world/Islands.h): what stands on the map made of boxes. The ground,
// the water, the roads' asphalt on land and the plants are drawn from the map itself
// (app/IslandsRender); the boxes are what a box is good for: bridges, the lighthouse, piles.
#include <algorithm>
#include <cmath>

#include "world/Islands.h"

namespace loco {

namespace {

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
const glm::vec3 kWoodPole{0.33f, 0.25f, 0.17f};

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
    const glm::vec2 hp = p + glm::normalize(m.mainCentre - p) * 12.0f;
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
    Roads(k, m);
    Bridges(k, m);
    PowerLine(k, m);
    Lighthouse(k, m);
    ChannelMarks(k, m);

    // ---- Where one starts, and the named spots ----
    auto ground = [&](const glm::vec2& q) { return glm::vec3(q.x, m.Height(q.x, q.y), q.y); };
    {
        // On the highway where it starts, in the big island's forest, facing along it.
        glm::vec3 best = ground(m.mainCentre);
        glm::vec3 dir{0.0f, 0.0f, 1.0f};
        for (const IslandRoad& r : m.roads) {
            if (!r.highway || r.pts.size() < 8) continue;
            best = r.pts[4], dir = glm::normalize(glm::vec3(r.pts[5].x - r.pts[4].x, 0.0f, r.pts[5].z - r.pts[4].z));
            break;
        }
        const glm::vec3 right{-dir.z, 0.0f, dir.x};
        // (on the verge, beside the asphalt)
        best          = best + right * 6.5f;
        best.y        = m.Height(best.x, best.z);
        L.playerSpawn = best + glm::vec3(0.0f, 0.1f, 0.0f);
        L.playerYaw   = std::atan2(dir.x, dir.z);
        L.markers.push_back({"spawn", L.playerSpawn, L.playerYaw});
        // Cars pulled over on the verge ahead of where one starts.
        const char*     cars[] = {"sports", "pickup", "hatchback"};
        for (int i = 0; i < 3; ++i) {
            const glm::vec3 at = best + dir * (9.0f + 8.0f * static_cast<float>(i)) - right * 3.0f;
            L.cars.push_back({cars[i], {at.x, m.Height(at.x, at.z) + 0.08f, at.z}, std::atan2(dir.x, dir.z)});
        }
    }
    {
        // In the forest: off the roads, on firm land, near the big island's middle.
        glm::vec2 q = m.mainCentre;
        for (int ring = 0; ring < 60; ++ring) {
            const float     a = 2.39996f * static_cast<float>(ring), d = 25.0f + 12.0f * static_cast<float>(ring);
            const glm::vec2 c = m.mainCentre + glm::vec2(std::cos(a), std::sin(a)) * d;
            if (m.RoadDistance(c.x, c.y) > 40.0f && m.LandMetres(c.x, c.y) > 60.0f && m.Normal(c.x, c.y).y > 0.95f) {
                q = c;
                break;
            }
        }
        L.markers.push_back({"ilhas_mata", ground(q) + glm::vec3(0.0f, 0.1f, 0.0f), m.mainAngle});
        // The cove: its beach, facing the water.
        glm::vec2 b = m.cove;
        for (int i = 0; i < 200 && m.Height(b.x, b.y) < 0.4f; ++i) b -= m.coveDir * 1.0f;
        L.markers.push_back({"ilhas_enseada", ground(b) + glm::vec3(0.0f, 0.1f, 0.0f), std::atan2(m.coveDir.x, m.coveDir.y)});
    }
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
        const glm::vec2 q = m.lighthouse + glm::normalize(m.mainCentre - m.lighthouse) * 22.0f;
        L.markers.push_back({"ilhas_farol", ground(q) + glm::vec3(0.0f, 0.1f, 0.0f), std::atan2(m.lighthouse.x - q.x, m.lighthouse.y - q.y)});
    }
    L.islands = map;
    return L;
}

}  // namespace loco
