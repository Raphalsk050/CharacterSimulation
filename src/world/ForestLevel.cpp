// The forest: a small wood, about 50 m across, walled in by hills. A trail runs through it from
// the south, where one starts, to a crest at the north, where the hills open on a valley full of
// mist; on the way it passes puddles, crosses a clearing with an old gnarled tree on a knoll, and
// climbs between two boulders. Two spurs leave it: west to a fallen trunk and a root cluster by a
// pool, east to a rocky outcrop round a bigger pool. Trees, shrubs, ferns, grass, rocks and dead
// wood are the nature set's models (assets/nature.json, model.* roles), placed by rules with a
// fixed seed (the same wood every time); the floor is the layered ground, painted where the trail,
// the clearing, the mud and the rocks are.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <string>

#include "world/Level.h"
#include "world/NatureModels.h"

namespace loco {

namespace {

// The ground: x from -48 to 48, z from -48 to 72 (the valley north of the crest), a height every
// quarter metre (a puddle a metre across has its shape).
constexpr float kWest = -48.0f, kSouth = -48.0f, kWidth = 96.0f, kDepth = 120.0f, kStep = 0.25f;
constexpr int   kPaint = 1024;  // the floor's paint, texels a side (LayeredMaterialDesc::size)
// The part one walks in, inside the walls.
constexpr float kPlayX = 26.0f, kPlaySouth = -28.0f, kPlayNorth = 29.0f;

float Smooth(float a, float b, float x) {
    const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

float Hash(int x, int z, int seed) {
    uint32_t h = static_cast<uint32_t>(x) * 374761393u + static_cast<uint32_t>(z) * 668265263u + static_cast<uint32_t>(seed) * 2246822519u;
    h          = (h ^ (h >> 13)) * 1274126177u;
    h ^= h >> 16;
    return static_cast<float>(h & 0xffffffu) / 16777216.0f;
}

// Smooth noise, 0..1, changing over about a unit.
float Noise(float x, float z, int seed) {
    const float fx = std::floor(x), fz = std::floor(z);
    const int   ix = static_cast<int>(fx), iz = static_cast<int>(fz);
    float       u = x - fx, v = z - fz;
    u = u * u * (3.0f - 2.0f * u), v = v * v * (3.0f - 2.0f * v);
    const float a = glm::mix(Hash(ix, iz, seed), Hash(ix + 1, iz, seed), u), b = glm::mix(Hash(ix, iz + 1, seed), Hash(ix + 1, iz + 1, seed), u);
    return glm::mix(a, b, v);
}

float Fbm(float x, float z, int seed, int octaves) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int o = 0; o < octaves; ++o) {
        sum += amp * Noise(x, z, seed + o * 17), norm += amp;
        x *= 2.03f, z *= 2.03f, amp *= 0.5f;
    }
    return sum / norm;
}

struct Rng {
    uint32_t s;
    float    Next() {
        s = s * 1664525u + 1013904223u;
        return static_cast<float>(s >> 8) / 16777216.0f;
    }
    float Range(float a, float b) { return a + (b - a) * Next(); }
    int   Pick(int n) { return std::min(static_cast<int>(Next() * static_cast<float>(n)), n - 1); }
};

// ---- The trail and its spurs: points along a curve through the given ones (Catmull-Rom) ----
struct Path {
    std::vector<glm::vec2> pts;
    float                  width = 1.3f;  // m: half the worn ground across
};

Path Curve(std::initializer_list<glm::vec2> knots, float width) {
    const std::vector<glm::vec2> k(knots);
    Path                         p;
    p.width = width;
    for (size_t i = 0; i + 1 < k.size(); ++i) {
        const glm::vec2 a = k[i > 0 ? i - 1 : i], b = k[i], c = k[i + 1], d = k[i + 2 < k.size() ? i + 2 : i + 1];
        const int       n = std::max(2, static_cast<int>(glm::length(c - b) / 0.5f));
        for (int s = 0; s < n; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(n), t2 = t * t, t3 = t2 * t;
            p.pts.push_back(0.5f * (2.0f * b + (c - a) * t + (2.0f * a - 5.0f * b + 4.0f * c - d) * t2 + (3.0f * b - a - 3.0f * c + d) * t3));
        }
    }
    p.pts.push_back(k.back());
    return p;
}

float DistanceTo(const Path& p, const glm::vec2& q) {
    float best = 1e9f;
    for (size_t i = 0; i + 1 < p.pts.size(); ++i) {
        const glm::vec2 a = p.pts[i], ab = p.pts[i + 1] - a;
        const float     t = std::clamp(glm::dot(q - a, ab) / std::max(glm::dot(ab, ab), 1e-6f), 0.0f, 1.0f);
        best              = std::min(best, glm::length(q - (a + ab * t)));
    }
    return best;
}

// ---- Puddles: a hollow dug in flattened ground, water in it to 5 cm under its rim ----
struct Puddle {
    glm::vec2 c;
    float     rx, rz, yaw, depth;
    int       seed;
};

// How far q is out from the puddle's middle, 1 at its rim (an ellipse with a wavering edge).
float Reach(const Puddle& p, const glm::vec2& q) {
    const glm::vec2 d = q - p.c;
    const float     cs = std::cos(p.yaw), sn = std::sin(p.yaw);
    const glm::vec2 l{cs * d.x + sn * d.y, -sn * d.x + cs * d.y};
    const float     a = std::atan2(l.y, l.x), s = static_cast<float>(p.seed);
    const float     wobble = 1.0f + 0.14f * std::sin(3.0f * a + s) + 0.08f * std::sin(5.0f * a + 2.3f * s) + 0.05f * std::sin(9.0f * a + 0.7f * s);
    return glm::length(glm::vec2(l.x / p.rx, l.y / p.rz)) / wobble;
}

// Half the side of the square its water's box is (the hollow wavers out to 1.27 of its radius).
float PuddleBox(const Puddle& p) { return 1.3f * std::max(p.rx, p.rz); }

const Puddle kPuddles[] = {
    {{-6.6f, -11.6f}, 1.35f, 0.85f, 0.5f, 0.22f, 1},   // on the trail, where it bends
    {{-1.6f, -15.8f}, 0.65f, 0.45f, -0.3f, 0.16f, 2},  // a small one beside it
    {{15.0f, -3.0f}, 2.3f, 1.6f, 0.2f, 0.38f, 3},      // the pool among the eastern rocks
    {{-17.0f, 3.2f}, 1.7f, 1.1f, -0.6f, 0.26f, 4},     // by the fallen trunk, west
    {{-1.2f, 10.5f}, 0.95f, 0.6f, 0.9f, 0.15f, 5},     // at the clearing's edge
    {{7.4f, 17.6f}, 0.75f, 0.5f, 0.2f, 0.14f, 6},      // on the climb, in a rut
};

struct Ground {
    Path trail, west, east;
    Ground()
        : trail(Curve({{2.0f, -30.0f}, {2.0f, -24.0f}, {-2.0f, -18.0f}, {-7.5f, -9.0f}, {-4.0f, 1.0f}, {2.0f, 6.0f}, {7.5f, 13.5f}, {6.5f, 21.0f}, {5.5f, 27.0f}, {5.0f, 34.0f}}, 1.2f)),
          west(Curve({{-5.0f, -3.5f}, {-10.0f, -2.5f}, {-14.5f, -0.5f}, {-17.5f, 1.0f}}, 0.75f)),
          east(Curve({{4.5f, 4.5f}, {8.5f, 2.0f}, {12.5f, -0.5f}}, 0.75f)) {}

    // 0..1: how worn the ground is by feet here (the trail 1, the spurs less), and how far off the
    // trail (m, past its worn edge).
    float Worn(const glm::vec2& q) const {
        const float wobble = 0.55f * (Noise(q.x * 0.6f, q.y * 0.6f, 41) - 0.5f) + 0.25f * (Noise(q.x * 2.1f, q.y * 2.1f, 42) - 0.5f);
        const float width  = trail.width * (0.7f + 0.6f * Noise(q.x * 0.12f, q.y * 0.12f, 43));  // narrow in places, wide at the bends
        // (Worn out to its edge over a wide band: feet stray, and the leaves and the grass come
        // onto it bit by bit, not at a line.)
        const float t = 1.0f - Smooth(0.35f, 1.35f, (DistanceTo(trail, q) + wobble) / width);
        const float w = 0.8f * (1.0f - Smooth(0.5f, 1.2f, (DistanceTo(west, q) + wobble) / west.width));
        const float e = 0.8f * (1.0f - Smooth(0.5f, 1.2f, (DistanceTo(east, q) + wobble) / east.width));
        return std::max(t, std::max(w, e));
    }
    float OffTrail(const glm::vec2& q) const {
        return std::min({DistanceTo(trail, q) - trail.width, DistanceTo(west, q) - west.width, DistanceTo(east, q) - east.width});
    }
    // 0..1: the clearing round (2, 6), its edge wavering.
    static float Clearing(const glm::vec2& q) {
        const glm::vec2 d = q - glm::vec2(2.0f, 6.0f);
        const float     r = glm::length(glm::vec2(d.x / 8.5f, d.y / 7.0f)) + 0.25f * (Noise(q.x * 0.35f, q.y * 0.35f, 7) - 0.5f);
        return 1.0f - Smooth(0.75f, 1.05f, r);
    }

    // The ground before the puddles are dug.
    float Base(const glm::vec2& q, float worn) const {
        const float x = q.x, z = q.y;
        const float clear = Clearing(q);
        float h = 2.4f * (Fbm(x / 26.0f, z / 26.0f, 1, 3) - 0.5f);                 // rise and fall over tens of metres
        h += (1.0f - 0.6f * clear) * 0.45f * (Fbm(x / 6.0f, z / 6.0f, 2, 2) - 0.5f);  // hummocks
        // Bumps a foot catches on, trodden flat wherever feet go even now and then (the worn look
        // fades out over a wider band than the tread does).
        const float trod = std::min(1.0f, 1.6f * worn);
        h += (1.0f - 0.8f * trod) * 0.07f * (Noise(x / 1.3f, z / 1.3f, 3) - 0.5f);
        h += 3.0f * Smooth(-6.0f, 26.0f, z);                                       // up to the crest at the north
        // The old tree's knoll; the trail climbs its side, with the rise to the crest no steeper than
        // 1 in 4 (at 0.9 m it was 0.26 where the trail goes up it).
        h += 0.75f * std::exp(-glm::dot(q - glm::vec2(6.5f, 9.5f), q - glm::vec2(6.5f, 9.5f)) / 20.0f);
        h -= 0.06f * worn;                                                         // the trail worn into it
        // The hills round the wood (west, east, south), and north either side of the gap the trail
        // leaves by; past the crest, in the gap, the ground falls into the valley.
        const float side = std::max(std::abs(x) - 23.0f, -z - 25.0f);
        const float gap  = Smooth(6.0f, 22.0f, std::abs(x - 5.0f));  // 0 in the gap
        const float rim  = std::max(5.0f * Smooth(0.0f, 18.0f, side), 5.5f * Smooth(0.0f, 18.0f, z - 26.0f) * gap);
        h += rim * (0.7f + 0.6f * Fbm(x / 7.0f, z / 7.0f, 5, 3));
        h -= 4.0f * Smooth(28.0f, 50.0f, z) * (1.0f - gap);
        return h;
    }

    float Height(const glm::vec2& q) const {
        const float worn = Worn(q);
        float       h    = Base(q, worn);
        for (const Puddle& p : kPuddles) {
            // Out from its water's box (PuddleBox), in metres; under 0 inside it.
            const float box = std::max(std::abs(q.x - p.c.x), std::abs(q.y - p.c.y)) - PuddleBox(p);
            if (box > 1.2f) continue;
            const float e   = Reach(p, q);
            const float rim = Base(p.c, Worn(p.c));
            h = glm::mix(h, rim, Smooth(1.8f, 1.05f, e));  // flattened round it
            // and nowhere in its water's box lower than its rim (on a slope the ground falls under
            // the water's level a little way off: water stood there on open ground), the bank
            // easing back to the ground over a metre past the box.
            h = glm::mix(h, std::max(h, rim + 0.01f), Smooth(1.2f, 0.0f, box));
            if (e < 1.0f) h -= p.depth * (1.0f - e * e) * (0.9f + 0.2f * Noise(q.x * 3.0f, q.y * 3.0f, p.seed));  // the hollow
        }
        return h;
    }
};

}  // namespace

Level BuildForestLevel() {
    Level L;
    L.finished = true;
    const Ground G;
    // ---- The ground ----
    LevelHeightfield f;
    f.corner  = {kWest, kSouth};
    f.columns = static_cast<int>(kWidth / kStep) + 1;
    f.rows    = static_cast<int>(kDepth / kStep) + 1;
    f.spacing = kStep;
    f.look    = "forest";
    f.heights = std::make_shared<std::vector<float>>(static_cast<size_t>(f.columns * f.rows));
    for (int j = 0; j < f.rows; ++j)
        for (int i = 0; i < f.columns; ++i) {
            const glm::vec2 q{kWest + static_cast<float>(i) * kStep, kSouth + static_cast<float>(j) * kStep};
            (*f.heights)[static_cast<size_t>(j * f.columns + i)] = G.Height(q);
        }
    L.fields.push_back(f);
    const LevelHeightfield& field  = L.fields.back();
    auto                    ground = [&](float x, float z) { return field.Height(x, z); };
    auto                    slope  = [&](float x, float z) {  // the normal's y
        const float dx = (ground(x + 0.3f, z) - ground(x - 0.3f, z)) / 0.6f, dz = (ground(x, z + 0.3f) - ground(x, z - 0.3f)) / 0.6f;
        return 1.0f / std::sqrt(1.0f + dx * dx + dz * dz);
    };
    // ---- The puddles ----
    for (const Puddle& p : kPuddles) {
        WaterVolume w;
        const float r = PuddleBox(p);
        w.min = p.c - glm::vec2(r), w.max = p.c + glm::vec2(r);
        w.level   = G.Base(p.c, G.Worn(p.c)) - 0.05f;
        w.density = 1000.0f;
        w.tint    = {0.80f, 0.70f, 0.52f};  // rain water a little stained by leaves
        w.clarity = 2.5f;
        L.water.push_back(w);
    }
    auto inPuddle = [&](const glm::vec2& q, float margin) {
        for (const Puddle& p : kPuddles)
            if (Reach(p, q) < 1.0f + margin / std::min(p.rx, p.rz)) return true;
        return false;
    };
    // ---- The floor's paint: R the trail, G the clearing's grass, B mud, A rocky ground ----
    {
        auto paint = std::make_shared<std::vector<uint8_t>>(static_cast<size_t>(kPaint * kPaint * 4));
        const glm::vec2 rocky[] = {{15.0f, -3.0f}, {4.0f, 22.5f}, {9.5f, 22.5f}, {-20.0f, -4.5f}};
        for (int j = 0; j < kPaint; ++j)
            for (int i = 0; i < kPaint; ++i) {
                const glm::vec2 q{kWest + (static_cast<float>(i) + 0.5f) / kPaint * kWidth, kSouth + (static_cast<float>(j) + 0.5f) / kPaint * kDepth};
                float           trail = 0.0f, grass = 0.0f, mud = 0.0f, rock = 0.0f;
                if (std::abs(q.x) < 34.0f && q.y > -36.0f && q.y < 40.0f) {
                    // The trail: its edge frayed (feet stray off it, leaves blow onto it), and on
                    // it drifts of leaves where fewer walk (the leaves are laid where it is not).
                    trail            = G.Worn(q);
                    const float fray = Noise(q.x * 2.3f, q.y * 2.3f, 21) - 0.5f;
                    trail            = std::clamp(trail + 2.8f * fray * trail * (1.0f - trail), 0.0f, 1.0f);
                    trail *= 1.0f - 0.55f * Smooth(0.6f, 0.85f, Noise(q.x * 0.7f, q.y * 0.7f, 22));
                    grass = Ground::Clearing(q) * (1.0f - trail);
                    for (const Puddle& p : kPuddles) mud = std::max(mud, 1.0f - Smooth(1.0f, 1.7f, Reach(p, q) + 0.3f * (Noise(q.x * 1.5f, q.y * 1.5f, 11) - 0.5f)));
                    // The trail's ruts: short wet stretches down its middle, in the wood's shade
                    // only (the clearing's sun dries it).
                    mud = std::max(mud, trail * trail * Smooth(0.7f, 0.85f, Noise(q.x * 0.9f, q.y * 0.9f, 12)) * (1.0f - Ground::Clearing(q)));
                    for (const glm::vec2& c : rocky)
                        rock = std::max(rock, (1.0f - Smooth(1.0f, 4.5f, glm::length(q - c) + 3.0f * (Noise(q.x * 0.7f, q.y * 0.7f, 13) - 0.5f))) * Smooth(0.3f, 0.6f, Noise(q.x * 1.6f, q.y * 1.6f, 14)));
                }
                uint8_t* t = &(*paint)[static_cast<size_t>((j * kPaint + i) * 4)];
                t[0] = static_cast<uint8_t>(255.0f * trail), t[1] = static_cast<uint8_t>(255.0f * grass);
                t[2] = static_cast<uint8_t>(255.0f * mud), t[3] = static_cast<uint8_t>(255.0f * rock);
            }
        // LOCO_PAINT_PROBE=x0,z0,x1,z1: the paint's four channels along that line, in 40 steps.
        if (const char* probe = std::getenv("LOCO_PAINT_PROBE")) {
            float a[4] = {};
            if (std::sscanf(probe, "%f,%f,%f,%f", &a[0], &a[1], &a[2], &a[3]) == 4)
                for (int s = 0; s <= 40; ++s) {
                    const glm::vec2 q = glm::mix(glm::vec2(a[0], a[1]), glm::vec2(a[2], a[3]), static_cast<float>(s) / 40.0f);
                    const int       i = std::clamp(static_cast<int>((q.x - kWest) / kWidth * kPaint), 0, kPaint - 1);
                    const int       j = std::clamp(static_cast<int>((q.y - kSouth) / kDepth * kPaint), 0, kPaint - 1);
                    const uint8_t*  t = &(*paint)[static_cast<size_t>((j * kPaint + i) * 4)];
                    std::printf("paint %6.2f %6.2f: trail %3d grass %3d mud %3d rock %3d%c", q.x, q.y, t[0], t[1], t[2], t[3], 10);
                }
        }
        L.fields.back().paint     = paint;
        L.fields.back().paintSize = kPaint;
    }

    // ---- What grows and lies on it ----
    auto box = [&](const glm::vec3& c, const glm::vec3& half, float yaw, BoxShape shape) {
        LevelBox b;
        b.center = c, b.half = half, b.rot = glm::angleAxis(yaw, glm::vec3(0.0f, 1.0f, 0.0f));
        b.visible = false, b.climbable = false, b.shape = shape, b.surface = Surface::Wood;
        L.boxes.push_back(b);
        return &L.boxes.back();
    };
    // Where something big already stands (no tree inside another's trunk, no rock in a tree).
    struct Taken {
        glm::vec2 at;
        float     r;
    };
    std::vector<Taken> taken;
    auto free = [&](const glm::vec2& q, float r) {
        for (const Taken& t : taken)
            if (glm::length(q - t.at) < r + t.r) return false;
        return true;
    };
    auto variants = [](const char* role) { return static_cast<int>(NatureModelFor(role).variants.size()); };
    auto plant    = [&](const char* role, int variant, const glm::vec2& q, float yaw, float scale, float sink, bool shadows) -> LevelPlant* {
        const NatureModel& m = NatureModelFor(role);
        if (m.Empty()) return nullptr;
        LevelPlant p;
        p.role = role, p.variant = std::clamp(variant, 0, static_cast<int>(m.variants.size()) - 1);
        p.yaw = yaw, p.scale = scale, p.shadows = shadows;
        // Its foot on the lowest ground under it (on a slope, its uphill side sunk), less `sink`
        // of its height.
        const NatureVariant& v   = m.variants[static_cast<size_t>(p.variant)];
        const float          rad = 0.35f * scale * std::max(v.max.x - v.min.x, v.max.z - v.min.z);
        float                low = ground(q.x, q.y);
        for (int k = 0; k < 6; ++k) {
            const float a = 1.047f * static_cast<float>(k);
            low           = std::min(low, ground(q.x + rad * std::cos(a), q.y + rad * std::sin(a)));
        }
        p.pos = {q.x, low - v.min.y * scale - sink * (v.max.y - v.min.y) * scale, q.y};
        L.plants.push_back(p);
        return &L.plants.back();
    };
    // A tree: its trunk where the model has it (measured off the models), a post round it to
    // collide with.
    struct TreeKind {
        const char* role;
        glm::vec2   trunk;
        float       radius, scale;
        float       crown;  // the share of its height its leaves start at
    };
    const TreeKind kWide1{"model.tree.wide_1", {-0.09f, -0.24f}, 0.22f, 2.2f, 0.40f}, kWide2{"model.tree.wide_2", {0.0f, 0.08f}, 0.24f, 2.5f, 0.35f},
        kGnarled{"model.tree.gnarled", {0.45f, 0.33f}, 0.34f, 3.0f, 0.30f}, kSlim{"model.tree.slim", {0.04f, -0.03f}, 0.08f, 2.6f, 0.45f};
    auto tree = [&](const TreeKind& k, const glm::vec2& trunkAt, float yaw, float scale) {
        // (The model's origin is put where its trunk comes out at trunkAt.)
        const float     cs = std::cos(yaw), sn = std::sin(yaw);
        const glm::vec2 off{cs * k.trunk.x + sn * k.trunk.y, -sn * k.trunk.x + cs * k.trunk.y};
        const glm::vec2 origin = trunkAt - off * scale;
        const LevelPlant* p = plant(k.role, 0, origin, yaw, scale, 0.01f, true);
        if (!p) return;
        const float r = std::max(k.radius * scale, 0.12f), y = ground(trunkAt.x, trunkAt.y);
        box({trunkAt.x, y + 1.5f, trunkAt.y}, {r, 2.0f, r}, 0.0f, BoxShape::Cylinder);
        taken.push_back({trunkAt, r});
        // Its crown, for the bake: a box the sky's light goes partly through (not drawn, not hit).
        const NatureVariant& v   = NatureModelFor(k.role).variants[0];
        const glm::vec3      mid = 0.5f * (v.min + v.max) * scale, size = (v.max - v.min) * scale;
        const float          lo = p->pos.y + v.min.y * scale + k.crown * size.y, hi = p->pos.y + v.max.y * scale;
        LevelBox             crown;
        crown.center    = {p->pos.x + cs * mid.x + sn * mid.z, 0.5f * (lo + hi), p->pos.z - sn * mid.x + cs * mid.z};
        crown.half      = {0.37f * size.x, 0.5f * (hi - lo), 0.37f * size.z};
        crown.rot       = glm::angleAxis(yaw, glm::vec3(0.0f, 1.0f, 0.0f));
        crown.color     = {0.20f, 0.30f, 0.08f};  // (what its leaves send on, back and through: green)
        crown.visible   = false, crown.collide = false, crown.climbable = false;
        crown.porosity  = 0.6f;
        L.boxes.push_back(crown);
    };
    Rng rng{20261204u};
    // The landmark: the old gnarled tree on the clearing's knoll, seen from the trail's bend.
    tree(kGnarled, {6.5f, 9.5f}, 2.4f, 3.0f);
    taken.back().r = 3.0f;  // its crown wide and low: nothing else under it
    // A second, smaller one by the western pool.
    tree(kGnarled, {-19.5f, 5.5f}, 0.7f, 2.2f);
    // The wood: trees by chance, nearer each other at the edges, none on the trail, in the
    // clearing or in a pool; grown ones first, then the young ones in the gaps between them (thin,
    // half their height: the wood's middle storey, what closes it in at eye level).
    {
        const TreeKind* kinds[] = {&kWide1, &kWide2, &kSlim, &kSlim, &kSlim, &kWide1};
        constexpr int   kWood = 190, kHills = 190, kYoung = 110;
        int             placed = 0, inWood = 0, onHills = 0;
        for (int tries = 0; tries < 40000 && (inWood < kWood || onHills < kHills); ++tries) {
            const glm::vec2 q{rng.Range(-46.0f, 46.0f), rng.Range(-46.0f, 50.0f)};
            const bool      inside = std::abs(q.x) < kPlayX && q.y > kPlaySouth && q.y < kPlayNorth;
            if (inside ? inWood >= kWood : onHills >= kHills) continue;
            if (q.y > 25.0f && std::abs(q.x - 5.0f) < 7.0f) continue;  // the way out stays open
            if (G.OffTrail(q) < 1.6f || Ground::Clearing(q) > 0.05f || inPuddle(q, 1.2f)) continue;
            const float edge = std::max(std::abs(q.x) - 18.0f, std::max(-q.y - 20.0f, 0.0f));
            if (rng.Next() > (inside ? 0.7f + 0.1f * edge : 0.9f)) continue;
            if (!free(q, inside ? 2.0f : 1.8f)) continue;
            const TreeKind& k = *kinds[rng.Pick(6)];
            tree(k, q, rng.Range(0.0f, 6.283f), k.scale * rng.Range(0.8f, 1.25f));
            ++placed, ++(inside ? inWood : onHills);
        }
        int young = 0;
        for (int tries = 0; tries < 20000 && young < kYoung; ++tries) {
            const glm::vec2 q{rng.Range(-kPlayX - 6.0f, kPlayX + 6.0f), rng.Range(kPlaySouth - 6.0f, kPlayNorth)};
            if (q.y > 25.0f && std::abs(q.x - 5.0f) < 7.0f) continue;
            if (G.OffTrail(q) < 1.3f || Ground::Clearing(q) > 0.3f || inPuddle(q, 0.8f)) continue;
            if (!free(q, 1.0f)) continue;
            const TreeKind& k = rng.Next() < 0.75f ? kSlim : kWide2;
            tree(k, q, rng.Range(0.0f, 6.283f), k.scale * rng.Range(0.4f, 0.65f));
            ++young;
        }
        std::printf("forest: %d trees (%d in the wood, %d on the hills, %d young)\n", placed + young + 2, inWood, onHills, young);
    }
    // ---- Rocks: the eastern outcrop round its pool, the boulders the trail climbs between, the
    // roots' grove west; small stones about ----
    auto rock = [&](const char* role, int variant, const glm::vec2& q, float yaw, float scale, float sink, bool collide) {
        LevelPlant* p = plant(role, variant, q, yaw, scale, sink, true);
        if (!p || !collide) return;
        const NatureVariant& v    = NatureModelFor(role).variants[static_cast<size_t>(p->variant)];
        const glm::vec3      half = 0.5f * (v.max - v.min) * scale * glm::vec3(0.8f, 1.0f, 0.8f);
        const glm::vec3      mid  = 0.5f * (v.max + v.min) * scale;
        const float          cs = std::cos(yaw), sn = std::sin(yaw);
        const glm::vec3      c    = p->pos + glm::vec3(cs * mid.x + sn * mid.z, mid.y, -sn * mid.x + cs * mid.z);
        box(c, half, yaw, BoxShape::Box)->surface = Surface::Concrete;
        taken.push_back({q, 0.8f * std::max(half.x, half.z)});
    };
    rock("model.rock.boulder", 0, {12.2f, -5.2f}, 0.4f, 1.1f, 0.22f, true);
    rock("model.rock.moss_set_1", 0, {17.6f, -5.0f}, 1.9f, 1.4f, 0.2f, true);
    rock("model.rock.moss_set_2", 1, {17.2f, -0.6f}, 0.8f, 1.5f, 0.2f, true);
    rock("model.rock.moss_set_1", 2, {13.0f, -0.2f}, 2.6f, 1.2f, 0.25f, true);
    rock("model.rock.boulder_flat", 0, {19.5f, -2.5f}, 1.2f, 0.9f, 0.25f, true);
    rock("model.rock.boulder", 0, {3.6f, 22.4f}, 2.2f, 1.25f, 0.2f, true);       // the gate's west post
    rock("model.rock.boulder_flat", 0, {9.8f, 22.8f}, 0.3f, 1.1f, 0.2f, true);   // and its east one
    rock("model.rock.moss_set_2", 3, {-21.5f, -6.0f}, 0.2f, 1.3f, 0.25f, true);
    rock("model.rock.moss_set_1", 4, {-10.0f, 15.0f}, 1.1f, 1.3f, 0.25f, true);
    rock("model.rock.moss_set_2", 0, {20.5f, 12.0f}, 2.0f, 1.4f, 0.25f, true);
    rock("model.rock.moss_set_1", 1, {-14.0f, -16.5f}, 0.5f, 1.2f, 0.25f, true);
    for (int n = 0, tries = 0; n < 22 && tries < 2000; ++tries) {  // stones: by the pools and the trail's edges
        const bool      byPool = n < 10;
        const Puddle&   pd     = kPuddles[rng.Pick(6)];
        const glm::vec2 q      = byPool ? pd.c + glm::vec2(std::cos(rng.Range(0.0f, 6.283f)), std::sin(rng.Range(0.0f, 6.283f))) * (std::max(pd.rx, pd.rz) * rng.Range(1.05f, 1.6f))
                                        : glm::vec2(rng.Range(-kPlayX, kPlayX), rng.Range(kPlaySouth, kPlayNorth));
        const float     off    = G.OffTrail(q);
        if (!byPool && (off < 0.1f || off > 1.2f)) continue;
        if (inPuddle(q, 0.05f) || !free(q, 0.3f)) continue;
        rock(rng.Next() < 0.5f ? "model.rock.stone_1" : "model.rock.stone_2", 0, q, rng.Range(0.0f, 6.283f), rng.Range(0.25f, 0.55f), 0.3f, false);
        taken.push_back({q, 0.3f});
        ++n;
    }
    // ---- Dead wood: the fallen trunk by the west pool, the root cluster, stumps, twigs ----
    {
        LevelPlant* log = plant("model.wood.log", 0, {-15.0f, 0.6f}, 0.35f, 1.0f, 0.12f, true);
        if (log) {
            const NatureVariant& v    = NatureModelFor("model.wood.log").variants[0];
            const glm::vec3      half = 0.5f * (v.max - v.min) * glm::vec3(0.9f, 0.8f, 0.9f);
            const glm::vec3      mid  = 0.5f * (v.max + v.min);
            const float          cs = std::cos(0.35f), sn = std::sin(0.35f);
            box(log->pos + glm::vec3(cs * mid.x + sn * mid.z, mid.y, -sn * mid.x + cs * mid.z), half, 0.35f, BoxShape::Box);
            taken.push_back({{-15.0f, 0.6f}, 1.8f});
        }
        rock("model.wood.roots", 0, {-20.5f, -1.5f}, 1.4f, 1.0f, 0.1f, true);
        rock("model.wood.stump", 0, {-12.0f, -9.5f}, 0.3f, 1.0f, 0.05f, true);
        rock("model.wood.stump", 0, {11.5f, 9.0f}, 2.0f, 0.85f, 0.05f, true);
        for (int n = 0, tries = 0; n < 14 && tries < 800; ++tries) {
            const glm::vec2 q{rng.Range(-kPlayX, kPlayX), rng.Range(kPlaySouth, kPlayNorth)};
            if (G.OffTrail(q) < 0.4f || inPuddle(q, 0.3f) || Ground::Clearing(q) > 0.5f) continue;
            plant("model.wood.twigs", rng.Pick(variants("model.wood.twigs")), q, rng.Range(0.0f, 6.283f), rng.Range(0.8f, 1.2f), 0.0f, false);
            ++n;
        }
    }
    // ---- The undergrowth: thickest at the trunks' feet, by the logs and rocks; thin on the trail's
    // verges; grass in the clearing; the damp-loving plants by the pools ----
    std::vector<glm::vec2> feet;  // where things stand that plants gather round
    for (const Taken& t : taken) feet.push_back(t.at);
    auto nearFoot = [&](const glm::vec2& q) {
        float best = 1e9f;
        for (const glm::vec2& f2 : feet) best = std::min(best, glm::length(q - f2));
        return best;
    };
    auto scatter = [&](const char* role, int count, float minScale, float maxScale, float sink, bool shadows, auto&& want) {
        const int nv = variants(role);
        if (nv == 0) return;
        int n = 0;
        for (int tries = 0; tries < count * 60 && n < count; ++tries) {
            const glm::vec2 q{rng.Range(-kPlayX - 4.0f, kPlayX + 4.0f), rng.Range(kPlaySouth - 4.0f, kPlayNorth)};
            if (inPuddle(q, 0.15f) || !free(q, 0.05f)) continue;
            if (rng.Next() > want(q)) continue;
            plant(role, rng.Pick(nv), q, rng.Range(0.0f, 6.283f), rng.Range(minScale, maxScale), sink, shadows);
            ++n;
        }
    };
    auto offTrail = [&](const glm::vec2& q, float clear) { return Smooth(clear, clear + 0.8f, G.OffTrail(q)); };
    auto damp     = [&](const glm::vec2& q) {
        float best = 1e9f;
        for (const Puddle& p : kPuddles) best = std::min(best, glm::length(q - p.c) - std::max(p.rx, p.rz));
        return 1.0f - Smooth(0.5f, 4.0f, best);
    };
    scatter("model.small_tree.pachira", 24, 0.9f, 1.2f, 0.0f, true, [&](const glm::vec2& q) { return offTrail(q, 1.2f) * (1.0f - Ground::Clearing(q)) * 0.5f; });
    scatter("model.small_tree.searsia", 28, 0.9f, 1.3f, 0.0f, true, [&](const glm::vec2& q) { return offTrail(q, 1.2f) * (1.0f - Ground::Clearing(q)) * 0.5f; });
    scatter("model.shrub.round", 5, 0.8f, 1.1f, 0.0f, true, [&](const glm::vec2& q) { return offTrail(q, 1.5f) * Smooth(6.0f, 1.0f, nearFoot(q)); });
    scatter("model.shrub.leafy", 45, 0.9f, 1.3f, 0.02f, true, [&](const glm::vec2& q) { return offTrail(q, 0.8f) * Smooth(5.0f, 0.8f, nearFoot(q)); });
    scatter("model.shrub.sprig", 40, 0.9f, 1.3f, 0.02f, true, [&](const glm::vec2& q) { return offTrail(q, 0.6f) * (0.3f + 0.7f * Smooth(5.0f, 0.8f, nearFoot(q))); });
    scatter("model.shrub.creeper", 12, 0.9f, 1.2f, 0.0f, true, [&](const glm::vec2& q) { return offTrail(q, 0.8f) * Smooth(4.0f, 0.5f, nearFoot(q)); });
    scatter("model.ground.fern", 300, 2.2f, 3.2f, 0.02f, false, [&](const glm::vec2& q) { return offTrail(q, 0.3f) * (1.0f - 0.85f * Ground::Clearing(q)) * (0.25f + 0.75f * Smooth(4.0f, 0.6f, nearFoot(q))); });
    scatter("model.ground.nettle", 10, 0.9f, 1.2f, 0.0f, false, [&](const glm::vec2& q) { const float c = Ground::Clearing(q); return offTrail(q, 0.4f) * c * (1.0f - c) * 4.0f; });
    scatter("model.ground.anthurium", 7, 1.0f, 1.3f, 0.0f, false, [&](const glm::vec2& q) { return offTrail(q, 0.4f) * damp(q); });
    scatter("model.ground.calathea", 7, 1.0f, 1.3f, 0.0f, false, [&](const glm::vec2& q) { return offTrail(q, 0.4f) * damp(q); });
    std::printf("forest: %zu plants, %zu colliders\n", L.plants.size(), L.boxes.size());

    // ---- The ground cover: grass, seedlings, dead grass and moss by the ten thousand (Level::cover,
    // drawn by se::GroundCover, thinned with distance), one copy at most to each 15 cm square.
    // Thick in the clearing and on the trail's verges, where the light comes in; under the crowns
    // lower and browner, moss in patches; none on the trodden middle, in the water, on the rocks,
    // in a trunk or on what is steep ----
    {
        constexpr float kCell = 0.25f;  // the grid of what stands (trunks, rocks) and of the light
        const int       cols = static_cast<int>((2.0f * kPlayX + 8.0f) / kCell), rows = static_cast<int>((kPlayNorth - kPlaySouth + 8.0f) / kCell);
        const glm::vec2 corner{-kPlayX - 4.0f, kPlaySouth - 4.0f};
        auto            index = [&](const glm::vec2& q) {
            const int i = static_cast<int>((q.x - corner.x) / kCell), j = static_cast<int>((q.y - corner.y) / kCell);
            return (i < 0 || j < 0 || i >= cols || j >= rows) ? -1 : j * cols + i;
        };
        // What stands there, and how open to the sky it is: 0.6 of it through each crown overhead
        // (as the bake has the crowns).
        std::vector<uint8_t> stand(static_cast<size_t>(cols * rows), 0);
        std::vector<float>   sky(static_cast<size_t>(cols * rows), 1.0f);
        // (Each cell any part of which a trunk or a rock takes.)
        for (const Taken& t : taken) {
            const float reach = t.r + kCell * 0.71f;
            for (float z = std::floor((t.at.y - reach - corner.y) / kCell) * kCell + corner.y + 0.5f * kCell; z <= t.at.y + reach; z += kCell)
                for (float x = std::floor((t.at.x - reach - corner.x) / kCell) * kCell + corner.x + 0.5f * kCell; x <= t.at.x + reach; x += kCell)
                    if (const int k = index({x, z}); k >= 0 && glm::length(glm::vec2(x, z) - t.at) <= reach) stand[static_cast<size_t>(k)] = 1;
        }
        for (const LevelBox& b : L.boxes) {
            if (b.porosity <= 0.0f) continue;
            const float r = std::max(b.half.x, b.half.z);
            for (float z = b.center.z - r; z <= b.center.z + r; z += kCell)
                for (float x = b.center.x - r; x <= b.center.x + r; x += kCell)
                    if (const int k = index({x, z}); k >= 0 && glm::length(glm::vec2(x - b.center.x, z - b.center.z)) <= r) sky[static_cast<size_t>(k)] *= b.porosity;
        }
        // The variants of each kind, by their names (grass_medium_01_tall_a, grass_bermuda_01_dead_b...).
        auto named = [](const char* role, std::initializer_list<const char*> parts) {
            std::vector<int> out;
            const NatureModel& m = NatureModelFor(role);
            for (size_t i = 0; i < m.variants.size(); ++i)
                for (const char* part : parts)
                    if (m.variants[i].name.find(part) != std::string::npos) {
                        out.push_back(static_cast<int>(i));
                        break;
                    }
            return out;
        };
        const char *kTuft = "model.ground.grass_tuft", *kShort = "model.ground.grass_short", *kMoss = "model.ground.moss";
        // (A few of each: every variant is drawn in its own batches, a few hundred copies at a time.)
        const std::vector<int> wide = named(kTuft, {"_large_a", "_large_c"}), clumps = named(kTuft, {"_mid_a", "_mid_b", "_tall_a"});
        const std::vector<int> blades = named(kShort, {"_medium_a", "_seedling_a"}), dead = named(kShort, {"_dead_a", "_flattened_a", "_small_b"});
        const std::vector<int> moss   = named(kMoss, {"moss_01_a", "moss_01_tall_a"});
        struct Kind {
            const char*             role;
            const std::vector<int>* variants;
            float                   lo, hi;  // its scale
        };
        // (The models are life size and small: tufts 10 to 30 cm, blades 5 to 15, moss 1 to 4. A
        // clearing's grass stands knee high, wide tufts closing over the ground; the moss lies in
        // cushions.)
        const Kind kinds[5] = {{kTuft, &wide, 1.8f, 2.8f}, {kTuft, &clumps, 1.4f, 2.2f}, {kShort, &blades, 1.8f, 2.6f}, {kShort, &dead, 1.8f, 2.6f}, {kMoss, &moss, 3.0f, 5.0f}};
        constexpr float kStep = 0.15f;
        for (float z = kPlaySouth - 3.0f; z < kPlayNorth + 1.0f; z += kStep)
            for (float x = -kPlayX - 3.0f; x < kPlayX + 3.0f; x += kStep) {
                const glm::vec2 q{x + rng.Range(0.0f, kStep), z + rng.Range(0.0f, kStep)};
                const int       k = index(q);
                if (k < 0 || stand[static_cast<size_t>(k)] || inPuddle(q, 0.08f) || slope(q.x, q.y) < 0.8f) continue;
                const float worn = G.Worn(q);
                if (worn > 0.65f) continue;
                const float clear = Ground::Clearing(q), verge = (1.0f - Smooth(0.0f, 1.8f, G.OffTrail(q))) * (1.0f - worn);
                const float lit   = std::clamp(std::max({sky[static_cast<size_t>(k)], clear, 0.8f * verge}), 0.0f, 1.0f);
                // Patches: where it grows thick, where thin (and where the trail's edge is trodden).
                const float patch = (0.55f + 0.9f * Noise(q.x * 0.45f, q.y * 0.45f, 31)) * (1.0f - worn / 0.65f);
                const float mossy = Smooth(0.45f, 0.7f, Noise(q.x * 0.6f, q.y * 0.6f, 32)) * (1.0f - lit);
                // Copies a square metre of each kind: wide tufts, tall ones, blades, dead grass, moss.
                // (The clearing's grass the thickest: the sun on it all day.)
                const float want[5] = {(1.5f + 2.5f * lit + 3.0f * clear) * patch, (1.5f + 3.0f * lit + 3.0f * clear) * patch, (2.0f + 5.0f * lit) * patch,
                                       (3.0f + 3.0f * (1.0f - lit)) * patch, 6.0f * mossy};
                float       total = 0.0f;
                for (float w : want) total += w;
                const float r = rng.Next();
                if (r >= total * kStep * kStep) continue;
                float pick = r / (kStep * kStep);
                int   kind = 0;
                while (kind < 4 && pick >= want[kind]) pick -= want[kind], ++kind;
                const Kind& kd = kinds[kind];
                if (kd.variants->empty()) continue;
                LevelPlant c;
                c.role    = kd.role;
                c.variant = (*kd.variants)[static_cast<size_t>(rng.Pick(static_cast<int>(kd.variants->size())))];
                c.yaw = rng.Range(0.0f, 6.283f), c.scale = rng.Range(kd.lo, kd.hi), c.shadows = false;
                c.pos = {q.x, ground(q.x, q.y) - 0.01f, q.y};
                L.cover.push_back(c);
            }
        std::printf("forest: %zu ground cover copies%c", L.cover.size(), 10);
    }

    // ---- The edges: walls no one sees, nothing climbs ----
    {
        const float     midZ = 0.5f * (kPlaySouth + kPlayNorth), halfZ = 0.5f * (kPlayNorth - kPlaySouth);
        const glm::vec3 walls[4][2] = {{{0.0f, 10.0f, kPlaySouth - 0.5f}, {kPlayX + 1.0f, 20.0f, 0.5f}},
                                       {{0.0f, 10.0f, kPlayNorth + 0.5f}, {kPlayX + 1.0f, 20.0f, 0.5f}},
                                       {{-kPlayX - 0.5f, 10.0f, midZ}, {0.5f, 20.0f, halfZ + 1.0f}},
                                       {{kPlayX + 0.5f, 10.0f, midZ}, {0.5f, 20.0f, halfZ + 1.0f}}};
        for (const auto& w : walls) box(w[0], w[1], 0.0f, BoxShape::Box)->surface = Surface::Concrete;
    }
    // ---- The air: a still morning in the wood, mist lying in it and filling the valley ----
    {
        LevelZone zone{"forest", {-300.0f, -60.0f, -300.0f}, {300.0f, 3000.0f, 300.0f}};
        zone.bands      = false;
        zone.openSky    = true;
        zone.fogDensity = 0.004f;
        zone.fogFalloff = 0.15f;
        zone.fogBase    = 0.0f;
        zone.fogFar     = 800.0f;
        zone.haze       = 0.005f;
        zone.dust       = 0.25f;
        // The eye used to the wood's shade: under the crowns the ground has 2 to 10 hundredths of
        // the open sky's light (loco_tests light floresta_poca), and is seen as plain brown, not
        // dark; the eye there opens up further than in the open (the sun's flecks then go near
        // white, as in the photos), and closes again at the crest over the valley.
        zone.exposure   = 3.0f;
        // The mist under the crowns: lit grey-green by the little sky that comes through and the
        // leaves round it, bright only where the sun's shafts cross it (the photos: never blue).
        zone.airLight   = {0.15f, 0.165f, 0.14f};
        // Baked light: probes 2 m apart over the wood, from under the ground to over the crowns
        // (the sky through the leaves, the light the ground and the leaves send back).
        zone.probeMin     = {-28.0f, -3.0f, -30.0f};
        zone.probeMax     = {28.0f, 15.0f, 32.0f};
        zone.probeSpacing = {2.0f, 1.5f, 2.0f};
        L.zones.push_back(zone);
        LevelClouds sky;  // broken cloud high over it
        sky.min.y    = 1100.0f;
        sky.max.y    = 2100.0f;
        sky.coverage = 0.35f;
        sky.wind     = {4.0f, 0.0f, 1.5f};
        L.clouds.push_back(sky);
        LevelClouds valley;  // the mist the way out looks down on
        valley.bank     = true;
        valley.min      = {-70.0f, -14.0f, 31.0f};
        valley.max      = {80.0f, -2.5f, 74.0f};
        valley.coverage = 0.75f;
        valley.density  = 0.06f;
        valley.billow   = 40.0f;
        valley.wind     = {0.6f, 0.0f, 0.2f};
        valley.seed     = 3.0f;
        L.clouds.push_back(valley);
    }
    // A morning sun from the south-east, across the trail: long shadows, shafts in the mist (high
    // enough to come down between the crowns in flecks).
    L.sunAngles = {40.0f, -150.0f};
    // ---- Where one starts, and the places the tests and the tour go to ----
    auto at = [&](float x, float z) { return glm::vec3(x, ground(x, z) + 0.05f, z); };
    // (On the trail's middle, where it starts up from the south wall.)
    {
        float x = 2.0f, best = 1e9f;
        for (float t = -3.0f; t <= 6.0f; t += 0.05f)
            if (const float d = DistanceTo(G.trail, {t, -25.5f}); d < best) best = d, x = t;
        L.playerSpawn = at(x, -25.5f);
    }
    L.playerYaw   = 0.0f;
    L.markers.push_back({"spawn", L.playerSpawn, 0.0f});
    L.markers.push_back({"floresta_poca", at(-5.0f, -14.0f), -0.6f});          // the puddle on the trail ahead
    L.markers.push_back({"floresta_poca_dentro", at(-6.6f, -11.6f), -0.6f});   // standing in it
    L.markers.push_back({"floresta_poca_pequena", at(-0.9f, -18.6f), -0.25f});  // the small one beside the trail, ahead
    L.markers.push_back({"floresta_clareira", at(-3.0f, 2.0f), 0.9f});          // the clearing and its tree
    L.markers.push_back({"floresta_tronco", at(-11.0f, -2.0f), -1.2f});         // the west spur, the fallen trunk ahead
    L.markers.push_back({"floresta_rochas", at(10.5f, 1.0f), 2.3f});            // the eastern pool among rocks
    L.markers.push_back({"floresta_portao", at(7.0f, 16.0f), -0.1f});           // the climb to the boulders
    L.markers.push_back({"floresta_saida", at(5.5f, 26.5f), 0.0f});             // the crest, the valley below
    return L;
}

}  // namespace loco
