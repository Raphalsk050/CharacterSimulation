#include "world/Islands.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <thread>

#include "physics/PhysicsWorld.h"

namespace loco {

namespace {

constexpr uint32_t kCacheVersion = 4;  // bump when what the map is made of changes

inline float Hash01(int x, int z, uint32_t s) {
    uint32_t h = static_cast<uint32_t>(x) * 0x8da6b343U ^ static_cast<uint32_t>(z) * 0xd8163841U ^ (s + 0x9e3779b9U) * 0xcb1ab31fU;
    h ^= h >> 13;
    h *= 0x5bd1e995U;
    h ^= h >> 15;
    h *= 0x27d4eb2dU;
    h ^= h >> 16;
    return static_cast<float>(h & 0xffffffU) / 16777216.0f;
}
inline float VNoise(float x, float z, uint32_t s) {
    const float fx = std::floor(x), fz = std::floor(z);
    const int   ix = static_cast<int>(fx), iz = static_cast<int>(fz);
    float       u = x - fx, v = z - fz;
    u             = u * u * (3.0f - 2.0f * u);
    v             = v * v * (3.0f - 2.0f * v);
    const float a = Hash01(ix, iz, s), b = Hash01(ix + 1, iz, s), c = Hash01(ix, iz + 1, s), d = Hash01(ix + 1, iz + 1, s);
    return a + (b - a) * u + (c - a) * v + (a - b - c + d) * u * v;
}
inline float Fbm(float x, float z, int octaves, uint32_t s) {
    float sum = 0.0f, amp = 0.5f, norm = 0.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * VNoise(x, z, s + static_cast<uint32_t>(i) * 101u);
        norm += amp;
        const float nx = x * 1.6f - z * 1.2f, nz = x * 1.2f + z * 1.6f;  // turned, so octaves do not line up
        x = nx + 3.1f, z = nz - 7.7f;
        amp *= 0.5f;
    }
    return sum / norm;
}
inline float Smooth(float a, float b, float x) {
    const float t = std::clamp((x - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
struct Rng {
    uint32_t s;
    float    operator()() {
        s ^= s << 13, s ^= s >> 17, s ^= s << 5;
        return static_cast<float>(s & 0xffffffU) / 16777216.0f;
    }
    float Range(float a, float b) { return a + (b - a) * (*this)(); }
};
inline glm::vec2 Rot(const glm::vec2& v, float a) {
    const float c = std::cos(a), s = std::sin(a);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}
inline int64_t CellKey(int cx, int cz) { return (static_cast<int64_t>(cx) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(cz)); }
inline float SegDist(const glm::vec2& p, const glm::vec2& a, const glm::vec2& b, float* t = nullptr) {
    const glm::vec2 ab = b - a;
    const float     l2 = glm::dot(ab, ab);
    const float     u  = l2 > 0.0f ? std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    if (t) *t = u;
    return glm::length(p - (a + ab * u));
}
// The distance to a polyline; which side of it (+1: right of its way), and how far past either
// end along it (0: beside it).
float PolyDist(const std::vector<glm::vec2>& line, const glm::vec2& p, float* side = nullptr, float* beyond = nullptr) {
    float best = 1e9f, sgn = 1.0f, past = 0.0f;
    for (size_t i = 0; i + 1 < line.size(); ++i) {
        float       t;
        const float d = SegDist(p, line[i], line[i + 1], &t);
        if (d < best) {
            best              = d;
            const glm::vec2 a = line[i + 1] - line[i];
            sgn               = glm::dot(p - line[i], glm::vec2(a.y, -a.x)) >= 0.0f ? 1.0f : -1.0f;
            const glm::vec2 u = a / std::max(glm::length(a), 1e-4f);
            past              = i == 0 && t <= 0.0f ? std::max(0.0f, -glm::dot(p - line[i], u)) : i + 2 == line.size() && t >= 1.0f ? std::max(0.0f, glm::dot(p - line[i + 1], u)) : 0.0f;
        }
    }
    if (side) *side = sgn;
    if (beyond) *beyond = past;
    return best;
}

template <class F>
int ParallelFor(int n, F&& f) {
    const int        threads = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    for (int t = 0; t < threads; ++t) {
        pool.emplace_back([&] {
            for (int r; (r = next.fetch_add(4)) < n;) {
                for (int k = r; k < std::min(n, r + 4); ++k) f(k);
            }
        });
    }
    for (auto& th : pool) th.join();
    return threads;
}

float EnvFloat(const char* name, float fallback) {
    const char* v = std::getenv(name);
    if (!v || !*v) return fallback;
    char* end = nullptr;
    // (A decimal comma, as a pt-BR shell writes it, is read as a point.)
    std::string s(v);
    std::replace(s.begin(), s.end(), ',', '.');
    const float f = std::strtof(s.c_str(), &end);
    return end && end != s.c_str() ? f : fallback;
}

// Per blob, what the height map asks of it a million times: kept worked out.
struct BlobFast {
    glm::vec2 c, invR;
    float     cs, sn, rmin, rmax, top, warp, shelf, beach;
    int       kind;
};

}  // namespace

// ---------------------------------------------------------------------------------------------
IslandParams IslandParams::FromEnv() {
    IslandParams p;
    p.sizeKm   = std::clamp(EnvFloat("LOCO_ISLANDS_KM", p.sizeKm), 2.0f, 32.0f);
    p.density  = std::clamp(EnvFloat("LOCO_ISLANDS_DENSITY", p.density), 0.0f, 8.0f);
    p.gridM    = std::clamp(EnvFloat("LOCO_ISLANDS_GRID", p.gridM), 1.0f, 8.0f);
    p.seed     = static_cast<uint32_t>(EnvFloat("LOCO_ISLANDS_SEED", static_cast<float>(p.seed)));
    const char* c = std::getenv("LOCO_ISLANDS_CACHE");
    p.useCache = !(c && c[0] == '0');
    p.remakeCache = c && std::string(c) == "new";
    return p;
}

std::string IslandParams::Key() const {
    char b[96];
    std::snprintf(b, sizeof b, "k%.2f_d%.2f_g%.2f_s%u_v%u", sizeKm, density, gridM, seed, kCacheVersion);
    return b;
}

float IslandMap::Sample(int ix, int iz) const {
    ix = std::clamp(ix, 0, samples - 1), iz = std::clamp(iz, 0, samples - 1);
    return heights[static_cast<size_t>(iz) * static_cast<size_t>(samples) + static_cast<size_t>(ix)];
}

float IslandMap::Height(float x, float z) const {
    const float gx = (x + half) / spacing, gz = (z + half) / spacing;
    if (gx < 0.0f || gz < 0.0f || gx > static_cast<float>(samples - 1) || gz > static_cast<float>(samples - 1)) return -34.0f;
    const int   ix = std::min(static_cast<int>(gx), samples - 2), iz = std::min(static_cast<int>(gz), samples - 2);
    const float fx = gx - static_cast<float>(ix), fz = gz - static_cast<float>(iz);
    const float h00 = Sample(ix, iz), h10 = Sample(ix + 1, iz), h01 = Sample(ix, iz + 1), h11 = Sample(ix + 1, iz + 1);
    // Split from (x, z+1) to (x+1, z), as Bullet's heightfield splits it.
    if (fx + fz <= 1.0f) return h00 + fx * (h10 - h00) + fz * (h01 - h00);
    return h11 + (1.0f - fx) * (h01 - h11) + (1.0f - fz) * (h10 - h11);
}

glm::vec3 IslandMap::Normal(float x, float z) const {
    const float e = spacing;
    return glm::normalize(glm::vec3(Height(x - e, z) - Height(x + e, z), 2.0f * e, Height(x, z - e) - Height(x, z + e)));
}

float IslandMap::Coarse(const std::vector<float>& f, float x, float z) const {
    const float gx = std::clamp((x + half) / coarseStep, 0.0f, static_cast<float>(coarseN - 1) - 0.001f);
    const float gz = std::clamp((z + half) / coarseStep, 0.0f, static_cast<float>(coarseN - 1) - 0.001f);
    const int   ix = static_cast<int>(gx), iz = static_cast<int>(gz);
    const float fx = gx - static_cast<float>(ix), fz = gz - static_cast<float>(iz);
    auto        at = [&](int a, int b) { return f[static_cast<size_t>(b) * static_cast<size_t>(coarseN) + static_cast<size_t>(a)]; };
    return glm::mix(glm::mix(at(ix, iz), at(ix + 1, iz), fx), glm::mix(at(ix, iz + 1), at(ix + 1, iz + 1), fx), fz);
}

namespace {
// The blobs, worked out once per map (kept beside it: the map's own vector stays the plain data).
struct FastBlobs {
    std::vector<BlobFast> b;
};
std::unordered_map<const IslandMap*, FastBlobs>& FastTable() {
    static std::unordered_map<const IslandMap*, FastBlobs> t;
    return t;
}
}  // namespace

// The land a blob makes at (x, z): metres inside its coast (warped), and its ground height there.
static inline void BlobAt(const BlobFast& f, float x, float z, float warpA, float warpB, float sea, float& metres, float& h) {
    const glm::vec2 d{x - f.c.x, z - f.c.y};
    const glm::vec2 q{(f.cs * d.x + f.sn * d.y) * f.invR.x, (-f.sn * d.x + f.cs * d.y) * f.invR.y};
    const float     dl = std::sqrt(q.x * q.x + q.y * q.y);
    const float     along = dl > 1e-4f ? std::sqrt(d.x * d.x + d.y * d.y) / dl : f.rmin;  // the ellipse's radius this way
    metres = (1.0f - dl) * along + f.warp * (warpA - 0.5f) * 2.0f + std::min(f.warp, 9.0f) * (warpB - 0.5f) * 2.0f;
    const float s = metres;
    if (f.kind == static_cast<int>(IslandKind::Sandbar)) {
        h = glm::mix(sea, f.top, Smooth(-f.shelf, 0.35f * f.rmin, s));
        return;
    }
    if (s < -f.shelf) {
        h = sea;
    } else if (s < 0.0f) {
        const float t = (s + f.shelf) / f.shelf;
        h             = glm::mix(sea, -0.4f, t * t * (3.0f - 2.0f * t));
    } else if (s < f.beach) {
        h = glm::mix(-0.4f, 0.9f, s / f.beach);
    } else {
        h = 0.9f + (f.top - 0.9f) * Smooth(f.beach, f.beach + 0.45f * f.rmin, s);
    }
}

float IslandMap::SeaFloor(float x, float z) const {
    const uint32_t s    = params.seed;
    const float    side = Coarse(sideField, x, z);  // + on the ocean side of the chain
    float          bay  = -1.3f - 1.9f * Fbm(x * 0.0011f, z * 0.0011f, 3, s + 11) - 0.7f * (Fbm(x * 0.006f, z * 0.006f, 2, s + 13) - 0.5f);
    float          h    = bay;
    if (side > 0.0f) {
        const float shelf = -2.2f - 3.0f * Smooth(60.0f, 600.0f, side);
        h                 = glm::mix(bay, shelf, Smooth(0.0f, 260.0f, side));
        const float rw    = Fbm(x * 0.004f, z * 0.004f, 2, s + 17);
        const float reef  = 1.0f - Smooth(50.0f, 150.0f, std::abs(side - 950.0f) + 90.0f * (rw - 0.5f));
        const float reefH = -0.9f - 1.0f * Fbm(x * 0.03f, z * 0.03f, 2, s + 19);
        const float deep  = -7.0f - 26.0f * Smooth(1150.0f, 2300.0f, side);
        h                 = glm::mix(h, deep, Smooth(1000.0f, 1350.0f, side));
        h                 = glm::mix(h, std::max(h, reefH), reef);
    }
    // The map's edge: deep all round.
    const float e = std::max(std::abs(x), std::abs(z)) / half + 0.03f * (Fbm(x * 0.002f, z * 0.002f, 2, s + 23) - 0.5f);
    h             = glm::mix(h, -34.0f, Smooth(0.86f, 0.97f, e));
    // The channel boats come in by.
    const float cd = Coarse(channelField, x, z);
    h              = std::min(h, glm::mix(-5.5f, h, Smooth(22.0f, 60.0f, cd)));
    return h;
}

float IslandMap::RawHeight(float x, float z) const {
    const float sea = SeaFloor(x, z);
    auto        it  = blobCells.find(CellKey(static_cast<int>(std::floor(x / 128.0f)), static_cast<int>(std::floor(z / 128.0f))));
    if (it == blobCells.end()) return sea;
    const auto& fast  = FastTable().at(this).b;
    const float warpA = Fbm(x * 0.0045f, z * 0.0045f, 3, params.seed + 31);
    const float warpB = Fbm(x * 0.022f, z * 0.022f, 2, params.seed + 37);
    float       h     = sea;
    for (int bi : it->second) {
        float metres, hb;
        BlobAt(fast[static_cast<size_t>(bi)], x, z, warpA, warpB, sea, metres, hb);
        h = std::max(h, hb);
    }
    // Inland: the ground is not flat (a hill's flank, a hollow), more on the bigger islands.
    if (h > 1.0f) {
        const float hills = Fbm(x * 0.0032f, z * 0.0032f, 3, params.seed + 41) - 0.5f;
        const float bumps = Fbm(x * 0.045f, z * 0.045f, 2, params.seed + 43) - 0.5f;
        h += (h - 1.0f) * 0.55f * hills + 0.25f * bumps * Smooth(1.0f, 2.0f, h);
    }
    return h;
}

float IslandMap::LandMetres(float x, float z, IslandKind* kind) const {
    auto it = blobCells.find(CellKey(static_cast<int>(std::floor(x / 128.0f)), static_cast<int>(std::floor(z / 128.0f))));
    if (kind) *kind = IslandKind::Sandbar;
    if (it == blobCells.end()) return -1000.0f;
    const auto& fast  = FastTable().at(this).b;
    const float warpA = Fbm(x * 0.0045f, z * 0.0045f, 3, params.seed + 31);
    const float warpB = Fbm(x * 0.022f, z * 0.022f, 2, params.seed + 37);
    float       best  = -1000.0f;
    for (int bi : it->second) {
        float metres, hb;
        BlobAt(fast[static_cast<size_t>(bi)], x, z, warpA, warpB, 0.0f, metres, hb);
        if (metres > best) {
            best = metres;
            if (kind) *kind = static_cast<IslandKind>(fast[static_cast<size_t>(bi)].kind);
        }
    }
    return best;
}

float IslandMap::RoadDistance(float x, float z) const {
    auto it = roadCells.find(CellKey(static_cast<int>(std::floor(x / 64.0f)), static_cast<int>(std::floor(z / 64.0f))));
    if (it == roadCells.end()) return 1e9f;
    float best = 1e9f;
    for (int si : it->second) {
        const Segment& sg = roadSegments[static_cast<size_t>(si)];
        best              = std::min(best, SegDist({x, z}, sg.a, sg.b) - sg.halfWidth);
    }
    return best;
}

size_t IslandMap::Bytes() const {
    size_t n = heights.size() * sizeof(float) + plants.size() * sizeof(PlantInstance) + cellStart.size() * sizeof(uint32_t);
    n += (sideField.size() + channelField.size()) * sizeof(float);
    for (const auto& [k, v] : roadCells) n += v.size() * sizeof(int) + 32;
    for (const auto& [k, v] : blobCells) n += v.size() * sizeof(int) + 32;
    return n;
}

CameraKey IslandMap::FlightAt(float t) const {
    if (flight.empty()) return {};
    if (t <= flight.front().t) return flight.front();
    if (t >= flight.back().t) return flight.back();
    size_t i = 0;
    while (i + 1 < flight.size() && flight[i + 1].t < t) ++i;
    // Catmull-Rom through the keys: no corner where one leg meets the next.
    const CameraKey& p1 = flight[i];
    const CameraKey& p2 = flight[i + 1];
    const CameraKey& p0 = i > 0 ? flight[i - 1] : p1;
    const CameraKey& p3 = i + 2 < flight.size() ? flight[i + 2] : p2;
    const float      u  = (t - p1.t) / std::max(p2.t - p1.t, 1e-3f);
    auto             cr = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& d) {
        return 0.5f * ((2.0f * b) + (-a + c) * u + (2.0f * a - 5.0f * b + 4.0f * c - d) * u * u + (-a + 3.0f * b - 3.0f * c + d) * u * u * u);
    };
    CameraKey k;
    k.t      = t;
    k.eye    = cr(p0.eye, p1.eye, p2.eye, p3.eye);
    k.target = cr(p0.target, p1.target, p2.target, p3.target);
    return k;
}

// ---------------------------------------------------------------------------------------------
// The layout: where the land is, the roads and bridges, the town, the harbour, the boats.
// ---------------------------------------------------------------------------------------------
namespace {

struct Layout {
    std::vector<glm::vec2> highway;   // town, then along the keys to the lighthouse
    std::vector<glm::vec2> oldRoad;   // the low causeway to the north island
    glm::vec2              marina{0.0f}, marinaDir{0.0f, 1.0f};
    glm::vec2              lighthouse{0.0f};
    std::vector<std::pair<glm::vec2, glm::vec2>> lots;  // the town's building lots: corner, size (town frame)
};

void MakeLayout(IslandMap& m, Layout& lay) {
    const float H = m.half;
    Rng         rng{m.params.seed * 2654435761u + 12345u};
    auto        add = [&](glm::vec2 c, glm::vec2 r, float angleDeg, float top, IslandKind kind, int island) {
        IslandBlob b;
        b.c = c, b.r = r, b.angle = Radians(angleDeg), b.top = top, b.kind = kind, b.island = island;
        m.blobs.push_back(b);
    };
    const float k = H / 4000.0f;  // the features keep their real size; their places scale with the map
    (void)k;
    // ---- The big island with the town (south-west) ----
    {
        const int id = static_cast<int>(m.islands.size());
        m.islands.push_back({"Ilha do Alisio", glm::vec2(-0.57f, -0.48f) * H, IslandKind::Town});
        add(glm::vec2(-0.58f, -0.50f) * H, glm::vec2(0.20f, 0.12f) * H, 25.0f, 9.0f, IslandKind::Town, id);
        add(glm::vec2(-0.45f, -0.40f) * H, glm::vec2(0.115f, 0.075f) * H, 38.0f, 5.5f, IslandKind::Town, id);
        add(glm::vec2(-0.71f, -0.38f) * H, glm::vec2(0.10f, 0.085f) * H, 0.0f, 12.0f, IslandKind::Town, id);
        add(glm::vec2(-0.50f, -0.64f) * H, glm::vec2(0.11f, 0.055f) * H, -12.0f, 5.0f, IslandKind::Town, id);
        add(glm::vec2(-0.66f, -0.27f) * H, glm::vec2(0.06f, 0.04f) * H, 60.0f, 4.0f, IslandKind::Town, id);
    }
    m.townCentre = glm::vec2(-0.43f, -0.38f) * H;
    m.townAngle  = Radians(38.0f);
    // ---- The chain of keys ----
    {
        const glm::vec2 P0 = glm::vec2(-0.37f, -0.27f) * H, P1 = glm::vec2(0.04f, -0.34f) * H, P2 = glm::vec2(0.56f, 0.04f) * H, P3 = glm::vec2(0.84f, 0.52f) * H;
        for (int i = 0; i <= 64; ++i) {
            const float t = static_cast<float>(i) / 64.0f, u = 1.0f - t;
            m.spine.push_back(u * u * u * P0 + 3.0f * u * u * t * P1 + 3.0f * u * t * t * P2 + t * t * t * P3);
        }
    }
    std::vector<float> arc{0.0f};
    for (size_t i = 1; i < m.spine.size(); ++i) arc.push_back(arc.back() + glm::length(m.spine[i] - m.spine[i - 1]));
    auto spineAt = [&](float s, glm::vec2& dir) {
        s        = std::clamp(s, 0.0f, arc.back());
        size_t i = 0;
        while (i + 2 < arc.size() && arc[i + 1] < s) ++i;
        const float u = (s - arc[i]) / std::max(arc[i + 1] - arc[i], 1e-3f);
        dir           = glm::normalize(m.spine[i + 1] - m.spine[i]);
        return glm::mix(m.spine[i], m.spine[i + 1], u);
    };
    const int   keys    = std::clamp(static_cast<int>(std::round(8.0f * m.params.sizeKm / 8.0f)), 3, 24);
    const float step    = arc.back() / static_cast<float>(keys);
    const int   skipped = keys >= 5 ? keys / 2 : -1;  // one left out: the long bridge
    static const char* kKeyNames[] = {"Ilha da Pedra Branca", "Ilha do Cacimbo", "Ilha Comprida", "Ilha dos Bugios", "Ilha do Meio", "Ilha do Sargo",
                                      "Ilha da Tainha", "Ilha do Vigia", "Ilha da Cavala", "Ilha do Xareu", "Ilha do Robalo", "Ilha das Ostras"};
    std::vector<std::pair<glm::vec2, glm::vec2>> keyEnds;  // where the highway runs onto and off each key
    for (int i = 0; i < keys; ++i) {
        if (i == skipped) continue;
        glm::vec2       dir;
        const float     s   = (static_cast<float>(i) + 0.5f + rng.Range(-0.08f, 0.08f)) * step;
        const glm::vec2 c   = spineAt(s, dir);
        const float     hl  = step * rng.Range(0.20f, 0.40f);
        const float     hw  = rng.Range(55.0f, 130.0f);
        const float     ang = std::atan2(dir.y, dir.x);
        const int       id  = static_cast<int>(m.islands.size());
        m.islands.push_back({kKeyNames[static_cast<size_t>(id) % (sizeof(kKeyNames) / sizeof(kKeyNames[0]))], c, IslandKind::Key});
        const glm::vec2 side{-dir.y, dir.x};
        const float     top = rng.Range(1.7f, 2.8f);
        add(c, {hl, hw}, Degrees(ang), top, IslandKind::Key, id);
        // Two lobes off its middle, to the bay side mostly: no key is a plain ellipse.
        add(c + dir * (hl * rng.Range(0.2f, 0.5f)) + side * (hw * rng.Range(0.3f, 0.8f)), {hl * rng.Range(0.3f, 0.5f), hw * rng.Range(0.5f, 0.9f)},
            Degrees(ang) + rng.Range(-25.0f, 25.0f), top * 0.9f, IslandKind::Key, id);
        add(c - dir * (hl * rng.Range(0.2f, 0.5f)) + side * (hw * rng.Range(-0.5f, 0.6f)), {hl * rng.Range(0.25f, 0.45f), hw * rng.Range(0.6f, 1.0f)},
            Degrees(ang) + rng.Range(-20.0f, 20.0f), top * 0.95f, IslandKind::Key, id);
        keyEnds.push_back({c - dir * (hl * 0.82f), c + dir * (hl * 0.82f)});
    }
    lay.lighthouse = keyEnds.back().second + glm::normalize(keyEnds.back().second - keyEnds.back().first) * 30.0f;
    // ---- The north island, reached by the old causeway ----
    glm::vec2 north = glm::vec2(-0.40f, 0.20f) * H;
    {
        const int id = static_cast<int>(m.islands.size());
        m.islands.push_back({"Ilha das Garcas", north, IslandKind::Hammock});
        add(north, glm::vec2(0.085f, 0.055f) * H, -20.0f, 3.2f, IslandKind::Hammock, id);
        add(north + glm::vec2(0.07f, 0.03f) * H, glm::vec2(0.05f, 0.035f) * H, 15.0f, 2.6f, IslandKind::Hammock, id);
    }
    // ---- The channel: from the harbour out across the bay, through the long bridge, to the ocean ----
    glm::vec2 longGapMid{0.0f}, longGapDir{1.0f, 0.0f};
    {
        float  longest = 0.0f;
        size_t gi      = 0;
        for (size_t i = 0; i + 1 < keyEnds.size(); ++i) {
            const float g = glm::length(keyEnds[i + 1].first - keyEnds[i].second);
            if (g > longest) longest = g, gi = i;
        }
        longGapMid = 0.5f * (keyEnds[gi].second + keyEnds[gi + 1].first);
        longGapDir = glm::normalize(keyEnds[gi + 1].first - keyEnds[gi].second);
    }
    const glm::vec2 oceanN{longGapDir.y, -longGapDir.x};  // right of the chain's way: the ocean
    // The harbour: on the town's bay shore, the first water met going north-west from the town.
    {
        const glm::vec2 out = glm::normalize(glm::vec2(-0.25f, 1.0f));
        glm::vec2       p   = m.townCentre;
        // (LandMetres needs the blob cells: made just for this, the full set after.)
        auto&           fast = FastTable()[&m];
        fast.b.clear();
        for (const IslandBlob& b : m.blobs) {
            BlobFast f;
            f.c = b.c, f.invR = 1.0f / b.r, f.cs = std::cos(b.angle), f.sn = std::sin(b.angle);
            f.rmin = std::min(b.r.x, b.r.y), f.rmax = std::max(b.r.x, b.r.y), f.top = b.top, f.kind = static_cast<int>(b.kind);
            f.warp = std::min(32.0f, 0.22f * f.rmin), f.shelf = 70.0f, f.beach = 18.0f;
            fast.b.push_back(f);
        }
        m.blobCells.clear();
        for (size_t bi = 0; bi < m.blobs.size(); ++bi) {
            const IslandBlob& b = m.blobs[bi];
            const float       R = std::max(b.r.x, b.r.y) + 140.0f;
            for (int cx = static_cast<int>(std::floor((b.c.x - R) / 128.0f)); cx <= static_cast<int>(std::floor((b.c.x + R) / 128.0f)); ++cx)
                for (int cz = static_cast<int>(std::floor((b.c.y - R) / 128.0f)); cz <= static_cast<int>(std::floor((b.c.y + R) / 128.0f)); ++cz) m.blobCells[CellKey(cx, cz)].push_back(static_cast<int>(bi));
        }
        for (int i = 0; i < 400 && m.LandMetres(p.x, p.y) > -4.0f; ++i) p += out * 5.0f;
        lay.marina    = p;
        lay.marinaDir = out;
        m.channel     = {p + out * 60.0f, p + out * 420.0f + glm::vec2(260.0f, 0.0f), longGapMid - oceanN * 700.0f, longGapMid, longGapMid + oceanN * 1700.0f};
    }
    // ---- Islets and sandbars in the bay (and a few on the ocean side) ----
    {
        const float area  = (m.params.sizeKm / 8.0f) * (m.params.sizeKm / 8.0f);
        const int   inBay = static_cast<int>(std::round(38.0f * area)), outside = static_cast<int>(std::round(6.0f * area));
        auto        clear = [&](glm::vec2 p, float r) {
            if (std::max(std::abs(p.x), std::abs(p.y)) > 0.84f * H - r) return false;
            for (const IslandBlob& b : m.blobs) {
                if (glm::length(p - b.c) < r + std::max(b.r.x, b.r.y) + 160.0f) return false;
            }
            if (PolyDist(m.channel, p) < r + 90.0f) return false;
            // Away from where the roads will run (town to the keys, the causeway north).
            if (SegDist(p, m.townCentre, keyEnds.front().first) < r + 120.0f) return false;
            if (SegDist(p, glm::vec2(-0.57f, -0.33f) * H, north) < r + 120.0f) return false;
            return true;
        };
        int placed = 0, tries = 0;
        while (placed < inBay + outside && tries < 6000) {
            ++tries;
            const bool ocean = placed >= inBay;
            glm::vec2  p{rng.Range(-0.85f, 0.85f) * H, rng.Range(-0.85f, 0.85f) * H};
            float      sideSign;
            const float d = PolyDist(m.spine, p, &sideSign);
            if (!ocean && (sideSign > 0.0f || d < 250.0f)) continue;
            if (ocean && (sideSign < 0.0f || d < 300.0f || d > 800.0f)) continue;
            const float roll = rng();
            IslandKind  kind = roll < 0.42f ? IslandKind::Mangrove : roll < 0.80f ? IslandKind::Sandbar : IslandKind::Hammock;
            if (ocean) kind = roll < 0.5f ? IslandKind::Sandbar : IslandKind::Mangrove;
            glm::vec2 r;
            float     top;
            if (kind == IslandKind::Mangrove) r = {rng.Range(40.0f, 150.0f), 0.0f}, r.y = r.x * rng.Range(0.5f, 0.9f), top = rng.Range(0.6f, 1.0f);
            else if (kind == IslandKind::Sandbar) r = {rng.Range(90.0f, 320.0f), rng.Range(18.0f, 55.0f)}, top = rng.Range(-0.35f, 0.25f);
            else r = {rng.Range(110.0f, 260.0f), 0.0f}, r.y = r.x * rng.Range(0.45f, 0.8f), top = rng.Range(2.0f, 3.2f);
            if (!clear(p, std::max(r.x, r.y))) continue;
            const int id = static_cast<int>(m.islands.size());
            static const char* kIslet[] = {"Ilhota", "Coroa", "Ilhota do Mangue"};
            m.islands.push_back({std::string(kIslet[kind == IslandKind::Sandbar ? 1 : kind == IslandKind::Mangrove ? 2 : 0]) + " " + std::to_string(id), p, kind});
            const float ang = rng.Range(0.0f, 180.0f);
            add(p, r, ang, top, kind, id);
            if (kind != IslandKind::Sandbar && rng() < 0.6f) add(p + Rot({r.x * 0.6f, 0.0f}, Radians(ang + rng.Range(-60.0f, 60.0f))), r * rng.Range(0.4f, 0.7f), ang + 40.0f, top, kind, id);
            ++placed;
        }
    }
    // ---- The roads' lines (heights come once the land is known) ----
    lay.highway.push_back(m.townCentre + Rot({60.0f, 0.0f}, m.townAngle));
    for (const auto& e : keyEnds) lay.highway.push_back(e.first), lay.highway.push_back(e.second);
    lay.oldRoad = {m.townCentre + Rot({-140.0f, 190.0f}, m.townAngle), glm::vec2(-0.57f, -0.33f) * H, north + glm::vec2(0.0f, -0.03f) * H, north + glm::vec2(0.03f, 0.01f) * H};
    // Boats: moored at the harbour, anchored in the bay, one in the channel.
    {
        const glm::vec2 side{lay.marinaDir.y, -lay.marinaDir.x};
        for (int i = 0; i < 6; ++i) {
            const glm::vec2 p = lay.marina + lay.marinaDir * (28.0f + 14.0f * static_cast<float>(i / 2)) + side * ((i % 2 ? 1.0f : -1.0f) * 7.5f);
            m.boats.push_back({{p.x, 0.0f, p.y}, std::atan2(lay.marinaDir.x, lay.marinaDir.y), rng.Range(6.0f, 9.5f), i % 3});
        }
        for (int i = 0; i < 5; ++i) {
            const glm::vec2 p = glm::mix(m.channel[1], m.channel[2], 0.15f + 0.17f * static_cast<float>(i)) + side * rng.Range(-260.0f, 260.0f);
            m.boats.push_back({{p.x, 0.0f, p.y}, rng.Range(0.0f, 6.28f), rng.Range(5.5f, 8.0f), i % 3});
        }
        const glm::vec2 c = glm::mix(m.channel[2], m.channel[3], 0.5f);
        m.boats.push_back({{c.x, 0.0f, c.y}, std::atan2(oceanN.x, oceanN.y), 8.5f, 1});
    }
}

// The roads made from their lines: each line cut, every few metres, into stretches on land (a
// road on the ground) and over the water (a bridge). Heights from the land itself, smoothed.
void MakeRoads(IslandMap& m, const Layout& lay) {
    auto build = [&](const std::vector<glm::vec2>& line, float width, bool highway, bool oldBridge) {
        std::vector<glm::vec2> pts;
        for (size_t i = 0; i + 1 < line.size(); ++i) {
            const float len = glm::length(line[i + 1] - line[i]);
            const int   n   = std::max(1, static_cast<int>(len / 6.0f));
            for (int k = 0; k < n; ++k) pts.push_back(glm::mix(line[i], line[i + 1], static_cast<float>(k) / static_cast<float>(n)));
        }
        pts.push_back(line.back());
        std::vector<char>  land(pts.size());
        std::vector<float> y(pts.size());
        for (size_t i = 0; i < pts.size(); ++i) {
            land[i] = m.LandMetres(pts[i].x, pts[i].y) > 8.0f && m.RawHeight(pts[i].x, pts[i].y) > 0.6f;
            y[i]    = std::max(m.RawHeight(pts[i].x, pts[i].y), 1.15f);
        }
        // Smoothed along the road (a road does not follow every bump).
        std::vector<float> ys(y.size());
        for (size_t i = 0; i < y.size(); ++i) {
            float s = 0.0f, w = 0.0f;
            for (int k = -8; k <= 8; ++k) {
                const size_t j = static_cast<size_t>(std::clamp(static_cast<int>(i) + k, 0, static_cast<int>(y.size()) - 1));
                if (!land[j]) continue;
                s += y[j], w += 1.0f;
            }
            ys[i] = w > 0.0f ? s / w : y[i];
        }
        // Water runs shorter than 25 m are filled (a creek under the road): land.
        size_t i = 0;
        while (i < pts.size()) {
            const bool   on = land[i];
            size_t       j  = i;
            while (j < pts.size() && land[j] == on) ++j;
            if (on) {
                IslandRoad r;
                r.width   = width;
                r.highway = highway;
                for (size_t k = i; k < j; ++k) r.pts.push_back({pts[k].x, ys[k], pts[k].y});
                if (r.pts.size() >= 2) m.roads.push_back(r);
            } else if (i > 0 && j < pts.size()) {
                // A bridge from the last point on land to the next, its ends a stretch into the land.
                IslandBridge b;
                const size_t a0 = i - 1, b0 = j;
                b.a     = {pts[a0].x, ys[a0], pts[a0].y};
                b.b     = {pts[b0].x, ys[b0], pts[b0].y};
                b.width = oldBridge ? 7.6f : 10.5f;
                b.old   = oldBridge;
                m.bridges.push_back(b);
            }
            i = j;
        }
    };
    build(lay.highway, 8.0f, true, false);
    build(lay.oldRoad, 6.5f, false, true);
    // The town's streets: a grid turned to the coast, kept where it is on firm land.
    {
        const float street = 96.0f;
        for (int axis = 0; axis < 2; ++axis) {
            for (int i = -3; i <= 3; ++i) {
                std::vector<glm::vec2> line;
                for (float a = -3.4f * street; a <= 3.4f * street; a += 6.0f) {
                    const glm::vec2 local = axis == 0 ? glm::vec2(a, static_cast<float>(i) * street) : glm::vec2(static_cast<float>(i) * street, a);
                    line.push_back(m.townCentre + Rot(local, m.townAngle));
                }
                // Keep the runs on land as streets.
                std::vector<glm::vec2> run;
                auto flush = [&] {
                    if (run.size() >= 10) {
                        IslandRoad r;
                        r.width = 7.0f;
                        for (const glm::vec2& p : run) r.pts.push_back({p.x, std::max(m.RawHeight(p.x, p.y), 1.15f), p.y});
                        // (smoothed: a street keeps an even grade)
                        std::vector<float> ys;
                        for (size_t k = 0; k < r.pts.size(); ++k) {
                            float s = 0.0f, w = 0.0f;
                            for (int d = -6; d <= 6; ++d) {
                                const int j = std::clamp(static_cast<int>(k) + d, 0, static_cast<int>(r.pts.size()) - 1);
                                s += r.pts[static_cast<size_t>(j)].y, w += 1.0f;
                            }
                            ys.push_back(s / w);
                        }
                        for (size_t k = 0; k < r.pts.size(); ++k) r.pts[k].y = ys[k];
                        m.roads.push_back(r);
                    }
                    run.clear();
                };
                for (const glm::vec2& p : line) {
                    if (m.LandMetres(p.x, p.y) > 22.0f && m.RawHeight(p.x, p.y) > 0.9f) run.push_back(p);
                    else flush();
                }
                flush();
            }
        }
    }
    // Segments and the cells that find them.
    m.roadSegments.clear();
    m.roadCells.clear();
    for (const IslandRoad& r : m.roads) {
        for (size_t i = 0; i + 1 < r.pts.size(); ++i) {
            IslandMap::Segment s;
            s.a = {r.pts[i].x, r.pts[i].z}, s.b = {r.pts[i + 1].x, r.pts[i + 1].z};
            s.ya = r.pts[i].y, s.yb = r.pts[i + 1].y;
            s.halfWidth = 0.5f * r.width + 1.2f;
            const int id = static_cast<int>(m.roadSegments.size());
            m.roadSegments.push_back(s);
            const float reach = s.halfWidth + 14.0f;
            const glm::vec2 lo = glm::min(s.a, s.b) - glm::vec2(reach), hi = glm::max(s.a, s.b) + glm::vec2(reach);
            for (int cx = static_cast<int>(std::floor(lo.x / 64.0f)); cx <= static_cast<int>(std::floor(hi.x / 64.0f)); ++cx)
                for (int cz = static_cast<int>(std::floor(lo.y / 64.0f)); cz <= static_cast<int>(std::floor(hi.y / 64.0f)); ++cz) m.roadCells[CellKey(cx, cz)].push_back(id);
        }
    }
}

// The ground with the roads laid on it: flat across a road, eased into the land beside it.
float FinalHeight(const IslandMap& m, float x, float z) {
    float h  = m.RawHeight(x, z);
    auto  it = m.roadCells.find(CellKey(static_cast<int>(std::floor(x / 64.0f)), static_cast<int>(std::floor(z / 64.0f))));
    if (it == m.roadCells.end()) return h;
    float bestW = 0.0f, bestY = h;
    for (int si : it->second) {
        const IslandMap::Segment& s = m.roadSegments[static_cast<size_t>(si)];
        float                     t;
        const float               d = SegDist({x, z}, s.a, s.b, &t);
        const float               w = 1.0f - Smooth(s.halfWidth, s.halfWidth + 12.0f, d);
        if (w > bestW) bestW = w, bestY = glm::mix(s.ya, s.yb, t) - 0.02f;
    }
    return glm::mix(h, bestY, bestW);
}

void MakePlants(IslandMap& m) {
    struct KindRule {
        PlantKind kind;
        float     spacing;
    };
    const float dens = std::max(m.params.density, 0.0f);
    if (dens <= 0.0f) return;
    const KindRule rules[] = {{PlantKind::Mangrove, 5.5f}, {PlantKind::Broadleaf, 7.0f}, {PlantKind::Palm, 9.0f}, {PlantKind::Shrub, 5.0f}};
    const glm::vec2 T = m.townCentre;
    std::vector<std::vector<PlantInstance>> rows;
    for (const KindRule& rule : rules) {
        const float sp = rule.spacing / std::sqrt(dens);
        const int   n  = static_cast<int>(2.0f * m.half / sp);
        std::vector<std::vector<PlantInstance>> found(static_cast<size_t>(n));
        const uint32_t seed = m.params.seed * 31u + static_cast<uint32_t>(rule.kind) * 7919u;
        ParallelFor(n, [&](int iz) {
            auto& out = found[static_cast<size_t>(iz)];
            for (int ix = 0; ix < n; ++ix) {
                const float x = -m.half + (static_cast<float>(ix) + Hash01(ix, iz, seed)) * sp;
                const float z = -m.half + (static_cast<float>(iz) + Hash01(ix, iz, seed + 1)) * sp;
                const float h = m.Height(x, z);
                if (h < -1.1f) continue;
                IslandKind  kind;
                const float s    = m.LandMetres(x, z, &kind);
                const float roll = Hash01(ix, iz, seed + 2);
                const float patch = Fbm(x * 0.009f, z * 0.009f, 3, seed + 3);
                const float road  = m.RoadDistance(x, z);
                const float town  = glm::length(glm::vec2(x, z) - T);
                float       p     = 0.0f;
                switch (rule.kind) {
                    case PlantKind::Mangrove: {
                        if (s < -16.0f || h > 1.3f || road < 4.0f) break;
                        const bool islet = kind == IslandKind::Mangrove;
                        if (!islet && (s > 12.0f || m.Coarse(m.sideField, x, z) > -60.0f)) break;  // keys: the bay side only
                        if (kind == IslandKind::Sandbar) break;
                        p = (islet ? 0.95f : 0.85f) * Smooth(0.25f, 0.42f, patch);
                        break;
                    }
                    case PlantKind::Broadleaf:
                        if (s < 14.0f || h < 1.0f || road < 4.5f || kind == IslandKind::Sandbar) break;
                        p = 0.85f * Smooth(0.36f, 0.52f, patch);
                        if (town < 480.0f) p *= 0.12f;
                        break;
                    case PlantKind::Palm:
                        if (h < 0.35f || road < 3.0f) break;
                        if (kind == IslandKind::Sandbar) p = 0.05f;
                        else if (s > 2.0f && s < 40.0f) p = 0.34f * Smooth(0.3f, 0.5f, patch + 0.2f);
                        else if (s >= 40.0f) p = 0.06f;
                        if (town < 480.0f) p = road < 9.0f ? 0.5f : p * 0.3f;  // along the town's streets
                        break;
                    case PlantKind::Shrub:
                        if (s < 4.0f || h < 0.6f || road < 3.5f || kind == IslandKind::Sandbar) break;
                        p = 0.32f * Smooth(0.3f, 0.6f, patch);
                        if (town < 400.0f) p *= 0.3f;
                        break;
                    default: break;
                }
                if (roll >= p) continue;
                if (rule.kind != PlantKind::Mangrove && m.Normal(x, z).y < 0.82f) continue;
                PlantInstance pi;
                pi.kind  = rule.kind;
                pi.pos   = {x, h, z};
                pi.yaw   = Hash01(ix, iz, seed + 4) * 6.2831853f;
                pi.shade = static_cast<uint8_t>(Hash01(ix, iz, seed + 5) * 255.0f);
                const float r6 = Hash01(ix, iz, seed + 6);
                switch (rule.kind) {
                    case PlantKind::Palm: pi.scale = 0.78f + 0.5f * r6, pi.lean = 0.05f + 0.32f * Hash01(ix, iz, seed + 7); break;
                    case PlantKind::Mangrove: pi.scale = 0.7f + 0.65f * r6 * Smooth(-12.0f, 8.0f, s + 6.0f) + 0.15f; break;
                    case PlantKind::Broadleaf: pi.scale = 0.7f + 0.75f * r6; break;
                    default: pi.scale = 0.6f + 0.7f * r6; break;
                }
                if (rule.kind == PlantKind::Mangrove) pi.pos.y = std::max(h, -0.25f);
                out.push_back(pi);
            }
        });
        for (auto& f : found) rows.push_back(std::move(f));
    }
    m.cells = static_cast<int>(std::ceil(2.0f * m.half / m.cellSize));
    auto cellOf = [&](const PlantInstance& p) {
        const int cx = std::clamp(static_cast<int>((p.pos.x + m.half) / m.cellSize), 0, m.cells - 1);
        const int cz = std::clamp(static_cast<int>((p.pos.z + m.half) / m.cellSize), 0, m.cells - 1);
        return cx + m.cells * cz;
    };
    size_t total = 0;
    for (const auto& r : rows) total += r.size();
    m.plants.clear();
    m.plants.reserve(total);
    for (auto& r : rows) m.plants.insert(m.plants.end(), r.begin(), r.end());
    std::stable_sort(m.plants.begin(), m.plants.end(), [&](const PlantInstance& a, const PlantInstance& b) { return cellOf(a) < cellOf(b); });
    m.cellStart.assign(static_cast<size_t>(m.cells * m.cells + 1), 0u);
    for (const PlantInstance& p : m.plants) ++m.cellStart[static_cast<size_t>(cellOf(p)) + 1];
    for (size_t i = 1; i < m.cellStart.size(); ++i) m.cellStart[i] += m.cellStart[i - 1];
}

bool ReadCache(IslandMap& m, const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    uint32_t magic = 0, version = 0, keyLen = 0;
    f.read(reinterpret_cast<char*>(&magic), 4).read(reinterpret_cast<char*>(&version), 4).read(reinterpret_cast<char*>(&keyLen), 4);
    if (!f || magic != 0x31534c49u || version != kCacheVersion || keyLen > 200) return false;
    std::string key(keyLen, ' ');
    f.read(key.data(), keyLen);
    if (key != m.params.Key()) return false;
    int32_t  samples = 0;
    uint64_t plantCount = 0;
    f.read(reinterpret_cast<char*>(&samples), 4);
    if (samples != m.samples) return false;
    m.heights.resize(static_cast<size_t>(samples) * static_cast<size_t>(samples));
    f.read(reinterpret_cast<char*>(m.heights.data()), static_cast<std::streamsize>(m.heights.size() * sizeof(float)));
    f.read(reinterpret_cast<char*>(&plantCount), 8);
    if (!f || plantCount > 100000000ull) return false;
    m.plants.resize(plantCount);
    f.read(reinterpret_cast<char*>(m.plants.data()), static_cast<std::streamsize>(plantCount * sizeof(PlantInstance)));
    int32_t cells = 0;
    f.read(reinterpret_cast<char*>(&cells), 4);
    m.cells = cells;
    m.cellStart.resize(static_cast<size_t>(cells * cells + 1));
    f.read(reinterpret_cast<char*>(m.cellStart.data()), static_cast<std::streamsize>(m.cellStart.size() * sizeof(uint32_t)));
    m.timing.cacheBytes = static_cast<size_t>(f.tellg());
    return static_cast<bool>(f);
}

void WriteCache(IslandMap& m, const std::string& path) {
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
    const std::string tmp = path + ".part";
    {
        std::ofstream f(tmp, std::ios::binary);
        if (!f) return;
        const uint32_t    magic = 0x31534c49u, version = kCacheVersion;
        const std::string key   = m.params.Key();
        const uint32_t    keyLen = static_cast<uint32_t>(key.size());
        const int32_t     samples = m.samples, cells = m.cells;
        const uint64_t    plantCount = m.plants.size();
        f.write(reinterpret_cast<const char*>(&magic), 4).write(reinterpret_cast<const char*>(&version), 4).write(reinterpret_cast<const char*>(&keyLen), 4);
        f.write(key.data(), keyLen);
        f.write(reinterpret_cast<const char*>(&samples), 4);
        f.write(reinterpret_cast<const char*>(m.heights.data()), static_cast<std::streamsize>(m.heights.size() * sizeof(float)));
        f.write(reinterpret_cast<const char*>(&plantCount), 8);
        f.write(reinterpret_cast<const char*>(m.plants.data()), static_cast<std::streamsize>(plantCount * sizeof(PlantInstance)));
        f.write(reinterpret_cast<const char*>(&cells), 4);
        f.write(reinterpret_cast<const char*>(m.cellStart.data()), static_cast<std::streamsize>(m.cellStart.size() * sizeof(uint32_t)));
        m.timing.cacheBytes = static_cast<size_t>(f.tellp());
    }
    std::filesystem::rename(tmp, path, ec);
}

void MakeFlight(IslandMap& m, const Layout& lay) {
    // The longest highway bridge: the fly-over runs along it.
    const IslandBridge* longBridge = nullptr;
    for (const IslandBridge& b : m.bridges) {
        if (!b.old && (!longBridge || glm::length(b.b - b.a) > glm::length(longBridge->b - longBridge->a))) longBridge = &b;
    }
    if (!longBridge) return;
    const glm::vec3 A = longBridge->a, B = longBridge->b;
    const glm::vec3 along = glm::normalize(glm::vec3(B.x - A.x, 0.0f, B.z - A.z));
    const glm::vec3 ocean{along.z, 0.0f, -along.x};
    const glm::vec3 mid  = 0.5f * (A + B) + glm::vec3(0.0f, 6.0f, 0.0f);
    const glm::vec3 up{0.0f, 1.0f, 0.0f};
    const glm::vec3 marina{lay.marina.x, 0.0f, lay.marina.y}, town{m.townCentre.x, 0.0f, m.townCentre.y};
    // A bay islet near the way from the bridge to the harbour.
    glm::vec3 islet = 0.5f * (mid + marina);
    float     best  = 1e9f;
    for (const IslandInfo& i : m.islands) {
        if (i.kind != IslandKind::Mangrove && i.kind != IslandKind::Sandbar) continue;
        const glm::vec2 p = i.c;
        const float     d = SegDist(p, {mid.x, mid.z}, {marina.x, marina.z});
        if (d < best) best = d, islet = {p.x, 0.0f, p.y};
    }
    const float L = glm::length(B - A);
    m.flight = {
        {0.0f, mid + ocean * 1300.0f + up * 320.0f - along * 400.0f, mid},
        {9.0f, mid + ocean * 260.0f + up * 45.0f - along * (0.45f * L), mid + along * (0.1f * L)},
        {18.0f, A + along * (0.25f * L) + ocean * 24.0f + up * 16.0f, A + along * (0.25f * L + 200.0f) + up * 6.0f},
        {28.0f, A + along * (0.85f * L) - ocean * 30.0f + up * 12.0f, islet + up * 2.0f},
        {40.0f, islet - glm::normalize(islet - marina) * -60.0f + up * 7.0f, marina + up * 4.0f},
        {50.0f, marina + glm::normalize(marina - islet) * -120.0f + up * 35.0f, town + up * 6.0f},
        {60.0f, town + up * 90.0f, town + glm::normalize(mid - town) * 600.0f},
        {72.0f, town + up * 850.0f - glm::normalize(mid - town) * 900.0f, mid + glm::normalize(mid - town) * 1500.0f},
    };
}

}  // namespace

// ---------------------------------------------------------------------------------------------
std::shared_ptr<IslandMap> IslandMap::Make(const IslandParams& p) {
    using Clock      = std::chrono::steady_clock;
    auto secs        = [](Clock::time_point a) { return std::chrono::duration<double>(Clock::now() - a).count(); };
    auto m           = std::make_shared<IslandMap>();
    m->params        = p;
    m->half          = p.sizeKm * 500.0f;
    m->spacing       = p.gridM;
    m->samples       = static_cast<int>(std::round(2.0f * m->half / m->spacing)) + 1;
    auto       t0    = Clock::now();
    Layout     lay;
    MakeLayout(*m, lay);
    // The coarse fields: which side of the chain (signed distance), how far from the channel.
    m->coarseN = static_cast<int>(2.0f * m->half / m->coarseStep) + 2;
    m->sideField.assign(static_cast<size_t>(m->coarseN) * static_cast<size_t>(m->coarseN), 0.0f);
    m->channelField.assign(m->sideField.size(), 0.0f);
    ParallelFor(m->coarseN, [&](int iz) {
        for (int ix = 0; ix < m->coarseN; ++ix) {
            const glm::vec2 q{-m->half + static_cast<float>(ix) * m->coarseStep, -m->half + static_cast<float>(iz) * m->coarseStep};
            float           sgn, past;
            const float     d = PolyDist(m->spine, q, &sgn, &past);
            const size_t    i = static_cast<size_t>(iz) * static_cast<size_t>(m->coarseN) + static_cast<size_t>(ix);
            // Past the chain's ends the ocean gives way to the bay's flats (the town island, at its
            // south-west end, stands in shallow water all round).
            m->sideField[i]    = d * sgn - 2.5f * past;
            m->channelField[i] = PolyDist(m->channel, q);
        }
    });
    // (The blob table again, with every blob now: the islets came after the harbour was found.)
    {
        auto& fast = FastTable()[m.get()];
        fast.b.clear();
        for (const IslandBlob& b : m->blobs) {
            BlobFast f;
            f.c = b.c, f.invR = 1.0f / b.r, f.cs = std::cos(b.angle), f.sn = std::sin(b.angle);
            f.rmin = std::min(b.r.x, b.r.y), f.rmax = std::max(b.r.x, b.r.y), f.top = b.top, f.kind = static_cast<int>(b.kind);
            f.warp  = std::min(32.0f, 0.22f * f.rmin);
            f.shelf = b.kind == IslandKind::Mangrove ? 45.0f : b.kind == IslandKind::Sandbar ? 60.0f : 75.0f;
            f.beach = b.kind == IslandKind::Mangrove ? 5.0f : b.kind == IslandKind::Town ? 22.0f : 16.0f;
            fast.b.push_back(f);
        }
        m->blobCells.clear();
        for (size_t bi = 0; bi < m->blobs.size(); ++bi) {
            const IslandBlob& b = m->blobs[bi];
            const float       R = std::max(b.r.x, b.r.y) + 140.0f;
            for (int cx = static_cast<int>(std::floor((b.c.x - R) / 128.0f)); cx <= static_cast<int>(std::floor((b.c.x + R) / 128.0f)); ++cx)
                for (int cz = static_cast<int>(std::floor((b.c.y - R) / 128.0f)); cz <= static_cast<int>(std::floor((b.c.y + R) / 128.0f)); ++cz) m->blobCells[CellKey(cx, cz)].push_back(static_cast<int>(bi));
        }
    }
    m->marina     = lay.marina;
    m->marinaDir  = lay.marinaDir;
    m->lighthouse = lay.lighthouse;
    MakeRoads(*m, lay);
    MakeFlight(*m, lay);
    m->timing.layout = secs(t0);

    const std::string cache = "cache/islands_" + p.Key() + ".bin";
    t0 = Clock::now();
    if (p.useCache && !p.remakeCache && ReadCache(*m, cache)) {
        m->timing.fromCache = true;
        m->timing.cacheRead = secs(t0);
        return m;
    }
    // The height map, row by row on every core.
    t0 = Clock::now();
    m->heights.assign(static_cast<size_t>(m->samples) * static_cast<size_t>(m->samples), 0.0f);
    m->timing.threads = ParallelFor(m->samples, [&](int iz) {
        const float z = -m->half + static_cast<float>(iz) * m->spacing;
        float*      row = m->heights.data() + static_cast<size_t>(iz) * static_cast<size_t>(m->samples);
        for (int ix = 0; ix < m->samples; ++ix) row[ix] = FinalHeight(*m, -m->half + static_cast<float>(ix) * m->spacing, z);
    });
    m->timing.heights = secs(t0);
    t0 = Clock::now();
    MakePlants(*m);
    m->timing.plants = secs(t0);
    if (p.useCache) {
        t0 = Clock::now();
        WriteCache(*m, cache);
        m->timing.cacheWrite = secs(t0);
    }
    return m;
}

// ---------------------------------------------------------------------------------------------
void IslandGround::Keep(PhysicsWorld& physics, const IslandMap& map, const std::vector<glm::vec3>& around, float reach) {
    const auto  t0   = std::chrono::steady_clock::now();
    const int   n    = kTileSamples - 1;
    const float side = static_cast<float>(n) * map.spacing;
    const int   last = (map.samples - 2) / n;
    auto        corner = [&](int tx, int tz) { return glm::vec2(-map.half + static_cast<float>(tx) * side, -map.half + static_cast<float>(tz) * side); };
    // Made where wanted.
    for (const glm::vec3& p : around) {
        const int x0 = static_cast<int>(std::floor((p.x - reach + map.half) / side)), x1 = static_cast<int>(std::floor((p.x + reach + map.half) / side));
        const int z0 = static_cast<int>(std::floor((p.z - reach + map.half) / side)), z1 = static_cast<int>(std::floor((p.z + reach + map.half) / side));
        for (int tz = std::max(z0, 0); tz <= std::min(z1, last); ++tz) {
            for (int tx = std::max(x0, 0); tx <= std::min(x1, last); ++tx) {
                const int64_t key = CellKey(tx, tz);
                if (tiles_.count(key)) continue;
                auto data = std::make_shared<std::vector<float>>(static_cast<size_t>(kTileSamples * kTileSamples));
                for (int j = 0; j < kTileSamples; ++j)
                    for (int i = 0; i < kTileSamples; ++i) (*data)[static_cast<size_t>(j * kTileSamples + i)] = map.Sample(tx * n + i, tz * n + j);
                ShapeDesc s;
                s.type     = ShapeDesc::Heightfield;
                s.heights  = data;
                s.columns  = kTileSamples;
                s.rows     = kTileSamples;
                s.spacing  = map.spacing;
                const glm::vec2 c = corner(tx, tz);
                BodyTag tag{BodyKind::World, -1, -1, true};
                Tile    t;
                t.body       = physics.AddBody(s, {glm::vec3(c.x, 0.0f, c.y), kQuatIdentity}, 0.0f, Layer::Static, Layer::All, tag, 0.85f, 0.05f);
                tiles_[key]  = t;
                ++made_;
            }
        }
    }
    // Let go of those far from everything.
    for (auto it = tiles_.begin(); it != tiles_.end();) {
        const int       tx = static_cast<int>(it->first >> 32), tz = static_cast<int>(static_cast<int32_t>(it->first & 0xffffffff));
        const glm::vec2 c  = corner(tx, tz) + glm::vec2(0.5f * side);
        bool            keep = false;
        for (const glm::vec3& p : around) {
            // (Made where the square of `reach` round a point touched it; let go once that square
            // is 32 m clear of it: a car going to and fro over a tile's edge does not remake it.)
            const float dx = std::max(0.0f, std::abs(p.x - c.x) - 0.5f * side), dz = std::max(0.0f, std::abs(p.z - c.y) - 0.5f * side);
            keep           = keep || std::max(dx, dz) < reach + 32.0f;
        }
        if (!keep) {
            physics.RemoveBody(it->second.body);
            it = tiles_.erase(it);
        } else {
            ++it;
        }
    }
    lastMs_  = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    worstMs_ = std::max(worstMs_, lastMs_);
}

}  // namespace loco
