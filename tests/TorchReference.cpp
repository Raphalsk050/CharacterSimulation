// TorchReference.cpp - the torch's light worked out on the processor by tracing paths, nothing
// left out: the yardstick the game's patches and probes are held against.
//
//   loco_tests reference <x,y,z,dx,dy,dz> [-player <marker>] [-spp n] [-bounces n] [-lift m]
//                        [-only <regex>] [-patches] [-image ex,ey,ez,tx,ty,tz <out.png>]
//                        [-width n] [-pixel n] [-exposure e]
//       In the torch's lab (LOCO_LEVEL=gi, whatever the variable says): the torch held at x,y,z
//       pointing along dx,dy,dz, as the renderer draws it (point_lights.glsl, spotCone: the core
//       and the spill with their smooth edges, the range's window, 1 / max(d2, 0.04); the
//       FlashlightSettings the game uses).
//       What is there: the level's boxes in the physics (not walkways), glass letting 85% through
//       each time it is crossed, each box matte by its colour as LevelFlashlightCast takes it
//       (capped at 0.92, metal at 0.6 of it). -player <marker>: the player stood there idle for
//       2 s, its body (the ragdoll's capsules, boxes and spheres where the physics has them)
//       matte at 0.5; without it, no body at all.
//       For each reading of the level within 15 m of the torch (and matching -only), the light
//       falling on its face (the same unit as the game's "## torch" lines), each colour:
//         ## ref <reading> direct R G B bounce1 R G B bounces R G B err E three R G B
//       direct: the beam's own; bounce1: what reaches it off one surface; bounces: off any number
//       of them; three: off one to three (what the game's patches stand for); err: the standard
//       error of `bounces`, the colours' mean.
//       The estimator: a path from the reading, each step spread by the cosine off the surface,
//       at each surface met the beam's light there (a ray to the torch) times the colours met on
//       the way; up to -bounces surfaces (64), past the third each step kept by chance (by the
//       surface's colour, the path's light divided by that chance). -spp paths a reading (1048576),
//       a fixed seed, split over every processor in fixed pieces: the same numbers every run.
//       -lift m: read that far off the surface (the game's "## torch" lines are at 0.08).
//       -patches: also the game's own patches summed at each reading, as the game prints them
//         ## patches <reading> R G B
//       -image: what a pinhole camera at e looking at t sees (50 degrees high, 16:9, -width
//       pixels across, 640; -pixel paths a pixel, 128): radiance times -exposure (20, the lab
//       zone's), clipped, through the sRGB curve, as PNG.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include "TestKit.h"
#include "physics/PhysicsWorld.h"
#include "world/Flashlight.h"
#include "world/Level.h"

using namespace kit;
using namespace loco;

namespace {

constexpr float kLift = 2e-4f;  // m off a surface a ray starts from

// --- What the light meets ------------------------------------------------------------------

struct RefHit {
    float     t = 0.0f;
    glm::vec3 point{0.0f}, normal{0.0f, 1.0f, 0.0f};  // the normal facing back along the ray
    glm::vec3 albedo{0.0f};
    float     through = 1.0f;  // what glass on the way let through
};

class RefScene {
public:
    struct Box {
        glm::vec3 center{0.0f}, half{0.5f};
        glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f}, inv{1.0f, 0.0f, 0.0f, 0.0f};
        glm::vec3 albedo{0.5f};
        bool      glass = false;
    };
    // A part of a body: a capsule along its local y (`half`.y between the centres and its middle),
    // a box, a sphere.
    struct Part {
        enum Kind { Capsule, Cube, Ball } kind = Capsule;
        glm::vec3 pos{0.0f}, half{0.5f};
        glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f}, inv{1.0f, 0.0f, 0.0f, 0.0f};
        float     radius = 0.1f;
    };
    std::vector<Box>  boxes;
    std::vector<Part> body;
    glm::vec3         bodyAlbedo{0.5f};

    void AddBox(const glm::vec3& center, const glm::vec3& half, const glm::quat& rot, const glm::vec3& albedo, bool glass = false) {
        Box b;
        b.center = center, b.half = half, b.rot = rot, b.inv = glm::inverse(rot), b.albedo = albedo, b.glass = glass;
        boxes.push_back(b);
    }
    void Span(const glm::vec3& lo, const glm::vec3& hi, const glm::vec3& albedo) { AddBox(0.5f * (lo + hi), 0.5f * (hi - lo), glm::quat(1.0f, 0.0f, 0.0f, 0.0f), albedo); }

    // The nearest thing that is not glass along o + d t, t in (0, tmax); the glass crossed before it.
    bool Trace(const glm::vec3& o, const glm::vec3& d, float tmax, RefHit& out) const {
        float     best = tmax;
        glm::vec3 n(0.0f), albedo(0.0f);
        bool      got = false;
        for (const Box& b : boxes) {
            if (b.glass) continue;
            float     t;
            glm::vec3 m;
            if (HitBox(b, o, d, best, t, m)) best = t, n = m, albedo = b.albedo, got = true;
        }
        for (const Part& p : body) {
            float     t;
            glm::vec3 m;
            if (HitPart(p, o, d, best, t, m)) best = t, n = m, albedo = bodyAlbedo, got = true;
        }
        out.through = Glass(o, d, got ? best : tmax);
        if (!got) return false;
        out.t      = best;
        out.point  = o + d * best;
        out.normal = glm::dot(n, d) > 0.0f ? -n : n;
        out.albedo = albedo;
        return true;
    }
    // What gets from a to b: 0 if something stands between, else what glass lets through.
    float Clear(const glm::vec3& a, const glm::vec3& b) const {
        const glm::vec3 v = b - a;
        const float     len = glm::length(v);
        if (len < 1e-6f) return 1.0f;
        const glm::vec3 d = v / len;
        float           t;
        glm::vec3       m;
        for (const Box& x : boxes)
            if (!x.glass && HitBox(x, a, d, len, t, m)) return 0.0f;
        for (const Part& p : body)
            if (HitPart(p, a, d, len, t, m)) return 0.0f;
        return Glass(a, d, len);
    }

private:
    static float Inv(float x) { return std::abs(x) < 1e-12f ? (x < 0.0f ? -1e12f : 1e12f) : 1.0f / x; }
    // Where the ray goes into the box, if it does between 0 and tmax (not from inside it: the
    // physics' rays do not meet a box they start in either).
    static bool HitBox(const Box& b, const glm::vec3& o, const glm::vec3& d, float tmax, float& t, glm::vec3& n) {
        const glm::vec3 lo = b.inv * (o - b.center), ld = b.inv * d;
        float           tIn = -1e30f, tOut = 1e30f;
        int             axis = 0;
        for (int k = 0; k < 3; ++k) {
            const float r  = Inv(ld[k]);
            float       t0 = (-b.half[k] - lo[k]) * r, t1 = (b.half[k] - lo[k]) * r;
            if (t0 > t1) std::swap(t0, t1);
            if (t0 > tIn) tIn = t0, axis = k;
            tOut = std::min(tOut, t1);
        }
        if (tIn > tOut || tIn <= 0.0f || tIn >= tmax) return false;
        glm::vec3 m(0.0f);
        m[axis] = ld[axis] > 0.0f ? -1.0f : 1.0f;
        t = tIn, n = b.rot * m;
        return true;
    }
    static bool HitPart(const Part& p, const glm::vec3& o, const glm::vec3& d, float tmax, float& t, glm::vec3& n) {
        if (p.kind == Part::Cube) {
            Box b;
            b.center = p.pos, b.half = p.half, b.rot = p.rot, b.inv = p.inv;
            return HitBox(b, o, d, tmax, t, n);
        }
        if (p.kind == Part::Ball) return HitBall(p.pos, p.radius, o, d, tmax, t, n);
        // The capsule: its side, then the ball at the end it is met nearer to.
        const glm::vec3 a = p.pos + p.rot * glm::vec3(0.0f, -p.half.y, 0.0f), e = p.pos + p.rot * glm::vec3(0.0f, p.half.y, 0.0f);
        const glm::vec3 ba = e - a, oa = o - a;
        const float     baba = glm::dot(ba, ba), bard = glm::dot(ba, d), baoa = glm::dot(ba, oa), rdoa = glm::dot(d, oa), oaoa = glm::dot(oa, oa);
        const float     qa = baba - bard * bard, qb = baba * rdoa - baoa * bard, qc = baba * oaoa - baoa * baoa - p.radius * p.radius * baba;
        if (qa > 1e-12f) {
            const float h = qb * qb - qa * qc;
            if (h < 0.0f) return false;
            const float ts = (-qb - std::sqrt(h)) / qa, y = baoa + ts * bard;
            if (y > 0.0f && y < baba) {
                if (ts <= 0.0f || ts >= tmax) return false;
                const glm::vec3 at = o + d * ts, axisPoint = a + ba * (y / baba);
                t = ts, n = glm::normalize(at - axisPoint);
                return true;
            }
            return HitBall(y <= 0.0f ? a : e, p.radius, o, d, tmax, t, n);
        }
        // Along its axis: the nearer end's ball.
        float     t1, t2;
        glm::vec3 n1, n2;
        const bool h1 = HitBall(a, p.radius, o, d, tmax, t1, n1), h2 = HitBall(e, p.radius, o, d, tmax, t2, n2);
        if (!h1 && !h2) return false;
        if (h1 && (!h2 || t1 < t2)) t = t1, n = n1;
        else t = t2, n = n2;
        return true;
    }
    static bool HitBall(const glm::vec3& c, float r, const glm::vec3& o, const glm::vec3& d, float tmax, float& t, glm::vec3& n) {
        const glm::vec3 oc = o - c;
        const float     b = glm::dot(oc, d), q = glm::dot(oc, oc) - r * r, h = b * b - q;
        if (h < 0.0f || q < 0.0f) return false;
        const float ts = -b - std::sqrt(h);
        if (ts <= 0.0f || ts >= tmax) return false;
        t = ts, n = (o + d * ts - c) / r;
        return true;
    }
    float Glass(const glm::vec3& o, const glm::vec3& d, float upTo) const {
        float     through = 1.0f, t;
        glm::vec3 m;
        for (const Box& b : boxes)
            if (b.glass && HitBox(b, o, d, upTo, t, m)) through *= 0.85f;
        return through;
    }
};

// --- The torch ---------------------------------------------------------------------------------

struct RefTorch {
    glm::vec3          pos{0.0f}, dir{0.0f, 0.0f, 1.0f};
    FlashlightSettings settings;
    Flashlight         beam;  // its profile (Profile is the shaders' spotCone)
    RefTorch(const glm::vec3& p, const glm::vec3& d, const FlashlightSettings& s = {}) : pos(p), dir(glm::normalize(d)), settings(s), beam(s) {}

    // The beam's light falling on a face at p looking along n, as the renderer lights it, with
    // a ray to the torch for its shadow.
    glm::vec3 Direct(const RefScene& scene, const glm::vec3& p, const glm::vec3& n) const {
        const glm::vec3 to = pos - p;
        const float     d2 = glm::dot(to, to), range = settings.range;
        if (d2 >= range * range || d2 < 1e-12f) return glm::vec3(0.0f);
        const glm::vec3 l    = to / std::sqrt(d2);
        const float     facing = glm::dot(n, l);
        if (facing <= 0.0f) return glm::vec3(0.0f);
        const float cone = beam.Profile(glm::dot(dir, -l));
        if (cone <= 0.0f) return glm::vec3(0.0f);
        const float f = d2 / (range * range), win = std::clamp(1.0f - f * f, 0.0f, 1.0f);
        const float seen = scene.Clear(p + n * kLift, pos);
        if (seen <= 0.0f) return glm::vec3(0.0f);
        return settings.color * (settings.intensity * cone * win * win / std::max(d2, 0.04f) * facing * seen);
    }
};

// --- The estimator -----------------------------------------------------------------------------

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) { Next(); }
    uint64_t Next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ull);
        z          = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z          = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    float Uniform() { return static_cast<float>(Next() >> 40) * (1.0f / 16777216.0f); }
};

glm::vec3 Cosine(const glm::vec3& n, Rng& rng) {
    const float     sign = n.z >= 0.0f ? 1.0f : -1.0f, a = -1.0f / (sign + n.z), b = n.x * n.y * a;
    const glm::vec3 t(1.0f + sign * n.x * n.x * a, sign * b, -sign * n.x), s(b, sign + n.y * n.y * a, -n.y);
    const float     u = rng.Uniform(), phi = 2.0f * kPi * rng.Uniform(), r = std::sqrt(u);
    return t * (r * std::cos(phi)) + s * (r * std::sin(phi)) + n * std::sqrt(std::max(1.0f - u, 0.0f));
}

// One path from a face at p looking along n: what reaches it off the first surface, off the
// first three, off all of them.
void Path(const RefScene& scene, const RefTorch& torch, const glm::vec3& p, const glm::vec3& n, int most, Rng& rng, glm::vec3& first, glm::vec3& three, glm::vec3& all) {
    first = three = all = glm::vec3(0.0f);
    glm::vec3 carried(1.0f), at = p, up = n;
    for (int k = 1; k <= most; ++k) {
        RefHit hit;
        if (!scene.Trace(at + up * kLift, Cosine(up, rng), 1e4f, hit)) break;
        carried *= hit.albedo * hit.through;
        const glm::vec3 got = carried * torch.Direct(scene, hit.point, hit.normal);
        all += got;
        if (k == 1) first += got;
        if (k <= 3) three += got;
        at = hit.point, up = hit.normal;
        if (k >= 3) {
            const float keep = std::clamp(std::max(hit.albedo.x, std::max(hit.albedo.y, hit.albedo.z)), 0.05f, 0.95f);
            if (rng.Uniform() >= keep) break;
            carried /= keep;
        }
        if (carried.x + carried.y + carried.z <= 0.0f) break;
    }
}

struct RefPoint {
    glm::vec3 p, n;
};
struct RefSum {
    glm::dvec3 direct{0.0}, first{0.0}, three{0.0}, all{0.0};
    double     err = 0.0;  // the standard error of `all`, the colours' mean
};

uint64_t Mix(uint64_t a, uint64_t b) {
    Rng r(a * 0x100000001B3ull ^ (b + 0x632BE59BD9B4E019ull));
    return r.Next();
}

// Each point `spp` paths, in pieces of 4096 spread over the processors; each piece its own seed
// from the point's index and its own, summed in their order: the same every run.
std::vector<RefSum> Estimate(const RefScene& scene, const RefTorch& torch, const std::vector<RefPoint>& points, int spp, int most, uint64_t seed) {
    constexpr int kPiece = 4096;
    const int     pieces = std::max(1, (spp + kPiece - 1) / kPiece);
    struct Piece {
        glm::dvec3 first{0.0}, three{0.0}, all{0.0};
        double     sum = 0.0, sq = 0.0;
        int        n   = 0;
    };
    std::vector<Piece>   parts(points.size() * static_cast<size_t>(pieces));
    std::atomic<size_t>  next{0};
    const auto           work = [&] {
        for (;;) {
            const size_t job = next.fetch_add(1);
            if (job >= parts.size()) return;
            const size_t    i = job / static_cast<size_t>(pieces);
            const int       k = static_cast<int>(job % static_cast<size_t>(pieces));
            const int       n = std::min(kPiece, spp - k * kPiece);
            Rng             rng(Mix(seed + i, static_cast<uint64_t>(k)));
            Piece&          out = parts[job];
            const RefPoint& q   = points[i];
            for (int s = 0; s < n; ++s) {
                glm::vec3 f, t, a;
                Path(scene, torch, q.p, q.n, most, rng, f, t, a);
                out.first += glm::dvec3(f), out.three += glm::dvec3(t), out.all += glm::dvec3(a);
                const double m = (static_cast<double>(a.x) + a.y + a.z) / 3.0;
                out.sum += m, out.sq += m * m;
            }
            out.n = n;
        }
    };
    const unsigned           cores = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::thread> pool;
    for (unsigned c = 0; c < cores; ++c) pool.emplace_back(work);
    for (auto& th : pool) th.join();

    std::vector<RefSum> out(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
        Piece whole;
        for (int k = 0; k < pieces; ++k) {
            const Piece& p = parts[i * static_cast<size_t>(pieces) + static_cast<size_t>(k)];
            whole.first += p.first, whole.three += p.three, whole.all += p.all, whole.sum += p.sum, whole.sq += p.sq, whole.n += p.n;
        }
        const double n = std::max(whole.n, 1);
        out[i].direct  = glm::dvec3(torch.Direct(scene, points[i].p, points[i].n));
        out[i].first   = whole.first / n, out[i].three = whole.three / n, out[i].all = whole.all / n;
        const double mean = whole.sum / n, var = std::max(whole.sq / n - mean * mean, 0.0);
        out[i].err = std::sqrt(var / n);
    }
    return out;
}

// --- The picture -------------------------------------------------------------------------------

uint32_t Crc(const uint8_t* p, size_t n, uint32_t c = 0xFFFFFFFFu) {
    static uint32_t table[256];
    static bool     made = false;
    if (!made) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t v = i;
            for (int k = 0; k < 8; ++k) v = v & 1u ? 0xEDB88320u ^ (v >> 1) : v >> 1;
            table[i] = v;
        }
        made = true;
    }
    for (size_t i = 0; i < n; ++i) c = table[(c ^ p[i]) & 0xFFu] ^ (c >> 8);
    return c;
}

// An RGB picture as PNG, its rows stored without compression.
bool WritePng(const std::string& path, int w, int h, const std::vector<uint8_t>& rgb) {
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(h) * (w * 3 + 1));
    for (int y = 0; y < h; ++y) {
        raw.push_back(0);
        raw.insert(raw.end(), rgb.begin() + static_cast<ptrdiff_t>(y) * w * 3, rgb.begin() + static_cast<ptrdiff_t>(y + 1) * w * 3);
    }
    std::vector<uint8_t> z = {0x78, 0x01};
    uint32_t             s1 = 1, s2 = 0;
    for (uint8_t b : raw) s1 = (s1 + b) % 65521u, s2 = (s2 + s1) % 65521u;
    for (size_t at = 0; at < raw.size() || at == 0;) {
        const size_t n = std::min<size_t>(65535, raw.size() - at);
        z.push_back(at + n >= raw.size() ? 1 : 0);
        z.push_back(static_cast<uint8_t>(n & 0xFF)), z.push_back(static_cast<uint8_t>(n >> 8));
        z.push_back(static_cast<uint8_t>(~n & 0xFF)), z.push_back(static_cast<uint8_t>((~n >> 8) & 0xFF));
        z.insert(z.end(), raw.begin() + static_cast<ptrdiff_t>(at), raw.begin() + static_cast<ptrdiff_t>(at + n));
        at += n;
        if (n == 0) break;
    }
    const uint32_t adler = (s2 << 16) | s1;
    for (int k = 3; k >= 0; --k) z.push_back(static_cast<uint8_t>(adler >> (8 * k)));
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const auto chunk = [f](const char* type, const std::vector<uint8_t>& data) {
        uint8_t len[4] = {static_cast<uint8_t>(data.size() >> 24), static_cast<uint8_t>(data.size() >> 16), static_cast<uint8_t>(data.size() >> 8), static_cast<uint8_t>(data.size())};
        std::fwrite(len, 1, 4, f);
        std::fwrite(type, 1, 4, f);
        if (!data.empty()) std::fwrite(data.data(), 1, data.size(), f);
        uint32_t c = Crc(reinterpret_cast<const uint8_t*>(type), 4);
        c          = Crc(data.data(), data.size(), c) ^ 0xFFFFFFFFu;
        uint8_t cb[4] = {static_cast<uint8_t>(c >> 24), static_cast<uint8_t>(c >> 16), static_cast<uint8_t>(c >> 8), static_cast<uint8_t>(c)};
        std::fwrite(cb, 1, 4, f);
    };
    static const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    std::fwrite(sig, 1, 8, f);
    std::vector<uint8_t> head = {static_cast<uint8_t>(w >> 24), static_cast<uint8_t>(w >> 16), static_cast<uint8_t>(w >> 8), static_cast<uint8_t>(w),
                                 static_cast<uint8_t>(h >> 24), static_cast<uint8_t>(h >> 16), static_cast<uint8_t>(h >> 8), static_cast<uint8_t>(h), 8, 2, 0, 0, 0};
    chunk("IHDR", head);
    chunk("IDAT", z);
    chunk("IEND", {});
    std::fclose(f);
    return true;
}

float Srgb(float c) {
    c = std::clamp(c, 0.0f, 1.0f);
    return c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f;
}

// Radiance through each pixel of a pinhole camera (the game's look camera: 50 degrees high),
// `spp` paths a pixel spread over it, rows shared over the processors.
std::vector<uint8_t> Picture(const RefScene& scene, const RefTorch& torch, const glm::vec3& eye, const glm::vec3& target, int w, int h, int spp, float exposure) {
    const glm::vec3 f = glm::normalize(target - eye), r = glm::normalize(glm::cross(f, glm::vec3(0.0f, 1.0f, 0.0f))), u = glm::cross(r, f);
    const float     tanY = std::tan(Radians(25.0f)), tanX = tanY * static_cast<float>(w) / static_cast<float>(h);
    std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);
    std::atomic<int>     next{0};
    const auto           work = [&] {
        for (;;) {
            const int y = next.fetch_add(1);
            if (y >= h) return;
            for (int x = 0; x < w; ++x) {
                Rng       rng(Mix(0xC0FFEEull + static_cast<uint64_t>(y), static_cast<uint64_t>(x)));
                glm::dvec3 sum(0.0);
                for (int s = 0; s < spp; ++s) {
                    const float     sx = (2.0f * (x + rng.Uniform()) / w - 1.0f) * tanX, sy = (1.0f - 2.0f * (y + rng.Uniform()) / h) * tanY;
                    const glm::vec3 d = glm::normalize(f + r * sx + u * sy);
                    RefHit          hit;
                    if (!scene.Trace(eye, d, 1e4f, hit)) continue;
                    glm::vec3 a, b, all;
                    Path(scene, torch, hit.point, hit.normal, 64, rng, a, b, all);
                    sum += glm::dvec3(hit.albedo / kPi * hit.through * (torch.Direct(scene, hit.point, hit.normal) + all));
                }
                const glm::dvec3 L = sum / static_cast<double>(spp);
                uint8_t*         o = &rgb[(static_cast<size_t>(y) * w + x) * 3];
                for (int c = 0; c < 3; ++c) o[c] = static_cast<uint8_t>(std::lround(255.0f * Srgb(static_cast<float>(L[c]) * exposure)));
            }
        }
    };
    const unsigned           cores = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::thread> pool;
    for (unsigned c = 0; c < cores; ++c) pool.emplace_back(work);
    for (auto& th : pool) th.join();
    return rgb;
}

// --- The level as the reference sees it ----------------------------------------------------------

// The level's boxes in the physics, each by its colour as the torch's cast takes it.
// (Only those within `reach` of `round`: the lab's scenes are 30 m apart, closed but for the wall.)
void AddLevel(RefScene& scene, const Level& level, const glm::vec3& round, float reach) {
    for (const LevelBox& b : level.boxes) {
        if (b.body < 0 || b.walkway) continue;
        const glm::vec3 lo = b.center - glm::vec3(glm::length(b.half)), hi = b.center + glm::vec3(glm::length(b.half));
        if (glm::length(glm::clamp(round, lo, hi) - round) > reach) continue;
        const glm::vec3 albedo = glm::min(b.color, glm::vec3(0.92f)) * (b.surface == Surface::Metal ? 0.6f : 1.0f);
        scene.AddBox(b.center, b.half, b.rot, albedo, b.glass);
    }
}

// The body of character `who` as the physics has it: its ragdoll's parts.
int AddBody(RefScene& scene, const PhysicsWorld& physics, int who) {
    int count = 0;
    physics.ForEachBody([&](int id) {
        const BodyTag tag = physics.Tag(id);
        if (tag.kind != BodyKind::RagdollBone || tag.owner != who) return;
        const ShapeDesc& s    = physics.Shape(id);
        const Xform      pose = physics.GetPose(id);
        RefScene::Part   p;
        p.pos = pose.pos, p.rot = pose.rot, p.inv = glm::inverse(pose.rot);
        if (s.type == ShapeDesc::Capsule) p.kind = RefScene::Part::Capsule, p.radius = s.radius, p.half = glm::vec3(0.0f, 0.5f * s.height, 0.0f);
        else if (s.type == ShapeDesc::Box) p.kind = RefScene::Part::Cube, p.half = s.half;
        else if (s.type == ShapeDesc::Sphere) p.kind = RefScene::Part::Ball, p.radius = s.radius, p.half = glm::vec3(0.0f);
        else {
            std::printf("## ref: a part of the body of a shape not drawn here (%d): left out\n", static_cast<int>(s.type));
            return;
        }
        scene.body.push_back(p);
        ++count;
    });
    return count;
}

bool ParseVec(const char* s, float* v, int n) {
    if (n == 6) return std::sscanf(s, "%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6;
    return false;
}

// --- The checks with an answer known without it ---------------------------------------------------

// The shaders' spotCone (point_lights.glsl) written out again here, word for word in its sums.
float ShaderCone(float c, const FlashlightSettings& s) {
    const float cosOuter = std::cos(Radians(s.spillAngle)), cosInner = cosOuter + (1.0f - cosOuter) * 0.45f;
    float       t        = std::clamp((c - cosOuter) / std::max(cosInner - cosOuter, 1e-4f), 0.0f, 1.0f);
    const float sm       = t * t * (3.0f - 2.0f * t);
    const float cosCore = std::cos(Radians(s.coreAngle)), cosHot = cosCore + (1.0f - cosCore) * 0.45f;
    const float u        = std::clamp((c - cosCore) / std::max(cosHot - cosCore, 1e-4f), 0.0f, 1.0f);
    const float a        = sm * s.spill;
    return a + (1.0f - a) * (u * u * (3.0f - 2.0f * u));
}

float Mean3(const glm::dvec3& c) { return static_cast<float>((c.x + c.y + c.z) / 3.0); }
float Mean3(const glm::vec3& c) { return (c.x + c.y + c.z) / 3.0f; }

void TorchReferenceChecks(Simulation&, Report& r) {
    const FlashlightSettings s;
    // The beam's shape: as the shaders draw it, angle by angle.
    {
        Flashlight f(s);
        float      worst = 0.0f;
        for (int i = 0; i <= 600; ++i) {
            const float c = std::cos(Radians(35.0f * i / 600.0f));
            worst         = std::max(worst, std::abs(f.Profile(c) - ShaderCone(c, s)));
        }
        r.Max("the beam's profile off the shaders' spotCone, the most", worst, 1e-5f);
    }
    // On the beam's axis, a wall 3 m off facing it: the formula.
    {
        RefScene scene;
        scene.Span({-3.0f, -2.0f, 3.0f}, {3.0f, 4.0f, 3.2f}, glm::vec3(0.7f));
        const RefTorch  torch({0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, s);
        const float     d2 = 9.0f, f = d2 / (s.range * s.range), win = (1.0f - f * f) * (1.0f - f * f);
        const glm::vec3 want = s.color * (s.intensity * win / d2);
        const glm::vec3 got  = torch.Direct(scene, {0.0f, 1.0f, 3.0f}, {0.0f, 0.0f, -1.0f});
        r.Near("on the axis 3 m off: direct over I win2 / d2", Mean3(got) / Mean3(want), 1.0f, 1e-4f);
        // 20 degrees off the axis (in the spill), on the same wall: the cone, the cosine, the distance.
        const float     a = Radians(20.0f), x = 3.0f * std::tan(a), e2 = 9.0f + x * x, g = e2 / (s.range * s.range), w2 = (1.0f - g * g) * (1.0f - g * g);
        const glm::vec3 want20 = s.color * (s.intensity * ShaderCone(std::cos(a), s) * w2 / e2 * std::cos(a));
        const glm::vec3 got20  = torch.Direct(scene, {x, 1.0f, 3.0f}, {0.0f, 0.0f, -1.0f});
        r.Near("20 degrees off the axis: direct over the formula", Mean3(got20) / Mean3(want20), 1.0f, 1e-4f);
        // Something in the way, 10 cm across on the axis halfway: nothing direct.
        RefScene in = scene;
        in.Span({-0.05f, 0.95f, 1.45f}, {0.05f, 1.05f, 1.55f}, glm::vec3(0.5f));
        r.Near("a block on the axis halfway: direct behind it", Mean3(torch.Direct(in, {0.0f, 1.0f, 3.0f}, {0.0f, 0.0f, -1.0f})), 0.0f, 0.0f);
        // The torch shut in a box of its own: nothing anywhere, direct or bounced.
        RefScene shut = scene;
        shut.Span({-0.1f, 0.9f, -0.1f}, {0.1f, 1.1f, 0.1f}, glm::vec3(0.9f));
        const auto sum = Estimate(shut, torch, {{{0.0f, 1.0f, 3.0f}, {0.0f, 0.0f, -1.0f}}, {{1.0f, 0.0f, 2.0f}, {0.0f, 1.0f, 0.0f}}}, 4096, 64, 7);
        r.Near("the torch shut in a box: direct and bounced on the wall", Mean3(sum[0].direct + sum[0].all), 0.0f, 0.0f);
        // Glass across the axis: 85% through.
        RefScene glass = scene;
        glass.AddBox({0.0f, 1.0f, 1.5f}, {1.0f, 1.0f, 0.005f}, glm::quat(1.0f, 0.0f, 0.0f, 0.0f), glm::vec3(0.5f), true);
        r.Near("a pane of glass across the axis: direct over without", Mean3(torch.Direct(glass, {0.0f, 1.0f, 3.0f}, {0.0f, 0.0f, -1.0f})) / Mean3(got), 0.85f, 1e-5f);
    }
    // One bounce, against the lit wall summed finely: a wall 5 x 5 m 3 m off, a card facing it out
    // of the beam; nothing else, so all that reaches the card came off the wall once.
    {
        RefScene scene;
        const glm::vec3 pale(0.7f);
        scene.Span({-2.5f, -1.0f, 3.0f}, {2.5f, 4.0f, 3.2f}, pale);
        const RefTorch  torch({0.0f, 1.5f, 0.0f}, {0.0f, 0.0f, 1.0f}, s);
        const glm::vec3 p(1.6f, 1.5f, 1.5f), n(0.0f, 0.0f, 1.0f);
        double          fine = 0.0;
        constexpr int   kSide = 250;
        const float     cell  = 5.0f / kSide;
        for (int i = 0; i < kSide; ++i)
            for (int j = 0; j < kSide; ++j) {
                const glm::vec3 x(-2.5f + (i + 0.5f) * cell, -1.0f + (j + 0.5f) * cell, 3.0f);
                const glm::vec3 to = x - p;
                const float     d2 = glm::dot(to, to);
                const glm::vec3 w  = to / std::sqrt(d2);
                const float     in = glm::dot(n, w), out = glm::dot(glm::vec3(0.0f, 0.0f, -1.0f), -w);
                if (in <= 0.0f || out <= 0.0f) continue;
                fine += Mean3(torch.Direct(scene, x, {0.0f, 0.0f, -1.0f}) * pale) / kPi * in * out / d2 * cell * cell;
            }
        const auto sum = Estimate(scene, torch, {{p, n}}, 262144, 64, 11);
        r.Info("one wall: the card's light, the wall summed finely", static_cast<float>(fine));
        r.Info("one wall: the card's light, traced (standard error)", static_cast<float>(sum[0].err));
        r.Near("one wall: traced first bounce over the wall summed finely", Mean3(sum[0].first) / static_cast<float>(fine), 1.0f, 0.02f);
        r.Near("one wall: all bounces over the first (nothing else to bounce off)", Mean3(sum[0].all) / std::max(Mean3(sum[0].first), 1e-12f), 1.0f, 1e-6f);
        r.Near("one wall: direct on the card (out of the beam, facing away from it)", Mean3(sum[0].direct), 0.0f, 0.0f);
    }
    // A closed room, all of it one grey: all the beam lands, and each bounce lands that grey's
    // share of the one before. Summed over the room's whole inside, the light of bounce k is
    // rho^k of the beam's, and of all the bounces rho / (1 - rho) of it.
    {
        const float rho = 0.5f;
        RefScene    room;
        const glm::vec3 g(rho);
        room.Span({-2.2f, -0.2f, -2.2f}, {2.2f, 0.0f, 2.2f}, g);
        room.Span({-2.2f, 4.0f, -2.2f}, {2.2f, 4.2f, 2.2f}, g);
        room.Span({-2.2f, 0.0f, -2.2f}, {-2.0f, 4.0f, 2.2f}, g);
        room.Span({2.0f, 0.0f, -2.2f}, {2.2f, 4.0f, 2.2f}, g);
        room.Span({-2.0f, 0.0f, -2.2f}, {2.0f, 4.0f, -2.0f}, g);
        room.Span({-2.0f, 0.0f, 2.0f}, {2.0f, 4.0f, 2.2f}, g);
        FlashlightSettings wide = s;
        wide.range              = 1e4f;  // (the range's window out of it)
        const RefTorch torch({0.3f, 1.7f, -0.4f}, glm::normalize(glm::vec3(0.2f, -0.1f, 1.0f)), wide);
        // The beam's whole light, summed finely as torch_beam does.
        double beam = 0.0;
        for (int i = 0; i < 200000; ++i) {
            const double t = (i + 0.5) * (kPi / 200000.0);
            beam += torch.beam.Profile(static_cast<float>(std::cos(t))) * std::sin(t) * (kPi / 200000.0);
        }
        beam *= 2.0 * kPi * wide.intensity * Mean3(wide.color);
        // The room's six faces, each cut in squares, a point at random in each.
        const auto faces = [&](int side, uint64_t seed) {
            std::vector<RefPoint> pts;
            Rng                   rng(seed);
            const glm::vec3       mid(0.0f, 2.0f, 0.0f);
            for (int face = 0; face < 6; ++face) {
                const int   axis = face / 2;
                const float sign = face % 2 ? 1.0f : -1.0f;
                glm::vec3   n(0.0f);
                n[axis] = -sign;
                for (int i = 0; i < side; ++i)
                    for (int j = 0; j < side; ++j) {
                        glm::vec3 p = mid;
                        p[axis] += sign * 2.0f;
                        p[(axis + 1) % 3] += -2.0f + 4.0f * (i + rng.Uniform()) / side;
                        p[(axis + 2) % 3] += -2.0f + 4.0f * (j + rng.Uniform()) / side;
                        pts.push_back({p, n});
                    }
            }
            return pts;
        };
        const float area = 6.0f * 16.0f;
        {
            const std::vector<RefPoint> pts = faces(160, 3);
            double                      sum = 0.0;
            for (const RefPoint& q : pts) sum += Mean3(torch.Direct(room, q.p, q.n));
            r.Near("closed grey room: the beam's light landed, summed over the room, over the beam's", static_cast<float>(sum / pts.size() * area / beam), 1.0f, 0.01f);
        }
        const std::vector<RefPoint> pts  = faces(16, 5);
        const auto                  sums = Estimate(room, torch, pts, 1024, 64, 13);
        double                      first = 0.0, three = 0.0, all = 0.0, sq = 0.0;
        for (const RefSum& q : sums) {
            const double a = Mean3(q.all);
            first += Mean3(q.first), three += Mean3(q.three), all += a, sq += a * a;
        }
        const double n = static_cast<double>(sums.size());
        const double meanAll = all / n, err = std::sqrt(std::max(sq / n - meanAll * meanAll, 0.0) / n) * area / beam;
        const float  geometric = rho / (1.0f - rho), upTo3 = rho + rho * rho + rho * rho * rho;
        r.Info("closed grey room: all bounces summed, of the beam's light", static_cast<float>(all / n * area / beam));
        r.Info("closed grey room: ... its standard error (over the points)", static_cast<float>(err));
        r.Near("closed grey room: the first bounce summed over the room, over rho", static_cast<float>(first / n * area / beam) / rho, 1.0f, 0.03f);
        r.Near("closed grey room: up to the third, over rho + rho2 + rho3", static_cast<float>(three / n * area / beam) / upTo3, 1.0f, 0.03f);
        r.Near("closed grey room: all bounces, over rho / (1 - rho)", static_cast<float>(all / n * area / beam) / geometric, 1.0f, 0.03f);
    }
    // The same numbers every run, whatever the processors do.
    {
        RefScene scene;
        scene.Span({-3.0f, -2.0f, 3.0f}, {3.0f, 4.0f, 3.2f}, glm::vec3(0.7f));
        scene.Span({-3.0f, -0.2f, -3.0f}, {3.0f, 0.0f, 3.2f}, glm::vec3(0.85f));
        const RefTorch              torch({0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, s);
        const std::vector<RefPoint> pts = {{{1.0f, 0.0f, -1.0f}, {0.0f, 1.0f, 0.0f}}};
        const auto                  a = Estimate(scene, torch, pts, 20000, 64, 99), b = Estimate(scene, torch, pts, 20000, 64, 99);
        r.True("the same paths twice: the same light to the last digit", a[0].all == b[0].all && a[0].first == b[0].first);
    }
}

}  // namespace

// --- The tool --------------------------------------------------------------------------------------

int RunTorchReference(int argc, char** argv) {
    float       at[6];
    if (argc < 3 || !ParseVec(argv[2], at, 6)) {
        std::printf("## usage: loco_tests reference x,y,z,dx,dy,dz [-player marker] [-spp n] [-bounces n] [-lift m] [-only regex] [-patches] [-image ex,ey,ez,tx,ty,tz out.png] [-width n] [-pixel n] [-exposure e]\n");
        return 1;
    }
    std::string player, only, image;
    int         spp = 1048576, most = 64, width = 640, pixel = 128;
    float       lift = 0.0f, exposure = 20.0f, view[6] = {};
    bool        patches = false;
    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "-player") == 0 && i + 1 < argc) player = argv[++i];
        else if (std::strcmp(argv[i], "-spp") == 0 && i + 1 < argc) spp = std::max(1, std::atoi(argv[++i]));
        else if (std::strcmp(argv[i], "-bounces") == 0 && i + 1 < argc) most = std::max(1, std::atoi(argv[++i]));
        else if (std::strcmp(argv[i], "-lift") == 0 && i + 1 < argc) lift = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-only") == 0 && i + 1 < argc) only = argv[++i];
        else if (std::strcmp(argv[i], "-patches") == 0) patches = true;
        else if (std::strcmp(argv[i], "-image") == 0 && i + 2 < argc && ParseVec(argv[i + 1], view, 6)) image = argv[i + 2], i += 2;
        else if (std::strcmp(argv[i], "-width") == 0 && i + 1 < argc) width = std::max(16, std::atoi(argv[++i]));
        else if (std::strcmp(argv[i], "-pixel") == 0 && i + 1 < argc) pixel = std::max(1, std::atoi(argv[++i]));
        else if (std::strcmp(argv[i], "-exposure") == 0 && i + 1 < argc) exposure = static_cast<float>(std::atof(argv[++i]));
        else {
            std::printf("## reference: what is %s?\n", argv[i]);
            return 1;
        }
    }
    const auto t0 = std::chrono::steady_clock::now();
    Simulation sim;
    SimOptions opt;
    opt.level = "gi";
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::printf("## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Level&    level = sim.GetLevel();
    const glm::vec3 from(at[0], at[1], at[2]), dir = glm::normalize(glm::vec3(at[3], at[4], at[5]));
    if (!player.empty() && !sim.TeleportPlayerTo(player)) {
        std::printf("## FAIL reference: no marker %s\n", player.c_str());
        return 1;
    }
    // (Stepped before anything is read from the physics: until then the bodies of the people
    // stand at the world's origin, in gi_color, and stop the patches' rays there.)
    Run(sim, 2.0f, nullptr);
    const RefTorch torch(from, dir);
    RefScene       scene;
    AddLevel(scene, level, from, torch.settings.range + 12.0f);
    std::string bodyNote = "none";
    if (!player.empty()) {
        const int parts = AddBody(scene, sim.Physics(), sim.Player().Id());
        // Where the body is, and how well its parts here match the physics' own: rays from round
        // it at its middle, each met (or missed) by both, and how much sooner or later the
        // physics' ray meets it where both do. (Bullet's ray meets a capsule some 1.3 cm before its
        // surface, measured: the parts here are the shapes as made, the physics' rays a little
        // wide of them.)
        glm::vec3 lo(1e9f), hi(-1e9f);
        for (const auto& p : scene.body) {
            if (p.kind == RefScene::Part::Cube) {
                for (int k = 0; k < 8; ++k) {
                    const glm::vec3 corner = p.pos + p.rot * (p.half * glm::vec3(k & 1 ? 1.0f : -1.0f, k & 2 ? 1.0f : -1.0f, k & 4 ? 1.0f : -1.0f));
                    lo = glm::min(lo, corner), hi = glm::max(hi, corner);
                }
                continue;
            }
            for (float end : {-1.0f, 1.0f}) {
                const glm::vec3 c = p.pos + p.rot * glm::vec3(0.0f, end * p.half.y, 0.0f);
                lo = glm::min(lo, c - glm::vec3(p.radius)), hi = glm::max(hi, c + glm::vec3(p.radius));
            }
        }
        int                agree = 0, rays = 0;
        std::vector<float> early;
        Rng                rng(42);
        RefScene           bodyAlone;
        bodyAlone.body = scene.body;
        for (int i = 0; i < 4000; ++i) {
            const glm::vec3 mid = 0.5f * (lo + hi), half = 0.5f * (hi - lo);
            const glm::vec3 aim = mid + (glm::vec3(rng.Uniform(), rng.Uniform(), rng.Uniform()) * 2.0f - 1.0f) * half;
            glm::vec3       d(rng.Uniform() * 2.0f - 1.0f, rng.Uniform() * 2.0f - 1.0f, rng.Uniform() * 2.0f - 1.0f);
            if (glm::length(d) < 0.1f) continue;
            d                    = glm::normalize(d);
            const glm::vec3 a    = aim - d * 2.0f, b = aim + d * 2.0f;
            RayHit          raw;
            const bool      phys = sim.Physics().Raycast(a, b, raw, Layer::Ragdoll) && raw.tag.owner == sim.Player().Id();
            RefHit          mine;
            const bool      ours = bodyAlone.Trace(a, d, 4.0f, mine);
            ++rays;
            if (phys == ours) {
                ++agree;
                if (phys) early.push_back(glm::distance(a, mine.point) - glm::distance(a, raw.point));
            }
        }
        std::sort(early.begin(), early.end());
        const float mid = early.empty() ? 0.0f : early[early.size() / 2], worst = early.empty() ? 0.0f : std::max(-early.front(), early.back());
        char        note[320];
        std::snprintf(note, sizeof note,
                      "%d parts at %s, x %.2f..%.2f y %.2f..%.2f z %.2f..%.2f, albedo 0.5; rays met or missed by both it and the physics %d of %d, where both meet the physics %.4f m sooner (middle), %.4f at most",
                      parts, player.c_str(), lo.x, hi.x, lo.y, hi.y, lo.z, hi.z, agree, rays, mid, worst);
        bodyNote = note;
        // (LOCO_REF_PARTS=1: each part, where it is and how big.)
        if (std::getenv("LOCO_REF_PARTS"))
            for (const auto& p : scene.body)
                std::printf("## ref part %d at %.3f %.3f %.3f, up %.2f %.2f %.2f, radius %.3f, half %.3f %.3f %.3f\n", static_cast<int>(p.kind), p.pos.x, p.pos.y, p.pos.z, (p.rot * glm::vec3(0, 1, 0)).x,
                            (p.rot * glm::vec3(0, 1, 0)).y, (p.rot * glm::vec3(0, 1, 0)).z, p.radius, p.half.x, p.half.y, p.half.z);
    }
    std::printf("## ref: level gi, torch at %.3f %.3f %.3f along %.3f %.3f %.3f (intensity %.1f, range %.0f, core %.0f, spill %.0f at %.2f), %zu boxes, body: %s\n", from.x, from.y, from.z, dir.x,
                dir.y, dir.z, torch.settings.intensity, torch.settings.range, torch.settings.coreAngle, torch.settings.spillAngle, torch.settings.spill, scene.boxes.size(), bodyNote.c_str());
    std::printf("## ref: %d paths a reading, up to %d bounces (kept by chance past the third), read %.3f m off the surface, %u threads\n", spp, most, lift, std::max(1u, std::thread::hardware_concurrency()));

    std::vector<const Level::Reading*> picked;
    std::vector<RefPoint>              points;
    const std::regex                   pattern(only.empty() ? std::string(".*") : only);
    for (const auto& rd : level.readings) {
        if (glm::dot(rd.normal, rd.normal) < 0.5f) continue;
        if (glm::length(glm::vec2(rd.pos.x - from.x, rd.pos.z - from.z)) > 15.0f) continue;
        if (!std::regex_search(rd.name, pattern)) continue;
        picked.push_back(&rd);
        const glm::vec3 n = glm::normalize(rd.normal);
        points.push_back({rd.pos + n * lift, n});
    }
    const auto t1   = std::chrono::steady_clock::now();
    const auto sums = Estimate(scene, torch, points, spp, most, 1234);
    const auto t2   = std::chrono::steady_clock::now();
    for (size_t i = 0; i < picked.size(); ++i) {
        const RefSum& q = sums[i];
        std::printf("## ref %s direct %.6f %.6f %.6f bounce1 %.6f %.6f %.6f bounces %.6f %.6f %.6f err %.6f three %.6f %.6f %.6f\n", picked[i]->name.c_str(), q.direct.x, q.direct.y, q.direct.z,
                    q.first.x, q.first.y, q.first.z, q.all.x, q.all.y, q.all.z, q.err, q.three.x, q.three.y, q.three.z);
    }
    if (patches) {
        // The game's own: its patches from the same torch (held, so the player's body is in the
        // way of its rays), summed at each reading 8 cm off as GameLayer prints "## torch".
        const std::vector<int> boxes = BoxesByBody(level);
        Flashlight             f;
        f.Update(from, dir, true, LevelFlashlightCast(sim.Physics(), level, boxes, -1));
        const auto hidden = [&sim](const glm::vec3& a, const glm::vec3& b) {
            RayHit hit;
            return sim.Physics().Raycast(a, b, hit, Layer::Static, -1);
        };
        for (const Level::Reading* rd : picked) {
            const glm::vec3 n = glm::normalize(rd->normal), e = PatchLight(f.Patches(), rd->pos + n * 0.08f, n, hidden);
            std::printf("## patches %s %.6f %.6f %.6f\n", rd->name.c_str(), e.x, e.y, e.z);
        }
        std::printf("## patches: %zu of them, the beam's light landed %.4f, sent by the first bounce %.4f, the second %.4f, the third %.4f\n", f.Patches().size(), f.FluxLanded(), f.FluxSent(1),
                    f.FluxSent(2), f.FluxSent(3));
    }
    const float readSeconds = std::chrono::duration<float>(t2 - t1).count();
    std::printf("## ref time: %zu readings in %.1f s (%.0f paths a second)\n", picked.size(), readSeconds, static_cast<double>(spp) * picked.size() / std::max(readSeconds, 1e-3f));
    if (!image.empty()) {
        const int  h   = width * 9 / 16;
        const auto t3  = std::chrono::steady_clock::now();
        const auto rgb = Picture(scene, torch, {view[0], view[1], view[2]}, {view[3], view[4], view[5]}, width, h, pixel, exposure);
        const bool ok  = WritePng(image, width, h, rgb);
        std::printf("## ref image %s: %dx%d, %d paths a pixel, radiance x %.1f then sRGB, %.1f s%s\n", image.c_str(), width, h, pixel, exposure,
                    std::chrono::duration<float>(std::chrono::steady_clock::now() - t3).count(), ok ? "" : " (NOT WRITTEN)");
    }
    std::printf("## ref time: all of it %.1f s\n", std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count());
    return 0;
}

std::vector<kit::Scenario> TorchReferenceScenarios() {
    return {
        {"torch_reference", TorchReferenceChecks},
    };
}
