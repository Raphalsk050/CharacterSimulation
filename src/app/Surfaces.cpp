#include "app/Surfaces.h"

#include <algorithm>
#include <cmath>

namespace loco {

namespace {

constexpr float kTau = 6.2831853f;

uint32_t Mix(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return x;
}
float Hash(int x, int y, int seed) { return static_cast<float>(Mix(static_cast<uint32_t>(x) * 73856093U ^ static_cast<uint32_t>(y) * 19349663U ^ static_cast<uint32_t>(seed) * 83492791U) & 0xffffff) / 16777216.0f; }
int   Wrap(int i, int n) { return ((i % n) + n) % n; }
float Smooth(float t) { return t * t * (3.0f - 2.0f * t); }
float Step(float lo, float hi, float x) { return Smooth(std::clamp((x - lo) / (hi - lo), 0.0f, 1.0f)); }
float Frac(float x) { return x - std::floor(x); }

// Value noise that repeats: px cells across u = 0..1, py across v.
float Noise(float u, float v, int px, int py, int seed) {
    const float x = u * static_cast<float>(px), y = v * static_cast<float>(py);
    const int   x0 = static_cast<int>(std::floor(x)), y0 = static_cast<int>(std::floor(y));
    const float tx = Smooth(x - static_cast<float>(x0)), ty = Smooth(y - static_cast<float>(y0));
    const float a = Hash(Wrap(x0, px), Wrap(y0, py), seed), b = Hash(Wrap(x0 + 1, px), Wrap(y0, py), seed);
    const float c = Hash(Wrap(x0, px), Wrap(y0 + 1, py), seed), d = Hash(Wrap(x0 + 1, px), Wrap(y0 + 1, py), seed);
    return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty;
}
// Several octaves of it, 0..1.
float Fbm(float u, float v, int px, int py, int octaves, int seed) {
    float sum = 0.0f, amp = 0.5f, total = 0.0f;
    for (int o = 0; o < octaves; ++o) {
        sum   += amp * Noise(u, v, px << o, py << o, seed + o * 17);
        total += amp;
        amp   *= 0.5f;
    }
    return sum / total;
}

uint8_t ToSrgb(float linear) { return static_cast<uint8_t>(std::lround(std::pow(std::clamp(linear, 0.0f, 1.0f), 1.0f / 2.2f) * 255.0f)); }
uint8_t ToByte(float x) { return static_cast<uint8_t>(std::lround(std::clamp(x, 0.0f, 1.0f) * 255.0f)); }

// What a finish is at one place of its tile.
struct Texel {
    glm::vec3 tone{1.0f};   // the colour, as a factor of the surface's own
    float     height = 0.5f;  // relief, 0..1
    float     rough  = 0.6f;
};

// Veined stone: clouds of tone, dark veins that wander, finer ones under them.
Texel Stone(float u, float v, int seed) {
    Texel       t;
    const float wu = Fbm(u, v, 3, 3, 4, seed + 1), wv = Fbm(u, v, 3, 3, 4, seed + 2);
    const float f  = Fbm(Frac(u + 0.30f * wu), Frac(v + 0.30f * wv), 2, 2, 5, seed + 3);
    const float g  = Fbm(Frac(u + 0.22f * wv), Frac(v + 0.22f * wu), 5, 5, 4, seed + 4);
    const float vein  = 1.0f - Step(0.0f, 0.028f, std::abs(f - 0.5f));
    const float fine  = 1.0f - Step(0.0f, 0.012f, std::abs(g - 0.5f));
    const float cloud = Fbm(u, v, 2, 2, 4, seed + 5);
    const float dark  = std::min(1.0f, vein * 0.75f + fine * 0.30f);
    t.tone   = glm::vec3(0.90f + 0.16f * cloud) * glm::mix(glm::vec3(1.0f), glm::vec3(0.56f, 0.52f, 0.47f), dark);
    t.height = 0.9f - 0.08f * dark;
    t.rough  = 0.16f + 0.10f * cloud + 0.08f * dark;
    return t;
}

Texel At(Surface s, float u, float v, int size) {
    Texel t;
    switch (s) {
        case Surface::Stone: {  // 2 x 2 tiles in the repeat, each cut from another part of the block
            const int   ix = u < 0.5f ? 0 : 1, iy = v < 0.5f ? 0 : 1;
            const float lu = u * 2.0f - static_cast<float>(ix), lv = v * 2.0f - static_cast<float>(iy);
            t              = Stone(Frac(lu * 0.5f + 0.37f * static_cast<float>(ix + 2 * iy)), Frac(lv * 0.5f + 0.61f * static_cast<float>(iy + 2 * ix)), 11 + ix + 2 * iy);
            const float edge = std::min(std::min(lu, 1.0f - lu), std::min(lv, 1.0f - lv)) * 0.5f * static_cast<float>(size);  // pixels from the joint
            const float joint = 1.0f - Step(1.0f, 2.6f, edge);
            t.tone   *= 1.0f - 0.55f * joint;
            t.height *= 1.0f - joint;
            t.rough   = glm::mix(t.rough, 0.85f, joint);
            break;
        }
        case Surface::Slab: t = Stone(u, v, 31); break;
        case Surface::Grain: {  // the grain runs along v: long streaks, fine pores, a slow wave of rings
            const float streak = Fbm(u, v, 20, 2, 4, 41), fine = Fbm(u, v, 96, 6, 3, 42);
            const float ring   = 0.5f + 0.5f * std::sin(kTau * (5.0f * u + 1.4f * Fbm(u, v, 3, 2, 3, 43)));
            t.tone   = glm::vec3(0.76f + 0.34f * streak + 0.10f * (fine - 0.5f) - 0.12f * ring * ring);
            t.height = 0.55f * streak + 0.45f * fine;
            t.rough  = 0.42f + 0.22f * fine;
            break;
        }
        case Surface::Fabric: {  // a plain weave: one thread over, the next under
            const int   threads = 64;
            const float x = u * static_cast<float>(threads), y = v * static_cast<float>(threads);
            const bool  over = (static_cast<int>(std::floor(x)) + static_cast<int>(std::floor(y))) % 2 == 0;
            const float h    = over ? std::sin(3.14159265f * Frac(x)) : std::sin(3.14159265f * Frac(y));
            const float fuzz = Fbm(u, v, 64, 64, 2, 51);
            t.tone   = glm::vec3(0.93f + 0.09f * h + 0.06f * (fuzz - 0.5f)) * (0.96f + 0.08f * Fbm(u, v, 3, 3, 3, 52));
            t.height = 0.25f + 0.75f * h;
            t.rough  = 0.92f;
            break;
        }
        case Surface::Plaster: {  // rolled paint on plaster: a fine orange peel, a slow change of tone
            const float peel = Fbm(u, v, 20, 20, 3, 61);
            t.tone   = glm::vec3(0.975f + 0.05f * Fbm(u, v, 3, 3, 3, 62));
            t.height = peel;
            t.rough  = 0.72f + 0.10f * (peel - 0.5f);
            break;
        }
        case Surface::Asphalt: {  // stones in tar: grit, lighter specks, patches worn smoother
            const float grit = Fbm(u, v, 96, 96, 3, 71), patch = Fbm(u, v, 4, 4, 4, 72);
            const float speck = Hash(static_cast<int>(u * static_cast<float>(size)), static_cast<int>(v * static_cast<float>(size)), 73);
            t.tone   = glm::vec3(0.72f + 0.50f * grit) * (0.86f + 0.28f * patch) * (speck > 0.986f ? 1.7f : 1.0f);
            t.height = grit;
            t.rough  = 0.80f + 0.16f * grit - 0.12f * patch;
            break;
        }
        case Surface::Cast: {  // concrete from a form: stains, pores, the lines of the boards and the tie holes
            const float stain = Fbm(u, v, 3, 3, 5, 81), pore = Fbm(u, v, 80, 80, 3, 82);
            const float lu = Frac(u * 2.0f), lv = Frac(v * 2.0f);
            const float px   = 0.5f * static_cast<float>(size);
            const float line = 1.0f - Step(0.8f, 2.2f, std::min(std::min(lu, 1.0f - lu), std::min(lv, 1.0f - lv)) * px);
            const float hole = 1.0f - Step(2.5f, 4.0f, glm::length(glm::vec2(lu - 0.25f, lv - 0.25f)) * px) + 1.0f - Step(2.5f, 4.0f, glm::length(glm::vec2(lu - 0.75f, lv - 0.75f)) * px);
            const float dent = std::min(1.0f, line * 0.6f + hole);
            t.tone   = glm::vec3(0.84f + 0.26f * stain) * (0.94f + 0.12f * pore) * (1.0f - 0.35f * dent);
            t.height = (0.7f + 0.3f * pore) * (1.0f - dent);
            t.rough  = 0.78f + 0.12f * pore;
            break;
        }
        default: break;
    }
    return t;
}

struct Recipe {
    int   size;
    float uvPerMetre, relief;  // relief: how steep the normal map makes the heights
};
Recipe RecipeOf(Surface s) {
    switch (s) {
        case Surface::Stone: return {512, 1.0f / 1.6f, 1.6f};   // 0.8 m tiles
        case Surface::Slab: return {512, 1.0f / 2.4f, 0.5f};
        case Surface::Grain: return {512, 1.0f / 1.2f, 1.4f};
        case Surface::Fabric: return {256, 1.0f / 0.3f, 1.1f};
        case Surface::Plaster: return {256, 1.0f / 1.0f, 0.10f};
        case Surface::Asphalt: return {512, 1.0f / 2.0f, 2.6f};
        case Surface::Cast: return {512, 1.0f / 2.5f, 1.8f};
        default: return {0, 0.5f, 0.0f};
    }
}

}  // namespace

float SurfaceUvPerMetre(Surface surface) { return RecipeOf(surface).uvPerMetre; }

SurfaceMaps MakeSurface(Surface surface, const glm::vec3& color, bool relief) {
    SurfaceMaps        out;
    const Recipe       r = RecipeOf(surface);
    if (r.size <= 0) return out;
    const int          n = r.size;
    out.size             = n;
    out.uvPerMetre       = r.uvPerMetre;
    // The pattern is worked out once for each finish; a colour of it is that pattern tinted.
    static std::vector<Texel> patterns[16];
    std::vector<Texel>&       pattern = patterns[static_cast<size_t>(surface) % 16];
    if (pattern.empty()) {
        pattern.resize(static_cast<size_t>(n) * n);
        for (int y = 0; y < n; ++y) {
            for (int x = 0; x < n; ++x)
                pattern[static_cast<size_t>(y) * n + x] = At(surface, (static_cast<float>(x) + 0.5f) / static_cast<float>(n), (static_cast<float>(y) + 0.5f) / static_cast<float>(n), n);
        }
    }
    out.albedo.resize(static_cast<size_t>(n) * n * 4);
    for (size_t i = 0; i < pattern.size(); ++i) {
        const glm::vec3 c = color * pattern[i].tone;
        out.albedo[i * 4] = ToSrgb(c.r), out.albedo[i * 4 + 1] = ToSrgb(c.g), out.albedo[i * 4 + 2] = ToSrgb(c.b), out.albedo[i * 4 + 3] = 255;
    }
    if (!relief) return out;
    std::vector<float> height(pattern.size());
    out.normal.resize(static_cast<size_t>(n) * n * 4);
    out.rough.resize(static_cast<size_t>(n) * n * 4);
    for (size_t i = 0; i < pattern.size(); ++i) {
        height[i]           = pattern[i].height;
        const uint8_t rough = ToByte(pattern[i].rough);
        out.rough[i * 4] = out.rough[i * 4 + 1] = out.rough[i * 4 + 2] = rough, out.rough[i * 4 + 3] = 255;
    }
    // The relief as a normal map: the slope of the heights, the tile's edges meeting each other.
    for (int y = 0; y < n; ++y) {
        for (int x = 0; x < n; ++x) {
            const float dx = height[static_cast<size_t>(y) * n + Wrap(x + 1, n)] - height[static_cast<size_t>(y) * n + Wrap(x - 1, n)];
            const float dy = height[static_cast<size_t>(Wrap(y + 1, n)) * n + x] - height[static_cast<size_t>(Wrap(y - 1, n)) * n + x];
            const glm::vec3 nrm = glm::normalize(glm::vec3(-dx * r.relief, -dy * r.relief, 1.0f));
            const size_t    i   = (static_cast<size_t>(y) * n + x) * 4;
            out.normal[i] = ToByte(nrm.x * 0.5f + 0.5f), out.normal[i + 1] = ToByte(nrm.y * 0.5f + 0.5f), out.normal[i + 2] = ToByte(nrm.z * 0.5f + 0.5f), out.normal[i + 3] = 255;
        }
    }
    return out;
}

void MapStats(const std::vector<uint8_t>& rgba, float& mean, float& spread) {
    mean = spread = 0.0f;
    const size_t n = rgba.size() / 4;
    if (n == 0) return;
    double sum = 0.0, sq = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double v = rgba[i * 4] / 255.0;
        sum += v;
        sq  += v * v;
    }
    mean   = static_cast<float>(sum / static_cast<double>(n));
    spread = static_cast<float>(std::sqrt(std::max(0.0, sq / static_cast<double>(n) - (sum / static_cast<double>(n)) * (sum / static_cast<double>(n)))));
}

}  // namespace loco
