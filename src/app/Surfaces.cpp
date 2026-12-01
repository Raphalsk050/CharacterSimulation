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
    glm::vec3 fixed{0.0f};    // a colour of its own (mortar between bricks of any colour) ...
    float     own = 0.0f;     // ... and how much of it shows here, 0..1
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
        case Surface::Floor: {  // poured concrete paving: 4 m slabs with sawn joints, stains, hairline cracks, grit
            const float cloud = Fbm(u, v, 3, 3, 5, 91), stain = Fbm(u, v, 7, 7, 4, 92), grit = Fbm(u, v, 160, 160, 3, 93);
            const float wu = Fbm(u, v, 4, 4, 4, 94), wv = Fbm(u, v, 4, 4, 4, 95);
            const float crack = 1.0f - Step(0.0f, 0.006f, std::abs(Fbm(Frac(u + 0.25f * wu), Frac(v + 0.25f * wv), 2, 2, 5, 96) - 0.5f));
            const float fine  = crack * Step(0.45f, 0.6f, Fbm(u, v, 3, 3, 2, 97));  // cracks only here and there
            const float px    = static_cast<float>(size);
            const float joint = 1.0f - Step(1.2f, 3.0f, std::min(std::min(u, 1.0f - u), std::min(v, 1.0f - v)) * px);
            const float oil   = Step(0.72f, 0.82f, Fbm(u, v, 5, 5, 3, 98));  // dark patches where something dripped
            const float speck = Hash(static_cast<int>(u * px), static_cast<int>(v * px), 99);
            t.tone   = glm::vec3(0.84f + 0.22f * cloud + 0.10f * (stain - 0.5f)) * (0.93f + 0.14f * grit) * (speck > 0.992f ? 1.25f : speck < 0.006f ? 0.75f : 1.0f);
            t.tone  *= (1.0f - 0.45f * fine) * (1.0f - 0.55f * joint) * (1.0f - 0.22f * oil);
            t.height = (0.75f + 0.25f * grit) * (1.0f - 0.9f * joint) * (1.0f - 0.6f * fine);
            t.rough  = 0.80f + 0.12f * grit - 0.22f * oil + 0.08f * joint;
            break;
        }
        case Surface::Concrete: {  // a rendered wall: blotches of damp and sun, pores, fine sand, a few hairlines
            const float cloud = Fbm(u, v, 2, 2, 5, 101), blot = Fbm(u, v, 6, 6, 4, 102), sand = Fbm(u, v, 128, 128, 3, 103);
            const float pore  = Step(0.70f, 0.78f, Fbm(u, v, 48, 48, 2, 104));
            const float wu    = Fbm(u, v, 3, 3, 3, 105);
            const float hair  = (1.0f - Step(0.0f, 0.005f, std::abs(Fbm(Frac(u + 0.3f * wu), v, 2, 2, 5, 106) - 0.5f))) * Step(0.5f, 0.65f, Fbm(u, v, 2, 2, 2, 107));
            t.tone   = glm::vec3(0.86f + 0.20f * cloud + 0.10f * (blot - 0.5f)) * (0.95f + 0.10f * sand) * (1.0f - 0.30f * pore) * (1.0f - 0.35f * hair);
            t.height = (0.7f + 0.3f * sand) * (1.0f - 0.7f * pore) * (1.0f - 0.5f * hair);
            t.rough  = 0.82f + 0.10f * sand + 0.06f * pore;
            break;
        }
        case Surface::Paint: {  // paint on something smooth: the fine peel a roller leaves, dust settled in a slow cloud
            const float peel = Fbm(u, v, 48, 48, 3, 111), cloud = Fbm(u, v, 3, 3, 4, 112);
            t.tone   = glm::vec3(0.95f + 0.09f * cloud + 0.03f * (peel - 0.5f));
            t.height = peel;
            t.rough  = 0.46f + 0.14f * cloud + 0.06f * (peel - 0.5f);
            break;
        }
        case Surface::Metal: {  // sheet steel: fine lines from the mill along u, scratches across them, a duller patch here and there
            const float line = Fbm(u, v, 4, 256, 3, 121), cloud = Fbm(u, v, 3, 3, 4, 122);
            const float wu   = Fbm(u, v, 2, 2, 3, 123);
            const float scratch = 1.0f - Step(0.0f, 0.004f, std::abs(Fbm(Frac(u + 0.5f * wu), Frac(v * 0.3f), 9, 2, 3, 124) - 0.5f));
            t.tone   = glm::vec3(0.92f + 0.10f * cloud + 0.08f * (line - 0.5f)) * (1.0f + 0.25f * scratch);
            t.height = 0.5f + 0.25f * (line - 0.5f) - 0.3f * scratch;
            t.rough  = 0.30f + 0.20f * cloud + 0.10f * (line - 0.5f) + 0.15f * scratch;
            break;
        }
        case Surface::Wood: {  // sawn boards, 15 cm wide, each from another part of the log, a dark gap between them
            const int   boards = 8;
            const float bx     = u * static_cast<float>(boards);
            const int   board  = static_cast<int>(std::floor(bx));
            const float lu     = bx - static_cast<float>(board);
            const float vv     = Frac(v + 0.37f * static_cast<float>(board));
            const float streak = Fbm(Frac(lu * 0.125f + 0.125f * static_cast<float>(board)), vv, 24, 2, 4, 131), fine = Fbm(u, v, 128, 8, 3, 132);
            const float ring   = 0.5f + 0.5f * std::sin(kTau * (3.0f * lu + 1.6f * Fbm(lu * 0.125f, vv, 2, 2, 3, 133 + board)));
            const float knot   = 1.0f - Step(0.02f, 0.07f, glm::length(glm::vec2((lu - 0.5f) * 0.125f, (vv - Hash(board, 0, 134)) * 0.35f)));
            const float gap    = 1.0f - Step(0.6f, 1.8f, std::min(lu, 1.0f - lu) * static_cast<float>(size) / static_cast<float>(boards));
            const float shade  = 0.90f + 0.20f * Hash(board, 1, 135);
            t.tone   = glm::vec3(0.78f + 0.30f * streak + 0.08f * (fine - 0.5f) - 0.10f * ring * ring) * shade * (1.0f - 0.45f * knot) * (1.0f - 0.7f * gap);
            t.height = (0.55f * streak + 0.45f * fine) * (1.0f - gap);
            t.rough  = 0.55f + 0.20f * fine + 0.2f * gap;
            break;
        }
        case Surface::Brick: {  // bricks 24 x 7.5 cm in running bond, each a little its own colour, sandy mortar between them
            const int   cols = 5, rows = 16;
            const float y    = v * static_cast<float>(rows);
            const int   row  = static_cast<int>(std::floor(y));
            const float ly   = y - static_cast<float>(row);
            const float x    = u * static_cast<float>(cols) + (row % 2 ? 0.5f : 0.0f);
            const int   col  = Wrap(static_cast<int>(std::floor(x)), cols);
            const float lx   = x - std::floor(x);
            const float mx   = std::min(lx, 1.0f - lx) * static_cast<float>(size) / static_cast<float>(cols);
            const float my   = std::min(ly, 1.0f - ly) * static_cast<float>(size) / static_cast<float>(rows);
            const float mortar = 1.0f - Step(1.6f, 3.4f, std::min(mx, my));
            const float shade = 0.74f + 0.50f * Hash(col, row, 151), hue = Hash(col, row, 152);
            const float grain = Fbm(u, v, 96, 96, 3, 153), blotch = Fbm(u, v, 5, 5, 3, 154);
            const float chip  = Step(0.80f, 0.86f, Fbm(u, v, 40, 40, 2, 155));  // a face chipped here and there
            t.tone   = glm::vec3(shade) * glm::vec3(1.0f, 0.90f + 0.20f * hue, 0.88f + 0.24f * hue) * (0.88f + 0.24f * grain) * (0.90f + 0.20f * blotch) * (1.0f - 0.25f * chip);
            t.fixed  = glm::vec3(0.50f, 0.48f, 0.44f) * (0.85f + 0.3f * grain);
            t.own    = mortar;
            t.height = (0.78f + 0.22f * grain - 0.25f * chip) * (1.0f - 0.75f * mortar);
            t.rough  = 0.80f + 0.12f * grain + 0.06f * mortar;
            break;
        }
        case Surface::Grass: {  // a mown lawn: blades, clumps, patches gone dry
            const float blade = Fbm(u, v, 200, 200, 3, 161), clump = Fbm(u, v, 14, 14, 4, 162), patch = Fbm(u, v, 3, 3, 3, 163);
            const float dry   = Step(0.58f, 0.78f, patch) * 0.55f;
            t.tone   = glm::vec3(0.62f + 0.76f * blade) * (0.78f + 0.44f * clump) * glm::mix(glm::vec3(1.0f), glm::vec3(1.45f, 1.15f, 0.75f), dry);
            t.height = 0.7f * blade + 0.3f * clump;
            t.rough  = 0.84f + 0.12f * blade;
            break;
        }
        case Surface::Rubber: {  // moulded rubber: a fine even grain, dust in it
            const float grain = Fbm(u, v, 128, 128, 2, 141), dust = Fbm(u, v, 4, 4, 4, 142);
            t.tone   = glm::vec3(0.90f + 0.12f * (grain - 0.5f) + 0.25f * dust * dust);
            t.height = grain;
            t.rough  = 0.86f + 0.08f * grain;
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
        case Surface::Floor: return {1024, 1.0f / 4.0f, 2.2f};
        case Surface::Concrete: return {512, 1.0f / 3.0f, 1.5f};
        case Surface::Paint: return {256, 1.0f / 1.0f, 0.12f};
        case Surface::Metal: return {512, 1.0f / 1.5f, 0.35f};
        case Surface::Wood: return {512, 1.0f / 1.2f, 1.5f};
        case Surface::Rubber: return {256, 1.0f / 0.5f, 0.6f};
        case Surface::Brick: return {512, 1.0f / 1.2f, 2.4f};
        case Surface::Grass: return {512, 1.0f / 2.0f, 3.0f};
        default: return {0, 0.5f, 0.0f};
    }
}

}  // namespace

float SurfaceUvPerMetre(Surface surface) { return RecipeOf(surface).uvPerMetre; }
bool  SurfaceHasMaps(Surface surface) { return RecipeOf(surface).size > 0; }
float SurfaceMetallic(Surface surface) { return surface == Surface::Metal ? 0.85f : 0.0f; }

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
        const glm::vec3 c = glm::mix(color * pattern[i].tone, pattern[i].fixed, pattern[i].own);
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
