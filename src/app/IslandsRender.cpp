#include "app/IslandsRender.h"

#include "app/GroundLayers.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gtc/matrix_transform.hpp>
#include <gtc/quaternion.hpp>

#include "engine/Log.h"
#include "engine/renderer/AutoLod.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/Material.h"
#include "engine/renderer/SceneRenderer.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/renderer/VertexArray.h"
#include "engine/resources/MaterialManager.h"
#include "world/Islands.h"

namespace loco {

namespace {

using Clock = std::chrono::steady_clock;
float MsSince(Clock::time_point t) { return std::chrono::duration<float, std::milli>(Clock::now() - t).count(); }

// ---- A mesh made on the CPU: position, normal, uv (8 floats a vertex) ---------------------------
struct CpuMesh {
    std::vector<float>    v;
    std::vector<uint32_t> i;
    glm::vec3             lo{1e9f}, hi{-1e9f};
    uint32_t Count() const { return static_cast<uint32_t>(v.size() / 8); }
    uint32_t Vert(const glm::vec3& p, const glm::vec3& n, const glm::vec2& uv) {
        v.insert(v.end(), {p.x, p.y, p.z, n.x, n.y, n.z, uv.x, uv.y});
        lo = glm::min(lo, p), hi = glm::max(hi, p);
        return Count() - 1;
    }
    glm::vec3 P(uint32_t k) const { return {v[k * 8], v[k * 8 + 1], v[k * 8 + 2]}; }
    void      Tri(uint32_t a, uint32_t b, uint32_t c) { i.insert(i.end(), {a, b, c}); }
    // A triangle wound so that it faces `out`.
    void TriFacing(uint32_t a, uint32_t b, uint32_t c, const glm::vec3& out) {
        if (glm::dot(glm::cross(P(b) - P(a), P(c) - P(a)), out) < 0.0f) std::swap(b, c);
        Tri(a, b, c);
    }
    bool Empty() const { return i.empty(); }
};

std::shared_ptr<se::VertexArray> Upload(const CpuMesh& m) {
    auto vb = std::make_shared<se::VertexBuffer>(const_cast<float*>(m.v.data()), static_cast<uint32_t>(m.v.size() * sizeof(float)));
    vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
    auto ib = std::make_shared<se::IndexBuffer>(const_cast<uint32_t*>(m.i.data()), static_cast<uint32_t>(m.i.size()));
    auto va = std::make_shared<se::VertexArray>();
    va->AddVertexBuffer(vb);
    va->SetIndexBuffer(ib);
    va->SetLocalBounds(m.lo, m.hi);
    // Coarser levels for the distance (engine AutoLod). The open edges stay put: a piece of ground
    // meets its neighbour along them.
    se::AutoLodOptions lod;
    lod.Lod.LockBorder = true;
    if (!m.v.empty()) se::AutoLod::Attach(va, m.v.data(), m.v.size() / 8, 8 * sizeof(float), m.i.data(), m.i.size(), m.v.data() + 3, 8 * sizeof(float), lod);
    return va;
}

inline float Hash01(uint32_t x) {
    x ^= x >> 16, x *= 0x7feb352dU, x ^= x >> 15, x *= 0x846ca68bU, x ^= x >> 16;
    return static_cast<float>(x & 0xffffffU) / 16777216.0f;
}
// A smooth wobble over a direction (for the lumps of a crown of leaves).
inline float Wobble(const glm::vec3& d, float seed) {
    return std::sin(d.x * 3.1f + seed) * std::sin(d.y * 2.7f + seed * 1.3f) * std::sin(d.z * 3.3f + seed * 0.7f) + 0.5f * std::sin(d.x * 6.3f - d.z * 5.1f + seed * 2.1f);
}

// ---- Plant shapes: made once, in the plant's own frame (y up, its root at 0), scale 1 ----------
// The uv: x how far out from the root (what the wind moves), y the colour's index (the shade of
// each plant is added to it as it is placed).
enum Colour { kFrond = 0, kPalmBark = 1, kMangroveLeaf = 2, kBroadLeaf = 3, kShrubLeaf = 4, kWood = 5 };

void Blob(CpuMesh& m, const glm::vec3& c, const glm::vec3& r, int subdiv, float lumps, float seed, int colour, float sway) {
    // An icosahedron, split `subdiv` times, pushed in and out (lumps of leaves).
    const float t = (1.0f + std::sqrt(5.0f)) * 0.5f;
    std::vector<glm::vec3> pts = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
    for (auto& p : pts) p = glm::normalize(p);
    std::vector<glm::uvec3> faces = {{0, 11, 5}, {0, 5, 1},  {0, 1, 7},   {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
                                     {3, 9, 4},  {3, 4, 2},  {3, 2, 6},   {3, 6, 8},  {3, 8, 9},   {4, 9, 5}, {2, 4, 11}, {6, 2, 10},  {8, 6, 7},  {9, 8, 1}};
    for (int s = 0; s < subdiv; ++s) {
        std::unordered_map<uint64_t, uint32_t> mid;
        auto midpoint = [&](uint32_t a, uint32_t b) {
            const uint64_t key = a < b ? (static_cast<uint64_t>(a) << 32 | b) : (static_cast<uint64_t>(b) << 32 | a);
            auto           it  = mid.find(key);
            if (it != mid.end()) return it->second;
            pts.push_back(glm::normalize(pts[a] + pts[b]));
            return mid[key] = static_cast<uint32_t>(pts.size() - 1);
        };
        std::vector<glm::uvec3> next;
        for (const auto& f : faces) {
            const uint32_t ab = midpoint(f.x, f.y), bc = midpoint(f.y, f.z), ca = midpoint(f.z, f.x);
            next.push_back({f.x, ab, ca}), next.push_back({f.y, bc, ab}), next.push_back({f.z, ca, bc}), next.push_back({ab, bc, ca});
        }
        faces = std::move(next);
    }
    const uint32_t base = m.Count();
    for (const glm::vec3& d : pts) {
        const float     k = 1.0f + lumps * Wobble(d, seed);
        const glm::vec3 p = c + d * r * k;
        // (Lit as a soft round thing: its normal leans up, a crown is lit from above more than its sides.)
        const glm::vec3 n = glm::normalize(d + glm::vec3(0.0f, 0.35f, 0.0f));
        m.Vert(p, n, {sway * (0.75f + 0.25f * std::max(d.y, 0.0f)), static_cast<float>(colour)});
    }
    for (const auto& f : faces) m.TriFacing(base + f.x, base + f.y, base + f.z, pts[f.x] + pts[f.y] + pts[f.z]);
}

// A tube through points, radius from radii, `sides` round, closed at neither end.
void Tube(CpuMesh& m, const std::vector<glm::vec3>& pts, const std::vector<float>& radii, int sides, int colour, float swayFoot, float swayTop) {
    const uint32_t base = m.Count();
    for (size_t k = 0; k < pts.size(); ++k) {
        const glm::vec3 along = glm::normalize(k + 1 < pts.size() ? pts[k + 1] - pts[k] : pts[k] - pts[k - 1]);
        const glm::vec3 side  = glm::normalize(std::abs(along.y) < 0.95f ? glm::cross(along, glm::vec3(0, 1, 0)) : glm::cross(along, glm::vec3(1, 0, 0)));
        const glm::vec3 other = glm::cross(along, side);
        const float     u     = glm::mix(swayFoot, swayTop, static_cast<float>(k) / static_cast<float>(pts.size() - 1));
        for (int s = 0; s < sides; ++s) {
            const float     a = 6.2831853f * static_cast<float>(s) / static_cast<float>(sides);
            const glm::vec3 n = side * std::cos(a) + other * std::sin(a);
            m.Vert(pts[k] + n * radii[k], n, {u, static_cast<float>(colour)});
        }
    }
    for (size_t k = 0; k + 1 < pts.size(); ++k) {
        for (int s = 0; s < sides; ++s) {
            const uint32_t a = base + static_cast<uint32_t>(k * sides + s), b = base + static_cast<uint32_t>(k * sides + (s + 1) % sides);
            const uint32_t c = a + static_cast<uint32_t>(sides), d = b + static_cast<uint32_t>(sides);
            const glm::vec3 out = m.P(a) - pts[k];
            m.TriFacing(a, b, c, out), m.TriFacing(b, d, c, out);
        }
    }
}

// A flattened octahedron: a far crown, a few faces.
void Octa(CpuMesh& m, const glm::vec3& c, const glm::vec3& r, int colour, float sway) {
    const glm::vec3 d[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    const uint32_t  base = m.Count();
    for (const glm::vec3& q : d) m.Vert(c + q * r, glm::normalize(q + glm::vec3(0, 0.6f, 0)), {sway, static_cast<float>(colour)});
    const int f[8][3] = {{0, 2, 4}, {4, 2, 1}, {1, 2, 5}, {5, 2, 0}, {0, 4, 3}, {4, 1, 3}, {1, 5, 3}, {5, 0, 3}};
    for (const auto& t : f) m.TriFacing(base + t[0], base + t[1], base + t[2], d[t[0]] + d[t[1]] + d[t[2]]);
}

// A palm's frond: a spine arched out and down, leaflets either side hanging in a V. Both faces.
void Frond(CpuMesh& m, const glm::vec3& top, float azimuth, float rise, float length, float width, int segments, bool vee, float seed) {
    const glm::vec3 out{std::cos(azimuth), 0.0f, std::sin(azimuth)};
    const glm::vec3 side = glm::normalize(glm::cross(glm::vec3(0, 1, 0), out));
    std::vector<glm::vec3> spine{top};
    std::vector<float>     ts{0.0f};
    for (int k = 0; k < segments; ++k) {
        const float t     = (static_cast<float>(k) + 0.5f) / static_cast<float>(segments);
        const float theta = rise - 1.25f * t * t;  // drooping more towards its tip
        spine.push_back(spine.back() + (out * std::cos(theta) + glm::vec3(0, 1, 0) * std::sin(theta)) * (length / static_cast<float>(segments)));
        ts.push_back(static_cast<float>(k + 1) / static_cast<float>(segments));
    }
    for (int half = 0; half < (vee ? 2 : 1); ++half) {
        const float sgn = vee ? (half == 0 ? -1.0f : 1.0f) : 1.0f;
        // Rows: the spine and the leaflets' tips (or, flat: both edges).
        std::vector<glm::vec3> a, b;
        for (size_t k = 0; k < spine.size(); ++k) {
            const float     t     = ts[k];
            const float     w     = width * std::sin(3.14159f * std::min(1.0f, 0.08f + t * 1.05f)) * (0.85f + 0.3f * Hash01(static_cast<uint32_t>(seed * 1000.0f) + static_cast<uint32_t>(k)));
            const glm::vec3 along = glm::normalize(k + 1 < spine.size() ? spine[k + 1] - spine[k] : spine[k] - spine[k - 1]);
            const glm::vec3 down  = glm::normalize(glm::cross(side, along)) * -1.0f;
            const float     hang  = 0.45f + 0.5f * t;  // the leaflets hang lower towards the tip
            if (vee) {
                a.push_back(spine[k]);
                b.push_back(spine[k] + (side * sgn * std::cos(hang) + down * std::sin(hang)) * w);
            } else {
                a.push_back(spine[k] - side * w * 0.8f + down * w * 0.3f);
                b.push_back(spine[k] + side * w * 0.8f + down * w * 0.3f);
            }
        }
        for (int face = 0; face < 2; ++face) {  // the two sides of the leaf
            const uint32_t base = m.Count();
            for (size_t k = 0; k < a.size(); ++k) {
                const float     u  = 0.5f + 0.5f * ts[k];
                const glm::vec3 e  = b[k] - a[k];
                const glm::vec3 al = glm::normalize(k + 1 < a.size() ? a[k + 1] - a[k] : a[k] - a[k - 1]);
                glm::vec3       n  = glm::cross(al, e);
                n                  = glm::length(n) > 1e-5f ? glm::normalize(n) : glm::vec3(0, 1, 0);
                if (n.y < 0.0f) n = -n;
                n = glm::normalize(n + glm::vec3(0, 0.6f, 0));
                if (face == 1) n = -n;
                m.Vert(a[k], n, {u, static_cast<float>(kFrond)});
                m.Vert(b[k], n, {u, static_cast<float>(kFrond)});
            }
            for (size_t k = 0; k + 1 < a.size(); ++k) {
                const uint32_t i0 = base + static_cast<uint32_t>(k * 2), i1 = i0 + 1, i2 = i0 + 2, i3 = i0 + 3;
                const glm::vec3 n{m.v[i0 * 8 + 3], m.v[i0 * 8 + 4], m.v[i0 * 8 + 5]};
                m.TriFacing(i0, i1, i2, n), m.TriFacing(i1, i3, i2, n);
            }
        }
    }
}

struct Shape {
    CpuMesh mesh;
    bool    bends = false;  // a palm's trunk curves with its lean
    float   height = 1.0f;
};
constexpr int kVariants = 3, kLods = 4;
using ShapeSet = std::vector<Shape>;  // [kind][variant][lod] flattened

ShapeSet MakeShapes() {
    ShapeSet set(static_cast<size_t>(PlantKind::Count) * kVariants * kLods);
    auto     at = [&](PlantKind k, int var, int lod) -> Shape& { return set[(static_cast<size_t>(k) * kVariants + static_cast<size_t>(var)) * kLods + static_cast<size_t>(lod)]; };
    for (int var = 0; var < kVariants; ++var) {
        const float seed = 1.7f + 2.3f * static_cast<float>(var);
        // ---- Palm: a tall slender trunk, a crown of arched fronds ----
        {
            const float H = 8.2f + 1.2f * static_cast<float>(var);
            for (int lod = 0; lod < kLods; ++lod) {
                Shape& s = at(PlantKind::Palm, var, lod);
                s.bends = true, s.height = H;
                const int rings = lod == 0 ? 8 : lod == 1 ? 3 : 2;
                std::vector<glm::vec3> pts;
                std::vector<float>     radii;
                for (int k = 0; k < rings; ++k) {
                    const float t = static_cast<float>(k) / static_cast<float>(rings - 1);
                    pts.push_back({0.0f, -0.3f + t * (H + 0.3f), 0.0f});
                    radii.push_back(0.16f + 0.07f * (1.0f - t) + 0.12f * std::max(0.0f, 1.0f - t * 6.0f));
                }
                if (lod < 3) Tube(s.mesh, pts, radii, lod == 0 ? 7 : lod == 1 ? 4 : 3, kPalmBark, 0.0f, 0.5f);
                const glm::vec3 top{0.0f, H, 0.0f};
                if (lod == 0) {
                    const int fronds = 11 + var;
                    for (int f = 0; f < fronds; ++f) {
                        const float az   = 6.2831853f * (static_cast<float>(f) + 0.3f * Hash01(static_cast<uint32_t>(f * 7 + var))) / static_cast<float>(fronds);
                        const float rise = 0.25f + 0.65f * Hash01(static_cast<uint32_t>(f * 13 + var * 5));
                        Frond(s.mesh, top, az, rise, 3.6f + 0.8f * Hash01(static_cast<uint32_t>(f * 3 + var)), 0.85f, 8, true, seed + static_cast<float>(f));
                    }
                    for (int c = 0; c < 3; ++c) {
                        const float a = 2.1f * static_cast<float>(c) + seed;
                        Octa(s.mesh, top + glm::vec3(0.28f * std::cos(a), -0.45f, 0.28f * std::sin(a)), glm::vec3(0.14f), kWood, 0.5f);
                    }
                } else if (lod == 1) {
                    for (int f = 0; f < 7; ++f) {
                        const float az = 6.2831853f * (static_cast<float>(f) + 0.5f * Hash01(static_cast<uint32_t>(f + var * 11))) / 7.0f;
                        Frond(s.mesh, top, az, 0.3f + 0.5f * Hash01(static_cast<uint32_t>(f * 5 + var)), 4.0f, 0.7f, 3, false, seed + static_cast<float>(f));
                    }
                } else {
                    Octa(s.mesh, top + glm::vec3(0, -0.6f, 0), {3.4f, 1.1f, 3.4f}, kFrond, 0.8f);
                }
            }
        }
        // ---- Mangrove: a low dark crown on arching prop roots, standing in the water ----
        {
            for (int lod = 0; lod < kLods; ++lod) {
                Shape& s = at(PlantKind::Mangrove, var, lod);
                s.height = 5.0f;
                if (lod == 0) {
                    // Many small uneven clumps at different heights, not one dome: a ragged, broken crown.
                    for (int b = 0; b < 8; ++b) {
                        const float a = 0.785f * static_cast<float>(b) + seed + 0.5f * Hash01(static_cast<uint32_t>(b * 11 + var));
                        const float r = b == 7 ? 0.2f : 1.0f + 1.0f * Hash01(static_cast<uint32_t>(b * 5 + var * 3));
                        const float h = 2.5f + 1.3f * Hash01(static_cast<uint32_t>(b + var * 3)) - 0.25f * r;
                        const float w = 0.9f + 0.5f * Hash01(static_cast<uint32_t>(b * 7 + var * 13));
                        Blob(s.mesh, {r * std::cos(a), h, r * std::sin(a)}, {w * 1.15f, w * 0.75f, w}, 1, 0.38f, seed + static_cast<float>(b), kMangroveLeaf, 0.8f);
                    }
                    for (int r = 0; r < 6; ++r) {
                        const float            a = 6.2831853f * (static_cast<float>(r) + 0.4f * Hash01(static_cast<uint32_t>(r + var * 17))) / 6.0f;
                        const glm::vec3        o{std::cos(a), 0.0f, std::sin(a)};
                        const float            reach = 1.5f + 0.8f * Hash01(static_cast<uint32_t>(r * 3 + var));
                        std::vector<glm::vec3> pts;
                        std::vector<float>     radii;
                        for (int k = 0; k <= 4; ++k) {
                            const float t = static_cast<float>(k) / 4.0f;
                            pts.push_back(o * (0.25f + reach * t) + glm::vec3(0.0f, 1.9f - 2.5f * t * t + 0.5f * t * (1.0f - t), 0.0f));
                            radii.push_back(0.09f - 0.03f * t);
                        }
                        Tube(s.mesh, pts, radii, 4, kWood, 0.15f, 0.0f);
                    }
                    Tube(s.mesh, {{0, 1.4f, 0}, {0.1f, 2.4f, 0.05f}, {0.0f, 3.2f, 0.0f}}, {0.14f, 0.12f, 0.08f}, 5, kWood, 0.1f, 0.4f);
                } else if (lod == 1) {
                    Blob(s.mesh, {0.9f, 3.0f, 0.3f}, {1.6f, 1.0f, 1.5f}, 0, 0.3f, seed, kMangroveLeaf, 0.8f);
                    Blob(s.mesh, {-0.9f, 2.7f, -0.4f}, {1.5f, 1.0f, 1.6f}, 0, 0.3f, seed + 1.0f, kMangroveLeaf, 0.8f);
                    Blob(s.mesh, {0.1f, 3.5f, -1.0f}, {1.3f, 0.9f, 1.3f}, 0, 0.3f, seed + 2.0f, kMangroveLeaf, 0.8f);
                    Tube(s.mesh, {{0, 0.0f, 0}, {0, 2.6f, 0}}, {0.2f, 0.1f}, 3, kWood, 0.0f, 0.3f);
                } else {
                    Octa(s.mesh, {0.0f, 3.0f, 0.0f}, {3.0f, 1.4f, 3.0f}, kMangroveLeaf, 0.8f);
                }
            }
        }
        // ---- Broadleaf: a grey trunk forking into a round, uneven crown ----
        {
            const float H = 4.2f + 0.7f * static_cast<float>(var);
            for (int lod = 0; lod < kLods; ++lod) {
                Shape& s = at(PlantKind::Broadleaf, var, lod);
                s.height = H + 3.0f;
                if (lod == 0) {
                    Tube(s.mesh, {{0, -0.2f, 0}, {0.1f, 1.5f, 0.0f}, {0.0f, H * 0.7f, 0.1f}}, {0.24f, 0.19f, 0.15f}, 6, kWood, 0.0f, 0.3f);
                    for (int b = 0; b < 2; ++b) {
                        const float a = 3.1f * static_cast<float>(b) + seed;
                        Tube(s.mesh, {{0.0f, H * 0.65f, 0.1f}, {1.3f * std::cos(a), H * 0.95f, 1.3f * std::sin(a)}}, {0.12f, 0.07f}, 4, kWood, 0.3f, 0.6f);
                    }
                    for (int b = 0; b < 4; ++b) {
                        const float a = 1.57f * static_cast<float>(b) + seed;
                        const float r = b == 3 ? 0.0f : 1.3f;
                        Blob(s.mesh, {r * std::cos(a), H + 0.6f * Hash01(static_cast<uint32_t>(b + var * 7)), r * std::sin(a)}, {1.9f, 1.5f, 1.9f}, 1, 0.25f, seed + static_cast<float>(b), kBroadLeaf, 0.8f);
                    }
                } else if (lod == 1) {
                    Tube(s.mesh, {{0, -0.2f, 0}, {0, H * 0.8f, 0}}, {0.22f, 0.14f}, 4, kWood, 0.0f, 0.3f);
                    Blob(s.mesh, {0.5f, H + 0.2f, 0.0f}, {2.4f, 1.8f, 2.2f}, 0, 0.2f, seed, kBroadLeaf, 0.8f);
                    Blob(s.mesh, {-0.8f, H - 0.1f, 0.4f}, {1.9f, 1.5f, 2.0f}, 0, 0.2f, seed + 2.0f, kBroadLeaf, 0.8f);
                } else {
                    if (lod == 2) Tube(s.mesh, {{0, 0.0f, 0}, {0, H * 0.8f, 0}}, {0.25f, 0.15f}, 3, kWood, 0.0f, 0.3f);
                    Octa(s.mesh, {0.0f, H + 0.2f, 0.0f}, {2.9f, 1.9f, 2.9f}, kBroadLeaf, 0.8f);
                }
            }
        }
        // ---- Shrub: low mounds of scrub ----
        for (int lod = 0; lod < kLods; ++lod) {
            Shape& s = at(PlantKind::Shrub, var, lod);
            s.height = 1.6f;
            if (lod == 0) {
                Blob(s.mesh, {0.0f, 0.55f, 0.0f}, {1.1f, 0.8f, 1.0f}, 1, 0.3f, seed, kShrubLeaf, 0.6f);
                Blob(s.mesh, {0.7f, 0.4f, 0.3f}, {0.8f, 0.6f, 0.8f}, 1, 0.3f, seed + 3.0f, kShrubLeaf, 0.6f);
            } else if (lod == 1) {
                Blob(s.mesh, {0.2f, 0.5f, 0.1f}, {1.3f, 0.8f, 1.2f}, 0, 0.2f, seed, kShrubLeaf, 0.6f);
            } else if (lod == 2) {
                Octa(s.mesh, {0.2f, 0.5f, 0.1f}, {1.3f, 0.75f, 1.2f}, kShrubLeaf, 0.6f);
            }
        }
    }
    return set;
}

// The plants in a box (x, z) at one level of detail, in one mesh.
void PlacePlants(CpuMesh& out, const ShapeSet& shapes, const IslandMap& map, const glm::vec2& lo, const glm::vec2& hi, int lod) {
    const int c0x = std::clamp(static_cast<int>((lo.x + map.half) / map.cellSize), 0, map.cells - 1), c1x = std::clamp(static_cast<int>((hi.x - 0.01f + map.half) / map.cellSize), 0, map.cells - 1);
    const int c0z = std::clamp(static_cast<int>((lo.y + map.half) / map.cellSize), 0, map.cells - 1), c1z = std::clamp(static_cast<int>((hi.y - 0.01f + map.half) / map.cellSize), 0, map.cells - 1);
    for (int cz = c0z; cz <= c1z; ++cz) {
        for (int cx = c0x; cx <= c1x; ++cx) {
            const size_t c = static_cast<size_t>(cx + map.cells * cz);
            for (uint32_t k = map.cellStart[c]; k < map.cellStart[c + 1]; ++k) {
                const PlantInstance& p = map.plants[k];
                if (p.pos.x < lo.x || p.pos.x >= hi.x || p.pos.z < lo.y || p.pos.z >= hi.y) continue;
                const int    var   = static_cast<int>(p.shade) % kVariants;
                const Shape& s     = shapes[(static_cast<size_t>(p.kind) * kVariants + static_cast<size_t>(var)) * kLods + static_cast<size_t>(lod)];
                if (s.mesh.Empty()) continue;
                const float  cy = std::cos(p.yaw), sy = std::sin(p.yaw);
                const float  shade = static_cast<float>(p.shade) / 255.0f * 0.98f;
                const uint32_t base = out.Count();
                const size_t   n    = s.mesh.v.size() / 8;
                for (size_t q = 0; q < n; ++q) {
                    const float* f = &s.mesh.v[q * 8];
                    glm::vec3    l{f[0], f[1], f[2]};
                    if (s.bends) l.x += p.lean * l.y * l.y / s.height;  // a palm's trunk curves away, its crown follows
                    l *= p.scale;
                    const glm::vec3 w{p.pos.x + cy * l.x + sy * l.z, p.pos.y + l.y, p.pos.z - sy * l.x + cy * l.z};
                    const glm::vec3 nn{cy * f[3] + sy * f[5], f[4], -sy * f[3] + cy * f[5]};
                    out.Vert(w, nn, {f[6], f[7] + shade});
                }
                for (uint32_t idx : s.mesh.i) out.i.push_back(base + idx);
            }
        }
    }
}

// ---- Boats ----------------------------------------------------------------------------------
struct BoatMeshes {
    CpuMesh hull, bottom, deck, dark;
};
void AddBox(CpuMesh& m, const glm::mat4& x, const glm::vec3& c, const glm::vec3& h) {
    const glm::vec3 n[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    for (const glm::vec3& f : n) {
        const glm::vec3 u = std::abs(f.y) > 0.5f ? glm::vec3(1, 0, 0) : glm::vec3(0, 1, 0);
        const glm::vec3 v = glm::cross(f, u);
        const glm::vec3 nw = glm::normalize(glm::vec3(x * glm::vec4(f, 0.0f)));
        uint32_t        q[4];
        int             k = 0;
        for (float a : {-1.0f, 1.0f})
            for (float b : {-1.0f, 1.0f}) q[k++] = m.Vert(glm::vec3(x * glm::vec4(c + h * (f + u * a + v * b), 1.0f)), nw, {0, 0});
        m.TriFacing(q[0], q[1], q[2], nw), m.TriFacing(q[1], q[3], q[2], nw);
    }
}
void AddBoat(BoatMeshes& b, const IslandBoat& boat) {
    const glm::mat4 x = glm::translate(glm::mat4(1.0f), boat.pos) * glm::mat4_cast(YawQuat(boat.yaw));
    const float     L = boat.length, B = 0.36f * L, s = L / 7.0f;
    const int       stations = 12;
    // Each station: (x, y) of the sheer, the chine and the keel, either side.
    auto section = [&](int k, glm::vec3 pts[5]) {
        const float t  = static_cast<float>(k) / static_cast<float>(stations);  // 0 stern .. 1 bow
        const float z  = -0.5f * L + t * L;
        const float bw = 0.5f * B * (t < 0.55f ? 1.0f : std::sqrt(std::max(0.0f, 1.0f - std::pow((t - 0.55f) / 0.45f, 2.0f))));
        const float yd = (boat.style == 2 ? 0.45f : 0.62f) * s + 0.3f * s * t * t;
        const float yk = -0.32f * s + 0.42f * s * std::pow(std::max(0.0f, t - 0.6f) / 0.4f, 2.0f);
        const float yc = -0.06f * s + 0.2f * s * std::pow(std::max(0.0f, t - 0.6f) / 0.4f, 2.0f);
        pts[0] = {-bw, yd, z}, pts[1] = {-0.9f * bw, yc, z}, pts[2] = {0.0f, yk, z}, pts[3] = {0.9f * bw, yc, z}, pts[4] = {bw, yd, z};
    };
    auto W = [&](const glm::vec3& p) { return glm::vec3(x * glm::vec4(p, 1.0f)); };
    for (int k = 0; k < stations; ++k) {
        glm::vec3 a[5], c[5];
        section(k, a), section(k + 1, c);
        for (int p = 0; p < 4; ++p) {
            CpuMesh&        m   = p == 0 || p == 3 ? b.hull : b.bottom;
            const glm::vec3 mid = 0.25f * (a[p] + a[p + 1] + c[p] + c[p + 1]);
            const glm::vec3 out = W(mid) - W(glm::vec3(0.0f, 0.1f * s, mid.z));
            const glm::vec3 n   = glm::normalize(glm::cross(W(c[p]) - W(a[p]), W(a[p + 1]) - W(a[p])));
            const glm::vec3 nn  = glm::dot(n, out) < 0.0f ? -n : n;
            const uint32_t  i0 = m.Vert(W(a[p]), nn, {0, 0}), i1 = m.Vert(W(a[p + 1]), nn, {0, 0}), i2 = m.Vert(W(c[p]), nn, {0, 0}), i3 = m.Vert(W(c[p + 1]), nn, {0, 0});
            m.TriFacing(i0, i1, i2, out), m.TriFacing(i1, i3, i2, out);
        }
        // The deck: flush with the sheer.
        const glm::vec3 up = glm::vec3(x * glm::vec4(0, 1, 0, 0));
        const uint32_t  d0 = b.deck.Vert(W(a[0]), up, {0, 0}), d1 = b.deck.Vert(W(a[4]), up, {0, 0}), d2 = b.deck.Vert(W(c[0]), up, {0, 0}), d3 = b.deck.Vert(W(c[4]), up, {0, 0});
        b.deck.TriFacing(d0, d1, d2, up), b.deck.TriFacing(d1, d3, d2, up);
    }
    {  // the transom
        glm::vec3 a[5];
        section(0, a);
        const glm::vec3 back = glm::vec3(x * glm::vec4(0, 0, -1, 0));
        const uint32_t  i0 = b.hull.Vert(W(a[0]), back, {0, 0}), i1 = b.hull.Vert(W(a[1]), back, {0, 0}), i2 = b.hull.Vert(W(a[2]), back, {0, 0}), i3 = b.hull.Vert(W(a[3]), back, {0, 0}),
                       i4 = b.hull.Vert(W(a[4]), back, {0, 0});
        b.hull.TriFacing(i0, i1, i2, back), b.hull.TriFacing(i0, i2, i4, back), b.hull.TriFacing(i2, i3, i4, back);
    }
    const float deckY = (boat.style == 2 ? 0.45f : 0.62f) * s;
    if (boat.style == 0) {  // centre console, a canopy over it on four posts
        AddBox(b.hull, x, {0.0f, deckY + 0.55f * s, 0.05f * L}, {0.38f * s, 0.55f * s, 0.32f * s});
        AddBox(b.dark, x, {0.0f, deckY + 1.18f * s, 0.05f * L + 0.18f * s}, {0.36f * s, 0.12f * s, 0.04f * s});
        for (float sx : {-1.0f, 1.0f})
            for (float sz : {-1.0f, 1.0f}) AddBox(b.hull, x, {sx * 0.55f * s, deckY + 1.1f * s, 0.05f * L + sz * 0.5f * s}, {0.025f * s, 1.1f * s, 0.025f * s});
        AddBox(b.dark, x, {0.0f, deckY + 2.22f * s, 0.05f * L}, {0.72f * s, 0.04f * s, 0.75f * s});
    } else if (boat.style == 1) {  // a cabin forward, its windows dark
        AddBox(b.hull, x, {0.0f, deckY + 0.55f * s, 0.12f * L}, {0.36f * B, 0.55f * s, 0.2f * L});
        AddBox(b.dark, x, {0.0f, deckY + 0.75f * s, 0.12f * L}, {0.365f * B, 0.16f * s, 0.18f * L});
        AddBox(b.hull, x, {0.0f, deckY + 1.15f * s, 0.06f * L}, {0.3f * B, 0.06f * s, 0.12f * L});
    }
    // The outboard motor on the transom.
    AddBox(b.dark, x, {0.0f, deckY + 0.05f * s, -0.5f * L - 0.25f * s}, {0.2f * s, 0.32f * s, 0.24f * s});
    AddBox(b.dark, x, {0.0f, deckY - 0.55f * s, -0.5f * L - 0.25f * s}, {0.07f * s, 0.45f * s, 0.1f * s});
}

// ---- Keys of the meshes ---------------------------------------------------------------------
enum Kind : uint64_t { kTerrainTile = 1, kTerrainChunk = 2, kPlantPatch = 3, kPlantCell = 4, kPlantChunk = 5 };
inline uint64_t Key(Kind kind, int lod, int x, int z) {
    return (static_cast<uint64_t>(kind) << 56) | (static_cast<uint64_t>(lod & 0xff) << 48) | (static_cast<uint64_t>(x & 0xffff) << 16) | static_cast<uint64_t>(z & 0xffff);
}
inline Kind KeyKind(uint64_t k) { return static_cast<Kind>(k >> 56); }
inline int  KeyLod(uint64_t k) { return static_cast<int>((k >> 48) & 0xff); }
inline int  KeyX(uint64_t k) { return static_cast<int>((k >> 16) & 0xffff); }
inline int  KeyZ(uint64_t k) { return static_cast<int>(k & 0xffff); }

constexpr float kChunk = 1024.0f, kTile = 256.0f, kPatch = 64.0f;

float BoxDistance(const glm::vec3& p, const glm::vec3& lo, const glm::vec3& hi) {
    const glm::vec3 d = glm::max(glm::max(lo - p, p - hi), glm::vec3(0.0f));
    return glm::length(d);
}

}  // namespace

// =============================================================================================
struct IslandsRender::Impl {
    std::shared_ptr<const IslandMap> map;
    std::shared_ptr<se::Material>    model;
    std::shared_ptr<se::TextureMaterial> terrainLook, waterLook, plantLook, hullLook, bottomLook, deckLook, darkLook;
    ShapeSet                         shapes;
    int                              chunks = 0;           // a side
    int                              tileSamples = 128;    // samples a tile's side spans
    std::vector<glm::vec2>           chunkRange, tileRange;  // min, max ground height
    std::vector<uint32_t>            cellPlants, patchPlants, chunkPlants;
    std::shared_ptr<se::VertexArray> water;
    std::vector<std::pair<std::shared_ptr<se::VertexArray>, std::shared_ptr<se::TextureMaterial>>> boats;

    struct Mesh {
        std::shared_ptr<se::VertexArray> va;  // null: known to hold nothing
        size_t    bytes = 0;
        uint32_t  tris  = 0;
        uint64_t  lastFrame = 0;
    };
    std::unordered_map<uint64_t, Mesh> resident;
    // Work for the threads, and what they made.
    std::mutex                                 mu;
    std::condition_variable                    cv;
    std::vector<std::pair<float, uint64_t>>    queue;  // distance, key
    std::unordered_set<uint64_t>               pending;  // queued, being made, or made and waiting for the GPU
    std::vector<std::pair<uint64_t, CpuMesh>>  done;
    std::vector<std::thread>                   workers;
    bool                                       stop = false;
    uint64_t                                   frame = 0;
    Stats                                      stats;

    // ---- What a tile, a square, a patch holds ----
    glm::vec2 Corner(float size, int x, int z) const { return {-map->half + static_cast<float>(x) * size, -map->half + static_cast<float>(z) * size}; }
    bool TileDeep(int tx, int tz) const {
        const int t = static_cast<int>(std::ceil(2.0f * map->half / kTile));
        return tileRange[static_cast<size_t>(tx + t * tz)].y < -14.0f;
    }
    bool ChunkDeep(int cx, int cz) const { return chunkRange[static_cast<size_t>(cx + chunks * cz)].y < -14.0f; }

    CpuMesh BuildTerrain(int x0, int z0, int squares, int step) const {
        // Samples (x0, z0) .. (x0 + squares, z0 + squares), every `step`; a skirt round its rim.
        CpuMesh     m;
        const int   n  = squares / step;
        const float sp = map->spacing;
        auto        normalAt = [&](int ix, int iz) {
            const int   e = std::max(step, 1);
            const float dx = map->Sample(ix - e, iz) - map->Sample(ix + e, iz), dz = map->Sample(ix, iz - e) - map->Sample(ix, iz + e);
            return glm::normalize(glm::vec3(dx, 2.0f * sp * static_cast<float>(e), dz));
        };
        m.v.reserve(static_cast<size_t>((n + 1) * (n + 1) + 4 * (n + 1)) * 8);
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                const int ix = x0 + i * step, iz = z0 + j * step;
                m.Vert({-map->half + static_cast<float>(ix) * sp, map->Sample(ix, iz), -map->half + static_cast<float>(iz) * sp}, normalAt(ix, iz), {0, 0});
            }
        }
        m.i.reserve(static_cast<size_t>(n * n * 6 + 4 * n * 12));
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                const uint32_t a = static_cast<uint32_t>(j * (n + 1) + i), b = a + 1, c = a + static_cast<uint32_t>(n + 1), d = c + 1;
                // (x, z) -> (x, z+1) -> (x+1, z): up, and split as the physics splits it.
                m.Tri(a, c, b), m.Tri(b, c, d);
            }
        }
        // Skirts: each rim vertex again, hanging below; both faces (whichever way it is seen).
        const float drop = 1.0f + 0.6f * sp * static_cast<float>(step);
        auto        skirt = [&](auto rimIndex) {
            uint32_t prevTop = 0, prevLow = 0;
            for (int k = 0; k <= n; ++k) {
                const uint32_t top = rimIndex(k);
                glm::vec3      p   = m.P(top);
                const glm::vec3 nn{m.v[top * 8 + 3], m.v[top * 8 + 4], m.v[top * 8 + 5]};
                const uint32_t low = m.Vert(p - glm::vec3(0.0f, drop, 0.0f), nn, {0, 0});
                if (k > 0) m.Tri(prevTop, top, prevLow), m.Tri(top, low, prevLow), m.Tri(prevTop, prevLow, top), m.Tri(top, prevLow, low);
                prevTop = top, prevLow = low;
            }
        };
        skirt([&](int k) { return static_cast<uint32_t>(k); });
        skirt([&](int k) { return static_cast<uint32_t>(n * (n + 1) + k); });
        skirt([&](int k) { return static_cast<uint32_t>(k * (n + 1)); });
        skirt([&](int k) { return static_cast<uint32_t>(k * (n + 1) + n); });
        return m;
    }

    CpuMesh Build(uint64_t key) const {
        const int x = KeyX(key), z = KeyZ(key), lod = KeyLod(key);
        const int chunkSamples = tileSamples * 4;
        switch (KeyKind(key)) {
            case kTerrainTile: {
                if (TileDeep(x, z)) return {};
                const int step = std::max(1, static_cast<int>(std::round((lod == 0 ? 2.0f : lod == 1 ? 4.0f : 8.0f) / map->spacing)));
                return BuildTerrain(x * tileSamples, z * tileSamples, tileSamples, step);
            }
            case kTerrainChunk: {
                if (ChunkDeep(x, z)) return {};
                const int step = std::max(1, static_cast<int>(std::round((lod == 0 ? 16.0f : 32.0f) / map->spacing)));
                return BuildTerrain(x * chunkSamples, z * chunkSamples, chunkSamples, step);
            }
            case kPlantPatch: {
                CpuMesh         m;
                const glm::vec2 lo = Corner(kPatch, x, z);
                PlacePlants(m, shapes, *map, lo, lo + glm::vec2(kPatch), 0);
                return m;
            }
            case kPlantCell: {
                CpuMesh         m;
                const glm::vec2 lo = Corner(kTile, x, z);
                PlacePlants(m, shapes, *map, lo, lo + glm::vec2(kTile), 1);
                return m;
            }
            case kPlantChunk: {
                CpuMesh         m;
                const glm::vec2 lo = Corner(kChunk, x, z);
                PlacePlants(m, shapes, *map, lo, lo + glm::vec2(kChunk), lod);
                return m;
            }
        }
        return {};
    }

    void Worker() {
        for (;;) {
            uint64_t key = 0;
            {
                std::unique_lock<std::mutex> lock(mu);
                cv.wait(lock, [&] { return stop || !queue.empty(); });
                if (stop) return;
                auto best = std::min_element(queue.begin(), queue.end());
                key       = best->second;
                *best     = queue.back();
                queue.pop_back();
            }
            CpuMesh m = Build(key);
            std::lock_guard<std::mutex> lock(mu);
            done.emplace_back(key, std::move(m));
        }
    }

    // Wanted now: drawn if it is there, asked for if not. Returns it or null.
    const Mesh* Want(uint64_t key, float dist) {
        auto it = resident.find(key);
        if (it != resident.end()) {
            it->second.lastFrame = frame;
            return &it->second;
        }
        if (!pending.count(key)) {
            pending.insert(key);
            std::lock_guard<std::mutex> lock(mu);
            queue.emplace_back(dist, key);
            cv.notify_one();
        }
        return nullptr;
    }
    const Mesh* Have(uint64_t key) {
        auto it = resident.find(key);
        if (it == resident.end()) return nullptr;
        it->second.lastFrame = frame;
        return &it->second;
    }

    void Take(uint64_t key, const CpuMesh& m) {
        Mesh mesh;
        mesh.lastFrame = frame;
        if (!m.Empty()) {
            mesh.va    = Upload(m);
            mesh.bytes = m.v.size() * sizeof(float) + m.i.size() * sizeof(uint32_t);
            mesh.tris  = static_cast<uint32_t>(m.i.size() / 3);
        }
        resident[key] = std::move(mesh);
        pending.erase(key);
        ++stats.built;
    }

    // Hands what the threads made to the GPU, up to a budget (all of it: `budgetMs` below 0).
    void Uploads(float budgetMs) {
        const auto t0 = Clock::now();
        stats.uploadsFrame = 0;
        for (;;) {
            std::pair<uint64_t, CpuMesh> item;
            {
                std::lock_guard<std::mutex> lock(mu);
                if (done.empty()) break;
                item = std::move(done.back());
                done.pop_back();
            }
            Take(item.first, item.second);
            ++stats.uploadsFrame;
            if (budgetMs >= 0.0f && (MsSince(t0) > budgetMs || stats.uploadsFrame >= 6)) break;
        }
        stats.uploadMs      = MsSince(t0);
        stats.worstUploadMs = std::max(stats.worstUploadMs, stats.uploadMs);
    }

    void Submit(se::SceneRenderer* r, const Mesh& m, const std::shared_ptr<se::TextureMaterial>& look, bool shadows, int& count) {
        if (!m.va) return;
        r->Submit(m.va, model, glm::mat4(1.0f), shadows, true, 1.0f, look);
        ++count;
        stats.trianglesSubmitted += m.tris;
    }

    void Select(se::SceneRenderer* r, const glm::vec3& eye) {
        const bool draw = r != nullptr;
        int terrainDraws = 0, plantDraws = 0;
        stats.trianglesSubmitted = 0;
        const int tilesSide = static_cast<int>(std::ceil(2.0f * map->half / kTile));
        for (int cz = 0; cz < chunks; ++cz) {
            for (int cx = 0; cx < chunks; ++cx) {
                const glm::vec2 c0 = Corner(kChunk, cx, cz);
                const glm::vec2 rg = chunkRange[static_cast<size_t>(cx + chunks * cz)];
                const float     d  = BoxDistance(eye, {c0.x, rg.x, c0.y}, {c0.x + kChunk, std::max(rg.y, 0.0f) + 12.0f, c0.y + kChunk});
                // ---- The ground ----
                if (!ChunkDeep(cx, cz)) {
                    bool split = d < 1500.0f;
                    if (split) {
                        // Every tile of the square at some level of detail, or the square whole.
                        for (int j = 0; j < 4 && split; ++j) {
                            for (int i = 0; i < 4 && split; ++i) {
                                const int tx = cx * 4 + i, tz = cz * 4 + j;
                                if (tx >= tilesSide || tz >= tilesSide || TileDeep(tx, tz)) continue;
                                const glm::vec2 t0 = Corner(kTile, tx, tz);
                                const glm::vec2 tr = tileRange[static_cast<size_t>(tx + tilesSide * tz)];
                                const float     dt = BoxDistance(eye, {t0.x, tr.x, t0.y}, {t0.x + kTile, tr.y, t0.y + kTile});
                                const int       want = dt < 260.0f ? 0 : dt < 650.0f ? 1 : 2;
                                Want(Key(kTerrainTile, want, tx, tz), dt);
                                if (want < 2) Want(Key(kTerrainTile, 2, tx, tz), dt);  // the fallback, always there before splitting
                                bool any = false;
                                for (int l = 0; l <= 2 && !any; ++l) any = Have(Key(kTerrainTile, l, tx, tz)) != nullptr;
                                split = any;
                            }
                        }
                    }
                    if (split) {
                        for (int j = 0; j < 4; ++j) {
                            for (int i = 0; i < 4; ++i) {
                                const int tx = cx * 4 + i, tz = cz * 4 + j;
                                if (tx >= tilesSide || tz >= tilesSide || TileDeep(tx, tz)) continue;
                                const glm::vec2 t0 = Corner(kTile, tx, tz);
                                const glm::vec2 tr = tileRange[static_cast<size_t>(tx + tilesSide * tz)];
                                const float     dt = BoxDistance(eye, {t0.x, tr.x, t0.y}, {t0.x + kTile, tr.y, t0.y + kTile});
                                const int       want = dt < 260.0f ? 0 : dt < 650.0f ? 1 : 2;
                                const Mesh*     m    = nullptr;
                                for (int l = want; l <= 2 && !m; ++l) m = Have(Key(kTerrainTile, l, tx, tz));
                                for (int l = want - 1; l >= 0 && !m; --l) m = Have(Key(kTerrainTile, l, tx, tz));
                                if (m && draw) Submit(r, *m, terrainLook, false, terrainDraws);
                            }
                        }
                    } else {
                        const Mesh* m = Have(Key(kTerrainChunk, d < 4500.0f ? 0 : 1, cx, cz));
                        if (!m) m = Have(Key(kTerrainChunk, 0, cx, cz));
                        if (m && draw) Submit(r, *m, terrainLook, false, terrainDraws);
                    }
                }
                // ---- The plants ----
                if (chunkPlants[static_cast<size_t>(cx + chunks * cz)] == 0) continue;
                bool split = d < 950.0f;
                if (split) {
                    for (int j = 0; j < 4; ++j) {
                        for (int i = 0; i < 4; ++i) {
                            const int tx = cx * 4 + i, tz = cz * 4 + j;
                            if (tx >= tilesSide || tz >= tilesSide || cellPlants[static_cast<size_t>(tx + tilesSide * tz)] == 0) continue;
                            const glm::vec2 t0 = Corner(kTile, tx, tz);
                            const float     dt = BoxDistance(eye, {t0.x, -2.0f, t0.y}, {t0.x + kTile, 25.0f, t0.y + kTile});
                            if (!Want(Key(kPlantCell, 1, tx, tz), dt)) split = false;
                        }
                    }
                }
                if (!split) {
                    const Mesh* m = Have(Key(kPlantChunk, d < 3000.0f ? 2 : 3, cx, cz));
                    if (!m) m = Have(Key(kPlantChunk, 3, cx, cz));
                    if (m && draw) Submit(r, *m, plantLook, false, plantDraws);
                    continue;
                }
                for (int j = 0; j < 4; ++j) {
                    for (int i = 0; i < 4; ++i) {
                        const int tx = cx * 4 + i, tz = cz * 4 + j;
                        if (tx >= tilesSide || tz >= tilesSide || cellPlants[static_cast<size_t>(tx + tilesSide * tz)] == 0) continue;
                        const glm::vec2 t0 = Corner(kTile, tx, tz);
                        const float     dt = BoxDistance(eye, {t0.x, -2.0f, t0.y}, {t0.x + kTile, 25.0f, t0.y + kTile});
                        // Nearest: the cell as its patches, each with its plants whole.
                        bool patches = dt < 120.0f;
                        if (patches) {
                            for (int pj = 0; pj < 4; ++pj) {
                                for (int pi = 0; pi < 4; ++pi) {
                                    const int px = tx * 4 + pi, pz = tz * 4 + pj;
                                    if (patchPlants[static_cast<size_t>(px + tilesSide * 4 * pz)] == 0) continue;
                                    const glm::vec2 p0 = Corner(kPatch, px, pz);
                                    if (!Want(Key(kPlantPatch, 0, px, pz), BoxDistance(eye, {p0.x, -2.0f, p0.y}, {p0.x + kPatch, 25.0f, p0.y + kPatch}))) patches = false;
                                }
                            }
                        }
                        if (patches) {
                            for (int pj = 0; pj < 4; ++pj) {
                                for (int pi = 0; pi < 4; ++pi) {
                                    const int px = tx * 4 + pi, pz = tz * 4 + pj;
                                    if (patchPlants[static_cast<size_t>(px + tilesSide * 4 * pz)] == 0) continue;
                                    if (const Mesh* m = Have(Key(kPlantPatch, 0, px, pz)); m && draw) Submit(r, *m, plantLook, true, plantDraws);
                                }
                            }
                        } else if (const Mesh* m = Have(Key(kPlantCell, 1, tx, tz)); m && draw) {
                            Submit(r, *m, plantLook, dt < 220.0f, plantDraws);
                        }
                    }
                }
            }
        }
        stats.terrainDraws = terrainDraws;
        stats.plantDraws   = plantDraws;
    }

    void Evict() {
        // What has not been drawn for a while (four seconds or so), but never the far squares.
        for (auto it = resident.begin(); it != resident.end();) {
            const Kind k = KeyKind(it->first);
            if (k != kTerrainChunk && k != kPlantChunk && frame - it->second.lastFrame > 240) {
                it = resident.erase(it);
                ++stats.evicted;
            } else {
                ++it;
            }
        }
    }
};

IslandsRender::IslandsRender() : impl_(std::make_unique<Impl>()) {}
IslandsRender::~IslandsRender() { Shutdown(); }

const IslandsRender::Stats& IslandsRender::GetStats() const { return impl_->stats; }
void IslandsRender::ResetWorst() { impl_->stats.worstUploadMs = impl_->stats.worstFrameMs = 0.0f; }

void IslandsRender::Init(std::shared_ptr<const IslandMap> map, const std::shared_ptr<se::Material>& modelMaterial, const glm::vec3& eye) {
    const auto t0 = Clock::now();
    Impl&      s  = *impl_;
    s.map         = std::move(map);
    // The scene's own shader for what is drawn with a finish (model.vert / model.frag, which shade
    // the ground, the sea and the plants by TextureMaterial::Shading). The material given is the
    // fallback if it cannot be had.
    {
        namespace fs = std::filesystem;
        const fs::path dir    = fs::current_path() / "assets" / "shaders" / "core";
        auto           shader = se::MaterialManager::GetShader("ModelShader", dir / "model.vert", dir / "model.frag");
        s.model               = shader ? se::MaterialManager::CreateMaterial(shader) : modelMaterial;
        if (!s.model) s.model = modelMaterial;
    }
    const IslandMap& m = *s.map;
    s.tileSamples = std::max(1, static_cast<int>(std::round(kTile / m.spacing)));
    s.chunks      = static_cast<int>(std::ceil(2.0f * m.half / kChunk));
    // ---- How high and low each tile and square goes ----
    const int tilesSide = static_cast<int>(std::ceil(2.0f * m.half / kTile));
    s.tileRange.assign(static_cast<size_t>(tilesSide * tilesSide), glm::vec2(1e9f, -1e9f));
    {
        std::vector<std::thread> pool;
        const int                threads = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
        for (int t = 0; t < threads; ++t) {
            pool.emplace_back([&, t] {
                for (int tz = t; tz < tilesSide; tz += threads) {
                    for (int tx = 0; tx < tilesSide; ++tx) {
                        glm::vec2& r = s.tileRange[static_cast<size_t>(tx + tilesSide * tz)];
                        for (int j = 0; j <= s.tileSamples; ++j)
                            for (int i = 0; i <= s.tileSamples; ++i) {
                                const float h = m.Sample(tx * s.tileSamples + i, tz * s.tileSamples + j);
                                r.x = std::min(r.x, h), r.y = std::max(r.y, h);
                            }
                    }
                }
            });
        }
        for (auto& th : pool) th.join();
    }
    s.chunkRange.assign(static_cast<size_t>(s.chunks * s.chunks), glm::vec2(1e9f, -1e9f));
    for (int tz = 0; tz < tilesSide; ++tz)
        for (int tx = 0; tx < tilesSide; ++tx) {
            glm::vec2&       c = s.chunkRange[static_cast<size_t>(tx / 4 + s.chunks * (tz / 4))];
            const glm::vec2& r = s.tileRange[static_cast<size_t>(tx + tilesSide * tz)];
            c.x = std::min(c.x, r.x), c.y = std::max(c.y, r.y);
        }
    // ---- How many plants each patch, cell and square holds ----
    s.cellPlants.assign(static_cast<size_t>(tilesSide * tilesSide), 0u);
    s.patchPlants.assign(static_cast<size_t>(tilesSide * 4 * tilesSide * 4), 0u);
    s.chunkPlants.assign(static_cast<size_t>(s.chunks * s.chunks), 0u);
    for (const PlantInstance& p : m.plants) {
        const int px = std::clamp(static_cast<int>((p.pos.x + m.half) / kPatch), 0, tilesSide * 4 - 1), pz = std::clamp(static_cast<int>((p.pos.z + m.half) / kPatch), 0, tilesSide * 4 - 1);
        ++s.patchPlants[static_cast<size_t>(px + tilesSide * 4 * pz)];
        ++s.cellPlants[static_cast<size_t>(px / 4 + tilesSide * (pz / 4))];
        ++s.chunkPlants[static_cast<size_t>(px / 16 + s.chunks * (pz / 16))];
    }
    s.stats.plants = m.plants.size();
    s.shapes       = MakeShapes();

    // ---- The looks ----
    s.terrainLook                  = std::make_shared<se::TextureMaterial>();
    s.terrainLook->Shading         = se::TextureMaterial::kShadingTerrain;
    s.terrainLook->RoughnessFactor = 0.9f;
    s.terrainLook->ShadingParams[0] = {0.66f, 0.60f, 0.47f, 1.0f};   // dry coral sand; noise scale
    s.terrainLook->ShadingParams[1] = {0.40f, 0.35f, 0.26f, 0.45f};  // wet sand; up to 0.45 m
    s.terrainLook->ShadingParams[2] = {0.21f, 0.23f, 0.095f, 1.5f};  // grass and scrub from 1.5 m (sun-dried, not lawn green)
    s.terrainLook->ShadingParams[3] = {0.30f, 0.26f, 0.20f, 0.80f};  // limestone and soil where steep
    s.terrainLook->ShadingParams[4] = {0.62f, 0.58f, 0.44f, 0.35f};  // the sea floor's sand; its share under sea grass
    s.terrainLook->ShadingParams[5] = {0.07f, 0.10f, 0.04f, 1.0f};   // sea grass; caustics
    // The textured ground, where its textures are there (else the ground above, made from noise).
    UseGroundLayers(*s.terrainLook, MakeIslandsGround());
    s.waterLook                    = std::make_shared<se::TextureMaterial>();
    s.waterLook->Shading           = se::TextureMaterial::kShadingWater;
    s.waterLook->RoughnessFactor   = 0.05f;
    s.waterLook->ShadingParams[0]  = {0.38f, 0.065f, 0.048f, 0.06f};   // absorption /m (red goes first); scattering /m (clear coastal water)
    s.waterLook->ShadingParams[1]  = {0.08f, 0.37f, 0.39f, 0.45f};     // what it scatters (teal, as the photos in _assets/reference/water); refraction
    s.waterLook->ShadingParams[2]  = {0.075f, 26.0f, 1.0f, 1.0f};      // wave slope, longest wave m, speed, foam
    s.waterLook->ShadingParams[3]  = {0.85f, 0.35f, 0.35f, 0.025f};    // wind's way, chop, roughness close by
    s.plantLook                    = std::make_shared<se::TextureMaterial>();
    s.plantLook->Shading           = se::TextureMaterial::kShadingFoliage;
    s.plantLook->RoughnessFactor   = 0.7f;
    s.plantLook->ShadingParams[kFrond]        = {0.12f, 0.20f, 0.045f, 0.62f};
    s.plantLook->ShadingParams[kPalmBark]     = {0.33f, 0.29f, 0.23f, 0.9f};
    s.plantLook->ShadingParams[kMangroveLeaf] = {0.050f, 0.10f, 0.030f, 0.5f};
    s.plantLook->ShadingParams[kBroadLeaf]    = {0.075f, 0.14f, 0.040f, 0.6f};
    s.plantLook->ShadingParams[kShrubLeaf]    = {0.11f, 0.15f, 0.050f, 0.75f};
    s.plantLook->ShadingParams[kWood]         = {0.16f, 0.13f, 0.10f, 0.9f};
    auto plain = [](const glm::vec3& c, float rough) {
        auto t             = std::make_shared<se::TextureMaterial>();
        t->BaseColor       = glm::vec4(c, 1.0f);
        t->RoughnessFactor = rough;
        return t;
    };
    s.hullLook   = plain({0.80f, 0.81f, 0.80f}, 0.22f);
    s.bottomLook = plain({0.05f, 0.08f, 0.20f}, 0.5f);
    s.deckLook   = plain({0.70f, 0.69f, 0.65f}, 0.75f);
    s.darkLook   = plain({0.035f, 0.04f, 0.045f}, 0.35f);

    // ---- The sea: one flat mesh to far beyond the map ----
    {
        CpuMesh     w;
        const float reach = m.half + 36000.0f;
        const int   n     = 12;
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i) w.Vert({-reach + 2.0f * reach * static_cast<float>(i) / n, 0.0f, -reach + 2.0f * reach * static_cast<float>(j) / n}, {0, 1, 0}, {0, 0});
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i) {
                const uint32_t a = static_cast<uint32_t>(j * (n + 1) + i), b = a + 1, c = a + static_cast<uint32_t>(n + 1), d = c + 1;
                w.Tri(a, c, b), w.Tri(b, c, d);
            }
        s.water = Upload(w);
    }
    // ---- The boats ----
    {
        BoatMeshes b;
        for (const IslandBoat& boat : m.boats) AddBoat(b, boat);
        if (!b.hull.Empty()) s.boats.push_back({Upload(b.hull), s.hullLook});
        if (!b.bottom.Empty()) s.boats.push_back({Upload(b.bottom), s.bottomLook});
        if (!b.deck.Empty()) s.boats.push_back({Upload(b.deck), s.deckLook});
        if (!b.dark.Empty()) s.boats.push_back({Upload(b.dark), s.darkLook});
    }
    // ---- The threads; the far squares, then what is near the eye, made before the first frame ----
    const int threads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()) - 2, 2, 6);
    for (int t = 0; t < threads; ++t) s.workers.emplace_back([&s] { s.Worker(); });
    for (int cz = 0; cz < s.chunks; ++cz)
        for (int cx = 0; cx < s.chunks; ++cx) {
            for (int l = 0; l < 2; ++l) s.Want(Key(kTerrainChunk, l, cx, cz), 0.0f);
            if (s.chunkPlants[static_cast<size_t>(cx + s.chunks * cz)]) {
                s.Want(Key(kPlantChunk, 2, cx, cz), 0.0f);
                s.Want(Key(kPlantChunk, 3, cx, cz), 0.0f);
            }
        }
    auto waitAll = [&] {
        for (int guard = 0; guard < 20000; ++guard) {
            s.Uploads(-1.0f);
            {
                std::lock_guard<std::mutex> lock(s.mu);
                if (s.pending.empty()) break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    };
    waitAll();
    // (Twice: the first asks for the tiles, the second, once they are there, for what they lead to.)
    for (int pass = 0; pass < 3; ++pass) {
        s.Select(nullptr, eye);
        waitAll();
    }
    s.stats.initSeconds = std::chrono::duration<double>(Clock::now() - t0).count();
    s.stats.worstUploadMs = 0.0f;
    size_t bytes = 0;
    for (const auto& [k, mesh] : s.resident) bytes += mesh.bytes;
    SE_LOG_INFO("[loco] islands: {} plants, {} meshes ({:.1f} MB) made in {:.2f} s by {} threads", m.plants.size(), s.resident.size(), static_cast<double>(bytes) / 1048576.0, s.stats.initSeconds,
                threads);
}

void IslandsRender::Shutdown() {
    Impl& s = *impl_;
    {
        std::lock_guard<std::mutex> lock(s.mu);
        s.stop = true;
    }
    s.cv.notify_all();
    for (auto& t : s.workers) t.join();
    s.workers.clear();
    s.resident.clear();
    s.queue.clear(), s.pending.clear(), s.done.clear();
    s.stop = false;
    s.water.reset();
    s.boats.clear();
}

void IslandsRender::SetWaterMap(uint32_t map, const glm::vec4& rect, uint32_t detail, float detailScale) {
    if (!impl_->waterLook) return;
    impl_->waterLook->ShadingMap = map, impl_->waterLook->ShadingMapRect = rect;
    impl_->waterLook->ShadingDetail = detail, impl_->waterLook->ShadingDetailScale = detailScale;
}

void IslandsRender::Frame(se::SceneRenderer& r) {
    Impl& s = *impl_;
    if (!s.map) return;
    const auto t0 = Clock::now();
    ++s.frame;
    s.Uploads(2.0f);
    const glm::vec3 eye = r.GetCameraPosition();
    s.Select(&r, eye);
    // The sea; the boats.
    r.Submit(s.water, s.model, glm::mat4(1.0f), false, true, 1.0f, s.waterLook);
    s.stats.waterDraws = 1;
    s.stats.boatDraws  = 0;
    for (const auto& [va, look] : s.boats) {
        r.Submit(va, s.model, glm::mat4(1.0f), true, true, 1.0f, look);
        ++s.stats.boatDraws;
    }
    if (s.frame % 30 == 0) s.Evict();
    s.stats.resident = static_cast<int>(s.resident.size());
    s.stats.gpuBytes = 0;
    for (const auto& [k, mesh] : s.resident) s.stats.gpuBytes += mesh.bytes;
    {
        std::lock_guard<std::mutex> lock(s.mu);
        s.stats.queued = static_cast<int>(s.pending.size());
    }
    s.stats.frameMs      = MsSince(t0);
    s.stats.worstFrameMs = std::max(s.stats.worstFrameMs, s.stats.frameMs);
}

}  // namespace loco
