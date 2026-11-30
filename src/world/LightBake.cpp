#include "world/LightBake.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

namespace loco {

namespace {

constexpr float kInvPi = 0.31830988618f;

// A box of the level as the rays meet it.
struct TraceBox {
    glm::vec3 center{0.0f}, half{0.5f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f}, inv{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 albedo{0.5f}, emissive{0.0f};
    glm::vec3 lo{0.0f}, hi{0.0f};  // its bounds in the world
    bool      solid = false;       // big enough for a probe to be inside it
    bool      lamp  = false;       // gives light: a lamp's own shade does not shadow the lamp
};

struct Hit {
    float     t = 0.0f;
    glm::vec3 n{0.0f, 1.0f, 0.0f};
    int       box = -1;
};

bool HitBox(const TraceBox& b, const glm::vec3& o, const glm::vec3& d, float tMax, float& t, glm::vec3& n) {
    const glm::vec3 lo = b.inv * (o - b.center), ld = b.inv * d;
    float           t0 = 1e-4f, t1 = tMax, sign = 0.0f;
    int             axis = -1;
    for (int a = 0; a < 3; ++a) {
        if (std::abs(ld[a]) < 1e-9f) {
            if (std::abs(lo[a]) > b.half[a]) return false;
            continue;
        }
        const float inv = 1.0f / ld[a];
        float       ta = (-b.half[a] - lo[a]) * inv, tb = (b.half[a] - lo[a]) * inv, s = -1.0f;
        if (ta > tb) {
            std::swap(ta, tb);
            s = 1.0f;
        }
        if (ta > t0) {
            t0   = ta;
            axis = a;
            sign = s;
        }
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    if (axis < 0) return false;  // the ray starts inside: it leaves without meeting the box
    glm::vec3 ln(0.0f);
    ln[axis] = sign;
    t        = t0;
    n        = b.rot * ln;
    return true;
}

class Tracer {
   public:
    explicit Tracer(const Level& level) {
        for (const LevelBox& lb : level.boxes) {
            if (!lb.visible || lb.walkway) continue;  // glass lets the light through; walkways are not there
            TraceBox b;
            b.center = lb.center;
            b.half   = glm::max(lb.half, glm::vec3(1e-4f));
            b.rot    = lb.rot;
            b.inv    = glm::conjugate(lb.rot);
            b.albedo = glm::min(lb.color, glm::vec3(0.92f)) * (lb.surface == Surface::Metal ? 0.6f : 1.0f);
            b.emissive = lb.glow;
            b.lamp     = glm::length(lb.glow) > 0.0f;
            const float thin = std::min(b.half.x, std::min(b.half.y, b.half.z));
            b.solid          = lb.shape == BoxShape::Box && thin >= 0.04f && (lb.collide || thin >= 0.1f);
            const glm::mat3 m = glm::mat3_cast(lb.rot);
            const glm::vec3 e = glm::abs(m[0]) * b.half.x + glm::abs(m[1]) * b.half.y + glm::abs(m[2]) * b.half.z;
            b.lo             = b.center - e;
            b.hi             = b.center + e;
            boxes_.push_back(b);
        }
        nodes_.reserve(boxes_.size() * 2 + 1);
        if (!boxes_.empty()) Build(0, static_cast<int>(boxes_.size()));
    }

    int             Boxes() const { return static_cast<int>(boxes_.size()); }
    const TraceBox& Box(int i) const { return boxes_[static_cast<size_t>(i)]; }

    bool Closest(const glm::vec3& o, const glm::vec3& d, float tMax, Hit& hit) const {
        if (nodes_.empty()) return false;
        const glm::vec3 invD(1.0f / (std::abs(d.x) > 1e-9f ? d.x : 1e-9f), 1.0f / (std::abs(d.y) > 1e-9f ? d.y : 1e-9f), 1.0f / (std::abs(d.z) > 1e-9f ? d.z : 1e-9f));
        int             stack[64], top = 0;
        stack[top++] = 0;
        bool found   = false;
        while (top > 0) {
            const Node& node = nodes_[static_cast<size_t>(stack[--top])];
            if (!Slab(node, o, invD, tMax)) continue;
            if (node.count > 0) {
                for (int i = node.first; i < node.first + node.count; ++i) {
                    float     t;
                    glm::vec3 n;
                    if (HitBox(boxes_[static_cast<size_t>(i)], o, d, tMax, t, n)) {
                        tMax    = t;
                        hit.t   = t;
                        hit.n   = n;
                        hit.box = i;
                        found   = true;
                    }
                }
            } else if (top < 62) {
                stack[top++] = node.left;
                stack[top++] = node.right;
            }
        }
        return found;
    }

    // Whether anything stands between o and o + d * tMax. `passLamps`: what gives light does not count.
    bool Blocked(const glm::vec3& o, const glm::vec3& d, float tMax, bool passLamps) const {
        if (nodes_.empty()) return false;
        const glm::vec3 invD(1.0f / (std::abs(d.x) > 1e-9f ? d.x : 1e-9f), 1.0f / (std::abs(d.y) > 1e-9f ? d.y : 1e-9f), 1.0f / (std::abs(d.z) > 1e-9f ? d.z : 1e-9f));
        int             stack[64], top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const Node& node = nodes_[static_cast<size_t>(stack[--top])];
            if (!Slab(node, o, invD, tMax)) continue;
            if (node.count > 0) {
                for (int i = node.first; i < node.first + node.count; ++i) {
                    const TraceBox& b = boxes_[static_cast<size_t>(i)];
                    if (passLamps && b.lamp) continue;
                    float     t;
                    glm::vec3 n;
                    if (HitBox(b, o, d, tMax, t, n)) return true;
                }
            } else if (top < 62) {
                stack[top++] = node.left;
                stack[top++] = node.right;
            }
        }
        return false;
    }

    // Whether p is inside something solid.
    bool Buried(const glm::vec3& p) const {
        if (nodes_.empty()) return false;
        int stack[64], top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const Node& node = nodes_[static_cast<size_t>(stack[--top])];
            if (p.x < node.lo.x || p.y < node.lo.y || p.z < node.lo.z || p.x > node.hi.x || p.y > node.hi.y || p.z > node.hi.z) continue;
            if (node.count > 0) {
                for (int i = node.first; i < node.first + node.count; ++i) {
                    const TraceBox& b = boxes_[static_cast<size_t>(i)];
                    if (!b.solid) continue;
                    const glm::vec3 l = b.inv * (p - b.center);
                    if (std::abs(l.x) <= b.half.x && std::abs(l.y) <= b.half.y && std::abs(l.z) <= b.half.z) return true;
                }
            } else if (top < 62) {
                stack[top++] = node.left;
                stack[top++] = node.right;
            }
        }
        return false;
    }

   private:
    struct Node {
        glm::vec3 lo{0.0f}, hi{0.0f};
        int       left = -1, right = -1, first = 0, count = 0;
    };
    static bool Slab(const Node& n, const glm::vec3& o, const glm::vec3& invD, float tMax) {
        float t0 = 0.0f, t1 = tMax;
        for (int a = 0; a < 3; ++a) {
            float ta = (n.lo[a] - o[a]) * invD[a], tb = (n.hi[a] - o[a]) * invD[a];
            if (ta > tb) std::swap(ta, tb);
            t0 = std::max(t0, ta);
            t1 = std::min(t1, tb);
            if (t0 > t1) return false;
        }
        return true;
    }
    int Build(int first, int count) {
        const int index = static_cast<int>(nodes_.size());
        nodes_.emplace_back();
        glm::vec3 lo(1e30f), hi(-1e30f), clo(1e30f), chi(-1e30f);
        for (int i = first; i < first + count; ++i) {
            const TraceBox& b = boxes_[static_cast<size_t>(i)];
            lo  = glm::min(lo, b.lo);
            hi  = glm::max(hi, b.hi);
            clo = glm::min(clo, b.center);
            chi = glm::max(chi, b.center);
        }
        nodes_[static_cast<size_t>(index)].lo = lo;
        nodes_[static_cast<size_t>(index)].hi = hi;
        const glm::vec3 ext  = chi - clo;
        const int       axis = ext.x > ext.y ? (ext.x > ext.z ? 0 : 2) : (ext.y > ext.z ? 1 : 2);
        if (count <= 4 || ext[axis] < 1e-4f) {
            nodes_[static_cast<size_t>(index)].first = first;
            nodes_[static_cast<size_t>(index)].count = count;
            return index;
        }
        const int mid = first + count / 2;
        std::nth_element(boxes_.begin() + first, boxes_.begin() + mid, boxes_.begin() + first + count,
                         [axis](const TraceBox& a, const TraceBox& b) { return a.center[axis] < b.center[axis]; });
        const int left  = Build(first, mid - first);
        const int right = Build(mid, first + count - mid);
        nodes_[static_cast<size_t>(index)].left  = left;
        nodes_[static_cast<size_t>(index)].right = right;
        return index;
    }
    std::vector<TraceBox> boxes_;
    std::vector<Node>     nodes_;
};

float Luma(const glm::vec3& c) { return glm::dot(c, glm::vec3(0.2126f, 0.7152f, 0.0722f)); }

uint32_t HashU32(uint32_t x) {
    x ^= x >> 16;
    x *= 0x7feb352dU;
    x ^= x >> 15;
    x *= 0x846ca68bU;
    x ^= x >> 16;
    return x;
}
float Hash01(uint32_t x) { return static_cast<float>(HashU32(x) & 0xffffff) / 16777216.0f; }

// n directions spread evenly over the sphere (a golden-angle spiral).
std::vector<glm::vec3> SphereDirections(int n) {
    std::vector<glm::vec3> out(static_cast<size_t>(n));
    const float            golden = 2.39996323f;
    for (int i = 0; i < n; ++i) {
        const float y = 1.0f - 2.0f * (static_cast<float>(i) + 0.5f) / static_cast<float>(n);
        const float r = std::sqrt(std::max(0.0f, 1.0f - y * y)), a = golden * static_cast<float>(i);
        out[static_cast<size_t>(i)] = {r * std::cos(a), y, r * std::sin(a)};
    }
    return out;
}

// One probe's four numbers for each colour, read between the probes round p.
void Sample(const ProbeVolume& v, const glm::vec3& p, glm::vec4& r, glm::vec4& g, glm::vec4& b) {
    const glm::vec3 span = glm::max(v.max - v.min, glm::vec3(1e-6f));
    glm::vec3       f    = glm::clamp((p - v.min) / span, glm::vec3(0.0f), glm::vec3(1.0f)) * glm::vec3(v.nx - 1, v.ny - 1, v.nz - 1);
    const int       x0 = std::min(static_cast<int>(f.x), std::max(v.nx - 2, 0)), y0 = std::min(static_cast<int>(f.y), std::max(v.ny - 2, 0)),
                    z0 = std::min(static_cast<int>(f.z), std::max(v.nz - 2, 0));
    const int       x1 = std::min(x0 + 1, v.nx - 1), y1 = std::min(y0 + 1, v.ny - 1), z1 = std::min(z0 + 1, v.nz - 1);
    const float     tx = f.x - static_cast<float>(x0), ty = f.y - static_cast<float>(y0), tz = f.z - static_cast<float>(z0);
    r = g = b = glm::vec4(0.0f);
    for (int k = 0; k < 8; ++k) {
        const int    x = k & 1 ? x1 : x0, y = k & 2 ? y1 : y0, z = k & 4 ? z1 : z0;
        const float  w = (k & 1 ? tx : 1.0f - tx) * (k & 2 ? ty : 1.0f - ty) * (k & 4 ? tz : 1.0f - tz);
        const size_t i = 4 * ((static_cast<size_t>(z) * static_cast<size_t>(v.ny) + static_cast<size_t>(y)) * static_cast<size_t>(v.nx) + static_cast<size_t>(x));
        r += w * glm::vec4(v.r[i], v.r[i + 1], v.r[i + 2], v.r[i + 3]);
        g += w * glm::vec4(v.g[i], v.g[i + 1], v.g[i + 2], v.g[i + 3]);
        b += w * glm::vec4(v.b[i], v.b[i + 1], v.b[i + 2], v.b[i + 3]);
    }
}

}  // namespace

glm::vec3 BakeSky::Radiance(const glm::vec3& dir) const {
    const glm::vec3 c = dir.y >= 0.0f ? glm::mix(horizon, zenith, std::pow(std::clamp(dir.y, 0.0f, 1.0f), 0.45f)) : glm::mix(horizon, below, std::clamp(-dir.y * 8.0f, 0.0f, 1.0f));
    return c * scale;
}

glm::vec3 ProbeVolume::Irradiance(const glm::vec3& p, const glm::vec3& n, float offset) const {
    if (Empty()) return glm::vec3(0.0f);
    glm::vec4 r, g, b;
    Sample(*this, p + n * offset, r, g, b);
    const glm::vec3 ambient(r.x, g.x, b.x);
    const glm::vec3 e = ambient + glm::vec3(glm::dot(glm::vec3(r.y, r.z, r.w), n), glm::dot(glm::vec3(g.y, g.z, g.w), n), glm::dot(glm::vec3(b.y, b.z, b.w), n));
    return glm::max(e, ambient * 0.1f);
}

glm::vec3 ProbeVolume::Ambient(const glm::vec3& p) const {
    if (Empty()) return glm::vec3(0.0f);
    glm::vec4 r, g, b;
    Sample(*this, p, r, g, b);
    return {r.x, g.x, b.x};
}

ProbeVolume BakeProbes(const Level& level, const glm::vec3& lo, const glm::vec3& hi, const BakeSun& sun, const BakeSky& sky, const BakeOptions& options) {
    const auto  started = std::chrono::steady_clock::now();
    ProbeVolume v;
    const glm::vec3 spacing = glm::max(options.spacing, glm::vec3(0.05f));
    v.nx  = std::max(1, static_cast<int>(std::floor((hi.x - lo.x) / spacing.x)));
    v.ny  = std::max(1, static_cast<int>(std::floor((hi.y - lo.y) / spacing.y)));
    v.nz  = std::max(1, static_cast<int>(std::floor((hi.z - lo.z) / spacing.z)));
    v.min = lo + 0.5f * spacing;
    v.max = lo + (glm::vec3(v.nx, v.ny, v.nz) - 0.5f) * spacing;
    const size_t probes = v.Count();
    v.r.assign(probes * 4, 0.0f);
    v.g.assign(probes * 4, 0.0f);
    v.b.assign(probes * 4, 0.0f);

    const Tracer                 tracer(level);
    const int                    rays = std::max(options.rays, 8);
    const std::vector<glm::vec3> dirs = SphereDirections(rays);
    const glm::vec3              toSun = glm::length(sun.toSun) > 1e-5f ? glm::normalize(sun.toSun) : glm::vec3(0.0f, 1.0f, 0.0f);
    // The lamps that can reach the volume.
    std::vector<const LevelLight*> lamps;
    for (const LevelLight& l : level.lights) {
        const glm::vec3 d = glm::max(glm::max(lo - l.pos, l.pos - hi), glm::vec3(0.0f));
        if (glm::length(d) < l.range + 12.0f) lamps.push_back(&l);
    }

    // What each ray of each probe met: enough to light it again when the light bounces.
    struct RaySample {
        glm::vec3 pos, n, albedo, direct;  // direct: the radiance it sends back before any bounce (the sky's, where it met nothing)
        glm::vec3 dir;
        bool      hit;
    };
    std::vector<RaySample> samples(probes * static_cast<size_t>(rays));
    std::vector<uint8_t>   buried(probes, 0);
    auto probePos = [&](size_t i) {
        const size_t x = i % static_cast<size_t>(v.nx), y = (i / static_cast<size_t>(v.nx)) % static_cast<size_t>(v.ny), z = i / (static_cast<size_t>(v.nx) * static_cast<size_t>(v.ny));
        return lo + (glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)) + 0.5f) * spacing;
    };
    // The light the sun and the lamps put on a surface at p facing n (irradiance), shadows and all.
    auto directOn = [&](const glm::vec3& p, const glm::vec3& n) {
        glm::vec3       e(0.0f);
        const glm::vec3 from = p + n * 0.02f;
        const float     nl   = glm::dot(n, toSun);
        if (sun.intensity > 0.0f && nl > 0.0f && !tracer.Blocked(from, toSun, 400.0f, false)) e += sun.color * (sun.intensity * nl);
        for (const LevelLight* l : lamps) {
            const glm::vec3 to = l->pos - p;
            const float     d2 = glm::dot(to, to);
            if (d2 >= l->range * l->range) continue;
            const float     d  = std::sqrt(std::max(d2, 1e-8f));
            const glm::vec3 w  = to / d;
            const float     c  = glm::dot(n, w);
            if (c <= 0.0f) continue;
            float cone = 1.0f;
            if (l->cone > 0.0f) {  // as point_lights.glsl
                const float cosOuter = std::cos(Radians(l->cone)), cosInner = cosOuter + (1.0f - cosOuter) * 0.45f;
                const float t        = std::clamp((glm::dot(SafeNormalize(l->dir, glm::vec3(0.0f, -1.0f, 0.0f)), -w) - cosOuter) / std::max(cosInner - cosOuter, 1e-4f), 0.0f, 1.0f);
                cone                 = t * t * (3.0f - 2.0f * t);
                if (cone <= 0.0f) continue;
            }
            const float f = d2 / (l->range * l->range), window = std::clamp(1.0f - f * f, 0.0f, 1.0f);
            if (tracer.Blocked(from, w, std::max(d - 0.06f, 0.0f), true)) continue;
            e += l->color * (l->intensity * c * cone * window * window / std::max(d2, 0.04f));
        }
        return e;
    };

    std::atomic<size_t> next{0};
    std::atomic<size_t> traced{0};
    auto gather = [&]() {
        size_t mine = 0;
        for (;;) {
            const size_t i = next.fetch_add(1);
            if (i >= probes) break;
            const glm::vec3 p = probePos(i);
            buried[i]         = tracer.Buried(p) ? 1 : 0;
            // Each probe's rays are the same set turned its own way, so that no pattern shows across probes.
            const float     a1 = Hash01(static_cast<uint32_t>(i) * 3U + 1U) * 6.2831853f, a2 = Hash01(static_cast<uint32_t>(i) * 3U + 2U) * 6.2831853f;
            const glm::quat turn = glm::angleAxis(a1, glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(a2, glm::vec3(1.0f, 0.0f, 0.0f));
            for (int k = 0; k < rays; ++k) {
                RaySample& s = samples[i * static_cast<size_t>(rays) + static_cast<size_t>(k)];
                s.dir        = turn * dirs[static_cast<size_t>(k)];
                s.hit        = false;
                s.direct     = sky.Radiance(s.dir);
                if (buried[i]) continue;
                Hit h;
                ++mine;
                if (!tracer.Closest(p, s.dir, 400.0f, h)) continue;
                const TraceBox& box = tracer.Box(h.box);
                s.hit               = true;
                s.pos               = p + s.dir * h.t;
                s.n                 = h.n;
                s.albedo            = box.albedo;
                s.direct            = box.emissive + box.albedo * kInvPi * directOn(s.pos, s.n);
                mine += 1 + lamps.size();
            }
        }
        traced += mine;
    };
    const int              threads = options.threads > 0 ? options.threads : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (int t = 1; t < threads; ++t) pool.emplace_back(gather);
    gather();
    for (std::thread& t : pool) t.join();
    v.rays = traced.load();

    // The probes from what their rays brought back; then, for each bounce, again with the light
    // the last round's probes put on the surfaces the rays met.
    const float wAll = 3.14159265f / static_cast<float>(rays), wLean = 2.0f * 3.14159265f / static_cast<float>(rays);
    auto fill = [&](ProbeVolume& pv) {
        // A probe inside something holds nothing true: it takes what its neighbours in the open
        // hold, so that reading between probes near a wall does not pull the dark of the wall in.
        std::vector<uint8_t> known(probes);
        for (size_t i = 0; i < probes; ++i) known[i] = buried[i] ? 0 : 1;
        for (int pass = 0; pass < 12; ++pass) {
            std::vector<uint8_t> now = known;
            bool                 any = false;
            for (int z = 0; z < pv.nz; ++z) {
                for (int y = 0; y < pv.ny; ++y) {
                    for (int x = 0; x < pv.nx; ++x) {
                        const size_t i = (static_cast<size_t>(z) * static_cast<size_t>(pv.ny) + static_cast<size_t>(y)) * static_cast<size_t>(pv.nx) + static_cast<size_t>(x);
                        if (known[i]) continue;
                        float sum[12] = {};
                        int   n       = 0;
                        const int nb[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
                        for (const auto& d : nb) {
                            const int xx = x + d[0], yy = y + d[1], zz = z + d[2];
                            if (xx < 0 || yy < 0 || zz < 0 || xx >= pv.nx || yy >= pv.ny || zz >= pv.nz) continue;
                            const size_t j = (static_cast<size_t>(zz) * static_cast<size_t>(pv.ny) + static_cast<size_t>(yy)) * static_cast<size_t>(pv.nx) + static_cast<size_t>(xx);
                            if (!known[j]) continue;
                            for (int c = 0; c < 4; ++c) {
                                sum[c]     += pv.r[j * 4 + static_cast<size_t>(c)];
                                sum[4 + c] += pv.g[j * 4 + static_cast<size_t>(c)];
                                sum[8 + c] += pv.b[j * 4 + static_cast<size_t>(c)];
                            }
                            ++n;
                        }
                        if (n == 0) continue;
                        for (int c = 0; c < 4; ++c) {
                            pv.r[i * 4 + static_cast<size_t>(c)] = sum[c] / static_cast<float>(n);
                            pv.g[i * 4 + static_cast<size_t>(c)] = sum[4 + c] / static_cast<float>(n);
                            pv.b[i * 4 + static_cast<size_t>(c)] = sum[8 + c] / static_cast<float>(n);
                        }
                        now[i] = 1;
                        any    = true;
                    }
                }
            }
            known = now;
            if (!any) break;
        }
    };
    ProbeVolume last;  // the round before: what the bounce reads
    for (int bounce = 0; bounce <= std::max(options.bounces, 0); ++bounce) {
        std::atomic<size_t> at{0};
        auto project = [&]() {
            for (;;) {
                const size_t i = at.fetch_add(1);
                if (i >= probes) break;
                if (buried[i]) continue;
                glm::vec3 all(0.0f), lean[3] = {glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f)};  // lean[axis] = rgb
                for (int k = 0; k < rays; ++k) {
                    const RaySample& s = samples[i * static_cast<size_t>(rays) + static_cast<size_t>(k)];
                    glm::vec3        radiance = s.direct;
                    if (s.hit && bounce > 0) radiance += s.albedo * kInvPi * last.Irradiance(s.pos, s.n, options.normalOffset);
                    all += radiance;
                    lean[0] += radiance * s.dir.x;
                    lean[1] += radiance * s.dir.y;
                    lean[2] += radiance * s.dir.z;
                }
                all *= wAll;
                v.r[i * 4] = all.r, v.g[i * 4] = all.g, v.b[i * 4] = all.b;
                for (int a = 0; a < 3; ++a) {
                    v.r[i * 4 + 1 + static_cast<size_t>(a)] = lean[a].r * wLean;
                    v.g[i * 4 + 1 + static_cast<size_t>(a)] = lean[a].g * wLean;
                    v.b[i * 4 + 1 + static_cast<size_t>(a)] = lean[a].b * wLean;
                }
            }
        };
        std::vector<std::thread> workers;
        for (int t = 1; t < threads; ++t) workers.emplace_back(project);
        project();
        for (std::thread& t : workers) t.join();
        fill(v);
        last = v;
    }

    for (size_t i = 0; i < probes; ++i) (buried[i] ? v.buried : v.open) += 1;
    // What a probe with nothing round it holds: the sky above and what lies below the horizon.
    glm::vec3 open(0.0f);
    for (const glm::vec3& d : dirs) open += sky.Radiance(d);
    v.skyRef  = Luma(open * wAll);
    v.seconds = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
    return v;
}

}  // namespace loco
