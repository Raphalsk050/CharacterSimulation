#include "world/LightBake.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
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
    bool      ball  = false;       // a ball filling the box, not the box
    bool      plain = false;       // a box drawn as a box: its faces are flat (LitPatches cuts them up)
    bool      mirror = false;      // smooth metal: what it shows is what it mirrors (BakePanorama), tinted by its colour
    float     porosity = 0.0f;     // a tree's crown: the share of rays that cross it unstopped
};

// Whether a ray crossing a see-through mass (box `box`, porosity `share`) goes through it: by a
// hash of the ray, so that the same ray always fares the same and rays from one point, each
// another way, go through about `share` of the time.
bool PassesThrough(const glm::vec3& o, const glm::vec3& d, int box, float share) {
    uint32_t bits[6];
    std::memcpy(bits, &o[0], 12), std::memcpy(bits + 3, &d[0], 12);
    uint32_t h = 2166136261u ^ static_cast<uint32_t>(box) * 0x9E3779B9u;
    for (uint32_t b : bits) h = (h ^ b) * 16777619u, h ^= h >> 15;
    h *= 0x2C1B3C6Du, h ^= h >> 12;
    return static_cast<float>(h & 0xffffffu) / 16777216.0f < share;
}

// A height map's ground as the rays meet it: marched in steps of half its spacing, a block of 8 x 8
// of its squares at a time passed over whole where the ray runs above the block's highest point.
struct TraceField {
    LevelHeightfield f;
    int              box = -1;  // the stand-in box it answers as (its colour)
    float            lowest = 0.0f, highest = 0.0f;
    int              bx = 0, bz = 0;  // blocks across, along
    std::vector<float> blockTop;
    static constexpr int kBlock = 8;

    explicit TraceField(const LevelHeightfield& field) : f(field) {
        lowest = 1e30f, highest = -1e30f;
        for (float h : *f.heights) lowest = std::min(lowest, h), highest = std::max(highest, h);
        bx = (f.columns - 2) / kBlock + 1, bz = (f.rows - 2) / kBlock + 1;
        blockTop.assign(static_cast<size_t>(bx * bz), -1e30f);
        for (int j = 0; j < f.rows; ++j)
            for (int i = 0; i < f.columns; ++i) {
                // (A sample on a block's edge belongs to the blocks either side.)
                for (int dj = -1; dj <= 0; ++dj)
                    for (int di = -1; di <= 0; ++di) {
                        const int b = std::min((i + di) / kBlock, bx - 1), c = std::min((j + dj) / kBlock, bz - 1);
                        if (i + di < 0 || j + dj < 0) continue;
                        float& top = blockTop[static_cast<size_t>(c * bx + b)];
                        top        = std::max(top, f.At(i, j));
                    }
            }
    }
    glm::vec3 Lo() const { return {f.corner.x, lowest, f.corner.y}; }
    glm::vec3 Hi() const { return {f.corner.x + static_cast<float>(f.columns - 1) * f.spacing, highest, f.corner.y + static_cast<float>(f.rows - 1) * f.spacing}; }
    bool      Under(const glm::vec3& p, float grow) const { return f.Covers(p.x, p.z) && p.y < f.Height(p.x, p.z) + grow; }
    glm::vec3 Normal(float x, float z) const {
        const float e = 0.5f * f.spacing;
        return glm::normalize(glm::vec3(f.Height(x - e, z) - f.Height(x + e, z), 2.0f * e, f.Height(x, z - e) - f.Height(x, z + e)));
    }
    bool Hit(const glm::vec3& o, const glm::vec3& d, float tMax, float& t, glm::vec3& n) const {
        // Where the ray is over the map, between its lowest and highest ground.
        const glm::vec3 lo = Lo(), hi = Hi();
        float           t0 = 1e-4f, t1 = tMax;
        for (int a = 0; a < 3; ++a) {
            if (std::abs(d[a]) < 1e-9f) {
                if (o[a] < lo[a] || o[a] > hi[a]) return false;
                continue;
            }
            float ta = (lo[a] - o[a]) / d[a], tb = (hi[a] - o[a]) / d[a];
            if (ta > tb) std::swap(ta, tb);
            t0 = std::max(t0, ta), t1 = std::min(t1, tb);
            if (t0 > t1) return false;
        }
        {
            const glm::vec3 p = o + d * t0;
            if (p.y < f.Height(p.x, p.z) - 1e-3f) return false;  // it starts under the ground: it leaves without meeting it
        }
        const float block = static_cast<float>(kBlock) * f.spacing, step = 0.5f * f.spacing;
        float       tt    = t0;
        while (tt < t1) {
            const glm::vec3 p  = o + d * tt;
            const int       b  = std::clamp(static_cast<int>((p.x - f.corner.x) / block), 0, bx - 1);
            const int       c  = std::clamp(static_cast<int>((p.z - f.corner.y) / block), 0, bz - 1);
            // Where the ray leaves this block (across x or z).
            float out = t1;
            for (int a : {0, 2}) {
                if (std::abs(d[a]) < 1e-9f) continue;
                const float edge = (a == 0 ? f.corner.x + static_cast<float>(b + (d.x > 0.0f ? 1 : 0)) * block : f.corner.y + static_cast<float>(c + (d.z > 0.0f ? 1 : 0)) * block);
                out              = std::min(out, (edge - o[a]) / d[a]);
            }
            out = std::max(out, tt + 1e-4f);
            const float top = blockTop[static_cast<size_t>(c * bx + b)];
            if (std::min(p.y, o.y + d.y * out) > top) {  // over the whole block
                tt = out + 1e-4f;
                continue;
            }
            // Stepped through it; the crossing found between two steps, then halved down.
            float prev = tt;
            for (float s = tt; s <= out + 1e-5f; s += step) {
                const float     ss = std::min(s, out);
                const glm::vec3 q  = o + d * ss;
                if (q.y <= f.Height(q.x, q.z)) {
                    float a = prev, z = ss;
                    for (int k = 0; k < 10; ++k) {
                        const float     m = 0.5f * (a + z);
                        const glm::vec3 r = o + d * m;
                        (r.y <= f.Height(r.x, r.z) ? z : a) = m;
                    }
                    if (z < 1e-4f || z > tMax) return false;
                    t = z;
                    const glm::vec3 at = o + d * z;
                    n                  = Normal(at.x, at.z);
                    return true;
                }
                prev = ss;
            }
            tt = out + 1e-4f;
        }
        return false;
    }
};

struct Hit {
    float     t = 0.0f;
    glm::vec3 n{0.0f, 1.0f, 0.0f};
    int       box = -1;
    int       face = 0;  // of a plain box: 0..5 for -x, +x, -y, +y, -z, +z in its own frame
};

bool HitBox(const TraceBox& b, const glm::vec3& o, const glm::vec3& d, float tMax, float& t, glm::vec3& n, int* face = nullptr) {
    const glm::vec3 lo = b.inv * (o - b.center), ld = b.inv * d;
    if (b.ball) {  // in the box's frame, squeezed so that the ball is of radius 1
        const glm::vec3 so = lo / b.half, sd = ld / b.half;
        const float     a = glm::dot(sd, sd), hb = glm::dot(so, sd), c = glm::dot(so, so) - 1.0f;
        if (c <= 0.0f || a < 1e-12f) return false;  // the ray starts inside: it leaves without meeting it
        const float disc = hb * hb - a * c;
        if (disc < 0.0f) return false;
        const float tt = (-hb - std::sqrt(disc)) / a;
        if (tt < 1e-4f || tt > tMax) return false;
        t = tt;
        n = b.rot * glm::normalize((so + sd * tt) / b.half);
        return true;
    }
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
    if (face) *face = axis * 2 + (sign > 0.0f ? 1 : 0);
    return true;
}

class Tracer {
   public:
    explicit Tracer(const Level& level) {
        for (const LevelBox& lb : level.boxes) {
            // Glass lets the light through; walkways are not there; crowns are seen though not drawn.
            if ((!lb.visible && lb.porosity <= 0.0f) || lb.walkway) continue;
            TraceBox b;
            b.center = lb.center;
            // Half a millimetre over: two boxes that meet face to face then overlap by a hair, and
            // no ray finds, between them, the gap that rounding leaves (a wall's end against the
            // next wall: a speck of sky in a closed room).
            b.half   = glm::max(lb.half, glm::vec3(1e-4f)) + glm::vec3(lb.shape == BoxShape::Box ? 5e-4f : 0.0f);
            b.rot    = lb.rot;
            b.inv    = glm::conjugate(lb.rot);
            b.albedo = glm::min(lb.color, glm::vec3(0.92f)) * (lb.surface == Surface::Metal ? 0.6f : 1.0f);
            b.emissive = lb.glow;
            b.lamp     = glm::length(lb.glow) > 0.0f;
            b.ball     = lb.shape == BoxShape::Sphere;
            b.plain    = lb.shape == BoxShape::Box && !b.lamp;
            b.mirror   = lb.metallic >= 0.5f && lb.roughness >= 0.0f && lb.roughness < 0.25f;
            const float thin = std::min(b.half.x, std::min(b.half.y, b.half.z));
            b.solid          = lb.shape == BoxShape::Box && thin >= 0.04f && (lb.collide || thin >= 0.1f);
            b.porosity       = std::clamp(lb.porosity, 0.0f, 1.0f);
            if (b.porosity > 0.0f) b.solid = false, b.plain = false, b.lamp = false, b.mirror = false;
            const glm::mat3 m = glm::mat3_cast(lb.rot);
            const glm::vec3 e = glm::abs(m[0]) * b.half.x + glm::abs(m[1]) * b.half.y + glm::abs(m[2]) * b.half.z;
            b.lo             = b.center - e;
            b.hi             = b.center + e;
            boxes_.push_back(b);
        }
        nodes_.reserve(boxes_.size() * 2 + 1);
        if (!boxes_.empty()) Build(0, static_cast<int>(boxes_.size()));
        for (int i = 0; i < static_cast<int>(boxes_.size()); ++i) {  // (after the build: it puts the boxes in its own order)
            if (boxes_[static_cast<size_t>(i)].lamp) emitters_.push_back(i);
        }
        // The ground from height maps: each answers as a box of its own (out of the tree, after
        // the rest), with the ground's colour.
        for (const LevelHeightfield& lf : level.fields) {
            if (!lf.heights || lf.columns < 2 || lf.rows < 2) continue;
            fields_.emplace_back(lf);
            TraceField& tf = fields_.back();
            TraceBox    b;
            b.lo = tf.Lo(), b.hi = tf.Hi();
            b.center = 0.5f * (b.lo + b.hi), b.half = 0.5f * (b.hi - b.lo);
            b.albedo = lf.look == "forest" ? glm::vec3(0.15f, 0.12f, 0.085f) : glm::vec3(0.50f, 0.46f, 0.36f);
            tf.box   = static_cast<int>(boxes_.size());
            boxes_.push_back(b);
        }
    }
    const std::vector<int>& Emitters() const { return emitters_; }  // the boxes that give light

    int             Boxes() const { return static_cast<int>(boxes_.size()); }
    const TraceBox& Box(int i) const { return boxes_[static_cast<size_t>(i)]; }

    bool Closest(const glm::vec3& o, const glm::vec3& d, float tMax, Hit& hit) const {
        bool found = false;
        for (const TraceField& f : fields_) {
            float     t;
            glm::vec3 n;
            if (f.Hit(o, d, tMax, t, n)) tMax = t, hit.t = t, hit.n = n, hit.box = f.box, hit.face = 0, found = true;
        }
        if (nodes_.empty()) return found;
        const glm::vec3 invD(1.0f / (std::abs(d.x) > 1e-9f ? d.x : 1e-9f), 1.0f / (std::abs(d.y) > 1e-9f ? d.y : 1e-9f), 1.0f / (std::abs(d.z) > 1e-9f ? d.z : 1e-9f));
        int             stack[64], top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const Node& node = nodes_[static_cast<size_t>(stack[--top])];
            if (!Slab(node, o, invD, tMax)) continue;
            if (node.count > 0) {
                for (int i = node.first; i < node.first + node.count; ++i) {
                    float     t;
                    glm::vec3 n;
                    int       face = 0;
                    if (HitBox(boxes_[static_cast<size_t>(i)], o, d, tMax, t, n, &face)) {
                        if (boxes_[static_cast<size_t>(i)].porosity > 0.0f && PassesThrough(o, d, i, boxes_[static_cast<size_t>(i)].porosity)) continue;
                        tMax     = t;
                        hit.t    = t;
                        hit.n    = n;
                        hit.box  = i;
                        hit.face = face;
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
        for (const TraceField& f : fields_) {
            float     t;
            glm::vec3 n;
            if (f.Hit(o, d, tMax, t, n)) return true;
        }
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
                    if (HitBox(b, o, d, tMax, t, n) && !(b.porosity > 0.0f && PassesThrough(o, d, i, b.porosity))) return true;
                }
            } else if (top < 62) {
                stack[top++] = node.left;
                stack[top++] = node.right;
            }
        }
        return false;
    }

    // Whether p is inside anything that stops light, however thin (not what glows), or within
    // `grow` of it.
    bool Inside(const glm::vec3& p, float grow = 0.0f) const {
        for (const TraceField& f : fields_)
            if (f.Under(p, grow)) return true;
        if (nodes_.empty()) return false;
        int stack[64], top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const Node& node = nodes_[static_cast<size_t>(stack[--top])];
            if (p.x < node.lo.x - grow || p.y < node.lo.y - grow || p.z < node.lo.z - grow || p.x > node.hi.x + grow || p.y > node.hi.y + grow || p.z > node.hi.z + grow) continue;
            if (node.count > 0) {
                for (int i = node.first; i < node.first + node.count; ++i) {
                    const TraceBox& b = boxes_[static_cast<size_t>(i)];
                    if (b.lamp || b.porosity > 0.0f) continue;  // (in a crown: in the open)
                    const glm::vec3 l = b.inv * (p - b.center);
                    if (b.ball) {
                        const glm::vec3 s = l / b.half;
                        if (glm::dot(s, s) < 1.0f) return true;
                    } else if (std::abs(l.x) < b.half.x + grow && std::abs(l.y) < b.half.y + grow && std::abs(l.z) < b.half.z + grow) {
                        return true;
                    }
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
        for (const TraceField& f : fields_)
            if (f.Under(p, 0.0f)) return true;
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
    std::vector<TraceBox>   boxes_;
    std::vector<Node>       nodes_;
    std::vector<int>        emitters_;
    std::vector<TraceField> fields_;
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

// A direction folded onto a square (an octahedral map), and back.
glm::vec2 OctEncode(const glm::vec3& d) {
    const float     sum = std::abs(d.x) + std::abs(d.y) + std::abs(d.z);
    const glm::vec3 n   = d / std::max(sum, 1e-9f);
    glm::vec2       e(n.x, n.y);
    if (n.z < 0.0f) e = {(1.0f - std::abs(n.y)) * (n.x >= 0.0f ? 1.0f : -1.0f), (1.0f - std::abs(n.x)) * (n.y >= 0.0f ? 1.0f : -1.0f)};
    return e * 0.5f + 0.5f;
}
glm::vec3 OctDecode(const glm::vec2& uv) {
    const glm::vec2 f = uv * 2.0f - 1.0f;
    glm::vec3       n(f.x, f.y, 1.0f - std::abs(f.x) - std::abs(f.y));
    const float     t = std::max(-n.z, 0.0f);
    n.x += n.x >= 0.0f ? -t : t;
    n.y += n.y >= 0.0f ? -t : t;
    return glm::normalize(n);
}

// What probe `probe` holds of how far it sees along dir: the mean distance and the mean of its
// square, read between the texels of its tile (x < 0: the probe is inside something).
glm::vec2 ReachAt(const ProbeVolume& v, size_t probe, const glm::vec3& dir) {
    const int       T    = v.reachTile;
    const float*    tile = &v.reach[probe * static_cast<size_t>(T * T) * 2];
    if (tile[0] < 0.0f) return {-1.0f, 0.0f};
    const glm::vec2 at = glm::clamp(OctEncode(dir) * static_cast<float>(T), glm::vec2(0.5f), glm::vec2(static_cast<float>(T) - 0.5f)) - 0.5f;
    const int       x0 = std::min(static_cast<int>(at.x), T - 2), y0 = std::min(static_cast<int>(at.y), T - 2);
    const float     fx = at.x - static_cast<float>(x0), fy = at.y - static_cast<float>(y0);
    glm::vec2       out(0.0f);
    for (int k = 0; k < 4; ++k) {
        const int   x = x0 + (k & 1), y = y0 + (k >> 1);
        const float w = (k & 1 ? fx : 1.0f - fx) * (k >> 1 ? fy : 1.0f - fy);
        out += w * glm::vec2(tile[(y * T + x) * 2], tile[(y * T + x) * 2 + 1]);
    }
    return out;
}

// One probe's four numbers for each colour, read between the eight probes round p for a surface
// facing n (n of no length: for a point in the air). Each probe counts by how near it is, and
// only as far as it sees the point: one inside something not at all, one with a wall between it
// and the point next to nothing (by how far past what it sees the point lies, as scene_light.glsl
// does it), one behind the surface less than one in front. Where none of the eight sees the
// point, they count by nearness alone.
// Whether nothing stands between a point and a probe `dist` away along dir.
// (A point in something, or in its skin, is seen by none: a ray that starts inside a box leaves
// it without meeting it, and would find the probe on the far side of that very wall. A ray that
// met a wall half a millimetre from a corner reads the light 30 cm off the wall, which is as
// near the next wall as the ray was.)
bool ProbeSees(const Tracer& tracer, const glm::vec3& from, const glm::vec3& dir, float dist) {
    return !tracer.Inside(from, 0.001f) && !tracer.Blocked(from, dir, std::max(dist - 2e-3f, 0.0f), true);
}

void Sample(const ProbeVolume& v, const glm::vec3& p, const glm::vec3& n, glm::vec4& r, glm::vec4& g, glm::vec4& b, const Tracer* exact = nullptr) {
    const glm::vec3 span = glm::max(v.max - v.min, glm::vec3(1e-6f));
    const glm::vec3 last(static_cast<float>(std::max(v.nx - 1, 1)), static_cast<float>(std::max(v.ny - 1, 1)), static_cast<float>(std::max(v.nz - 1, 1)));
    glm::vec3       f    = glm::clamp((p - v.min) / span, glm::vec3(0.0f), glm::vec3(1.0f)) * glm::vec3(v.nx - 1, v.ny - 1, v.nz - 1);
    const int       x0 = std::min(static_cast<int>(f.x), std::max(v.nx - 2, 0)), y0 = std::min(static_cast<int>(f.y), std::max(v.ny - 2, 0)),
                    z0 = std::min(static_cast<int>(f.z), std::max(v.nz - 2, 0));
    const int       x1 = std::min(x0 + 1, v.nx - 1), y1 = std::min(y0 + 1, v.ny - 1), z1 = std::min(z0 + 1, v.nz - 1);
    const float     tx = f.x - static_cast<float>(x0), ty = f.y - static_cast<float>(y0), tz = f.z - static_cast<float>(z0);
    const bool      facing = glm::dot(n, n) > 0.25f;
    glm::vec4       sr(0.0f), sg(0.0f), sb(0.0f), pr(0.0f), pg(0.0f), pb(0.0f);
    float           total = 0.0f, all = 0.0f;  // what the probes that see the point weigh; what they would if all saw it
    for (int k = 0; k < 8; ++k) {
        const int    x = k & 1 ? x1 : x0, y = k & 2 ? y1 : y0, z = k & 4 ? z1 : z0;
        const float  w = (k & 1 ? tx : 1.0f - tx) * (k & 2 ? ty : 1.0f - ty) * (k & 4 ? tz : 1.0f - tz);
        const size_t probe = (static_cast<size_t>(z) * static_cast<size_t>(v.ny) + static_cast<size_t>(y)) * static_cast<size_t>(v.nx) + static_cast<size_t>(x);
        const size_t i = 4 * probe;
        const glm::vec4 cr(v.r[i], v.r[i + 1], v.r[i + 2], v.r[i + 3]), cg(v.g[i], v.g[i + 1], v.g[i + 2], v.g[i + 3]), cb(v.b[i], v.b[i + 1], v.b[i + 2], v.b[i + 3]);
        pr += w * cr, pg += w * cg, pb += w * cb;
        if (v.reach.empty() || w <= 0.0f) continue;
        const glm::vec3 at   = v.min + glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)) * (span / last);
        const glm::vec3 to   = p - at;
        const float     dist = glm::length(to);
        float           ww   = w, sees = 1.0f;
        if (dist > 1e-3f) {
            const glm::vec2 m = ReachAt(v, probe, to / dist);
            if (m.x < 0.0f) continue;
            if (exact) {
                // The bake: where the probe met nothing that way as far as it looks, the point is
                // seen; else a ray from the point to the probe says. (The nearest thing its few
                // rays met is no proof: a wall can stand nearer along a way none of them took.)
                const int    T    = v.reachTile;
                const glm::vec2 at = glm::clamp(OctEncode(to / dist) * static_cast<float>(T), glm::vec2(0.5f), glm::vec2(static_cast<float>(T) - 0.5f)) - 0.5f;
                const int    tx0 = std::min(static_cast<int>(at.x), T - 2), ty0 = std::min(static_cast<int>(at.y), T - 2);
                const float* nearest = &v.reachNear[probe * static_cast<size_t>(T * T)];
                const float  sure = std::min(std::min(nearest[ty0 * T + tx0], nearest[ty0 * T + tx0 + 1]), std::min(nearest[(ty0 + 1) * T + tx0], nearest[(ty0 + 1) * T + tx0 + 1]));
                if (sure < 0.98f * v.reachMax) sees = ProbeSees(*exact, p, -to / dist, dist) ? 1.0f : 0.0f;
            } else if (dist > m.x && m.x < 0.98f * v.reachMax) {
                const float var = std::abs(m.y - m.x * m.x), d = dist - m.x, c = var / (var + d * d);
                sees = c * c * c;
                if (sees < 0.2f) sees *= sees * sees / 0.04f;  // a probe that barely sees the point counts for next to nothing
                // ... and the further past what the probe sees the point lies, the less: half as
                // far again as the wall, and it is behind the wall.
                sees *= std::clamp(1.0f - d / (0.5f * m.x + 0.05f), 0.0f, 1.0f);
            }
            if (facing) {
                const float wrap = (glm::dot(-to / dist, n) + 1.0f) * 0.5f;
                ww *= wrap * wrap + 0.2f;
            }
        } else if (!v.Open(probe)) {
            continue;
        }
        sr += ww * sees * cr, sg += ww * sees * cg, sb += ww * sees * cb;
        total += ww * sees;
        all += ww;
    }
    if (all > 1e-6f) {
        // Where few of the probes see the point, their light is not made up to a whole: a place
        // no probe sees comes out dark, not lit by the far side of its wall.
        const float k = 1.0f / std::max(total, 0.25f * all);
        r = sr * k, g = sg * k, b = sb * k;
    } else {
        r = pr, g = pg, b = pb;
    }
}

// What gives light (a glowing panel, a tube, a screen) is a lamp with a size: the faces of every
// glowing box near lo..hi cut into patches no bigger than `size` (`cap` a side at most).
struct Patch {
    glm::vec3 pos, n, radiance;
    float     area;
    int       owner = -1;  // a lit patch: the face it is cut from (tracer box * 6 + face); what glows: -1
    glm::vec3 eu{0.0f}, ew{0.0f};  // what glows: half its two sides (RectIrradiance reads its corners)
};

// What a glowing rectangle (middle c, half sides a and b) gives a point x of a surface facing n,
// per unit of its radiance: the solid angle it fills, each part times its cosine at x (Lambert's
// formula), the rectangle cut to what stands above x's horizon. Exact however near: the area over
// the distance squared, which it stands for, runs to infinity there (and was cut at 1.5, half of
// what a tube 2 cm from a wall gives the wall behind it).
float RectIrradiance(const glm::vec3& x, const glm::vec3& n, const glm::vec3& c, const glm::vec3& a, const glm::vec3& b) {
    const glm::vec3 corner[4] = {c - a - b - x, c + a - b - x, c + a + b - x, c - a + b - x};
    glm::vec3       poly[8];
    int             count = 0;
    for (int k = 0; k < 4; ++k) {
        const glm::vec3 &p = corner[k], &q = corner[(k + 1) % 4];
        const float      dp = glm::dot(n, p), dq = glm::dot(n, q);
        if (dp >= 0.0f) poly[count++] = p;
        if ((dp >= 0.0f) != (dq >= 0.0f)) poly[count++] = p + (q - p) * (dp / (dp - dq));
    }
    if (count < 3) return 0.0f;
    float sum = 0.0f;
    for (int k = 0; k < count; ++k) {
        const glm::vec3 &p = poly[k], &q = poly[(k + 1) % count];
        const float      lp = glm::length(p), lq = glm::length(q);
        if (lp < 1e-7f || lq < 1e-7f) continue;
        const glm::vec3 g = glm::cross(p / lp, q / lq);
        const float     s = glm::length(g);
        if (s < 1e-9f) continue;
        sum += std::atan2(s, glm::dot(p / lp, q / lq)) * glm::dot(n, g) / s;
    }
    return 0.5f * std::abs(sum);
}
// The light the sun and the lamps put on a surface (irradiance), shadows and all.
struct Direct {
    const Tracer&                  tracer;
    BakeSun                        sun;
    glm::vec3                      toSun{0.0f, 1.0f, 0.0f};
    std::vector<const LevelLight*> lamps;  // those that can reach the box lo..hi

    Direct(const Tracer& t, const Level& level, const BakeSun& s, const glm::vec3& lo, const glm::vec3& hi) : tracer(t), sun(s) {
        toSun = glm::length(s.toSun) > 1e-5f ? glm::normalize(s.toSun) : glm::vec3(0.0f, 1.0f, 0.0f);
        for (const LevelLight& l : level.lights) {
            const glm::vec3 d = glm::max(glm::max(lo - l.pos, l.pos - hi), glm::vec3(0.0f));
            if (glm::length(d) < l.range + 12.0f) lamps.push_back(&l);
        }
    }
    glm::vec3 On(const glm::vec3& p, const glm::vec3& n) const {
        glm::vec3       e(0.0f);
        const glm::vec3 from = p + n * 0.02f;
        if (tracer.Inside(from, 0.001f)) return e;  // in the next wall's skin (a point at a corner): its rays would start past that wall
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
    }
};

// The sky's ways into the place lo..hi (LevelOpening): both big faces of each hole, each with the
// way out of the hole (its outward normal: a point on that side sees the sky through it), and the
// same faces cut into patches of `size` at most (`cap` a side), each with its face's index. The sky
// seen through them is added patch by patch, as what glows is; the texel's rays that leave by one
// of those faces are not counted again.
struct SkyFace {
    glm::vec3 c, eu, ew, n;
    int       face = 0;
};
struct SkyWays {
    std::vector<SkyFace> faces, patches;
};
SkyWays SkyWaysIn(const Level& level, const glm::vec3& lo, const glm::vec3& hi, float size, int cap) {
    SkyWays s;
    for (const LevelZone& z : level.zones) {
        for (const LevelOpening& o : z.openings) {
            if (glm::any(glm::lessThan(o.max, lo - 1.0f)) || glm::any(glm::greaterThan(o.min, hi + 1.0f))) continue;
            const glm::vec3 ext = o.max - o.min, mid = 0.5f * (o.min + o.max);
            const int       a = ext.x <= ext.y && ext.x <= ext.z ? 0 : ext.y <= ext.z ? 1 : 2, u = (a + 1) % 3, w = (a + 2) % 3;
            const int       nu = std::clamp(static_cast<int>(std::ceil(ext[u] / size)), 1, cap), nw = std::clamp(static_cast<int>(std::ceil(ext[w] / size)), 1, cap);
            for (float side : {-1.0f, 1.0f}) {
                SkyFace f{mid, glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f), static_cast<int>(s.faces.size())};
                f.n[a]  = side;
                f.c[a]  = side > 0.0f ? o.max[a] : o.min[a];
                f.eu[u] = 0.5f * ext[u];
                f.ew[w] = 0.5f * ext[w];
                s.faces.push_back(f);
                for (int iu = 0; iu < nu; ++iu) {
                    for (int iw = 0; iw < nw; ++iw) {
                        SkyFace p = f;
                        p.c[u]    = o.min[u] + ext[u] * (static_cast<float>(iu) + 0.5f) / static_cast<float>(nu);
                        p.c[w]    = o.min[w] + ext[w] * (static_cast<float>(iw) + 0.5f) / static_cast<float>(nw);
                        p.eu[u]   = 0.5f * ext[u] / static_cast<float>(nu);
                        p.ew[w]   = 0.5f * ext[w] / static_cast<float>(nw);
                        s.patches.push_back(p);
                    }
                }
            }
        }
    }
    return s;
}

// Whether a ray from p along d leaves by one of these faces, p on its outer side.
bool LeavesBy(const std::vector<SkyFace>& faces, const glm::vec3& p, const glm::vec3& d) {
    for (const SkyFace& f : faces) {
        const float side = glm::dot(f.n, p - f.c), dn = glm::dot(d, f.n);
        if (side <= 0.0f || dn >= -1e-6f) continue;
        const glm::vec3 q = p + d * (-side / dn) - f.c;
        if (std::abs(glm::dot(q, f.eu)) <= glm::dot(f.eu, f.eu) && std::abs(glm::dot(q, f.ew)) <= glm::dot(f.ew, f.ew)) return true;
    }
    return false;
}

std::vector<Patch> EmitterPatches(const Tracer& tracer, const glm::vec3& lo, const glm::vec3& hi, float size, int cap) {
    std::vector<Patch> patches;
    for (int e : tracer.Emitters()) {
        const TraceBox& box   = tracer.Box(e);
        const glm::vec3 reach = glm::max(glm::max(lo - box.hi, box.lo - hi), glm::vec3(0.0f));
        if (glm::length(reach) > 25.0f) continue;  // too far from the place to light it
        for (int axis = 0; axis < 3; ++axis) {
            const int   u = (axis + 1) % 3, w = (axis + 2) % 3;
            const float su = 2.0f * box.half[u], sw = 2.0f * box.half[w];
            if (su * sw < 1e-5f) continue;
            const int nu = std::clamp(static_cast<int>(std::ceil(su / size)), 1, cap), nw = std::clamp(static_cast<int>(std::ceil(sw / size)), 1, cap);
            for (float side : {-1.0f, 1.0f}) {
                glm::vec3 ln(0.0f);
                ln[axis] = side;
                for (int iu = 0; iu < nu; ++iu) {
                    for (int iw = 0; iw < nw; ++iw) {
                        glm::vec3 l(0.0f);
                        l[axis] = side * (box.half[axis] + 2e-3f);
                        l[u]    = -box.half[u] + su * (static_cast<float>(iu) + 0.5f) / static_cast<float>(nu);
                        l[w]    = -box.half[w] + sw * (static_cast<float>(iw) + 0.5f) / static_cast<float>(nw);
                        glm::vec3 hu(0.0f), hw(0.0f);
                        hu[u] = 0.5f * su / static_cast<float>(nu);
                        hw[w] = 0.5f * sw / static_cast<float>(nw);
                        patches.push_back({box.center + box.rot * l, box.rot * ln, box.emissive, su * sw / static_cast<float>(nu * nw), -1, box.rot * hu, box.rot * hw});
                    }
                }
            }
        }
    }
    return patches;
}

// What the sun and the lamps light, as patches that send that light on: each face of each plain
// box near lo..hi cut into squares of about `size`, each holding what it gives back (its colour
// over pi times the light that falls on it, the mean of four points of it). This is the light's
// first bounce, added up patch by patch as what glows is: left to the scattered rays of a probe
// or a texel, a patch of sun on a floor is met by a few of them or none, and the light it throws
// on the walls comes out in clouds.
std::vector<Patch> LitPatches(const Tracer& tracer, const Direct& direct, const glm::vec3& lo, const glm::vec3& hi, float size) {
    std::vector<Patch> patches;
    if (direct.sun.intensity <= 0.0f && direct.lamps.empty()) return patches;
    for (int bi = 0; bi < tracer.Boxes(); ++bi) {
        const TraceBox& box = tracer.Box(bi);
        if (!box.plain) continue;
        const glm::vec3 away = glm::max(glm::max(lo - box.hi, box.lo - hi), glm::vec3(0.0f));
        if (glm::length(away) > 6.0f) continue;  // what is lit further off bounces little in
        for (int axis = 0; axis < 3; ++axis) {
            const int   u = (axis + 1) % 3, w = (axis + 2) % 3;
            const float su = 2.0f * box.half[u], sw = 2.0f * box.half[w];
            if (su * sw < 4e-4f) continue;
            const int nu = std::clamp(static_cast<int>(std::ceil(su / size)), 1, 64), nw = std::clamp(static_cast<int>(std::ceil(sw / size)), 1, 64);
            for (float side : {-1.0f, 1.0f}) {
                glm::vec3 ln(0.0f);
                ln[axis] = side;
                const glm::vec3 n = box.rot * ln;
                for (int iu = 0; iu < nu; ++iu) {
                    for (int iw = 0; iw < nw; ++iw) {
                        glm::vec3 sum(0.0f), middle(0.0f);
                        int       open = 0;
                        for (int s = 0; s < 4; ++s) {
                            glm::vec3 l(0.0f);
                            l[axis] = side * box.half[axis];
                            l[u]    = -box.half[u] + su * (static_cast<float>(iu) + (s & 1 ? 0.75f : 0.25f)) / static_cast<float>(nu);
                            l[w]    = -box.half[w] + sw * (static_cast<float>(iw) + (s & 2 ? 0.75f : 0.25f)) / static_cast<float>(nw);
                            const glm::vec3 p = box.center + box.rot * l;
                            if (tracer.Inside(p + n * 0.02f, 0.003f)) continue;  // covered: it sends nothing
                            sum += direct.On(p, n);
                            middle += p;
                            ++open;
                        }
                        if (open == 0) continue;
                        const glm::vec3 radiance = box.albedo * kInvPi * (sum * 0.25f);
                        const float     area     = su * sw / static_cast<float>(nu * nw);
                        if (std::max(radiance.r, std::max(radiance.g, radiance.b)) * area < 2e-6f) continue;
                        patches.push_back({middle / static_cast<float>(open) + n * 2e-3f, n, radiance, area, bi * 6 + axis * 2 + (side > 0.0f ? 1 : 0)});
                    }
                }
            }
        }
    }
    return patches;
}

// Where each face's patches start in a list LitPatches made (they come in the faces' order): for
// face f, patches [start[f], start[f + 1]).
std::vector<int> PatchStarts(const std::vector<Patch>& lit, int faces) {
    std::vector<int> start(static_cast<size_t>(faces) + 1, 0);
    for (const Patch& p : lit) {
        if (p.owner >= 0 && p.owner < faces) ++start[static_cast<size_t>(p.owner) + 1];
    }
    for (int f = 0; f < faces; ++f) start[static_cast<size_t>(f) + 1] += start[static_cast<size_t>(f)];
    return start;
}

}  // namespace

namespace {
// Sunlight scattered once on its way through the air, seen from the ground looking along `dir`
// (Nishita's model: molecules scatter blue all round, haze scatters all colours forwards; both
// thin with height; the earth is round, so the horizon looks through forty times more air than
// the zenith). In units of the sun's light above the air.
glm::dvec3 AirLight(const glm::dvec3& dir, const glm::dvec3& sun) {
    const double     kEarth = 6360e3, kTop = 6420e3, kHr = 7994.0, kHm = 1200.0, kG = 0.76, kPi = 3.14159265358979;
    const glm::dvec3 betaR(5.8e-6, 13.5e-6, 33.1e-6), betaM(21e-6);
    // Ozone, high up (a layer round 25 km), takes out orange and green: without it the sky
    // comes out teal, and the horizon at sunset has no purple.
    const glm::dvec3 betaO(0.650e-6, 1.881e-6, 0.085e-6);
    const auto       ozone = [](double h) { return std::max(0.0, 1.0 - std::abs(h - 25e3) / 15e3); };
    const glm::dvec3 eye(0.0, kEarth + 2.0, 0.0);
    const auto       toTop = [&](const glm::dvec3& o, const glm::dvec3& d) {
        const double b = glm::dot(o, d), c = glm::dot(o, o) - kTop * kTop;
        return -b + std::sqrt(std::max(b * b - c, 0.0));
    };
    const int    kSteps = 40, kLight = 8;
    const double reach = toTop(eye, dir);
    glm::dvec3   sumR(0.0), sumM(0.0), sumAll(0.0);
    double       depthR = 0.0, depthM = 0.0, depthO = 0.0;
    for (int i = 0; i < kSteps; ++i) {
        // Steps that grow with distance: most of the air on a level line is in its first kilometres.
        const double t0 = reach * std::pow(static_cast<double>(i) / kSteps, 3.0), t1 = reach * std::pow(static_cast<double>(i + 1) / kSteps, 3.0), ds = t1 - t0;
        const glm::dvec3 p = eye + dir * (0.5 * (t0 + t1));
        const double     h = glm::length(p) - kEarth;
        const double     hr = std::exp(-h / kHr) * ds, hm = std::exp(-h / kHm) * ds;
        depthR += hr, depthM += hm, depthO += ozone(h) * ds;
        // To the sun from here (in the earth's shadow: none).
        const double b = glm::dot(p, sun), c = glm::dot(p, p) - kEarth * kEarth;
        if (b < 0.0 && b * b - c > 0.0) continue;
        const double dl = toTop(p, sun) / kLight;
        double       lightR = 0.0, lightM = 0.0, lightO = 0.0;
        for (int j = 0; j < kLight; ++j) {
            const double hl = glm::length(p + sun * (dl * (j + 0.5))) - kEarth;
            lightR += std::exp(-hl / kHr) * dl, lightM += std::exp(-hl / kHm) * dl, lightO += ozone(hl) * dl;
        }
        const glm::dvec3 tau = betaR * (depthR + lightR) + betaM * 1.1 * (depthM + lightM) + betaO * (depthO + lightO);
        const glm::dvec3 through(std::exp(-tau.x), std::exp(-tau.y), std::exp(-tau.z));
        sumR += through * hr, sumM += through * hm;
        // Light scattered more than once, roughly: what the air took out of the sun's beam on its
        // way here did not vanish, half of it comes down again from all round. It is what keeps
        // the horizon pale instead of a dim orange.
        const glm::dvec3 tauL = betaR * lightR + betaM * lightM, tauV = betaR * depthR + betaM * 1.1 * depthM + betaO * depthO;
        const glm::dvec3 lost(1.0 - std::exp(-tauL.x), 1.0 - std::exp(-tauL.y), 1.0 - std::exp(-tauL.z));
        sumAll += glm::dvec3(std::exp(-tauV.x), std::exp(-tauV.y), std::exp(-tauV.z)) * lost * (betaR * hr + betaM * hm) * 0.5;
    }
    const double mu = glm::dot(dir, sun);
    const double phaseR = 3.0 / (16.0 * kPi) * (1.0 + mu * mu);
    const double phaseM = 3.0 / (8.0 * kPi) * ((1.0 - kG * kG) * (1.0 + mu * mu)) / ((2.0 + kG * kG) * std::pow(1.0 + kG * kG - 2.0 * kG * mu, 1.5));
    return sumR * betaR * phaseR + sumM * betaM * phaseM + sumAll / (4.0 * kPi);
}
// Where a direction of the upper half falls in the table: across by its bearing, up by the
// square root of its height (more rows by the horizon, where the sky changes fastest).
glm::vec3 TableDirection(int x, int y) {
    const float phi = (static_cast<float>(x) + 0.5f) / BakeSky::kTableW * 6.2831853f;
    const float up  = static_cast<float>(y) / (BakeSky::kTableH - 1);
    const float h   = up * up, r = std::sqrt(std::max(1.0f - h * h, 0.0f));
    return {r * std::cos(phi), h, r * std::sin(phi)};
}
}  // namespace

void BakeSky::Physical(const glm::vec3& toSun) {
    auto             made = std::make_shared<std::vector<glm::vec3>>(static_cast<size_t>(kTableW) * kTableH);
    const glm::dvec3 sun  = glm::normalize(glm::dvec3(toSun));
    // Light on level ground from each sky (what the three colours gave, the air's is scaled to).
    double  was = 0.0, is = 0.0;
    BakeSky plain = *this;
    plain.table.reset();
    plain.scale = 1.0f;
    for (int y = 0; y < kTableH; ++y) {
        for (int x = 0; x < kTableW; ++x) {
            const glm::vec3 d = TableDirection(x, y);
            const glm::vec3 c = glm::vec3(AirLight(glm::normalize(glm::dvec3(d.x, std::max(d.y, 1e-3f), d.z)), sun));
            (*made)[static_cast<size_t>(y) * kTableW + x] = c;
            // The rows are even in sqrt(height): a row's share of the half sphere goes as its row's height step.
            const float up = static_cast<float>(y) / (kTableH - 1), weight = std::max(up, 0.5f / (kTableH - 1)) * d.y;
            was += static_cast<double>(Luma(plain.Radiance(d)) * weight);
            is  += static_cast<double>(Luma(c) * weight);
        }
    }
    const float gain = is > 0.0 ? static_cast<float>(was / is) : 1.0f;
    for (glm::vec3& c : *made) c *= gain;
    table = made;
}

glm::vec3 BakeSky::Radiance(const glm::vec3& dir) const {
    if (table) {
        const std::vector<glm::vec3>& t = *table;
        const float fx = (std::atan2(dir.z, dir.x) / 6.2831853f + 1.0f) * kTableW - 0.5f;
        const float fy = std::sqrt(std::clamp(dir.y, 0.0f, 1.0f)) * (kTableH - 1);
        const int   x0 = static_cast<int>(std::floor(fx)), y0 = std::min(static_cast<int>(fy), kTableH - 2);
        const float ax = fx - static_cast<float>(x0), ay = std::clamp(fy - static_cast<float>(y0), 0.0f, 1.0f);
        const auto  at = [&](int x, int y) { return t[static_cast<size_t>(y) * kTableW + static_cast<size_t>(((x % kTableW) + kTableW) % kTableW)]; };
        glm::vec3   c  = glm::mix(glm::mix(at(x0, y0), at(x0 + 1, y0), ax), glm::mix(at(x0, y0 + 1), at(x0 + 1, y0 + 1), ax), ay);
        if (dir.y < 0.0f) c = glm::mix(c, below, std::clamp(-dir.y * 8.0f, 0.0f, 1.0f));
        return c * scale;
    }
    const glm::vec3 c = dir.y >= 0.0f ? glm::mix(horizon, zenith, std::pow(std::clamp(dir.y, 0.0f, 1.0f), 0.45f)) : glm::mix(horizon, below, std::clamp(-dir.y * 8.0f, 0.0f, 1.0f));
    return c * scale;
}

BakeSky SkyOfZone(const LevelZone& zone, const glm::vec3& toSun, float scale) {
    BakeSky sky;
    sky.zenith  = zone.skyZenith;
    sky.horizon = zone.skyHorizon;
    sky.below   = zone.skyBelow;
    sky.scale   = scale;
    if (zone.openSky && !zone.night && zone.skyPhysical && toSun.y > 0.02f) sky.Physical(toSun);
    return sky;
}

glm::vec3 ProbeVolume::Irradiance(const glm::vec3& p, const glm::vec3& n, float offset) const {
    if (Empty()) return glm::vec3(0.0f);
    glm::vec4 r, g, b;
    Sample(*this, p + n * offset, n, r, g, b);
    const glm::vec3 ambient(r.x, g.x, b.x);
    const glm::vec3 e = ambient + glm::vec3(glm::dot(glm::vec3(r.y, r.z, r.w), n), glm::dot(glm::vec3(g.y, g.z, g.w), n), glm::dot(glm::vec3(b.y, b.z, b.w), n));
    return glm::max(e, ambient * 0.1f);
}

glm::vec3 ProbeVolume::Ambient(const glm::vec3& p) const {
    if (Empty()) return glm::vec3(0.0f);
    glm::vec4 r, g, b;
    Sample(*this, p, glm::vec3(0.0f), r, g, b);
    return {r.x, g.x, b.x};
}

namespace {
// As ProbeVolume::Irradiance, with whether each probe sees the point traced (for the bake).
glm::vec3 IrradianceTraced(const Tracer& tracer, const ProbeVolume& v, const glm::vec3& p, const glm::vec3& n, float offset = 0.3f) {
    if (v.Empty()) return glm::vec3(0.0f);
    glm::vec4 r, g, b;
    Sample(v, p + n * offset, n, r, g, b, v.reachNear.empty() ? nullptr : &tracer);
    const glm::vec3 ambient(r.x, g.x, b.x);
    return glm::max(ambient + glm::vec3(glm::dot(glm::vec3(r.y, r.z, r.w), n), glm::dot(glm::vec3(g.y, g.z, g.w), n), glm::dot(glm::vec3(b.y, b.z, b.w), n)), ambient * 0.1f);
}
}  // namespace

glm::vec3 ProbeVolume::Position(size_t probe) const {
    const size_t    x = probe % static_cast<size_t>(nx), y = (probe / static_cast<size_t>(nx)) % static_cast<size_t>(ny), z = probe / (static_cast<size_t>(nx) * static_cast<size_t>(ny));
    const glm::vec3 last(static_cast<float>(std::max(nx - 1, 1)), static_cast<float>(std::max(ny - 1, 1)), static_cast<float>(std::max(nz - 1, 1)));
    return min + glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)) * ((max - min) / last);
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
    v.reachMax = 1.75f * glm::length(spacing);
    v.reach.assign(probes * static_cast<size_t>(v.reachTile * v.reachTile) * 2, 0.0f);
    v.reachNear.assign(probes * static_cast<size_t>(v.reachTile * v.reachTile), 0.0f);

    const Tracer                 tracer(level);
    const int                    rays = std::max(options.rays, 8);
    const std::vector<glm::vec3> dirs = SphereDirections(rays);
    const Direct                 lighting(tracer, level, sun, lo, hi);
    const auto&                  lamps = lighting.lamps;

    // What glows, as patches: each probe adds up, patch by patch, what it sees of them. Left to
    // the probe's scattered rays, a small bright thing is hit by a few of them or none, and the
    // light it gives comes out in blotches.
    const std::vector<Patch> patches  = EmitterPatches(tracer, lo, hi, 0.25f, 6);
    const std::vector<Patch> litFaces = LitPatches(tracer, lighting, lo, hi, 0.3f);
    const std::vector<int>   litStart = PatchStarts(litFaces, tracer.Boxes() * 6);
    std::vector<float> lit(probes * 12, 0.0f);  // each probe's light from the patches: rgb from all round, then its lean along x, y, z

    // What each ray of each probe met: enough to light it again when the light bounces.
    struct RaySample {
        glm::vec3 pos, n, albedo, direct;  // direct: the radiance it sends back before any bounce (the sky's, where it met nothing)
        glm::vec3 dir;
        bool      hit;
        int       owner;  // the face of the plain box it met (tracer box * 6 + face), else -1
    };
    std::vector<RaySample> samples(probes * static_cast<size_t>(rays));
    std::vector<uint8_t>   buried(probes, 0);
    auto probePos = [&](size_t i) {
        const size_t x = i % static_cast<size_t>(v.nx), y = (i / static_cast<size_t>(v.nx)) % static_cast<size_t>(v.ny), z = i / (static_cast<size_t>(v.nx) * static_cast<size_t>(v.ny));
        return lo + (glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)) + 0.5f) * spacing;
    };
    auto directOn = [&](const glm::vec3& p, const glm::vec3& n) { return lighting.On(p, n); };

    // What probe i, at p, receives of a patch: added to its light where nothing stands between.
    // Returns the rays it took.
    auto addPatch = [&](size_t i, const glm::vec3& p, const Patch& patch) -> size_t {
        const glm::vec3 to = patch.pos - p;
        const float     d2 = std::max(glm::dot(to, to), 0.0025f);
        const glm::vec3 w  = to / std::sqrt(d2);
        const float     facing = glm::dot(patch.n, -w);
        if (facing <= 0.0f) return 0;
        const float solid = std::min(patch.area * facing / d2, 1.0f);  // the solid angle it fills from here
        if (solid * std::max(patch.radiance.r, std::max(patch.radiance.g, patch.radiance.b)) < 2e-5f) return 0;
        if (tracer.Blocked(p, w, std::sqrt(d2) - 4e-3f, true)) return 1;
        const glm::vec3 light = patch.radiance * solid;
        float*          out   = &lit[i * 12];
        for (int c = 0; c < 3; ++c) {
            out[c] += light[c] * 0.25f;
            out[3 + c] += light[c] * 0.5f * w.x;
            out[6 + c] += light[c] * 0.5f * w.y;
            out[9 + c] += light[c] * 0.5f * w.z;
        }
        return 1;
    };

    std::atomic<size_t> next{0};
    std::atomic<size_t> traced{0};
    auto gather = [&]() {
        size_t mine = 0;
        for (;;) {
            const size_t i = next.fetch_add(1);
            if (i >= probes) break;
            const glm::vec3 p = probePos(i);
            // Inside anything at all, or on its skin: a probe in a wall 5 cm thin, or on a wall's
            // face, would send half its rays through the wall and hold both sides' light.
            buried[i]         = tracer.Inside(p, 0.02f) ? 1 : 0;
            // How far it sees each way (four rays a texel of its tile): what says, when the light is
            // read between probes, that a wall stands between this one and the point.
            {
                const int T    = v.reachTile;
                float*    tile = &v.reach[i * static_cast<size_t>(T * T) * 2];
                for (int ty = 0; ty < T; ++ty) {
                    for (int tx = 0; tx < T; ++tx) {
                        float sum = 0.0f, sum2 = 0.0f, nearest = v.reachMax;
                        for (int s = 0; s < 4 && !buried[i]; ++s) {
                            const glm::vec3 dir = OctDecode({(static_cast<float>(tx) + (s & 1 ? 0.75f : 0.25f)) / static_cast<float>(T), (static_cast<float>(ty) + (s & 2 ? 0.75f : 0.25f)) / static_cast<float>(T)});
                            Hit             h;
                            const float     d = tracer.Closest(p, dir, v.reachMax, h) ? h.t : v.reachMax;
                            sum += d, sum2 += d * d;
                            nearest = std::min(nearest, d);
                            ++mine;
                        }
                        tile[(ty * T + tx) * 2]     = buried[i] ? -1.0f : sum * 0.25f;
                        tile[(ty * T + tx) * 2 + 1] = buried[i] ? 0.0f : sum2 * 0.25f;
                        v.reachNear[i * static_cast<size_t>(T * T) + static_cast<size_t>(ty * T + tx)] = buried[i] ? 0.0f : nearest;
                    }
                }
            }
            // Each probe's rays are the same set turned its own way, so that no pattern shows across probes.
            const float     a1 = Hash01(static_cast<uint32_t>(i) * 3U + 1U) * 6.2831853f, a2 = Hash01(static_cast<uint32_t>(i) * 3U + 2U) * 6.2831853f;
            const glm::quat turn = glm::angleAxis(a1, glm::vec3(0.0f, 1.0f, 0.0f)) * glm::angleAxis(a2, glm::vec3(1.0f, 0.0f, 0.0f));
            for (int k = 0; k < rays; ++k) {
                RaySample& s = samples[i * static_cast<size_t>(rays) + static_cast<size_t>(k)];
                s.dir        = turn * dirs[static_cast<size_t>(k)];
                s.hit        = false;
                s.owner      = -1;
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
                // (Not what the box gives of its own light: that is counted patch by patch, below.)
                // (Not the sun's and the lamps' light on a plain box either: its faces are patches
                // too. A ball's or a cylinder's is worked out here, where the ray met it.)
                s.direct            = box.plain ? glm::vec3(0.0f) : box.albedo * kInvPi * directOn(s.pos, s.n);
                s.owner             = box.plain ? h.box * 6 + h.face : -1;
                mine += box.plain ? 0 : 1 + lamps.size();
            }
            if (buried[i]) continue;
            for (const Patch& patch : patches) mine += addPatch(i, p, patch);
        }
        traced += mine;
    };
    const int              threads = options.threads > 0 ? options.threads : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (int t = 1; t < threads; ++t) pool.emplace_back(gather);
    gather();
    for (std::thread& t : pool) t.join();
    // The light's first bounce: of the faces the sun and the lamps light, those this probe's rays
    // met, or the rays of the six probes beside it (a face lit and seen by none of them is small
    // or far). Without that choice every probe would try every lit face of the whole place,
    // nearly all of them behind walls.
    if (!litFaces.empty()) {
        std::atomic<size_t> at{0};
        auto first = [&]() {
            std::vector<uint32_t> stamp(static_cast<size_t>(tracer.Boxes()) * 6, 0);
            uint32_t              mark = 0;
            size_t                mine = 0;
            for (;;) {
                const size_t i = at.fetch_add(1);
                if (i >= probes) break;
                if (buried[i]) continue;
                ++mark;
                const glm::vec3 p  = probePos(i);
                const long long sx = 1, sy = v.nx, sz = static_cast<long long>(v.nx) * v.ny;
                const size_t    x = i % static_cast<size_t>(v.nx), y = (i / static_cast<size_t>(v.nx)) % static_cast<size_t>(v.ny), z = i / (static_cast<size_t>(v.nx) * static_cast<size_t>(v.ny));
                const long long beside[7] = {0, x > 0 ? -sx : 0, x + 1 < static_cast<size_t>(v.nx) ? sx : 0, y > 0 ? -sy : 0, y + 1 < static_cast<size_t>(v.ny) ? sy : 0, z > 0 ? -sz : 0,
                                             z + 1 < static_cast<size_t>(v.nz) ? sz : 0};
                for (int b = 0; b < 7; ++b) {
                    if (b > 0 && beside[b] == 0) continue;
                    const size_t j = static_cast<size_t>(static_cast<long long>(i) + beside[b]);
                    if (buried[j]) continue;
                    for (int k = 0; k < rays; ++k) {
                        const int owner = samples[j * static_cast<size_t>(rays) + static_cast<size_t>(k)].owner;
                        if (owner < 0 || stamp[static_cast<size_t>(owner)] == mark) continue;
                        stamp[static_cast<size_t>(owner)] = mark;
                        for (int q = litStart[static_cast<size_t>(owner)]; q < litStart[static_cast<size_t>(owner) + 1]; ++q) mine += addPatch(i, p, litFaces[static_cast<size_t>(q)]);
                    }
                }
            }
            traced += mine;
        };
        std::vector<std::thread> workers;
        for (int t = 1; t < threads; ++t) workers.emplace_back(first);
        first();
        for (std::thread& t : workers) t.join();
    }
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
                    if (s.hit && bounce > 0) radiance += s.albedo * kInvPi * IrradianceTraced(tracer, last, s.pos, s.n, options.normalOffset);
                    all += radiance;
                    lean[0] += radiance * s.dir.x;
                    lean[1] += radiance * s.dir.y;
                    lean[2] += radiance * s.dir.z;
                }
                const float* glow = &lit[i * 12];  // what gives light, seen from here patch by patch
                all = all * wAll + glm::vec3(glow[0], glow[1], glow[2]);
                v.r[i * 4] = all.r, v.g[i * 4] = all.g, v.b[i * 4] = all.b;
                for (int a = 0; a < 3; ++a) {
                    v.r[i * 4 + 1 + static_cast<size_t>(a)] = lean[a].r * wLean + glow[3 + 3 * a];
                    v.g[i * 4 + 1 + static_cast<size_t>(a)] = lean[a].g * wLean + glow[3 + 3 * a + 1];
                    v.b[i * 4 + 1 + static_cast<size_t>(a)] = lean[a].b * wLean + glow[3 + 3 * a + 2];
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

bool ProbeVolume::Covers(const glm::vec3& p) const {
    if (Empty()) return false;
    const glm::vec3 cell = (max - min) / glm::max(glm::vec3(static_cast<float>(nx - 1), static_cast<float>(ny - 1), static_cast<float>(nz - 1)), glm::vec3(1.0f));
    const glm::vec3 lo = min - cell * 0.75f, hi = max + cell * 0.75f;
    return p.x >= lo.x && p.y >= lo.y && p.z >= lo.z && p.x <= hi.x && p.y <= hi.y && p.z <= hi.z;
}

glm::vec3 BakedIrradiance(const Level& level, const ProbeVolume& probes, const glm::vec3& p, const glm::vec3& n) {
    const Tracer tracer(level);
    return IrradianceTraced(tracer, probes, p, n);
}

int RaysEscaping(const Level& level, const glm::vec3& from, float reach, int rays, glm::vec3* first) {
    const Tracer                 tracer(level);
    const std::vector<glm::vec3> dirs = SphereDirections(std::max(rays, 1));
    int                          out  = 0;
    for (const glm::vec3& d : dirs) {
        Hit h;
        if (tracer.Closest(from, d, 400.0f, h) && h.t <= reach) continue;
        if (out++ == 0 && first) *first = d;
    }
    return out;
}

glm::vec3 PanoramaDirection(int x, int y, int width, int height) {
    const float theta = ((static_cast<float>(y) + 0.5f) / static_cast<float>(height) - 0.5f) * 3.14159265f;
    const float phi   = ((static_cast<float>(x) + 0.5f) / static_cast<float>(width) - 0.5f) * 6.2831853f;
    return {std::cos(theta) * std::cos(phi), std::sin(theta), std::cos(theta) * std::sin(phi)};
}

void SkyIrradiance(const float* panorama, int width, int height, int channels, int step, float cap, glm::vec3 out[9]) {
    // The sky's light over all directions, weighed by each of nine simple shapes (one even, three
    // that lean one way, five with two lobes): spherical harmonics. Light falling on a surface is
    // that, blurred over the half of all directions the surface faces: the same nine numbers, each
    // shape's by its own factor (pi, 2 pi / 3, pi / 4).
    glm::dvec3 l[9];
    for (auto& v : l) v = glm::dvec3(0.0);
    step = std::max(step, 1);
    const double dTheta = 3.14159265358979 / height * step, dPhi = 6.28318530717959 / width * step;
    for (int y = step / 2; y < height; y += step) {
        const double theta = ((y + 0.5) / height - 0.5) * 3.14159265358979, solid = std::cos(theta) * dTheta * dPhi;
        for (int x = step / 2; x < width; x += step) {
            const float*     t = panorama + (static_cast<size_t>(y) * width + x) * channels;
            const glm::dvec3 c(std::min(std::max(t[0], 0.0f), cap), std::min(std::max(t[1], 0.0f), cap), std::min(std::max(t[2], 0.0f), cap));
            const glm::dvec3 d(PanoramaDirection(x, y, width, height));
            const double     shape[9] = {0.282095,           0.488603 * d.y,           0.488603 * d.z,           0.488603 * d.x,          1.092548 * d.y * d.x,
                                         1.092548 * d.y * d.z, 0.315392 * (3.0 * d.z * d.z - 1.0), 1.092548 * d.z * d.x, 0.546274 * (d.x * d.x - d.y * d.y)};
            for (int i = 0; i < 9; ++i) l[i] += c * (shape[i] * solid);
        }
    }
    const double pi = 3.14159265358979;
    const double factor[9] = {pi * 0.282095,
                              2.0 * pi / 3.0 * 0.488603, 2.0 * pi / 3.0 * 0.488603, 2.0 * pi / 3.0 * 0.488603,
                              pi / 4.0 * 1.092548, pi / 4.0 * 1.092548, pi / 4.0 * 0.315392, pi / 4.0 * 1.092548, pi / 4.0 * 0.546274};
    for (int i = 0; i < 9; ++i) out[i] = glm::vec3(l[i] * factor[i]);
}

glm::vec3 SkyIrradianceAt(const glm::vec3 nine[9], const glm::vec3& n) {
    return nine[0] + nine[1] * n.y + nine[2] * n.z + nine[3] * n.x + nine[4] * (n.y * n.x) + nine[5] * (n.y * n.z) + nine[6] * (3.0f * n.z * n.z - 1.0f) +
           nine[7] * (n.z * n.x) + nine[8] * (n.x * n.x - n.y * n.y);
}

std::vector<float> BakePanorama(const Level& level, const glm::vec3& eye, const BakeSun& sun, const BakeSky& sky, const ProbeVolume* probes, int width, int height, int threads) {
    width  = std::max(width, 8);
    height = std::max(height, 4);
    std::vector<float> rgb(static_cast<size_t>(width) * static_cast<size_t>(height) * 3, 0.0f);
    const Tracer       tracer(level);
    const Direct       lighting(tracer, level, sun, eye - glm::vec3(30.0f), eye + glm::vec3(30.0f));
    std::atomic<int>   next{0};
    auto rows = [&]() {
        for (;;) {
            const int y = next.fetch_add(1);
            if (y >= height) break;
            for (int x = 0; x < width; ++x) {
                glm::vec3 dir = PanoramaDirection(x, y, width, height), from = eye, tint(1.0f);
                glm::vec3 c(0.0f);
                // A smooth metal shows what it mirrors: the ray goes on, reflected, tinted by its
                // colour (three times at most: a mirror ball on a mirror floor). (Taken as matt, a
                // mirror floor was a white floor in the room's picture, dark under what stood on it.)
                for (int bounce = 0; bounce < 4; ++bounce) {
                    Hit h;
                    if (!tracer.Closest(from, dir, 400.0f, h)) {
                        c = tint * sky.Radiance(dir);
                        break;
                    }
                    const TraceBox& box = tracer.Box(h.box);
                    const glm::vec3 p   = from + dir * h.t;
                    if (box.mirror && bounce < 3) {
                        tint *= box.albedo;
                        dir  = glm::reflect(dir, h.n);
                        from = p + h.n * 1e-3f;
                        continue;
                    }
                    // What the surface sends back: its own glow, and of the light that falls on
                    // it (straight from the sun and the lamps, and bounced: the probes', or
                    // outside them half a sky) the share a matt surface of its colour returns.
                    glm::vec3 e = lighting.On(p, h.n);
                    e += probes && probes->Covers(p) ? IrradianceTraced(tracer, *probes, p, h.n) : sky.Radiance(h.n) * (0.5f * 3.14159265f);
                    c = tint * (box.emissive + box.albedo * kInvPi * e);
                    break;
                }
                float* out = &rgb[(static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3];
                out[0] = std::clamp(c.r, 0.0f, 48.0f), out[1] = std::clamp(c.g, 0.0f, 48.0f), out[2] = std::clamp(c.b, 0.0f, 48.0f);
            }
        }
    };
    const int                count = threads > 0 ? threads : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (int t = 1; t < count; ++t) pool.emplace_back(rows);
    rows();
    for (std::thread& t : pool) t.join();
    return rgb;
}

// ---------------------------------------------------------------------------------------------
// The lightmap
// ---------------------------------------------------------------------------------------------
int Lightmap::FaceFor(size_t box, const glm::vec3& normal, const glm::vec3& centre, const glm::vec3& half) const {
    if (Empty() || box * 6 + 5 >= charts.size()) return -1;
    int   best  = -1;
    float score = 0.2f;
    for (int face = 0; face < 6; ++face) {
        if (charts[box * 6 + static_cast<size_t>(face)].w <= 0) continue;
        const int   axis = face / 2;
        const float side = face & 1 ? 1.0f : -1.0f;
        // Facing the face's way, and lying on it or within a bevel of it.
        const float s = normal[axis] * side + 0.75f * std::max(0.0f, 1.0f - std::abs(half[axis] - centre[axis] * side) / 0.06f);
        if (s > score) {
            score = s;
            best  = face;
        }
    }
    return best;
}

glm::vec2 Lightmap::Uv(size_t box, int face, const glm::vec3& point, const glm::vec3& half) const {
    if (Empty() || face < 0 || face > 5 || box * 6 + 5 >= charts.size()) return glm::vec2(-1.0f);
    const int    axis = face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
    const Chart& c    = charts[box * 6 + static_cast<size_t>(face)];
    if (c.w <= 0) return glm::vec2(-1.0f);
    const float a = std::clamp((point[u] + half[u]) / std::max(2.0f * half[u], 1e-6f), 0.0f, 1.0f), b = std::clamp((point[w] + half[w]) / std::max(2.0f * half[w], 1e-6f), 0.0f, 1.0f);
    return {(static_cast<float>(c.x) + a * static_cast<float>(c.w)) / static_cast<float>(width), (static_cast<float>(c.y) + b * static_cast<float>(c.h)) / static_cast<float>(height)};
}
glm::vec3 Lightmap::At(size_t box, int face, float a, float b) const {
    if (Empty() || box * 6 + 5 >= charts.size() || face < 0 || face > 5) return glm::vec3(-1.0f);
    const Chart& c = charts[box * 6 + static_cast<size_t>(face)];
    if (c.w <= 0) return glm::vec3(-1.0f);
    const float fx = std::clamp(a * static_cast<float>(c.w) - 0.5f, 0.0f, static_cast<float>(c.w - 1)), fy = std::clamp(b * static_cast<float>(c.h) - 0.5f, 0.0f, static_cast<float>(c.h - 1));
    const int   x0 = std::min(static_cast<int>(fx), std::max(c.w - 2, 0)), y0 = std::min(static_cast<int>(fy), std::max(c.h - 2, 0));
    const int   x1 = std::min(x0 + 1, c.w - 1), y1 = std::min(y0 + 1, c.h - 1);
    const float tx = fx - static_cast<float>(x0), ty = fy - static_cast<float>(y0);
    glm::vec3   out(0.0f);
    for (int k = 0; k < 4; ++k) {
        const int    x = c.x + (k & 1 ? x1 : x0), y = c.y + (k & 2 ? y1 : y0);
        const float* v = &rgb[(static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3];
        out += (k & 1 ? tx : 1.0f - tx) * (k & 2 ? ty : 1.0f - ty) * glm::vec3(v[0], v[1], v[2]);
    }
    return out;
}

Lightmap BakeLightmap(const Level& level, const std::vector<LightmapPlace>& places, int rays, int threads) {  // (rays: 48 even the bounce to a part in a thousand)
    const auto started = std::chrono::steady_clock::now();
    Lightmap   lm;
    lm.charts.assign(level.boxes.size() * 6, {});
    // Which faces: those of the drawn boxes whose middle stands in one of the places.
    struct Job {
        size_t box;
        int    face, place, w, h;
    };
    std::vector<Job> jobs;
    for (size_t bi = 0; bi < level.boxes.size(); ++bi) {
        const LevelBox& lb = level.boxes[bi];
        if (!lb.visible || lb.walkway || lb.shape != BoxShape::Box || glm::length(lb.glow) > 0.0f) continue;
        for (int face = 0; face < 6; ++face) {
            const int axis = face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
            glm::vec3 ln(0.0f);
            ln[axis] = face & 1 ? 1.0f : -1.0f;
            const glm::vec3 at = lb.center + lb.rot * (ln * (lb.half[axis] + 0.05f));
            for (size_t pi = 0; pi < places.size(); ++pi) {
                const LightmapPlace& place = places[pi];
                if (at.x < place.lo.x || at.y < place.lo.y || at.z < place.lo.z || at.x > place.hi.x || at.y > place.hi.y || at.z > place.hi.z) continue;
                if (!place.rooms.empty()) {
                    bool inside = false;
                    for (const auto& [rl, rh] : place.rooms) inside = inside || (at.x >= rl.x && at.y >= rl.y && at.z >= rl.z && at.x <= rh.x && at.y <= rh.y && at.z <= rh.z);
                    if (!inside) continue;
                }
                const float texel = std::max(place.texel, 0.02f);
                jobs.push_back({bi, face, static_cast<int>(pi), std::clamp(static_cast<int>(std::ceil(2.0f * lb.half[u] / texel)), 1, 192),
                                std::clamp(static_cast<int>(std::ceil(2.0f * lb.half[w] / texel)), 1, 192)});
                break;
            }
        }
    }
    if (jobs.empty()) return lm;
    // Tallest first (the order the map is laid out in, below, when no face is made finer).
    std::sort(jobs.begin(), jobs.end(), [](const Job& a, const Job& b) { return a.h != b.h ? a.h > b.h : a.w > b.w; });

    const Tracer tracer(level);
    struct PlaceLight {
        Direct             direct;
        std::vector<Patch> patches;   // what glows
        std::vector<Patch> lit;       // what the sun and the lamps light, face by face
        std::vector<int>   litStart;
        SkyWays            sky;       // the holes the sky comes in by
    };
    std::vector<PlaceLight> lights;
    lights.reserve(places.size());
    for (const LightmapPlace& place : places) {
        lights.push_back({Direct(tracer, level, place.sun, place.lo, place.hi), EmitterPatches(tracer, place.lo, place.hi, 0.08f, 24), {}, {}, SkyWaysIn(level, place.lo, place.hi, 0.25f, 8)});
        lights.back().lit      = LitPatches(tracer, lights.back().direct, place.lo, place.hi, 0.16f);
        lights.back().litStart = PatchStarts(lights.back().lit, tracer.Boxes() * 6);
    }
    // The ways a texel looks for the light that reaches it off other surfaces: spread so that
    // each counts the same (more of them near the surface's normal, where the light counts more).
    rays = std::max(rays, 8);
    std::vector<glm::vec3> hemisphere(static_cast<size_t>(rays));
    for (int i = 0; i < rays; ++i) {
        const float r = std::sqrt((static_cast<float>(i) + 0.5f) / static_cast<float>(rays)), a = 2.39996323f * static_cast<float>(i);
        hemisphere[static_cast<size_t>(i)] = {r * std::cos(a), r * std::sin(a), std::sqrt(std::max(0.0f, 1.0f - r * r))};
    }

    // A face's frame: its normal and the two ways across it, and where a point of it lies.
    struct Frame {
        const LevelBox* lb;
        int             axis, u, w;
        glm::vec3       ln, n, t1, t2;
        glm::vec3       Local(int i, int across, int j, int down) const {  // the middle of texel (i, j) of across x down
            glm::vec3 l = ln * lb->half[axis];
            l[u]        = -lb->half[u] + 2.0f * lb->half[u] * (static_cast<float>(i) + 0.5f) / static_cast<float>(across);
            l[w]        = -lb->half[w] + 2.0f * lb->half[w] * (static_cast<float>(j) + 0.5f) / static_cast<float>(down);
            return l;
        }
    };
    const auto frameOf = [&](const Job& job) {
        Frame f;
        f.lb   = &level.boxes[job.box];
        f.axis = job.face / 2, f.u = (f.axis + 1) % 3, f.w = (f.axis + 2) % 3;
        f.ln   = glm::vec3(0.0f);
        f.ln[f.axis] = job.face & 1 ? 1.0f : -1.0f;
        glm::vec3 lu(0.0f), lw(0.0f);
        lu[f.u] = 1.0f;
        lw[f.w] = 1.0f;
        f.n  = f.lb->rot * f.ln;
        f.t1 = f.lb->rot * lu;
        f.t2 = f.lb->rot * lw;
        return f;
    };
    // Where a texel is looked from: its middle, or, where that is in something or on its very face
    // (a floor's texel whose middle falls on the line of a wall: its rays would start in the
    // wall's skin and pass through it to the sky), a third of a texel to one side. False: in
    // something all round (under a cupboard, in a wall however thin), nobody sees it.
    const auto lookFrom = [&](const Frame& f, const glm::vec3& l, float du, float dw, glm::vec3& p, glm::vec3& from) {
        const float tries[9][2] = {{0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
        for (const auto& k : tries) {
            glm::vec3 lk = l;
            lk[f.u] += k[0] * du;
            lk[f.w] += k[1] * dw;
            p    = f.lb->center + f.lb->rot * lk;
            from = p + f.n * 0.02f;
            if (!tracer.Inside(from, 0.003f)) return true;
        }
        return false;
    };
    // Each face's bake at the place's texel, kept until the map is laid out: a face with detail
    // in it (a thing standing near, the edge of a shadow, a wall across it) is then made finer
    // there (LightmapPlace::refine).
    struct Baked {
        std::vector<glm::vec3>    glow, blurred, points;
        std::vector<glm::vec3>    distant;      // of the glow, what the patches not near the face give
        std::vector<uint8_t>      apart, open;  // open: looked at from out of everything (not filled from its neighbours)
        std::vector<uint8_t>      detail;       // texels the face is made finer round
        std::vector<float>        nearest;      // m to the nearest thing the texel's bounce rays met
        std::vector<const Patch*> lighters;
        std::vector<uint64_t>     seen;         // which lighters each texel saw (glowAt), words a texel
        std::vector<uint64_t>     nearby;       // the lighters near the face (their first bit)
        std::vector<int>          nearbyList;
        // Of the bounce, evened out: what the rays that met nothing within `reach` of the texel
        // bring (outer, and the share of the rays they are), and the sky through the holes.
        std::vector<glm::vec3>    outer, holes;
        std::vector<float>        outerShare;
        float                     reach = 0.0f;
        size_t                    words = 0;
        int                       k     = 1;    // its texels split k x k
    };

    // What a patch that glows gives a point, nothing standing between; zero where it gives
    // nothing that counts (behind it, below the point's horizon, too dim).
    const auto shareOf = [](const Patch& patch, const glm::vec3& seat, const glm::vec3& n, glm::vec3& dir, float& d) {
        const glm::vec3 to = patch.pos - seat;
        const float     d2 = std::max(glm::dot(to, to), 1e-4f);
        d                  = std::sqrt(d2);
        dir                = to / d;
        const float here = glm::dot(n, dir), there = glm::dot(patch.n, -dir);
        if (there <= 0.0f || here <= 0.0f) return glm::vec3(0.0f);  // (a patch half below the horizon: its middle is, and so out of sight)
        // A glowing rectangle worked out corner by corner only within six of its sides: further
        // off, its area over the distance squared is within a part in a hundred of it.
        const float side2 = 4.0f * std::max(glm::dot(patch.eu, patch.eu), glm::dot(patch.ew, patch.ew));
        const float share = side2 > 0.0f && d2 < 36.0f * side2 ? RectIrradiance(seat, n, patch.pos, patch.eu, patch.ew) : std::min(patch.area * there / d2, 1.5f) * here;
        const glm::vec3 add = patch.radiance * share;
        return std::max(add.r, std::max(add.g, add.b)) < 1e-4f ? glm::vec3(0.0f) : add;
    };
    // Looked at from 2 mm off the face, not 2 cm (a tube 2 cm from its wall had its back face
    // level with the point, and the wall right behind it came out dark), unless that is in
    // something.
    const auto seatOf = [&](const glm::vec3& p, const glm::vec3& from, const glm::vec3& n) { return tracer.Inside(p + n * 0.002f) ? from : p + n * 0.002f; };
    constexpr uint64_t kLook = 0x5555555555555555ULL;  // the first of each patch's two bits
    // What glows, patch by patch, where nothing stands between. seen: where given, two bits a
    // patch (looked for; seen), kept for the small texels round the texel (glowFine); distant:
    // where given, the light of the patches not near the face (nearby: their bits), kept apart.
    const auto glowAt = [&](const std::vector<const Patch*>& lighters, const glm::vec3& p, const glm::vec3& from, const glm::vec3& n, size_t& mine, uint64_t* seen = nullptr,
                            glm::vec3* distant = nullptr, const uint64_t* nearby = nullptr) {
        const glm::vec3 seat = seatOf(p, from, n);
        glm::vec3       e(0.0f), dir;
        float           d;
        for (size_t q = 0; q < lighters.size(); ++q) {
            const glm::vec3 add = shareOf(*lighters[q], seat, n, dir, d);
            if (add == glm::vec3(0.0f)) continue;
            ++mine;
            const bool     open = !tracer.Blocked(seat, dir, d - 4e-3f, true);
            const uint64_t look = uint64_t(1) << (2 * (q % 32));
            if (seen) seen[q / 32] |= look | (open ? look << 1 : 0);
            if (!open) continue;
            e += add;
            if (distant && !(nearby[q / 32] & look)) *distant += add;
        }
        return e;
    };
    // The coarse texels a small texel is read from (c, their weights wt, as the picture reads
    // between them; cx, cy: where it lies among them), those seen from out of everything: use,
    // their weights uw adding up to one; how many.
    const auto roundOf = [](const Baked& b, const size_t* c, const float* wt, int W, int H, float cx, float cy, size_t* use, float* uw) {
        float total = 0.0f;
        int   count = 0;
        for (int q = 0; q < 4; ++q) {
            if (wt[q] <= 0.0f || !b.open[c[q]]) continue;
            use[count] = c[q], uw[count++] = wt[q], total += wt[q];
        }
        for (int q = 0; q < 4 && count == 0; ++q) {
            if (b.open[c[q]]) use[count] = c[q], uw[count++] = 1.0f, total = 1.0f;
        }
        // None of the four seen (the small texel by the foot of a cupboard whose texels are under
        // it): the four nearest seen a texel further out, the nearer counting more.
        if (count == 0) {
            const int x0 = static_cast<int>(cx), y0 = static_cast<int>(cy);
            for (int y = std::max(y0 - 1, 0); y <= std::min(y0 + 2, H - 1); ++y) {
                for (int x = std::max(x0 - 1, 0); x <= std::min(x0 + 2, W - 1); ++x) {
                    const size_t at = static_cast<size_t>(y * W + x);
                    if (!b.open[at]) continue;
                    const float weight = 1.0f / (0.25f + (static_cast<float>(x) - cx) * (static_cast<float>(x) - cx) + (static_cast<float>(y) - cy) * (static_cast<float>(y) - cy));
                    int         slot   = count;
                    if (count == 4) {  // the least of the four makes way, if this one is nearer
                        slot = 0;
                        for (int k = 1; k < 4; ++k) slot = uw[k] < uw[slot] ? k : slot;
                        if (uw[slot] >= weight) continue;
                    } else {
                        ++count;
                    }
                    use[slot] = at, uw[slot] = weight;
                }
            }
            total = 0.0f;
            for (int k = 0; k < count; ++k) total += uw[k];
        }
        for (int k = 0; k < count; ++k) uw[k] /= total;
        return count;
    };
    // What glows at a small texel, from the coarse texels round it (roundOf): the light of the
    // patches not near the face read between theirs, and worked out again only for those some of
    // them saw and some did not (the edge of a shadow); the patches near the face worked out,
    // their shadows taken from the texels round where they agree.
    const auto glowFine = [&](const Baked& b, const glm::vec3& p, const glm::vec3& from, const glm::vec3& n, const size_t* use, const float* uw, int count, size_t& mine) {
        const glm::vec3 seat = seatOf(p, from, n);
        glm::vec3 e(0.0f), dir;
        float     d;
        if (count == 0) {  // none round it seen: every patch worked out
            for (const Patch* each : b.lighters) {
                const glm::vec3 add = shareOf(*each, seat, n, dir, d);
                if (add == glm::vec3(0.0f)) continue;
                ++mine;
                if (!tracer.Blocked(seat, dir, d - 4e-3f, true)) e += add;
            }
            return e;
        }
        for (int k = 0; k < count; ++k) e += uw[k] * b.distant[use[k]];
        for (const int q : b.nearbyList) {
            const glm::vec3 add = shareOf(*b.lighters[static_cast<size_t>(q)], seat, n, dir, d);
            if (add == glm::vec3(0.0f)) continue;
            const size_t   word = static_cast<size_t>(q) / 32;
            const uint64_t look = uint64_t(1) << (2 * (q % 32));
            int            said = -1;  // -1 none looked, 0 hidden, 1 seen, 2 they differ
            for (int k = 0; k < count && said != 2; ++k) {
                const uint64_t bits = b.seen[use[k] * b.words + word];
                if (!(bits & look)) continue;
                const int now = (bits & (look << 1)) ? 1 : 0;
                said          = said < 0 ? now : (said == now ? said : 2);
            }
            bool open = said == 1;
            if (said < 0 || said == 2) {
                ++mine;
                open = !tracer.Blocked(seat, dir, d - 4e-3f, true);
            }
            if (open) e += add;
        }
        for (size_t word = 0; word < b.words; ++word) {
            // (A patch some of them did not look for gave those too little to count, or stood
            // below their horizon: what the others say of it holds.)
            uint64_t sawAny = 0, hidAny = 0;
            for (int k = 0; k < count; ++k) {
                const uint64_t bits = b.seen[use[k] * b.words + word], saw = (bits >> 1) & kLook;
                sawAny |= saw, hidAny |= bits & kLook & ~saw;
            }
            uint64_t odd = sawAny & hidAny & ~b.nearby[word];
            for (size_t q = word * 32; odd; odd >>= 2, ++q) {
                if (!(odd & 1)) continue;
                const glm::vec3 add = shareOf(*b.lighters[q], seat, n, dir, d);
                if (add == glm::vec3(0.0f)) continue;
                float was = 0.0f;  // as read between the texels round it
                for (int k = 0; k < count; ++k) was += (b.seen[use[k] * b.words + word] >> (2 * (q % 32) + 1)) & 1 ? uw[k] : 0.0f;
                ++mine;
                e += add * ((tracer.Blocked(seat, dir, d - 4e-3f, true) ? 0.0f : 1.0f) - was);
            }
        }
        return glm::max(e, glm::vec3(0.0f));
    };

    // Where a face's texels would blur detail: a thing within a texel of it (its foot, a corner), a
    // texel under something, a wall across the face, or the light of what glows bending from one
    // texel to the next by more than read between them would give (a twenty-fifth: the edge of a
    // shadow, the pool under a tube).
    const auto detailOf = [](const std::vector<glm::vec3>& glow, const std::vector<uint8_t>& open, const std::vector<float>& nearest, const std::vector<uint8_t>& apart, int W, int H,
                             float reach) {
        std::vector<uint8_t> detail(static_cast<size_t>(W * H), 0);
        const auto           lum = [&](int i, int j) { return Luma(glow[static_cast<size_t>(j * W + i)]); };
        for (int j = 0; j < H; ++j) {
            for (int i = 0; i < W; ++i) {
                const size_t at = static_cast<size_t>(j * W + i);
                if (!open[at] || nearest[at] < reach) detail[at] = 1;
                for (int way = 0; way < 2; ++way) {
                    const int ii = i + (way == 0 ? 1 : 0), jj = j + (way == 1 ? 1 : 0);
                    if (ii >= W || jj >= H) continue;
                    if (apart[at] & (1 << way)) detail[at] = detail[static_cast<size_t>(jj * W + ii)] = 1;
                }
                // Against the line through its neighbours; at the face's edge, the line the two
                // texels inside it make (the light of a strip along the edge, the foot of a wall);
                // a face two texels across, against the one beside it.
                const float c    = lum(i, j);
                const auto  bent = [&](float want, float a, float b) { return std::abs(c - want) > 0.04f * std::max(c, std::max(a, b)) + 1e-4f; };
                const auto  test = [&](int at0, int size, auto get) {
                    if (size < 2) return false;
                    if (size == 2) return bent(get(1 - at0), get(1 - at0), get(1 - at0));
                    if (at0 == 0) return bent(2.0f * get(1) - get(2), get(1), get(2));
                    if (at0 == size - 1) return bent(2.0f * get(size - 2) - get(size - 3), get(size - 2), get(size - 3));
                    return bent(0.5f * (get(at0 - 1) + get(at0 + 1)), get(at0 - 1), get(at0 + 1));
                };
                if (test(i, W, [&](int x) { return lum(x, j); }) || test(j, H, [&](int y) { return lum(i, y); })) detail[at] = 1;
            }
        }
        return detail;
    };

    std::vector<Baked> baked(jobs.size());

    std::atomic<size_t> next{0}, traced{0};
    std::atomic<int>    texels{0}, unseen{0};
    using Clock = std::chrono::steady_clock;
    std::atomic<long long> spent[5] = {0, 0, 0, 0, 0};  // ns: lighters, glow, sky, bounce, the rest
    const auto since = [](Clock::time_point& t) {
        const Clock::time_point now = Clock::now();
        const long long         ns  = std::chrono::duration_cast<std::chrono::nanoseconds>(now - t).count();
        t                           = now;
        return ns;
    };
    // What a ray of a texel's bounce brings from the surface it meets: that surface lit by the sun
    // and the lamps (their shadows traced) and by the probes' light, which is every bounce after.
    const auto rayLight = [&](const LightmapPlace& place, const PlaceLight& light, const glm::vec3& from, const glm::vec3& dir, const Hit& hit, size_t& mine) {
        const TraceBox& box = tracer.Box(hit.box);
        const glm::vec3 hp  = from + dir * hit.t;
        glm::vec3       in  = box.plain ? glm::vec3(0.0f) : light.direct.On(hp, hit.n);  // (a plain box's is in the patches)
        in += place.probes && place.probes->Covers(hp) ? IrradianceTraced(tracer, *place.probes, hp, hit.n) : place.sky.Radiance(hit.n) * (0.5f * 3.14159265f);
        mine += box.plain ? 0 : 1 + light.direct.lamps.size();
        return box.albedo * kInvPi * in;
    };
    auto bake = [&]() {
        long long              mineSpent[5] = {0, 0, 0, 0, 0};
        std::vector<glm::vec3> bounce;
        std::vector<uint8_t>   seen, now;
        std::vector<uint32_t>  stamp;  // for each face of the level: the last face in hand that saw it
        uint32_t               mark = 0;
        size_t                 mine = 0;
        for (;;) {
            const size_t ji = next.fetch_add(1);
            if (ji >= jobs.size()) break;
            const Job&           job   = jobs[ji];
            const LevelBox&      lb    = level.boxes[job.box];
            const LightmapPlace& place = places[static_cast<size_t>(job.place)];
            const PlaceLight&    light = lights[static_cast<size_t>(job.place)];
            const Frame          f     = frameOf(job);
            const int            axis = f.axis, u = f.u, w = f.w, W = job.w, H = job.h;
            const glm::vec3      ln = f.ln, n = f.n, t1 = f.t1, t2 = f.t2;
            Baked&               out      = baked[ji];
            auto&                glow     = out.glow;
            auto&                blurred  = out.blurred;
            auto&                points   = out.points;
            auto&                apart    = out.apart;
            auto&                lighters = out.lighters;
            Clock::time_point    clock    = Clock::now();
            // The patches that can light this face at all: in front of it, facing it, and near or
            // bright enough to count.
            lighters.clear();
            {
                const glm::vec3 centre = lb.center + lb.rot * (ln * lb.half[axis]);
                const float     radius = std::sqrt(lb.half[u] * lb.half[u] + lb.half[w] * lb.half[w]);
                const glm::vec3 corners[4] = {centre + t1 * lb.half[u] + t2 * lb.half[w], centre + t1 * lb.half[u] - t2 * lb.half[w], centre - t1 * lb.half[u] + t2 * lb.half[w],
                                              centre - t1 * lb.half[u] - t2 * lb.half[w]};
                auto consider = [&](const Patch& patch) {
                    const glm::vec3 to = patch.pos - centre;
                    if (glm::dot(to, n) < 0.004f) return;
                    bool facing = false;
                    for (const glm::vec3& c : corners) facing = facing || glm::dot(c - patch.pos, patch.n) > 0.0f;
                    if (!facing) return;
                    const float d = std::max(glm::length(to) - radius, 0.05f);
                    if (std::max(patch.radiance.r, std::max(patch.radiance.g, patch.radiance.b)) * std::min(patch.area / (d * d), 1.5f) < 1e-4f) return;
                    lighters.push_back(&patch);
                };
                for (const Patch& patch : light.patches) consider(patch);
                // Of the lit faces, those this face sees: rays from a spread of its texels say
                // which (a lit face none of them meets is small or far).
                if (!light.lit.empty()) {
                    if (stamp.empty()) stamp.assign(static_cast<size_t>(tracer.Boxes()) * 6, 0);
                    ++mark;
                    const int su = std::min(W, 5), sw = std::min(H, 5);
                    for (int a = 0; a < su; ++a) {
                        for (int b = 0; b < sw; ++b) {
                            glm::vec3 l = ln * lb.half[axis];
                            l[u] = -lb.half[u] + 2.0f * lb.half[u] * (static_cast<float>(a) + 0.5f) / static_cast<float>(su);
                            l[w] = -lb.half[w] + 2.0f * lb.half[w] * (static_cast<float>(b) + 0.5f) / static_cast<float>(sw);
                            const glm::vec3 from = lb.center + lb.rot * l + n * 0.02f;
                            if (tracer.Inside(from, 0.003f)) continue;
                            for (int k = 0; k < 32 && k < rays; ++k) {
                                const glm::vec3& h   = hemisphere[static_cast<size_t>(k * rays / std::min(rays, 32))];
                                const glm::vec3  dir = t1 * h.x + t2 * h.y + n * h.z;
                                Hit              hit;
                                ++mine;
                                if (!tracer.Closest(from, dir, 400.0f, hit) || !tracer.Box(hit.box).plain) continue;
                                const size_t owner = static_cast<size_t>(hit.box) * 6 + static_cast<size_t>(hit.face);
                                if (stamp[owner] == mark) continue;
                                stamp[owner] = mark;
                                for (int q = light.litStart[owner]; q < light.litStart[owner + 1]; ++q) consider(light.lit[static_cast<size_t>(q)]);
                            }
                        }
                    }
                }
            }
            mineSpent[0] += since(clock);
            glow.assign(static_cast<size_t>(W * H), glm::vec3(0.0f));
            bounce.assign(static_cast<size_t>(W * H), glm::vec3(0.0f));
            seen.assign(static_cast<size_t>(W * H), 0);
            points.assign(static_cast<size_t>(W * H), glm::vec3(0.0f));
            apart.assign(static_cast<size_t>(W * H), 0);
            out.nearest.assign(static_cast<size_t>(W * H), 1e30f);
            const bool keepSeen = place.refine > 1;
            out.words           = keepSeen ? (lighters.size() + 31) / 32 : 0;
            out.seen.assign(static_cast<size_t>(W * H) * out.words, 0);
            out.distant.assign(keepSeen ? static_cast<size_t>(W * H) : 0, glm::vec3(0.0f));
            out.outer.assign(keepSeen ? static_cast<size_t>(W * H) : 0, glm::vec3(0.0f));
            out.holes.assign(keepSeen ? static_cast<size_t>(W * H) : 0, glm::vec3(0.0f));
            out.outerShare.assign(keepSeen ? static_cast<size_t>(W * H) : 0, 0.0f);
            out.reach = 2.5f * std::max(2.0f * lb.half[u] / static_cast<float>(W), 2.0f * lb.half[w] / static_cast<float>(H));
            // The lighters near the face (within four texels of it): their light bends too much
            // across a texel to be read between texels, and the small texels work it out.
            out.nearby.assign(out.words, 0);
            out.nearbyList.clear();
            if (keepSeen) {
                const glm::vec3 centre = lb.center + lb.rot * (ln * lb.half[axis]);
                const float     reach  = 4.0f * std::max(2.0f * lb.half[u] / static_cast<float>(W), 2.0f * lb.half[w] / static_cast<float>(H));
                for (size_t q = 0; q < lighters.size(); ++q) {
                    const glm::vec3 to = lighters[q]->pos - centre;
                    const float     a = std::max(std::abs(glm::dot(to, t1)) - lb.half[u], 0.0f), b = std::max(std::abs(glm::dot(to, t2)) - lb.half[w], 0.0f), c = glm::dot(to, n);
                    if (a * a + b * b + c * c >= reach * reach) continue;
                    out.nearby[q / 32] |= uint64_t(1) << (2 * (q % 32));
                    out.nearbyList.push_back(static_cast<int>(q));
                }
            }
            int valid = 0;
            for (int j = 0; j < H; ++j) {
                for (int i = 0; i < W; ++i) {
                    const glm::vec3 l  = f.Local(i, W, j, H);
                    const float     du = 0.6f * lb.half[u] / static_cast<float>(W), dw = 0.6f * lb.half[w] / static_cast<float>(H);
                    glm::vec3       p(0.0f), from(0.0f);
                    if (!lookFrom(f, l, du, dw, p, from)) continue;
                    const size_t at = static_cast<size_t>(j * W + i);
                    seen[at]        = 1;
                    points[at]      = from;
                    ++valid;
                    mineSpent[4] += since(clock);
                    glow[at] = keepSeen ? glowAt(lighters, p, from, n, mine, &out.seen[at * out.words], &out.distant[at], out.nearby.data()) : glowAt(lighters, p, from, n, mine);
                    mineSpent[1] += since(clock);
                    // The sky through the holes in the walls, patch by patch, as much of each as is
                    // seen past what stands between (in the room or beyond the hole: four rays
                    // across the patch, else its shadow on the floor comes in steps, one a patch);
                    // looked at from where the texel's rays start, which do not count it again.
                    glm::vec3 skyIn(0.0f);
                    for (const SkyFace& sp : light.sky.patches) {
                        if (glm::dot(sp.n, from - sp.c) <= 0.0f) continue;  // on the hole's far side
                        const glm::vec3 to = sp.c - from;
                        const float     d  = glm::length(to);
                        if (d < 1e-4f || glm::dot(n, to) <= 0.0f) continue;
                        const float share = RectIrradiance(from, n, sp.c, sp.eu, sp.ew);
                        if (share < 1e-6f) continue;
                        float open = 0.0f;
                        for (const float a : {-0.5f, 0.5f}) {
                            for (const float c : {-0.5f, 0.5f}) {
                                const glm::vec3 s = sp.c + sp.eu * a + sp.ew * c - from;
                                if (glm::dot(n, s) <= 0.0f) continue;
                                ++mine;
                                if (!tracer.Blocked(from, glm::normalize(s), 400.0f, false)) open += 0.25f;
                            }
                        }
                        skyIn += place.sky.Radiance(to / d) * (share * open);
                    }
                    mineSpent[2] += since(clock);
                    // What the surfaces round it send (rayLight).
                    const float     turn = Hash01(static_cast<uint32_t>(ji) * 7919U + static_cast<uint32_t>(at)) * 6.2831853f, ct = std::cos(turn), st = std::sin(turn);
                    glm::vec3       sum(0.0f), outer(0.0f);
                    float           nearest = 1e30f;
                    int             outers  = 0;
                    for (const glm::vec3& h : hemisphere) {
                        const glm::vec3 dir = t1 * (h.x * ct - h.y * st) + t2 * (h.x * st + h.y * ct) + n * h.z;
                        Hit             hit;
                        ++mine;
                        glm::vec3 got(0.0f);
                        bool      close = false;
                        if (!tracer.Closest(from, dir, 400.0f, hit)) {
                            if (!LeavesBy(light.sky.faces, from, dir)) got = place.sky.Radiance(dir);
                        } else {
                            nearest = std::min(nearest, hit.t);
                            got     = rayLight(place, light, from, dir, hit, mine);
                            close   = hit.t < out.reach;
                        }
                        sum += got;
                        if (keepSeen && !close) outer += got, ++outers;
                    }
                    out.nearest[at] = nearest;
                    bounce[at]      = sum * (3.14159265f / static_cast<float>(rays)) + skyIn;
                    if (keepSeen) {
                        out.outer[at]      = outer * (3.14159265f / static_cast<float>(rays));
                        out.outerShare[at] = static_cast<float>(outers) / static_cast<float>(rays);
                        out.holes[at]      = skyIn;
                    }
                    mineSpent[3] += since(clock);
                }
            }
            out.open = seen;
            // Whether two points of the face are in one room: one sees the other, or does by a
            // step to one side (round the foot of a pillar, the end of a wall). A wall that
            // crosses the whole face parts them; a thing that stands on it does not.
            const float span = 1.5f * std::max(2.0f * lb.half[u] / static_cast<float>(W), 2.0f * lb.half[w] / static_cast<float>(H));
            auto clear = [&](const glm::vec3& a, const glm::vec3& b) {
                const glm::vec3 d    = b - a;
                const float     dist = glm::length(d);
                ++mine;
                return dist < 1e-4f || !tracer.Blocked(a, d / dist, dist, true);
            };
            auto together = [&](const glm::vec3& a, const glm::vec3& b) {
                if (clear(a, b)) return true;
                glm::vec3   side = glm::cross(n, b - a);
                const float len  = glm::length(side);
                if (len < 1e-6f) return false;
                side *= span / len;
                for (float s : {-1.0f, 1.0f}) {
                    const glm::vec3 a2 = a + side * s, b2 = b + side * s;
                    if (tracer.Inside(a2, 0.001f) || tracer.Inside(b2, 0.001f)) continue;
                    if (clear(a, a2) && clear(a2, b2) && clear(b2, b)) return true;
                }
                return false;
            };
            texels += W * H;
            unseen += W * H - valid;
            // A texel nobody sees takes its neighbours' light: the picture reads between texels,
            // and the dark of a wall's inside must not come out at its foot.
            if (valid == 0) {
                for (int j = 0; j < H; ++j) {
                    for (int i = 0; i < W; ++i) {
                        const glm::vec3 p = lb.center + lb.rot * f.Local(i, W, j, H);
                        if (place.probes && place.probes->Covers(p)) bounce[static_cast<size_t>(j * W + i)] = IrradianceTraced(tracer, *place.probes, p, n);
                    }
                }
            } else {
                for (int pass = 0; pass < W + H && valid < W * H; ++pass) {
                    now = seen;
                    for (int j = 0; j < H; ++j) {
                        for (int i = 0; i < W; ++i) {
                            const size_t at = static_cast<size_t>(j * W + i);
                            if (seen[at]) continue;
                            // Their mean: under the foot of a pillar the floor's light goes on as
                            // it does round it. Unless a wall parts them (a texel inside a thin
                            // wall has a lit room on one side and a dark one on the other): then
                            // the darkest, so that what is read between it and the dark side's
                            // texels is dark.
                            size_t    from[4];
                            int       count = 0;
                            const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                            for (const auto& d : nb) {
                                const int ii = i + d[0], jj = j + d[1];
                                if (ii < 0 || jj < 0 || ii >= W || jj >= H || !seen[static_cast<size_t>(jj * W + ii)]) continue;
                                from[count++] = static_cast<size_t>(jj * W + ii);
                            }
                            if (count == 0) continue;
                            bool walled = false;
                            for (int a = 0; a < count && !walled; ++a) {
                                for (int b = a + 1; b < count && !walled; ++b) {
                                    if (points[from[a]] == glm::vec3(0.0f) || points[from[b]] == glm::vec3(0.0f)) continue;
                                    walled = !together(points[from[a]], points[from[b]]);
                                }
                            }
                            glm::vec3 g(0.0f), b(0.0f);
                            float     least = 1e30f;
                            for (int a = 0; a < count; ++a) {
                                const float l = Luma(glow[from[a]] + bounce[from[a]]);
                                if (walled && l >= least) continue;
                                least = l;
                                g     = walled ? glow[from[a]] : g + glow[from[a]] / static_cast<float>(count);
                                b     = walled ? bounce[from[a]] : b + bounce[from[a]] / static_cast<float>(count);
                            }
                            glow[at]   = g;
                            bounce[at] = b;
                            now[at]    = 1;
                            ++valid;
                        }
                    }
                    seen = now;
                }
            }
            // Where a wall stands between a texel and the next (a partition across a floor): the
            // two are not evened with each other, and both then hold the darker of their lights.
            // The picture is read between texels: read across the wall it would put the lit
            // room's light on the dark room's floor. A band of the lit side by the wall comes
            // out a little dark for it; nothing ever comes out lit that is not.
            for (int j = 0; j < H; ++j) {
                for (int i = 0; i < W; ++i) {
                    const size_t at = static_cast<size_t>(j * W + i);
                    if (points[at] == glm::vec3(0.0f)) continue;
                    for (int way = 0; way < 2; ++way) {
                        const int ii = i + (way == 0 ? 1 : 0), jj = j + (way == 1 ? 1 : 0);
                        if (ii >= W || jj >= H) continue;
                        const size_t to = static_cast<size_t>(jj * W + ii);
                        if (points[to] == glm::vec3(0.0f)) continue;
                        if (!together(points[at], points[to])) apart[at] |= static_cast<uint8_t>(1 << way);
                    }
                }
            }
            auto parted = [&](int i, int j, int ii, int jj) {  // (i, j) and a texel beside it
                if (ii < 0 || jj < 0 || ii >= W || jj >= H) return true;
                if (ii != i) return (apart[static_cast<size_t>(j * W + std::min(i, ii))] & 1) != 0;
                return (apart[static_cast<size_t>(std::min(j, jj) * W + i)] & 2) != 0;
            };
            // The bounced light was gathered with a few rays a texel and is even by nature: each
            // texel is evened with the four beside it, three times over (what glows and what the
            // sun and the lamps light was added up exactly and is left sharp).
            blurred = bounce;
            for (int pass = 0; pass < 3; ++pass) {
                const std::vector<glm::vec3> before = blurred;
                for (int j = 0; j < H; ++j) {
                    for (int i = 0; i < W; ++i) {
                        glm::vec3 sum    = 2.0f * before[static_cast<size_t>(j * W + i)];
                        float     weight = 2.0f;
                        const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                        for (const auto& d : nb) {
                            const int ii = i + d[0], jj = j + d[1];
                            if (parted(i, j, ii, jj)) continue;
                            sum += before[static_cast<size_t>(jj * W + ii)];
                            weight += 1.0f;
                        }
                        blurred[static_cast<size_t>(j * W + i)] = sum / weight;
                    }
                }
            }
            // The bounce's parts kept for the small texels, evened out alike, from the texels
            // seen only (the others are never read from).
            const auto evenSeen = [&](auto& v) {
                for (int pass = 0; pass < 3; ++pass) {
                    const auto before = v;
                    for (int j = 0; j < H; ++j) {
                        for (int i = 0; i < W; ++i) {
                            const size_t at = static_cast<size_t>(j * W + i);
                            if (!out.open[at]) continue;
                            auto      sum    = 2.0f * before[at];
                            float     weight = 2.0f;
                            const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                            for (const auto& d : nb) {
                                const int ii = i + d[0], jj = j + d[1];
                                if (parted(i, j, ii, jj) || !out.open[static_cast<size_t>(jj * W + ii)]) continue;
                                sum += before[static_cast<size_t>(jj * W + ii)];
                                weight += 1.0f;
                            }
                            v[at] = sum / weight;
                        }
                    }
                }
            };
            if (keepSeen) {
                evenSeen(out.outer);
                evenSeen(out.outerShare);
                evenSeen(out.holes);
            }
            for (int pass = 0; pass < 2; ++pass) {
                for (int j = 0; j < H; ++j) {
                    for (int i = 0; i < W; ++i) {
                        const size_t at = static_cast<size_t>(j * W + i);
                        for (int way = 0; way < 2; ++way) {
                            if (!(apart[at] & (1 << way))) continue;
                            const size_t to = static_cast<size_t>((j + (way == 1 ? 1 : 0)) * W + i + (way == 0 ? 1 : 0));
                            const size_t dark = Luma(glow[at] + blurred[at]) <= Luma(glow[to] + blurred[to]) ? at : to, lit = dark == at ? to : at;
                            glow[lit]    = glow[dark];
                            blurred[lit] = blurred[dark];
                        }
                    }
                }
            }
            // Made finer where there is detail the texels would blur (detailOf).
            const int refine = std::clamp(place.refine, 1, 8);
            if (refine > 1 && valid > 0) {
                const float reach = std::max(2.0f * lb.half[u] / static_cast<float>(W), 2.0f * lb.half[w] / static_cast<float>(H));
                out.detail        = detailOf(glow, out.open, out.nearest, apart, W, H, reach);
                for (const uint8_t d : out.detail) out.k = d ? refine : out.k;
            }
            if (out.k == 1) {
                std::vector<uint64_t>().swap(out.seen);
                std::vector<glm::vec3>().swap(out.distant);
                std::vector<glm::vec3>().swap(out.outer);
                std::vector<glm::vec3>().swap(out.holes);
                std::vector<float>().swap(out.outerShare);
            }
            mineSpent[4] += since(clock);
        }
        traced += mine;
        for (int k = 0; k < 5; ++k) spent[k] += mineSpent[k];
    };
    const int                count = threads > 0 ? threads : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (int t = 1; t < count; ++t) pool.emplace_back(bake);
    bake();
    for (std::thread& t : pool) t.join();
    pool.clear();

    // Their places in the map: tallest first, in rows, each with a texel of margin all round (the
    // texel beside a chart's edge repeats the edge, so that reading between texels at the edge
    // of a face takes nothing from the next chart).
    std::vector<size_t> order(jobs.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        const int ha = jobs[a].h * baked[a].k, hb = jobs[b].h * baked[b].k, wa = jobs[a].w * baked[a].k, wb = jobs[b].w * baked[b].k;
        return ha != hb ? ha > hb : wa > wb;
    });
    size_t area = 0;
    int    widest = 0;
    for (const size_t ji : order) {
        const int w = jobs[ji].w * baked[ji].k, h = jobs[ji].h * baked[ji].k;
        area += static_cast<size_t>(w + 2) * static_cast<size_t>(h + 2);
        widest = std::max(widest, w + 2);
    }
    lm.width = 64;
    while (lm.width < widest || static_cast<size_t>(lm.width) * static_cast<size_t>(lm.width) < area + area / 6) lm.width *= 2;
    {
        int x = 0, y = 0, row = 0;
        for (const size_t ji : order) {
            const int w = jobs[ji].w * baked[ji].k, h = jobs[ji].h * baked[ji].k;
            if (x + w + 2 > lm.width) {
                x = 0;
                y += row;
                row = 0;
            }
            lm.charts[jobs[ji].box * 6 + static_cast<size_t>(jobs[ji].face)] = {x + 1, y + 1, w, h};
            x += w + 2;
            row = std::max(row, h + 2);
        }
        lm.height = y + row;
    }
    lm.rgb.assign(static_cast<size_t>(lm.width) * static_cast<size_t>(lm.height) * 3, 0.0f);

    // The finer faces: each texel split k x k. The bounced light (and the sky's, which rides with
    // it) is even by nature and is read between the face's texels as the picture would; what
    // glows is worked out again for each small texel. A small texel nobody sees takes the darkest
    // of those beside it.
    std::atomic<int> fineFaces{0}, fineTexels{0}, fineWorked{0};
    next = 0;
    auto finer = [&]() {
        long long              mineSpent[5] = {0, 0, 0, 0, 0};
        size_t                 mine = 0;
        std::vector<glm::vec3> glowF, bounceF, pointsF;
        std::vector<uint8_t>   work, seenF, nowF, apartF;
        for (;;) {
            const size_t ji = next.fetch_add(1);
            if (ji >= jobs.size()) break;
            Baked& b = baked[ji];
            if (b.k <= 1) continue;
            Clock::time_point clock = Clock::now();
            const Job&        job   = jobs[ji];
            const LevelBox&   lb    = level.boxes[job.box];
            const Frame       f     = frameOf(job);
            const int         W = job.w, H = job.h, k = b.k, FW = W * k, FH = H * k;
            glowF.assign(static_cast<size_t>(FW * FH), glm::vec3(0.0f));
            bounceF.assign(static_cast<size_t>(FW * FH), glm::vec3(0.0f));
            pointsF.assign(static_cast<size_t>(FW * FH), glm::vec3(0.0f));
            work.assign(static_cast<size_t>(FW * FH), 0);
            seenF.assign(static_cast<size_t>(FW * FH), 1);
            apartF.assign(static_cast<size_t>(FW * FH), 0);
            bool walls = false;
            for (int fj = 0; fj < FH; ++fj) {
                for (int fi = 0; fi < FW; ++fi) {
                    // The coarse texels round it, as the picture reads between them.
                    const float  cx = std::clamp((static_cast<float>(fi) + 0.5f) / static_cast<float>(k) - 0.5f, 0.0f, static_cast<float>(W - 1));
                    const float  cy = std::clamp((static_cast<float>(fj) + 0.5f) / static_cast<float>(k) - 0.5f, 0.0f, static_cast<float>(H - 1));
                    const int    x0 = std::min(static_cast<int>(cx), W - 1), y0 = std::min(static_cast<int>(cy), H - 1);
                    const int    x1 = std::min(x0 + 1, W - 1), y1 = std::min(y0 + 1, H - 1);
                    const float  tx = cx - static_cast<float>(x0), ty = cy - static_cast<float>(y0);
                    const size_t c[4] = {static_cast<size_t>(y0 * W + x0), static_cast<size_t>(y0 * W + x1), static_cast<size_t>(y1 * W + x0), static_cast<size_t>(y1 * W + x1)};
                    const float  wt[4] = {(1.0f - tx) * (1.0f - ty), tx * (1.0f - ty), (1.0f - tx) * ty, tx * ty};
                    const size_t at = static_cast<size_t>(fj * FW + fi);
                    glm::vec3    g(0.0f), bo(0.0f);
                    bool         nearWall = false;
                    for (int q = 0; q < 4; ++q) {
                        g += wt[q] * b.glow[c[q]];
                        bo += wt[q] * b.blurred[c[q]];
                        nearWall = nearWall || b.apart[c[q]] != 0;
                    }
                    walls       = walls || nearWall;
                    bounceF[at] = bo;
                    glowF[at]   = g;
                    work[at]    = nearWall ? 1 : 0;
                    // What glows, at every small texel: a patch the coarse texels round it all saw
                    // (or all did not) needs no ray, so only the edges of shadows are traced.
                    const glm::vec3 l  = f.Local(fi, FW, fj, FH);
                    const float     du = 0.6f * lb.half[f.u] / static_cast<float>(FW), dw = 0.6f * lb.half[f.w] / static_cast<float>(FH);
                    glm::vec3       p(0.0f), from(0.0f);
                    if (!lookFrom(f, l, du, dw, p, from)) {
                        seenF[at] = 0;
                        continue;
                    }
                    pointsF[at] = from;
                    mineSpent[4] += since(clock);
                    size_t          use[4];
                    float           uw[4];
                    const int       count = roundOf(b, c, wt, W, H, cx, cy, use, uw);
                    glowF[at]             = glowFine(b, p, from, f.n, use, uw, count, mine);
                    mineSpent[1] += since(clock);
                    ++fineWorked;
                    // The bounce, near something (a coarse texel round it met a thing within
                    // reach): the rays that meet a thing within reach worked out, the
                    // rest read between the coarse texels' and scaled by how many of this small
                    // texel's rays go past reach.
                    bool close = false;
                    for (int q = 0; q < 4; ++q) close = close || b.nearest[c[q]] < b.reach;
                    if (!close || count == 0) continue;
                    const LightmapPlace& place = places[static_cast<size_t>(job.place)];
                    const PlaceLight&    light = lights[static_cast<size_t>(job.place)];
                    const float turn = Hash01(static_cast<uint32_t>(ji) * 7919U + 0x9E3779B9U + static_cast<uint32_t>(at)) * 6.2831853f, ct = std::cos(turn), st = std::sin(turn);
                    glm::vec3   inner(0.0f), outerI(0.0f), holesI(0.0f);
                    float       shareI = 0.0f;
                    int         outers = 0, used = 0;
                    for (size_t r = 0; r < hemisphere.size(); r += 2, ++used) {  // every other way: the small texels are evened out after
                        const glm::vec3& h   = hemisphere[r];
                        const glm::vec3  dir = f.t1 * (h.x * ct - h.y * st) + f.t2 * (h.x * st + h.y * ct) + f.n * h.z;
                        Hit              hit;
                        ++mine;
                        if (!tracer.Closest(from, dir, b.reach, hit)) {
                            ++outers;
                            continue;
                        }
                        inner += rayLight(place, light, from, dir, hit, mine);
                    }
                    for (int q = 0; q < count; ++q) {
                        outerI += uw[q] * b.outer[use[q]];
                        holesI += uw[q] * b.holes[use[q]];
                        shareI += uw[q] * b.outerShare[use[q]];
                    }
                    const float share = static_cast<float>(outers) / static_cast<float>(used);
                    bounceF[at]       = inner * (3.14159265f / static_cast<float>(used)) + holesI + outerI * (shareI > 1e-3f ? std::min(share / shareI, 2.0f) : 1.0f);
                    mineSpent[3] += since(clock);
                }
            }
            // The bounce evened out as the coarse texels' was, three times over, not across a
            // wall the coarse texels saw.
            {
                const auto parted = [&](int fi, int fj, int fi2, int fj2) {
                    const int ci = fi / k, cj = fj / k, ci2 = fi2 / k, cj2 = fj2 / k;
                    if (ci == ci2 && cj == cj2) return false;
                    if (ci != ci2) return (b.apart[static_cast<size_t>(cj * W + std::min(ci, ci2))] & 1) != 0;
                    return (b.apart[static_cast<size_t>(std::min(cj, cj2) * W + ci)] & 2) != 0;
                };
                for (int pass = 0; pass < 3; ++pass) {
                    const std::vector<glm::vec3> before = bounceF;
                    for (int fj = 0; fj < FH; ++fj) {
                        for (int fi = 0; fi < FW; ++fi) {
                            glm::vec3 sum    = 2.0f * before[static_cast<size_t>(fj * FW + fi)];
                            float     weight = 2.0f;
                            const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                            for (const auto& d : nb) {
                                const int ii = fi + d[0], jj = fj + d[1];
                                if (ii < 0 || jj < 0 || ii >= FW || jj >= FH || parted(fi, fj, ii, jj)) continue;
                                sum += before[static_cast<size_t>(jj * FW + ii)];
                                weight += 1.0f;
                            }
                            bounceF[static_cast<size_t>(fj * FW + fi)] = sum / weight;
                        }
                    }
                }
            }
            // A small texel nobody sees: the darkest of its neighbours', what glows and what bounced.
            for (int pass = 0; pass < 2 * k; ++pass) {
                nowF      = seenF;
                bool left = false;
                for (int fj = 0; fj < FH; ++fj) {
                    for (int fi = 0; fi < FW; ++fi) {
                        const size_t at = static_cast<size_t>(fj * FW + fi);
                        if (seenF[at]) continue;
                        float     least = 1e30f;
                        size_t    best  = at;
                        const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
                        for (const auto& d : nb) {
                            const int ii = fi + d[0], jj = fj + d[1];
                            if (ii < 0 || jj < 0 || ii >= FW || jj >= FH) continue;
                            const size_t to = static_cast<size_t>(jj * FW + ii);
                            if (!seenF[to]) continue;
                            const float l = Luma(glowF[to] + bounceF[to]);
                            if (l < least) least = l, best = to;
                        }
                        if (best == at) {
                            left = true;
                            continue;
                        }
                        glowF[at]   = glowF[best];
                        bounceF[at] = glm::min(bounceF[at], bounceF[best]);
                        nowF[at]    = 1;
                    }
                }
                seenF = nowF;
                if (!left) break;
            }
            // A wall across the face: small texels on either side of it hold the darker light.
            if (walls) {
                const float span = 1.5f * std::max(2.0f * lb.half[f.u] / static_cast<float>(FW), 2.0f * lb.half[f.w] / static_cast<float>(FH));
                auto        clear = [&](const glm::vec3& a, const glm::vec3& c) {
                    const glm::vec3 d    = c - a;
                    const float     dist = glm::length(d);
                    ++mine;
                    return dist < 1e-4f || !tracer.Blocked(a, d / dist, dist, true);
                };
                auto together = [&](const glm::vec3& a, const glm::vec3& c) {
                    if (clear(a, c)) return true;
                    glm::vec3   side = glm::cross(f.n, c - a);
                    const float len  = glm::length(side);
                    if (len < 1e-6f) return false;
                    side *= span / len;
                    for (float s : {-1.0f, 1.0f}) {
                        const glm::vec3 a2 = a + side * s, c2 = c + side * s;
                        if (tracer.Inside(a2, 0.001f) || tracer.Inside(c2, 0.001f)) continue;
                        if (clear(a, a2) && clear(a2, c2) && clear(c2, c)) return true;
                    }
                    return false;
                };
                for (int fj = 0; fj < FH; ++fj) {
                    for (int fi = 0; fi < FW; ++fi) {
                        const size_t at = static_cast<size_t>(fj * FW + fi);
                        if (!work[at] || pointsF[at] == glm::vec3(0.0f)) continue;
                        for (int way = 0; way < 2; ++way) {
                            const int ii = fi + (way == 0 ? 1 : 0), jj = fj + (way == 1 ? 1 : 0);
                            if (ii >= FW || jj >= FH) continue;
                            const size_t to = static_cast<size_t>(jj * FW + ii);
                            if (!work[to] || pointsF[to] == glm::vec3(0.0f)) continue;
                            if (!together(pointsF[at], pointsF[to])) apartF[at] |= static_cast<uint8_t>(1 << way);
                        }
                    }
                }
                for (int pass = 0; pass < 2; ++pass) {
                    for (int fj = 0; fj < FH; ++fj) {
                        for (int fi = 0; fi < FW; ++fi) {
                            const size_t at = static_cast<size_t>(fj * FW + fi);
                            for (int way = 0; way < 2; ++way) {
                                if (!(apartF[at] & (1 << way))) continue;
                                const size_t to   = static_cast<size_t>((fj + (way == 1 ? 1 : 0)) * FW + fi + (way == 0 ? 1 : 0));
                                const size_t dark = Luma(glowF[at] + bounceF[at]) <= Luma(glowF[to] + bounceF[to]) ? at : to, lit = dark == at ? to : at;
                                glowF[lit]   = glowF[dark];
                                bounceF[lit] = bounceF[dark];
                            }
                        }
                    }
                }
            }
            const Lightmap::Chart& c = lm.charts[job.box * 6 + static_cast<size_t>(job.face)];
            for (int j = -1; j <= FH; ++j) {
                for (int i = -1; i <= FW; ++i) {
                    const size_t    at  = static_cast<size_t>(std::clamp(j, 0, FH - 1) * FW + std::clamp(i, 0, FW - 1));
                    const int       part = places[static_cast<size_t>(job.place)].part;
                    const glm::vec3 e    = (part == 2 ? glm::vec3(0.0f) : glowF[at]) + (part == 1 ? glm::vec3(0.0f) : bounceF[at]);
                    float*          dst = &lm.rgb[(static_cast<size_t>(c.y + j) * static_cast<size_t>(lm.width) + static_cast<size_t>(c.x + i)) * 3];
                    dst[0] = e.r, dst[1] = e.g, dst[2] = e.b;
                }
            }
            ++fineFaces;
            fineTexels += FW * FH;
            mineSpent[4] += since(clock);
        }
        traced += mine;
        for (int q = 0; q < 5; ++q) spent[q] += mineSpent[q];
    };
    for (int t = 1; t < count; ++t) pool.emplace_back(finer);
    finer();
    for (std::thread& t : pool) t.join();
    // The faces kept at the place's texel.
    for (size_t ji = 0; ji < jobs.size(); ++ji) {
        const Baked& b = baked[ji];
        if (b.k > 1) continue;
        const Job&             job = jobs[ji];
        const int              W = job.w, H = job.h;
        const Lightmap::Chart& c = lm.charts[job.box * 6 + static_cast<size_t>(job.face)];
        for (int j = -1; j <= H; ++j) {
            for (int i = -1; i <= W; ++i) {
                const size_t    at  = static_cast<size_t>(std::clamp(j, 0, H - 1) * W + std::clamp(i, 0, W - 1));
                const int       part = places[static_cast<size_t>(job.place)].part;
                const glm::vec3 e    = (part == 2 ? glm::vec3(0.0f) : b.glow[at]) + (part == 1 ? glm::vec3(0.0f) : b.blurred[at]);
                float*          dst = &lm.rgb[(static_cast<size_t>(c.y + j) * static_cast<size_t>(lm.width) + static_cast<size_t>(c.x + i)) * 3];
                dst[0] = e.r, dst[1] = e.g, dst[2] = e.b;
            }
        }
    }
    lm.texels          = texels.load();
    lm.unseen          = unseen.load();
    lm.rays            = traced.load();
    lm.fineFaces       = fineFaces.load();
    lm.fineTexels      = fineTexels.load();
    lm.fineWorked      = fineWorked.load();
    lm.seconds         = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
    lm.lightersSeconds = static_cast<float>(spent[0].load()) * 1e-9f;
    lm.glowSeconds     = static_cast<float>(spent[1].load()) * 1e-9f;
    lm.skySeconds      = static_cast<float>(spent[2].load()) * 1e-9f;
    lm.bounceSeconds   = static_cast<float>(spent[3].load()) * 1e-9f;
    lm.restSeconds     = static_cast<float>(spent[4].load()) * 1e-9f;
    return lm;
}

}  // namespace loco