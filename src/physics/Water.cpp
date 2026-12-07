#include "physics/Water.h"

#include <LinearMath/btConvexHullComputer.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

namespace loco {

namespace {

// Drag: a bluff face meeting the water square on (a plate across a flow: about 1.1); the water
// dragged along a face it slides past (rough, small bodies: well above a long smooth hull's 0.003);
// and a part that goes as the speed itself, which is what takes a small bob out (the waves a
// floating thing makes as it moves up and down carry its motion away).
constexpr float kPressureDrag = 1.05f, kSkinDrag = 0.012f, kWaveDamping = 0.30f;  // -, -, m/s
// The gaps of a hollow body pass water as an orifice does: 0.6 of sqrt(2 g h) times their area.
constexpr float kOrifice = 0.6f;
// A point going down through the surface faster than this throws water up.
constexpr float kSplashSpeed = 1.2f;
// Added mass: the water a body has to push out of its way moves with it, as if it weighed more
// (half the water it puts aside for a sphere; about so for the blunt things here).
constexpr float kAddedMass = 0.5f;

struct Plane {
    glm::vec3 n{0.0f};
    float     d = 0.0f;
};

void Bounds(const ShapeDesc& s, glm::vec3& lo, glm::vec3& hi) {
    switch (s.type) {
        case ShapeDesc::Box:
        case ShapeDesc::Cylinder: lo = -s.half, hi = s.half; break;
        case ShapeDesc::Sphere: lo = glm::vec3(-s.radius), hi = glm::vec3(s.radius); break;
        case ShapeDesc::Capsule: hi = glm::vec3(s.radius, s.radius + 0.5f * s.height, s.radius), lo = -hi; break;
        case ShapeDesc::Hull: {
            lo = glm::vec3(1e9f), hi = glm::vec3(-1e9f);
            for (const glm::vec3& p : s.points) lo = glm::min(lo, p), hi = glm::max(hi, p);
            if (s.points.empty()) lo = hi = glm::vec3(0.0f);
            break;
        }
        default: lo = hi = glm::vec3(0.0f); break;
    }
}

bool Inside(const ShapeDesc& s, const std::vector<Plane>& planes, const glm::vec3& p) {
    switch (s.type) {
        case ShapeDesc::Box: return std::abs(p.x) <= s.half.x && std::abs(p.y) <= s.half.y && std::abs(p.z) <= s.half.z;
        case ShapeDesc::Sphere: return glm::dot(p, p) <= s.radius * s.radius;
        case ShapeDesc::Capsule: {
            const float y = std::clamp(p.y, -0.5f * s.height, 0.5f * s.height);
            return glm::length(p - glm::vec3(0.0f, y, 0.0f)) <= s.radius;
        }
        case ShapeDesc::Cylinder: return p.x * p.x + p.z * p.z <= s.half.x * s.half.x && std::abs(p.y) <= s.half.y;
        case ShapeDesc::Hull:
            for (const Plane& q : planes) {
                if (glm::dot(q.n, p) > q.d + 1e-5f) return false;
            }
            return !planes.empty();
        default: return false;
    }
}

// The volume where it is known exactly (below 0: count it).
float ExactVolume(const ShapeDesc& s) {
    switch (s.type) {
        case ShapeDesc::Box: return 8.0f * s.half.x * s.half.y * s.half.z;
        case ShapeDesc::Sphere: return 4.0f / 3.0f * kPi * s.radius * s.radius * s.radius;
        case ShapeDesc::Capsule: return kPi * s.radius * s.radius * s.height + 4.0f / 3.0f * kPi * s.radius * s.radius * s.radius;
        case ShapeDesc::Cylinder: return kPi * s.half.x * s.half.x * 2.0f * s.half.y;
        default: return -1.0f;
    }
}

// Points spread evenly over a sphere's directions (a Fibonacci spiral), the upper half only if asked.
std::vector<glm::vec3> Directions(int n, bool upper) {
    std::vector<glm::vec3> d;
    const float            golden = kPi * (3.0f - std::sqrt(5.0f));
    for (int i = 0; i < n; ++i) {
        const float y = upper ? 1.0f - (static_cast<float>(i) + 0.5f) / static_cast<float>(n) : 1.0f - 2.0f * (static_cast<float>(i) + 0.5f) / static_cast<float>(n);
        const float r = std::sqrt(std::max(0.0f, 1.0f - y * y)), a = golden * static_cast<float>(i);
        d.push_back({r * std::cos(a), y, r * std::sin(a)});
    }
    return d;
}

// A triangle of a hull's skin, cut in four until its pieces are small enough.
void SkinTriangle(std::vector<Water::Patch>& skin, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec3& n, float most, int depth) {
    const float area = 0.5f * glm::length(glm::cross(b - a, c - a));
    if (area < 1e-6f) return;
    if (area > most && depth < 6) {
        const glm::vec3 ab = 0.5f * (a + b), bc = 0.5f * (b + c), ca = 0.5f * (c + a);
        SkinTriangle(skin, a, ab, ca, n, most, depth + 1), SkinTriangle(skin, ab, b, bc, n, most, depth + 1);
        SkinTriangle(skin, ca, bc, c, n, most, depth + 1), SkinTriangle(skin, ab, bc, ca, n, most, depth + 1);
        return;
    }
    Water::Patch p;
    p.p = (a + b + c) / 3.0f, p.n = n, p.a = area, p.h = std::sqrt(area);
    skin.push_back(p);
}

}  // namespace

float Water::MakeCells(const ShapeDesc& s, std::vector<Cell>& cells, std::vector<Patch>& skin) {
    cells.clear(), skin.clear();
    if (s.type == ShapeDesc::Heightfield || s.type == ShapeDesc::TriangleMesh || s.type == ShapeDesc::Compound) return 0.0f;
    glm::vec3 lo, hi;
    Bounds(s, lo, hi);
    const glm::vec3 ext = hi - lo;
    if (ext.x <= 0.0f || ext.y <= 0.0f || ext.z <= 0.0f) return 0.0f;
    // A hull's faces (Bullet's hull of its points): what is inside, and its skin.
    std::vector<Plane> planes;
    if (s.type == ShapeDesc::Hull) {
        btConvexHullComputer hc;
        hc.compute(&s.points[0].x, sizeof(glm::vec3), static_cast<int>(s.points.size()), 0.0f, 0.0f);
        glm::vec3 mid{0.0f};
        for (int i = 0; i < hc.vertices.size(); ++i) mid += glm::vec3(hc.vertices[i].x(), hc.vertices[i].y(), hc.vertices[i].z());
        mid /= static_cast<float>(std::max(1, hc.vertices.size()));
        float total = 0.0f;
        std::vector<std::vector<glm::vec3>> faces;
        for (int f = 0; f < hc.faces.size(); ++f) {
            std::vector<glm::vec3>             poly;
            const btConvexHullComputer::Edge* first = &hc.edges[hc.faces[f]];
            const btConvexHullComputer::Edge* e     = first;
            do {
                const btVector3& v = hc.vertices[e->getSourceVertex()];
                poly.push_back({v.x(), v.y(), v.z()});
                e = e->getNextEdgeOfFace();
            } while (e != first && poly.size() < 64);
            if (poly.size() < 3) continue;
            glm::vec3 n{0.0f};
            for (size_t i = 1; i + 1 < poly.size(); ++i) n += glm::cross(poly[i] - poly[0], poly[i + 1] - poly[0]);
            if (glm::length(n) < 1e-9f) continue;
            total += 0.5f * glm::length(n);
            n = glm::normalize(n);
            if (glm::dot(n, poly[0] - mid) < 0.0f) n = -n, std::reverse(poly.begin(), poly.end());
            planes.push_back({n, glm::dot(n, poly[0])});
            faces.push_back(std::move(poly));
        }
        const float most = std::max(total / 80.0f, 0.01f);
        for (const auto& poly : faces) {
            const glm::vec3 n = glm::normalize(glm::cross(poly[1] - poly[0], poly[2] - poly[0]));
            for (size_t i = 1; i + 1 < poly.size(); ++i) SkinTriangle(skin, poly[0], poly[i], poly[i + 1], n, most, 0);
        }
    }
    // The volume: a grid of about a hundred cells over the shape's box, each measured by 27 points
    // inside it, kept with the share of it that is inside the shape and that share's middle. Never
    // fewer than three across any side: a plank on its edge has to feel which way it leans.
    const float c = std::cbrt(ext.x * ext.y * ext.z / 100.0f);
    const int   nx = std::clamp(static_cast<int>(std::round(ext.x / c)), 3, 10), ny = std::clamp(static_cast<int>(std::round(ext.y / c)), 3, 10),
              nz = std::clamp(static_cast<int>(std::round(ext.z / c)), 3, 10);
    const glm::vec3 cell = ext / glm::vec3(static_cast<float>(nx), static_cast<float>(ny), static_cast<float>(nz));
    const float     cellV = cell.x * cell.y * cell.z;
    float           counted = 0.0f;
    for (int k = 0; k < nz; ++k)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) {
                const glm::vec3 c0 = lo + cell * glm::vec3(static_cast<float>(i), static_cast<float>(j), static_cast<float>(k));
                glm::vec3       sum{0.0f};
                int             in = 0;
                for (int c2 = 0; c2 < 3; ++c2)
                    for (int b2 = 0; b2 < 3; ++b2)
                        for (int a2 = 0; a2 < 3; ++a2) {
                            const glm::vec3 p = c0 + cell * (glm::vec3(static_cast<float>(a2), static_cast<float>(b2), static_cast<float>(c2)) + 0.5f) / 3.0f;
                            if (Inside(s, planes, p)) sum += p, ++in;
                        }
                if (in == 0) continue;
                Cell q;
                q.p = sum / static_cast<float>(in);
                q.v = cellV * static_cast<float>(in) / 27.0f;
                q.h = cell.y, q.size = cell;
                counted += q.v;
                cells.push_back(q);
            }
    const float exact = ExactVolume(s);
    if (exact > 0.0f && counted > 0.0f) {
        for (Cell& q : cells) q.v *= exact / counted;
        counted = exact;
    }
    // The skin of the shapes Bullet makes from numbers.
    auto add = [&](const glm::vec3& p, const glm::vec3& n, float a) {
        Patch q;
        q.p = p, q.n = n, q.a = a, q.h = std::sqrt(a);
        skin.push_back(q);
    };
    switch (s.type) {
        case ShapeDesc::Box: {
            const int n[3] = {nx, ny, nz};
            for (int axis = 0; axis < 3; ++axis) {
                const int   u = (axis + 1) % 3, v = (axis + 2) % 3;
                const float a = (2.0f * s.half[u]) * (2.0f * s.half[v]) / static_cast<float>(n[u] * n[v]);
                for (int side = -1; side <= 1; side += 2)
                    for (int iu = 0; iu < n[u]; ++iu)
                        for (int iv = 0; iv < n[v]; ++iv) {
                            glm::vec3 p{0.0f}, nn{0.0f};
                            p[axis] = static_cast<float>(side) * s.half[axis], nn[axis] = static_cast<float>(side);
                            p[u]    = -s.half[u] + (static_cast<float>(iu) + 0.5f) * 2.0f * s.half[u] / static_cast<float>(n[u]);
                            p[v]    = -s.half[v] + (static_cast<float>(iv) + 0.5f) * 2.0f * s.half[v] / static_cast<float>(n[v]);
                            add(p, nn, a);
                        }
            }
            break;
        }
        case ShapeDesc::Sphere: {
            const int n = 48;
            for (const glm::vec3& d : Directions(n, false)) add(d * s.radius, d, 4.0f * kPi * s.radius * s.radius / static_cast<float>(n));
            break;
        }
        case ShapeDesc::Capsule:
        case ShapeDesc::Cylinder: {
            const bool  cap = s.type == ShapeDesc::Capsule;
            const float r = cap ? s.radius : s.half.x, H = cap ? s.height : 2.0f * s.half.y;
            const int   rings = std::max(1, static_cast<int>(std::round(H / std::max(r, 0.01f)))), around = 8;
            for (int i = 0; i < rings && H > 0.0f; ++i)
                for (int j = 0; j < around; ++j) {
                    const float y = -0.5f * H + H * (static_cast<float>(i) + 0.5f) / static_cast<float>(rings), a = 2.0f * kPi * static_cast<float>(j) / static_cast<float>(around);
                    const glm::vec3 d{std::cos(a), 0.0f, std::sin(a)};
                    add(d * r + glm::vec3(0.0f, y, 0.0f), d, 2.0f * kPi * r * H / static_cast<float>(rings * around));
                }
            for (int end = -1; end <= 1; end += 2) {
                const glm::vec3 top{0.0f, 0.5f * H * static_cast<float>(end), 0.0f};
                if (cap) {
                    for (glm::vec3 d : Directions(16, true)) {
                        d.y *= static_cast<float>(end);
                        add(top + d * r, d, 2.0f * kPi * r * r / 16.0f);
                    }
                } else {
                    const glm::vec3 n{0.0f, static_cast<float>(end), 0.0f};
                    add(top, n, kPi * r * r / 7.0f);
                    for (int j = 0; j < 6; ++j) {
                        const float a = 2.0f * kPi * static_cast<float>(j) / 6.0f;
                        add(top + glm::vec3(std::cos(a), 0.0f, std::sin(a)) * (0.65f * r), n, kPi * r * r / 7.0f);
                    }
                }
            }
            break;
        }
        default: break;
    }
    return counted;
}

Water::Water(PhysicsWorld& physics) : physics_(physics) {}
Water::~Water() {
    if (physics_.GetWater() == this) physics_.SetWater(nullptr);
}

se::OceanWaves Swell(const WaterVolume& v, float gravity) {
    se::OceanWaves o;
    o.waves    = v.waves;
    o.level    = v.level;
    o.chop     = v.chop;
    o.gravity  = gravity;
    o.foamFold = v.foamFold;
    o.min = v.min, o.max = v.max;
    o.floor = v.floor;
    o.Shape();  // what its floor does to the waves near the shore
    return o;
}

void WindWaves(WaterVolume& v, float speed, glm::vec2 way, uint32_t seed) {
    const se::OceanWaves o = se::OceanWaves::FromWind(speed, way, seed);
    v.waves = o.waves, v.chop = o.chop, v.foamFold = o.foamFold;
}

int Water::Add(const WaterVolume& v) {
    volumes_.push_back(v);
    // What floats feels the highest waves only; the short low ones on them are drawn, and would cost
    // here at every point of every body for a few centimetres.
    swells_.push_back(Swell(v, Gravity()).Felt(kFeltWaves));
    return static_cast<int>(volumes_.size()) - 1;
}
void Water::Clear() {
    volumes_.clear(), swells_.clear(), splashes_.clear();
}

float Water::Gravity() const { return std::abs(physics_.Gravity()); }

int Water::VolumeAt(float x, float z) const {
    for (size_t i = 0; i < volumes_.size(); ++i) {
        const WaterVolume& v = volumes_[i];
        if (x >= v.min.x && x <= v.max.x && z >= v.min.y && z <= v.max.y) return static_cast<int>(i);
    }
    return -1;
}

// The surface over one body's ground plan: worked out exactly at the points of a small grid over it
// (where its water rests and how high it stands, how fast it rises there, how the water moves at a
// few depths), bilinear in between. The waves are several times longer than the grid's steps, so
// this is as good as the sums at each of the body's many cells and faces, at a few of them. Made
// afresh every few substeps and carried on in between by how fast the surface rises and falls (a
// few milliseconds of a swell: well under a millimetre off).
struct SurfaceGrid {
    static constexpr int   kMax = 8, kLayers = 3;
    static constexpr float kDepths[kLayers] = {0.0f, 1.0f, 3.0f};  // m under the surface (deeper: as at 3 m)
    static constexpr float kMargin = 0.15f;                          // m round the body (it moves on between)
    const se::OceanWaves* o = nullptr;
    float     t = -1e9f, step = 1.0f, age = 0.0f;
    glm::vec2 lo{0.0f};
    int       nx = 0, nz = 0;
    bool      coarse = false;
    float     h[kMax * kMax], rise[kMax * kMax];
    glm::vec3 flow[kMax * kMax][kLayers];

    // `coarse`: one point only, in the middle (the surface flat there, rising and falling with it), a
    // stopgap till its turn (a body just come, or gone off it: many at once cost no more than a few
    // in a substep).
    void Build(const se::OceanWaves& ocean, float time, glm::vec2 a, glm::vec2 b, bool coarse = false) {
        o = &ocean, t = time, age = 0.0f, this->coarse = coarse;
        a -= kMargin, b += kMargin;
        // The steps: a sixth of the shortest wave that carries much (the short low ones are off by
        // millimetres between the points), a metre at most, and no more than kMax points a side.
        float most = 0.0f, shortest = 1e9f;
        const size_t n = std::min(ocean.waves.size(), static_cast<size_t>(se::OceanWaves::kMaxWaves));
        for (size_t i = 0; i < n; ++i) most = std::max(most, std::abs(ocean.waves[i].height));
        for (size_t i = 0; i < n; ++i)
            if (std::abs(ocean.waves[i].height) >= 0.3f * most) shortest = std::min(shortest, ocean.waves[i].length);
        const glm::vec2 size = glm::max(b - a, glm::vec2(1e-3f));
        if (coarse) {
            nx = nz = 2, step = std::max(size.x, size.y), lo = 0.5f * (a + b - step);
            h[0]    = o->Sample(0.5f * (a + b), t, kDepths, kLayers, flow[0]);
            rise[0] = flow[0][0].y;
            for (int k : {1, kMax, kMax + 1}) {
                h[k] = h[0], rise[k] = rise[0];
                for (int l = 0; l < kLayers; ++l) flow[k][l] = flow[0][l];
            }
            return;
        }
        step = std::max(std::max(size.x, size.y) / (kMax - 1), std::min(1.0f, shortest / 6.0f));
        nx = std::clamp(static_cast<int>(std::ceil(size.x / step)) + 1, 2, kMax);
        nz = std::clamp(static_cast<int>(std::ceil(size.y / step)) + 1, 2, kMax);
        lo = 0.5f * (a + b) - 0.5f * step * glm::vec2(nx - 1, nz - 1);
        for (int j = 0; j < nz; ++j)
            for (int i = 0; i < nx; ++i) {
                const int k = j * kMax + i;
                h[k]    = o->Sample(lo + step * glm::vec2(i, j), t, kDepths, kLayers, flow[k]);
                rise[k] = flow[k][0].y;
            }
    }
    // Whether it is over all of a ground plan from a to b.
    bool Covers(glm::vec2 a, glm::vec2 b) const {
        return o && a.x >= lo.x && a.y >= lo.y && b.x <= lo.x + step * (nx - 1) && b.y <= lo.y + step * (nz - 1);
    }
    // The waves' own motion of the water at (x, z), `depth` m under the surface.
    glm::vec3 Flow(float x, float z, float depth) const {
        const float fx = std::clamp((x - lo.x) / step, 0.0f, nx - 1.001f), fz = std::clamp((z - lo.y) / step, 0.0f, nz - 1.001f);
        const int   i = static_cast<int>(fx), j = static_cast<int>(fz);
        const float u = fx - i, v = fz - j;
        const int   k = j * kMax + i;
        const float d = std::clamp(depth, 0.0f, kDepths[kLayers - 1]);
        int         l = 0;
        while (l < kLayers - 2 && d > kDepths[l + 1]) ++l;
        const float a = (d - kDepths[l]) / (kDepths[l + 1] - kDepths[l]);
        auto at = [&](int c) { return glm::mix(flow[c][l], flow[c][l + 1], a); };
        return glm::mix(glm::mix(at(k), at(k + 1), u), glm::mix(at(k + kMax), at(k + kMax + 1), u), v);
    }
    float At(float x, float z) const {
        const float fx = std::clamp((x - lo.x) / step, 0.0f, nx - 1.001f), fz = std::clamp((z - lo.y) / step, 0.0f, nz - 1.001f);
        const int   i = static_cast<int>(fx), j = static_cast<int>(fz);
        const float u = fx - i, v = fz - j;
        const int   k = j * kMax + i;
        auto at = [&](int c) { return h[c] + rise[c] * age; };
        return glm::mix(glm::mix(at(k), at(k + 1), u), glm::mix(at(k + kMax), at(k + kMax + 1), u), v);
    }
};

void Water::Wave(const WaterVolume& v, float x, float z, float& height, glm::vec3* flowTop, float depth, glm::vec3* flow) const {
    // Gerstner waves (se::OceanWaves, as drawn): the water over (x, z) is from a little way off,
    // going round; it moves as it goes round, less the deeper (e^-kz).
    const se::OceanWaves& o = swells_[static_cast<size_t>(&v - volumes_.data())];
    if (!flow) {
        height = o.Height({x, z}, time_);
    } else {
        height = o.Sample({x, z}, time_, &depth, 1, flow);
        *flow += glm::vec3(v.current.x, 0.0f, v.current.y);
    }
    (void)flowTop;
}

bool Water::Surface(float x, float z, float& height) const {
    const int i = VolumeAt(x, z);
    if (i < 0) return false;
    Wave(volumes_[static_cast<size_t>(i)], x, z, height, nullptr, 0.0f, nullptr);
    return true;
}

float Water::Depth(const glm::vec3& p) const {
    float h = 0.0f;
    return Surface(p.x, p.z, h) ? h - p.y : -1e9f;
}

glm::vec3 Water::Flow(const glm::vec3& p) const {
    const int i = VolumeAt(p.x, p.z);
    if (i < 0) return glm::vec3(0.0f);
    float     h = 0.0f;
    glm::vec3 f{0.0f};
    Wave(volumes_[static_cast<size_t>(i)], p.x, p.z, h, nullptr, 0.0f, nullptr);
    Wave(volumes_[static_cast<size_t>(i)], p.x, p.z, h, nullptr, h - p.y, &f);
    return f;
}

void Water::SetBody(int id, const WaterBodyParams& p) {
    Body& b       = bodies_[id];
    b.params      = p;
    b.own         = true;
    b.ownSerial   = physics_.Serial(id);
    b.serial      = 0;  // measured again at the next substep
}

const WaterState* Water::State(int id) const {
    auto it = bodies_.find(id);
    return it != bodies_.end() && it->second.serial == physics_.Serial(id) ? &it->second.state : nullptr;
}

void Water::Prepare(int id, Body& b) {
    const uint32_t serial = physics_.Serial(id);
    const BodyTag  tag    = physics_.Tag(id);
    const float    mass   = physics_.Mass(id);
    // Its own settings stay with it when only its shape changed (a car crushed in a crash).
    const bool keep = b.own && (b.ownSerial == serial || (b.mass == mass && b.kind == static_cast<int>(tag.kind) && b.owner == tag.owner));
    std::vector<float> inside = b.inside;
    if (!keep) b.params = WaterBodyParams{}, b.own = false, inside.clear();
    b.serial = serial, b.ownSerial = serial, b.mass = mass, b.kind = static_cast<int>(tag.kind), b.owner = tag.owner;
    b.volume = MakeCells(physics_.Shape(id), b.cells, b.skin);
    b.skinArea = 0.0f;
    for (const Patch& p : b.skin) b.skinArea += p.a;
    b.lowY = 1e9f, b.highY = -1e9f;
    for (const Cell& c : b.cells) b.lowY = std::min(b.lowY, c.p.y - 0.5f * c.h), b.highY = std::max(b.highY, c.p.y + 0.5f * c.h);
    // What it puts aside: by its kind unless it was told. A person is about as dense as sea water
    // (a little less with a breath in), steel 7.8 t/m^3, a car's panels and trim 2.5 on the whole.
    float displaced = b.params.displaced;
    if (displaced < 0.0f) {
        switch (tag.kind) {
            case BodyKind::RagdollBone: displaced = mass / 985.0f; break;
            case BodyKind::Debris: displaced = mass / 7800.0f; break;
            case BodyKind::VehiclePart: displaced = mass / 2500.0f; break;
            default: displaced = b.volume; break;
        }
    }
    b.share = b.volume > 0.0f ? displaced / b.volume : 0.0f;
    if (b.params.hollow > 0.0f || !b.params.rooms.empty()) b.share = 1.0f;  // (a hollow body puts aside its whole shape; the water let in weighs it down)
    for (Cell& c : b.cells) {
        c.room = 0, c.water = 0.0f;
        for (size_t r = 0; r < b.params.rooms.size(); ++r) {
            const WaterRoom& R = b.params.rooms[r];
            if (glm::all(glm::greaterThanEqual(c.p, R.min)) && glm::all(glm::lessThanEqual(c.p, R.max))) {
                c.room = static_cast<int>(r) + 1;
                break;
            }
        }
    }
    // What had come in stays in (now spread over the new shape's cells, from the bottom).
    inside.resize(1 + b.params.rooms.size(), 0.0f);
    b.inside = std::move(inside);
    b.state  = WaterState{};
    b.state.volume = b.volume;
}

void Water::Tick(float dt) {
    const auto t0 = std::chrono::steady_clock::now();
    time_ += dt;
    ++tick_;
    stats_ = Stats{};
    touches_.clear();
    if (volumes_.empty() || dt <= 0.0f) return;
    const float g = Gravity();
    for (int id : physics_.Movers()) {
        if (!physics_.Valid(id) || physics_.IsKinematic(id) || physics_.Mass(id) <= 0.0f) continue;
        glm::vec3 lo, hi;
        if (!physics_.Aabb(id, lo, hi)) continue;
        ++stats_.bodies;
        const glm::vec3 mid = 0.5f * (lo + hi);
        const int       vi  = VolumeAt(mid.x, mid.z);
        auto            it  = bodies_.find(id);
        float           top = -1e9f;
        if (vi >= 0) {
            const WaterVolume& V = volumes_[static_cast<size_t>(vi)];
            // (The most the waves there reach, with the set-up and the waves grown near a shore; the
            // water from a little way off can be over it: 10 cm more.)
            top = V.level + swells_[static_cast<size_t>(vi)].ReachAt({mid.x, mid.z}) + 0.1f;
        }
        if (vi < 0 || lo.y > top + 0.02f) {
            // Clear of the water: nothing to do but forget the surface it was under.
            if (it != bodies_.end()) {
                Body& b = it->second;
                if (b.state.wet > 0.0f || b.state.depth > -1e8f) {
                    b.state.wet = 0.0f, b.state.submerged = 0.0f, b.state.lift = b.state.drag = glm::vec3(0.0f);
                    b.state.depth = vi >= 0 ? top - lo.y : -1e9f;
                    for (Patch& p : b.skin) p.was = -1.0f;
                    b.splashed = false;
                }
                // A hollow body out of the water lets what came in run out of each room.
                for (size_t r = 0; r < b.inside.size(); ++r) {
                    const float gap = r == 0 ? b.params.gapArea : b.params.rooms[r - 1].gapArea;
                    if (b.inside[r] <= 0.0f || gap <= 0.0f) continue;
                    const float share = r == 0 ? b.params.hollow : b.params.rooms[r - 1].share;
                    float       cap   = 0.0f;
                    for (const Cell& c : b.cells) cap += c.room == static_cast<int>(r) ? c.v * share : 0.0f;
                    const float fill = (b.highY - b.lowY) * std::min(1.0f, b.inside[r] / std::max(cap, 1e-6f));
                    b.inside[r]      = std::max(0.0f, b.inside[r] - kOrifice * gap * std::sqrt(2.0f * g * fill) * dt);
                }
            }
            continue;
        }
        const WaterVolume& V = volumes_[static_cast<size_t>(vi)];
        Body&              b = bodies_[id];
        if (b.serial != physics_.Serial(id)) {
            const auto p0 = std::chrono::steady_clock::now();
            Prepare(id, b);
            stats_.prepMs += std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - p0).count();
        }
        if (b.cells.empty()) continue;
        // At rest on the bottom, all of it under: it stays asleep (the water's push is less than
        // its weight, or it would not be lying there).
        if (physics_.Asleep(id) && b.state.submerged > 0.999f && V.waves.empty() && glm::length(V.current) < 0.01f) continue;
        ++stats_.wet;
        // The surface over it (and the water's motion), from a small grid over it: made afresh every
        // kGridEvery substeps, each body on its own turn (no one substep does them all), or when it
        // has moved off it. A body just come has a coarse one first, even on its turn (many come at
        // once: a crate dropped in a heap).
        const se::OceanWaves& ocean = swells_[static_cast<size_t>(vi)];
        if (!b.grid) b.grid = std::make_shared<SurfaceGrid>();
        SurfaceGrid& grid = *b.grid;
        const bool   turn = (tick_ + static_cast<uint32_t>(id)) % kGridEvery == 0;
        const auto   g0   = std::chrono::steady_clock::now();
        if (turn && grid.o == &ocean) grid.Build(ocean, time_, glm::vec2(lo.x, lo.z), glm::vec2(hi.x, hi.z));
        else if (grid.o != &ocean || !grid.Covers({lo.x, lo.z}, {hi.x, hi.z}) || time_ < grid.t || time_ - grid.t > 1.5f * kGridEvery * dt)
            grid.Build(ocean, time_, glm::vec2(lo.x, lo.z), glm::vec2(hi.x, hi.z), true);
        if (grid.t == time_) stats_.points += grid.coarse ? 1 : grid.nx * grid.nz, stats_.gridMs += std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - g0).count();
        grid.age = time_ - grid.t;
        auto surfaceAt = [&](float x, float z) { return grid.At(x, z); };
        auto flowAt    = [&](float x, float z, float depth) { return glm::vec3(V.current.x, 0.0f, V.current.y) + grid.Flow(x, z, depth); };
        const Xform     pose = physics_.GetPose(id);
        const glm::vec3 com  = pose.pos, v = physics_.LinearVelocity(id), w = physics_.AngularVelocity(id);
        const float     mass = physics_.Mass(id), rho = V.density;
        // ---- The water let into a hollow body: in through the gaps as deep as they are under
        // the surface (less the water already inside), lying at the bottom of the hollow. ----
        // (How tall each cell stands as the body is turned now: a box's extent along the vertical.)
        const glm::vec3 up    = glm::abs(glm::conjugate(pose.rot) * glm::vec3(0.0f, 1.0f, 0.0f));
        const float     cellH = std::max(glm::dot(up, b.cells.front().size), 1e-4f);
        float lowest = 1e9f, lowestX = com.x, lowestZ = com.z;
        for (const Cell& c : b.cells) {
            const glm::vec3 p = com + pose.rot * c.p;
            if (p.y - 0.5f * cellH < lowest) lowest = p.y - 0.5f * cellH, lowestX = p.x, lowestZ = p.z;
        }
        const float surfLow = surfaceAt(lowestX, lowestZ);
        const bool hollow = b.params.hollow > 0.0f || !b.params.rooms.empty();
        auto       shareOf = [&](int r) { return r == 0 ? b.params.hollow : b.params.rooms[static_cast<size_t>(r - 1)].share; };
        auto       openOf  = [&](int r) { return r > 0 && b.params.rooms[static_cast<size_t>(r - 1)].open; };
        if (hollow) {
            b.inside.resize(1 + b.params.rooms.size(), 0.0f);
            for (Cell& c : b.cells) c.water = 0.0f;
            std::vector<std::pair<float, int>> order;
            for (int r = 0; r < static_cast<int>(b.inside.size()); ++r) {
                const float share = shareOf(r);
                if (openOf(r) || share <= 0.0f) continue;
                // Its cells, the lowest first, and its lowest point (where its gaps are).
                order.clear();
                float cap = 0.0f, low = 1e9f, lowX = com.x, lowZ = com.z;
                for (size_t i = 0; i < b.cells.size(); ++i) {
                    const Cell& c = b.cells[i];
                    if (c.room != r) continue;
                    const glm::vec3 p = com + pose.rot * c.p;
                    order.push_back({p.y, static_cast<int>(i)});
                    cap += c.v * share;
                    if (p.y - 0.5f * cellH < low) low = p.y - 0.5f * cellH, lowX = p.x, lowZ = p.z;
                }
                if (order.empty()) continue;
                // The water in it lies flat: the level that holds what is in it (each cell full up to
                // where the level crosses it).
                auto below = [&](float level) {
                    float sum = 0.0f;
                    for (const auto& o : order) sum += b.cells[static_cast<size_t>(o.second)].v * share * std::clamp((level - (o.first - 0.5f * cellH)) / cellH, 0.0f, 1.0f);
                    return sum;
                };
                auto levelFor = [&](float volume) {
                    float a0 = low, a1 = low;
                    for (const auto& o : order) a1 = std::max(a1, o.first + 0.5f * cellH);
                    if (volume <= 0.0f) return low;
                    for (int it = 0; it < 24; ++it) {
                        const float m = 0.5f * (a0 + a1);
                        (below(m) < volume ? a0 : a1) = m;
                    }
                    return 0.5f * (a0 + a1);
                };
                float& in = b.inside[static_cast<size_t>(r)];
                // The flow through its gaps: as fast as the water outside stands over that inside
                // (Torricelli); out, the other way.
                const float inLevel = levelFor(in);
                const float sLow    = surfaceAt(lowX, lowZ);
                const float gap  = r == 0 ? b.params.gapArea : b.params.rooms[static_cast<size_t>(r - 1)].gapArea;
                const float head = std::max(sLow - low, 0.0f) - (inLevel - low);  // > 0: the water outside stands higher
                const float q    = kOrifice * gap * std::sqrt(2.0f * g * std::abs(head)) * (head > 0.0f ? 1.0f : -1.0f);
                in               = std::clamp(in + q * dt, 0.0f, cap);
                const float now  = levelFor(in);
                for (const auto& o : order) {
                    Cell& c = b.cells[static_cast<size_t>(o.second)];
                    c.water = c.v * share * std::clamp((now - (o.first - 0.5f * cellH)) / cellH, 0.0f, 1.0f);
                }
            }
        }
        // ---- Held up: the weight of the water each cell puts aside, where the cell is. ----
        glm::vec3 lift{0.0f}, liftTurn{0.0f};
        float     under = 0.0f, openWater = 0.0f, pushed = 0.0f;
        for (const Cell& c : b.cells) {
            const glm::vec3 p = com + pose.rot * c.p;
            const float     s = surfaceAt(p.x, p.z);
            const float f = std::clamp((s - p.y) / cellH + 0.5f, 0.0f, 1.0f);
            under += c.v * f;
            // What it puts aside, less the water in it (an open cell is as full as it is under).
            float vol = c.v * b.share * f;
            pushed += vol;
            if (hollow) {
                const bool  open = openOf(c.room);
                const float in   = open ? c.v * shareOf(c.room) * f : c.water;
                if (open) openWater += in;
                vol -= in;
            }
            if (vol == 0.0f) continue;
            // (pushed at the middle of the part under: lower in the cell the less of it is under)
            const glm::vec3 F{0.0f, rho * g * vol, 0.0f};
            const glm::vec3 at = p - glm::vec3(0.0f, 0.5f * (1.0f - f) * cellH, 0.0f);
            lift += F, liftTurn += glm::cross(at - com, F);
        }
        stats_.samples += static_cast<int>(b.cells.size() + b.skin.size());
        // ---- Slowed: the water pushing on the faces that move into it, and dragging on those that
        // slide past it. Each point's speed is the body's there, less the water's own. ----
        glm::vec3 drag{0.0f}, dragTurn{0.0f};
        float     splashArea = 0.0f, splashSpeed = 0.0f;
        glm::vec3 splashAt{0.0f};
        for (Patch& q : b.skin) {
            const glm::vec3 p = com + pose.rot * q.p, n = pose.rot * q.n;
            const float     s = surfaceAt(p.x, p.z);
            const float depth = s - p.y;
            const float f     = std::clamp(depth / q.h + 0.5f, 0.0f, 1.0f);
            const glm::vec3 pv = v + glm::cross(w, p - com);
            if (q.was < 0.0f && depth >= 0.0f && pv.y < -kSplashSpeed) {
                splashArea += q.a, splashSpeed += q.a * -pv.y, splashAt += q.a * glm::vec3(p.x, s, p.z);
            }
            q.was = depth;
            // At the surface: a source of ripples (moving through the water, as the water does not).
            if (const float dip = 1.0f - std::abs(depth) / std::max(q.h, 0.2f); dip > 0.0f)
                touches_.push_back({glm::vec3(p.x, s, p.z), pv - glm::vec3(V.current.x, 0.0f, V.current.y), q.a, dip});
            if (f <= 0.0f) continue;
            const glm::vec3 u  = pv - flowAt(p.x, p.z, depth);
            const float     un = glm::dot(u, n);
            const glm::vec3 ut = u - un * n;
            // The waves a face makes as it moves up and down through the surface carry its energy away
            // (the bob's own damping, both ways): only at the surface, none deep down.
            const float     atTop = std::max(0.0f, 1.0f - std::abs(depth) / std::max(q.h, 0.25f));
            glm::vec3       F     = -rho * kWaveDamping * q.a * atTop * un * n;
            if (un > 0.0f) F -= 0.5f * rho * kPressureDrag * b.params.drag * q.a * f * un * un * n;
            F -= 0.5f * rho * kSkinDrag * q.a * f * glm::length(ut) * ut;
            drag += F, dragTurn += glm::cross(p - com, F);
        }
        // The drag can only take out the motion there is: never turn it the other way in a substep.
        {
            const float     sc  = surfaceAt(com.x, com.z);
            const glm::vec3 rel = v - flowAt(com.x, com.z, sc - com.y);
            const float     most = mass * glm::length(rel) / dt;
            if (glm::length(drag) > most && glm::length(drag) > 0.0f) drag *= most / glm::length(drag);
            const glm::vec3 I    = physics_.LocalInertia(id);
            const float     inertia = (I.x + I.y + I.z) / 3.0f;
            const float     size    = std::max(0.05f, 0.5f * glm::length(hi - lo));
            const float     turnMost = inertia * (glm::length(w) + glm::length(rel) / size) / dt;
            if (inertia > 0.0f && glm::length(dragTurn) > turnMost) dragTurn *= turnMost / glm::length(dragTurn);
        }
        const bool moving = glm::length(v) > 0.03f || glm::length(w) > 0.05f || !V.waves.empty() || glm::length(V.current) > 0.01f;
        const bool afloat = under > 0.0f && under < b.volume * 0.999f;
        // With the water it drags along, the body is heavier to move, not to hold up: what the water
        // and its weight do to it go into (mass + added) instead of its mass alone. (A light crate
        // comes up at about a g, not five; a car under goes down slowly.)
        const float     k    = mass / (mass + kAddedMass * rho * pushed);
        const glm::vec3 grav = glm::vec3(0.0f, physics_.Gravity(), 0.0f) * mass;
        physics_.ApplyImpulses(id, (k * (lift + drag + grav) - grav) * dt, k * (liftTurn + dragTurn) * dt, afloat || moving);
        // What is going on, for the game and the tests.
        WaterState& st = b.state;
        st.volume      = b.volume;
        st.submerged   = b.volume > 0.0f ? under / b.volume : 0.0f;
        st.flooded     = openWater;
        for (float in : b.inside) st.flooded += in;
        st.depth       = surfLow - lowest;
        st.surface     = surfaceAt(com.x, com.z);
        st.lift = lift, st.drag = drag;
        st.wet  = under > 0.0f ? st.wet + dt : 0.0f;
        // One splash each time it goes in: the faces that meet the water first throw it up; a body
        // bobbing in it, or going on under, throws up no more until it has been out again.
        if (under <= 0.0f) b.splashed = false;
        else if (splashArea > 0.0f && !b.splashed) splashes_.push_back({splashAt / splashArea, splashSpeed / splashArea, splashArea, mass, id}), b.splashed = true;
    }
    stats_.ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

std::vector<WaterSplash> Water::TakeSplashes() {
    // One per body: what its substeps found, put together.
    std::vector<WaterSplash> out;
    for (const WaterSplash& s : splashes_) {
        auto it = std::find_if(out.begin(), out.end(), [&](const WaterSplash& o) { return o.body == s.body; });
        if (it == out.end()) {
            out.push_back(s);
            continue;
        }
        const float a = it->area + s.area;
        it->point     = (it->point * it->area + s.point * s.area) / a;
        it->speed     = std::max(it->speed, s.speed);
        it->area      = a;
    }
    splashes_.clear();
    return out;
}

}  // namespace loco
