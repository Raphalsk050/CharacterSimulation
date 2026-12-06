#include "world/Breakables.h"

#include <algorithm>
#include <cmath>
#include <deque>

#include "physics/PhysicsWorld.h"

namespace loco {

namespace {

// The part of a convex outline where dot(q - m, n) <= 0.
std::vector<glm::vec2> ClipHalf(const std::vector<glm::vec2>& poly, const glm::vec2& m, const glm::vec2& n) {
    std::vector<glm::vec2> out;
    const size_t           k = poly.size();
    out.reserve(k + 1);
    for (size_t i = 0; i < k; ++i) {
        const glm::vec2 a = poly[i], b = poly[(i + 1) % k];
        const float     da = glm::dot(a - m, n), db = glm::dot(b - m, n);
        if (da <= 0.0f) out.push_back(a);
        if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f)) out.push_back(a + (b - a) * (da / (da - db)));
    }
    return out;
}

// Drops corners that lie on top of the one before (cuts through a corner make them).
void Tidy(std::vector<glm::vec2>& poly) {
    std::vector<glm::vec2> out;
    for (const glm::vec2& p : poly) {
        if (out.empty() || glm::distance(out.back(), p) > 1e-5f) out.push_back(p);
    }
    while (out.size() > 1 && glm::distance(out.front(), out.back()) <= 1e-5f) out.pop_back();
    poly.swap(out);
}

float Density(PanelKind k) { return k == PanelKind::Glass ? 2500.0f : k == PanelKind::Wood ? 550.0f : 650.0f; }

// Two outlines touch along an edge (a stretch of one edge lies on one of the other's, a millimetre
// or more of it).
bool Touch(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b) {
    for (size_t i = 0; i < a.size(); ++i) {
        const glm::vec2 p = a[i], q = a[(i + 1) % a.size()];
        const glm::vec2 d = q - p;
        const float     len = glm::length(d);
        if (len < 1e-4f) continue;
        const glm::vec2 u = d / len, n(-u.y, u.x);
        for (size_t j = 0; j < b.size(); ++j) {
            const glm::vec2 r = b[j], s = b[(j + 1) % b.size()];
            if (std::abs(glm::dot(r - p, n)) > 5e-4f || std::abs(glm::dot(s - p, n)) > 5e-4f) continue;
            const float t0 = glm::dot(r - p, u), t1 = glm::dot(s - p, u);
            const float lo = std::max(std::min(t0, t1), 0.0f), hi = std::min(std::max(t0, t1), len);
            if (hi - lo > 1e-3f) return true;
        }
    }
    return false;
}

// The outline lies along one of the panel's held edges (a millimetre or more of it).
bool OnHeldEdge(const std::vector<glm::vec2>& poly, const LevelPanel& panel) {
    const float hx = panel.size.x * 0.5f, hy = panel.size.y * 0.5f;
    for (size_t i = 0; i < poly.size(); ++i) {
        const glm::vec2 p = poly[i], q = poly[(i + 1) % poly.size()];
        const float     eps = 5e-4f;
        if ((panel.held & 1) && std::abs(p.x + hx) < eps && std::abs(q.x + hx) < eps && std::abs(p.y - q.y) > 1e-3f) return true;
        if ((panel.held & 2) && std::abs(p.x - hx) < eps && std::abs(q.x - hx) < eps && std::abs(p.y - q.y) > 1e-3f) return true;
        if ((panel.held & 4) && std::abs(p.y + hy) < eps && std::abs(q.y + hy) < eps && std::abs(p.x - q.x) > 1e-3f) return true;
        if ((panel.held & 8) && std::abs(p.y - hy) < eps && std::abs(q.y - hy) < eps && std::abs(p.x - q.x) > 1e-3f) return true;
    }
    return false;
}

}  // namespace

float OutlineArea(const std::vector<glm::vec2>& poly) {
    float a = 0.0f;
    for (size_t i = 0; i < poly.size(); ++i) {
        const glm::vec2 p = poly[i], q = poly[(i + 1) % poly.size()];
        a += p.x * q.y - q.x * p.y;
    }
    return std::abs(a) * 0.5f;
}

glm::vec2 OutlineMiddle(const std::vector<glm::vec2>& poly) {
    float     a = 0.0f;
    glm::vec2 c(0.0f), mean(0.0f);
    for (size_t i = 0; i < poly.size(); ++i) {
        const glm::vec2 p = poly[i], q = poly[(i + 1) % poly.size()];
        const float     w = p.x * q.y - q.x * p.y;
        a += w;
        c += (p + q) * w;
        mean += p;
    }
    if (std::abs(a) < 1e-12f) return poly.empty() ? glm::vec2(0.0f) : mean / static_cast<float>(poly.size());
    return c / (3.0f * a);
}

bool InsideOutline(const std::vector<glm::vec2>& poly, const glm::vec2& p) {
    if (poly.size() < 3) return false;
    bool pos = false, neg = false;
    for (size_t i = 0; i < poly.size(); ++i) {
        const glm::vec2 a = poly[i], b = poly[(i + 1) % poly.size()];
        const float     c = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        pos = pos || c > 1e-9f;
        neg = neg || c < -1e-9f;
    }
    return !(pos && neg);
}

std::vector<std::vector<glm::vec2>> CellsOf(const std::vector<glm::vec2>& outline, const std::vector<glm::vec2>& seeds, const glm::vec2& grain, float stretch) {
    const glm::vec2 g = glm::length(grain) > 1e-6f ? glm::normalize(grain) : glm::vec2(1.0f, 0.0f), c(-g.y, g.x);
    const float     k = std::max(stretch, 1e-3f);
    // Into a plane where the grain is k times shorter (the cells there are plain Voronoi cells).
    auto in  = [&](const glm::vec2& q) { return glm::vec2(glm::dot(q, g) / k, glm::dot(q, c)); };
    auto out = [&](const glm::vec2& u) { return g * (u.x * k) + c * u.y; };
    std::vector<glm::vec2> shape, at;
    for (const glm::vec2& q : outline) shape.push_back(in(q));
    for (const glm::vec2& s : seeds) at.push_back(in(s));
    std::vector<std::vector<glm::vec2>> cells;
    for (size_t i = 0; i < at.size(); ++i) {
        std::vector<glm::vec2> cell = shape;
        for (size_t j = 0; j < at.size() && cell.size() >= 3; ++j) {
            if (j == i) continue;
            const glm::vec2 n = at[j] - at[i];
            if (glm::dot(n, n) < 1e-12f) continue;
            cell = ClipHalf(cell, 0.5f * (at[i] + at[j]), n);
        }
        Tidy(cell);
        if (cell.size() < 3) continue;
        for (glm::vec2& q : cell) q = out(q);
        if (OutlineArea(cell) < 1e-8f) continue;
        cells.push_back(std::move(cell));
    }
    return cells;
}

// ------------------------------------------------------------------------------------------

float Breakables::Rand() {
    rng_ ^= rng_ << 13, rng_ ^= rng_ >> 17, rng_ ^= rng_ << 5;
    return static_cast<float>(rng_ & 0xFFFFFFu) / static_cast<float>(0x1000000);
}

float Breakables::Strength(int panel) const {
    if (panel < 0 || panel >= static_cast<int>(panels_.size())) return 0.0f;
    const LevelPanel& p = panels_[static_cast<size_t>(panel)];
    if (p.strength >= 0.0f) return p.strength;
    // Glass: the first round. A board of pine 25 mm thick: four or five pistol rounds through it (each
    // leaves some 90 J), or one load of buckshot. A sheet of plywood: about as many.
    return p.kind == PanelKind::Glass ? 1.0f : p.kind == PanelKind::Wood ? 420.0f : 260.0f;
}

Xform Breakables::PanelPose(int panel) const {
    const LevelPanel& p = panels_[static_cast<size_t>(panel)];
    return {p.center, p.rot};
}

int Breakables::FindPanel(const std::string& name) const {
    for (size_t i = 0; i < panels_.size(); ++i) {
        if (panels_[i].name == name) return static_cast<int>(i);
    }
    return -1;
}

Xform Breakables::PoseOf(const Piece& piece, const PhysicsWorld& world) const {
    if (piece.body >= 0 && world.Valid(piece.body)) return world.GetPose(piece.body);
    return PanelPose(piece.panel) * Xform{glm::vec3(piece.middle, 0.0f), kQuatIdentity};
}

void Breakables::Clear() {
    panels_.clear();
    damage_.clear();
    pieces_.clear();
    byBody_.clear();
    breaks_.clear();
    ++version_;
}

void Breakables::Build(const std::vector<LevelPanel>& panels, PhysicsWorld& world) {
    Clear();
    rng_    = 20261205u;
    panels_ = panels;
    damage_.assign(panels_.size(), 0.0f);
    for (size_t i = 0; i < panels_.size(); ++i) {
        const float hx = panels_[i].size.x * 0.5f, hy = panels_[i].size.y * 0.5f;
        AddPiece(static_cast<int>(i), {{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}}, false, world, glm::vec3(0.0f), glm::vec3(0.0f), glm::vec3(0.0f));
    }
}

int Breakables::AddPiece(int panel, const std::vector<glm::vec2>& outline, bool loose, PhysicsWorld& world, const glm::vec3& push, const glm::vec3& at, const glm::vec3& spin) {
    const LevelPanel& p = panels_[static_cast<size_t>(panel)];
    Piece             pc;
    pc.serial = ++serial_;
    pc.panel  = panel;
    pc.middle = OutlineMiddle(outline);
    for (const glm::vec2& q : outline) pc.outline.push_back(q - pc.middle);
    pc.area  = OutlineArea(outline);
    pc.loose = loose;
    // A slab with this outline, as thick as the panel. Bullet keeps a margin round a hull: the
    // points are set in by it, so that the slab is as thick as it is drawn.
    ShapeDesc s;
    s.type         = ShapeDesc::Hull;
    s.margin       = std::min(0.004f, p.thickness * 0.25f);
    const float hz = std::max(p.thickness * 0.5f - s.margin, p.thickness * 0.15f);
    for (const glm::vec2& q : pc.outline) s.points.push_back({q.x, q.y, hz}), s.points.push_back({q.x, q.y, -hz});
    const Xform pose = PanelPose(panel) * Xform{glm::vec3(pc.middle, 0.0f), kQuatIdentity};
    if (!loose) {
        pc.body = world.AddBody(s, pose, 0.0f, Layer::Static, Layer::All, {BodyKind::World, -1, -1, true}, 0.7f, 0.05f);
    } else {
        const float mass = std::max(pc.area * p.thickness * Density(p.kind), 0.004f);
        pc.body          = world.AddBody(s, pose, mass, Layer::Prop, Layer::Static | Layer::Prop | Layer::Vehicle, {BodyKind::Debris, -1, -1}, 0.65f, p.kind == PanelKind::Glass ? 0.05f : 0.15f);
        world.SetDamping(pc.body, 0.05f, 0.3f);
        world.SetVelocity(pc.body, push, spin);
        (void)at;
    }
    pieces_.push_back(std::move(pc));
    byBody_[pieces_.back().body] = static_cast<int>(pieces_.size()) - 1;
    ++version_;
    return static_cast<int>(pieces_.size()) - 1;
}

void Breakables::Reindex() {
    byBody_.clear();
    for (size_t i = 0; i < pieces_.size(); ++i) byBody_[pieces_[i].body] = static_cast<int>(i);
}

void Breakables::RemovePiece(size_t index, PhysicsWorld& world) {
    if (pieces_[index].body >= 0) world.RemoveBody(pieces_[index].body);
    pieces_.erase(pieces_.begin() + static_cast<std::ptrdiff_t>(index));
    Reindex();
    ++version_;
}

void Breakables::Loosen(size_t index, PhysicsWorld& world, const glm::vec3& push, const glm::vec3& at) {
    Piece             old  = pieces_[index];
    std::vector<glm::vec2> outline;
    for (const glm::vec2& q : old.outline) outline.push_back(q + old.middle);
    RemovePiece(index, world);
    const glm::vec3 spin = glm::vec3(Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f) * 6.0f;
    AddPiece(old.panel, outline, true, world, push, at, spin);
}

int Breakables::PieceOfBody(int body) const {
    const auto it = byBody_.find(body);
    return it == byBody_.end() ? -1 : it->second;
}

int Breakables::Loose() const {
    int n = 0;
    for (const Piece& p : pieces_) n += p.loose ? 1 : 0;
    return n;
}

int Breakables::Held(int panel) const {
    int n = 0;
    for (const Piece& p : pieces_) n += !p.loose && p.panel == panel ? 1 : 0;
    return n;
}

bool Breakables::Strike(int body, const glm::vec3& point, const glm::vec3& dir, float spent, PhysicsWorld& world) {
    const int index = PieceOfBody(body);
    if (index < 0 || pieces_[static_cast<size_t>(index)].loose) return false;
    const int panel = pieces_[static_cast<size_t>(index)].panel;
    damage_[static_cast<size_t>(panel)] += std::max(spent, 0.0f);
    if (damage_[static_cast<size_t>(panel)] < Strength(panel)) return false;
    const Xform     pose = PanelPose(panel);
    const glm::vec3 l    = pose.Inverse().Apply(point);
    return Fracture(static_cast<size_t>(index), glm::vec2(l.x, l.y), point, dir, spent, world);
}

bool Breakables::Shatter(int panel, const glm::vec3& point, const glm::vec3& dir, float spent, PhysicsWorld& world) {
    if (panel < 0 || panel >= static_cast<int>(panels_.size())) return false;
    const Xform     pose = PanelPose(panel);
    const glm::vec3 l    = pose.Inverse().Apply(point);
    const glm::vec2 hit(l.x, l.y);
    // The piece in place the point is in (or the nearest one).
    int   best = -1;
    float near_ = 1e9f;
    for (size_t i = 0; i < pieces_.size(); ++i) {
        const Piece& p = pieces_[i];
        if (p.loose || p.panel != panel) continue;
        std::vector<glm::vec2> o;
        for (const glm::vec2& q : p.outline) o.push_back(q + p.middle);
        const float d = InsideOutline(o, hit) ? 0.0f : glm::distance(p.middle, hit);
        if (d < near_) near_ = d, best = static_cast<int>(i);
    }
    if (best < 0) return false;
    damage_[static_cast<size_t>(panel)] = std::max(damage_[static_cast<size_t>(panel)], Strength(panel));
    return Fracture(static_cast<size_t>(best), hit, point, dir, spent, world);
}

bool Breakables::Fracture(size_t index, const glm::vec2& hit, const glm::vec3& point, const glm::vec3& dir, float spent, PhysicsWorld& world) {
    const Piece       piece = pieces_[index];
    const int         panel = piece.panel;
    const LevelPanel& p     = panels_[static_cast<size_t>(panel)];
    const Xform       pose  = PanelPose(panel);
    std::vector<glm::vec2> outline;
    for (const glm::vec2& q : piece.outline) outline.push_back(q + piece.middle);

    Break b;
    b.serial = ++breakSerial_;
    b.panel  = panel;
    b.at     = point;
    b.dir    = dir;
    // Which way out of the panel the round went (the side the pieces are thrown to).
    const glm::vec3 face = pose.rot * glm::vec3(0.0f, 0.0f, 1.0f);
    const glm::vec3 out  = glm::dot(dir, face) >= 0.0f ? face : -face;
    // The box round what came away (in the world): the marks on it go with it.
    auto gone = [&](const std::vector<glm::vec2>& abs) {
        glm::vec2 lo(1e9f), hi(-1e9f);
        for (const glm::vec2& q : abs) lo = glm::min(lo, q), hi = glm::max(hi, q);
        Break::Box box;
        box.centre = pose.Apply(glm::vec3(0.5f * (lo + hi), 0.0f));
        box.rot    = pose.rot;
        box.half   = glm::vec3(0.5f * (hi - lo) + glm::vec2(0.005f), p.thickness * 0.5f + 0.04f);
        b.gone.push_back(box);
    };
    auto finish = [&]() {
        DropUnheld(panel, world, b);
        // Too many loose pieces in the level: the oldest go.
        while (Loose() > kMostLoose) {
            size_t oldest = pieces_.size();
            for (size_t i = 0; i < pieces_.size(); ++i) {
                if (pieces_[i].loose && (oldest == pieces_.size() || pieces_[i].serial < pieces_[oldest].serial)) oldest = i;
            }
            if (oldest == pieces_.size()) break;
            RemovePiece(oldest, world);
        }
        breaks_.push_back(std::move(b));
        if (breaks_.size() > 64) breaks_.erase(breaks_.begin());
        return true;
    };
    // How a loose piece is thrown: out of the far side along the round's way, hardest at the hole,
    // dropping off with the distance; glass a little outwards from the hole too.
    const float kick = p.kind == PanelKind::Glass ? 2.2f : 3.0f;
    auto push = [&](const glm::vec2& at2) {
        const float     d    = glm::distance(at2, hit);
        const glm::vec2 off2 = at2 - hit;
        const glm::vec3 away = pose.rot * glm::vec3(glm::length(off2) > 1e-5f ? off2 / glm::length(off2) : glm::vec2(0.0f, 1.0f), 0.0f);
        const float     k    = std::exp(-d / 0.12f);
        return (glm::normalize(dir + out) * (kick * k) + away * (0.6f * k) + glm::vec3(Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f) * 0.3f) *
               std::clamp(0.6f + spent / 300.0f, 0.6f, 2.0f);
    };

    // A small piece in place does not split again: it all comes away.
    if (piece.area < kSmallestHeld) {
        gone(outline);
        if (piece.area < kSmallest) {
            RemovePiece(index, world);
            ++b.dust;
        } else {
            Loosen(index, world, push(piece.middle), point);
        }
        ++b.loosened;
        return finish();
    }

    // The seeds the cells grow round, and the grain they are stretched along.
    std::vector<glm::vec2> seeds{hit};
    glm::vec2              grain(1.0f, 0.0f);
    float                  stretch = 1.0f, looseRadius = 0.0f;
    const float            turn = Rand() * kTwoPi;
    if (p.kind == PanelKind::Glass) {
        // Rings out from the hole, each a little wider apart than the last: the cells between them
        // are the shards (rays and rings of cracks, as a round leaves in a pane).
        const float radii[] = {0.022f, 0.045f, 0.08f, 0.13f, 0.21f, 0.33f, 0.52f};
        for (int k = 0; k < 7 && static_cast<int>(seeds.size()) < kMostPerBreak; ++k) {
            const int n = 5 + k;
            for (int j = 0; j < n && static_cast<int>(seeds.size()) < kMostPerBreak; ++j) {
                const float a = turn + kTwoPi * (static_cast<float>(j) + 0.35f * (Rand() - 0.5f)) / static_cast<float>(n) + 0.4f * static_cast<float>(k);
                const float r = radii[k] * (0.8f + 0.4f * Rand());
                seeds.push_back(hit + r * glm::vec2(std::cos(a), std::sin(a)));
            }
        }
        looseRadius = 0.06f + 0.05f * std::clamp(spent / 60.0f, 0.0f, 1.5f);
    } else {
        // Wood: long splinters along the grain (the panel's longer side), the board broken through
        // where it was struck. A panel: shorter ones, less stretched.
        grain   = p.size.x >= p.size.y ? glm::vec2(1.0f, 0.0f) : glm::vec2(0.0f, 1.0f);
        stretch = p.kind == PanelKind::Wood ? 5.0f : 1.8f;
        const glm::vec2 across(-grain.y, grain.x);
        const float     width = p.kind == PanelKind::Wood ? std::min(p.size.x, p.size.y) : 0.5f;
        const int       rows  = p.kind == PanelKind::Wood ? 4 : 6;
        const float     alongStep = p.kind == PanelKind::Wood ? 0.14f : 0.09f;
        for (int a = -3; a <= 3 && static_cast<int>(seeds.size()) < kMostPerBreak; ++a) {
            for (int r = 0; r < rows && static_cast<int>(seeds.size()) < kMostPerBreak; ++r) {
                const float al = (static_cast<float>(a) + 0.6f * (Rand() - 0.5f)) * alongStep * (1.0f + 0.15f * std::abs(static_cast<float>(a)));
                const float ac = ((static_cast<float>(r) + 0.5f) / static_cast<float>(rows) - 0.5f) * width + (Rand() - 0.5f) * width / static_cast<float>(rows) * 0.7f;
                const glm::vec2 s = (p.kind == PanelKind::Wood ? glm::vec2(glm::dot(hit, grain)) * grain + across * ac : hit + across * ac) + grain * al;
                if (glm::distance(s, hit) > 0.01f) seeds.push_back(s);
            }
        }
        // (Measured with the grain's length cut by `stretch`: for a board, 0.06 is splinters up to
        // some 30 cm along it, from the middle of its width only.)
        looseRadius = p.kind == PanelKind::Wood ? 0.06f + 0.04f * std::clamp(spent / 200.0f, 0.0f, 1.5f) : 0.09f + 0.06f * std::clamp(spent / 200.0f, 0.0f, 1.5f);
    }
    // Only seeds inside the piece (or a little outside it: they cut its edge).
    std::vector<glm::vec2> inside;
    for (const glm::vec2& s : seeds) {
        if (InsideOutline(outline, s)) inside.push_back(s);
    }
    if (inside.empty()) inside.push_back(piece.middle);
    const auto cells = CellsOf(outline, inside, grain, stretch);
    if (cells.empty()) return false;
    RemovePiece(index, world);
    b.made = static_cast<int>(cells.size());
    for (const auto& cell : cells) {
        const glm::vec2 mid  = OutlineMiddle(cell);
        // Distance from the hole, measured along the grain as the cells are.
        const glm::vec2 g    = glm::normalize(grain), ac(-g.y, g.x);
        const glm::vec2 off  = mid - hit;
        const float     d    = std::sqrt(std::pow(glm::dot(off, g) / stretch, 2.0f) + std::pow(glm::dot(off, ac), 2.0f));
        const bool      hole = InsideOutline(cell, hit);
        // Glass: the hole and the shards round it come out, and some of the next ring.
        const bool      out_ = hole || d < looseRadius || (p.kind == PanelKind::Glass && d < looseRadius * 1.8f && Rand() < 0.35f);
        const float     area = OutlineArea(cell);
        if (out_) gone(cell);
        if (out_ && area < kSmallest) {
            ++b.dust, ++b.loosened;
            continue;
        }
        AddPiece(panel, cell, out_, world, out_ ? push(mid) : glm::vec3(0.0f), point, glm::vec3(Rand() - 0.5f, Rand() - 0.5f, Rand() - 0.5f) * 8.0f);
        b.loosened += out_ ? 1 : 0;
    }
    return finish();
}

// Pieces in place that no longer hold to a held edge through the others come away and fall.
void Breakables::DropUnheld(int panel, PhysicsWorld& world, Break& b) {
    const LevelPanel& p = panels_[static_cast<size_t>(panel)];
    std::vector<size_t> held;
    std::vector<std::vector<glm::vec2>> shapes;
    for (size_t i = 0; i < pieces_.size(); ++i) {
        if (pieces_[i].loose || pieces_[i].panel != panel) continue;
        held.push_back(i);
        std::vector<glm::vec2> o;
        for (const glm::vec2& q : pieces_[i].outline) o.push_back(q + pieces_[i].middle);
        shapes.push_back(std::move(o));
    }
    std::vector<char>   reached(held.size(), 0);
    std::deque<size_t>  open;
    for (size_t k = 0; k < held.size(); ++k) {
        if (OnHeldEdge(shapes[k], p)) reached[k] = 1, open.push_back(k);
    }
    while (!open.empty()) {
        const size_t k = open.front();
        open.pop_front();
        for (size_t m = 0; m < held.size(); ++m) {
            if (reached[m] || !Touch(shapes[k], shapes[m])) continue;
            reached[m] = 1;
            open.push_back(m);
        }
    }
    // (From the last: removing a piece moves the ones after it.)
    const Xform pose = PanelPose(panel);
    for (size_t k = held.size(); k-- > 0;) {
        if (reached[k]) continue;
        const Piece& pc = pieces_[held[k]];
        glm::vec2    lo(1e9f), hi(-1e9f);
        for (const glm::vec2& q : pc.outline) lo = glm::min(lo, q), hi = glm::max(hi, q);
        Break::Box box;
        box.centre = pose.Apply(glm::vec3(pc.middle + 0.5f * (lo + hi), 0.0f));
        box.rot    = pose.rot;
        box.half   = glm::vec3(0.5f * (hi - lo) + glm::vec2(0.01f), p.thickness * 0.5f + 0.04f);
        b.gone.push_back(box);
        Loosen(held[k], world, glm::vec3(Rand() - 0.5f, 0.0f, Rand() - 0.5f) * 0.2f, pose.Apply(glm::vec3(pc.middle, 0.0f)));
        ++b.loosened;
    }
}

void Breakables::Update(float dt, PhysicsWorld& world) {
    bool fell = false;
    for (size_t i = 0; i < pieces_.size(); ++i) {
        Piece& p = pieces_[i];
        if (!p.loose) continue;
        p.age += dt;
        // Lying all but still: asleep (a slab a few millimetres thick on the floor rocks, spins on
        // the spot and creeps without end otherwise: a shard of 3 cm turned at 6 rad/s there for
        // ever). Something that strikes it wakes it. (Its spin is not asked: one going nowhere
        // and spinning is lying on something; one that tumbles through the air falls fast.)
        if (p.body >= 0 && p.age > 1.0f) {
            const bool slow = glm::length(world.LinearVelocity(p.body)) < 0.15f && glm::length(world.AngularVelocity(p.body)) < 12.0f;
            p.still         = slow ? p.still + dt : 0.0f;
            if (p.still >= kRestAfter) {
                world.SetVelocity(p.body, glm::vec3(0.0f), glm::vec3(0.0f));
                world.Sleep(p.body);
                // Woken again by its neighbours in a heap, it would rock as before: from now on
                // it loses its motion fast (as a shard on a floor does, by friction).
                world.SetDamping(p.body, 0.6f, 0.95f);
                p.still = 0.0f;
            }
        }
        // Fallen out of the world.
        if (p.body >= 0 && world.GetPose(p.body).pos.y < -60.0f) {
            world.RemoveBody(p.body);
            p.body = -1;
            fell   = true;
        }
    }
    if (fell) {
        pieces_.erase(std::remove_if(pieces_.begin(), pieces_.end(), [](const Piece& p) { return p.loose && p.body < 0; }), pieces_.end());
        Reindex();
        ++version_;
    }
}

}  // namespace loco
