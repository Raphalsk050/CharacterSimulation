#include "sim/Nav.h"

#include <algorithm>
#include <cmath>
#include <queue>

#include "core/Math.h"

namespace loco {

namespace {

// How far a box reaches over the floor: its footprint as a rectangle turned about the upright,
// and the heights it spans. (A box tipped over, a ramp, is taken as the upright box round it.)
struct Footprint {
    glm::vec2 centre, half;
    float     yaw, bottom, top;
};
Footprint FootprintOf(const LevelBox& b) {
    const glm::vec3 ax = b.rot * glm::vec3(1.0f, 0.0f, 0.0f), ay = b.rot * glm::vec3(0.0f, 1.0f, 0.0f), az = b.rot * glm::vec3(0.0f, 0.0f, 1.0f);
    Footprint       f;
    f.centre = {b.center.x, b.center.z};
    const float up = std::abs(ax.y) * b.half.x + std::abs(ay.y) * b.half.y + std::abs(az.y) * b.half.z;
    f.bottom = b.center.y - up, f.top = b.center.y + up;
    if (std::abs(ay.y) > 0.999f) {  // upright: turned about y only
        f.yaw  = std::atan2(ax.z, ax.x);
        f.half = {b.half.x, b.half.z};
    } else {
        f.yaw  = 0.0f;
        f.half = {std::abs(ax.x) * b.half.x + std::abs(ay.x) * b.half.y + std::abs(az.x) * b.half.z, std::abs(ax.z) * b.half.x + std::abs(ay.z) * b.half.y + std::abs(az.z) * b.half.z};
    }
    return f;
}

}  // namespace

void NavGrid::ToCell(const glm::vec3& p, int& x, int& z) const {
    x = static_cast<int>(std::floor((p.x - lo_.x) / cell_));
    z = static_cast<int>(std::floor((p.z - lo_.y) / cell_));
}

void NavGrid::Shut(const glm::vec2& centre, const glm::vec2& half, float yaw, float grow) {
    const float     c = std::cos(yaw), s = std::sin(yaw);
    const glm::vec2 ax{c, s}, az{-s, c};  // the rectangle's own axes on the floor
    const glm::vec2 h = half + glm::vec2(grow);
    const float     ex = std::abs(ax.x) * h.x + std::abs(az.x) * h.y, ez = std::abs(ax.y) * h.x + std::abs(az.y) * h.y;
    const int x0 = std::max(0, static_cast<int>(std::floor((centre.x - ex - lo_.x) / cell_))), x1 = std::min(nx_ - 1, static_cast<int>(std::floor((centre.x + ex - lo_.x) / cell_)));
    const int z0 = std::max(0, static_cast<int>(std::floor((centre.y - ez - lo_.y) / cell_))), z1 = std::min(nz_ - 1, static_cast<int>(std::floor((centre.y + ez - lo_.y) / cell_)));
    for (int z = z0; z <= z1; ++z) {
        for (int x = x0; x <= x1; ++x) {
            const glm::vec2 d = glm::vec2(lo_.x + (static_cast<float>(x) + 0.5f) * cell_, lo_.y + (static_cast<float>(z) + 0.5f) * cell_) - centre;
            if (std::abs(glm::dot(d, ax)) <= h.x && std::abs(glm::dot(d, az)) <= h.y) open_[static_cast<size_t>(Index(x, z))] = 0;
        }
    }
}

void NavGrid::Build(const Level& level, float ground, const Options& o) {
    cell_   = o.cell;
    ground_ = ground;
    glm::vec2 lo(1e30f), hi(-1e30f);
    std::vector<Footprint> floors, blocks;
    for (const LevelBox& b : level.boxes) {
        if (!b.collide || b.walkway) continue;
        const Footprint f = FootprintOf(b);
        if (f.top <= ground + o.stepHeight && f.top >= ground - 0.6f) {
            floors.push_back(f);  // something to stand on
        } else if (f.top > ground + o.stepHeight && f.bottom < ground + o.headroom) {
            blocks.push_back(f);  // something in the way
        } else {
            continue;
        }
        // (The square round the footprint as it is turned, no more: a grid drawn round its
        // corners' circle would be half empty.)
        const float     c = std::abs(std::cos(f.yaw)), s = std::abs(std::sin(f.yaw));
        const glm::vec2 reach{c * f.half.x + s * f.half.y, s * f.half.x + c * f.half.y};
        lo = glm::min(lo, f.centre - reach), hi = glm::max(hi, f.centre + reach);
    }
    if (lo.x > hi.x) {
        open_.clear();
        nx_ = nz_ = 0;
        return;
    }
    // (No larger than 400 m a side: a level's far scenery is not somewhere to walk.)
    lo -= glm::vec2(o.margin), hi += glm::vec2(o.margin);
    lo_ = lo;
    nx_ = std::clamp(static_cast<int>(std::ceil((hi.x - lo.x) / cell_)), 1, 800);
    nz_ = std::clamp(static_cast<int>(std::ceil((hi.y - lo.y) / cell_)), 1, 800);
    // Open where there is floor, shut where something stands on it. (Shut writes 0: the floors are
    // marked with it on a grid of ones, and the grid then turned round.)
    open_.assign(static_cast<size_t>(nx_) * static_cast<size_t>(nz_), 1);
    for (const Footprint& f : floors) Shut(f.centre, f.half, f.yaw, 0.0f);
    for (uint8_t& c : open_) c = c ? 0 : 1;
    for (const Footprint& f : blocks) Shut(f.centre, f.half, f.yaw, o.agentRadius);
    // Parked cars: their bodies stand in the way as a wall does.
    for (const CarSpawn& car : level.cars) {
        const glm::vec2 half = car.car == "truck" ? glm::vec2(1.35f, 4.0f) : glm::vec2(1.05f, 2.45f);
        Shut({car.pos.x, car.pos.z}, half, -car.yaw, o.agentRadius);  // (a car's nose points along its z)
    }
    // The pieces of floor, once. (Side by side only: a step across a corner is taken only where
    // both cells beside it are open, so what touches at a corner alone is not one piece.)
    region_.assign(open_.size(), 0);
    regions_ = 0;
    std::vector<int> stack;
    for (int start = 0; start < static_cast<int>(open_.size()); ++start) {
        if (!open_[static_cast<size_t>(start)] || region_[static_cast<size_t>(start)]) continue;
        region_[static_cast<size_t>(start)] = ++regions_;
        stack.push_back(start);
        while (!stack.empty()) {
            const int cell = stack.back();
            stack.pop_back();
            const int x = cell % nx_, z = cell / nx_;
            const int ax[4] = {x + 1, x - 1, x, x}, az[4] = {z, z, z + 1, z - 1};
            for (int k = 0; k < 4; ++k) {
                if (!Open(ax[k], az[k]) || region_[static_cast<size_t>(Index(ax[k], az[k]))]) continue;
                region_[static_cast<size_t>(Index(ax[k], az[k]))] = regions_;
                stack.push_back(Index(ax[k], az[k]));
            }
        }
    }
    cost_.assign(open_.size(), 0.0f);
    from_.assign(open_.size(), -1);
    seen_.assign(open_.size(), 0);
    stamp_ = 0;
}

bool NavGrid::Walkable(const glm::vec3& p) const {
    if (open_.empty()) return false;
    int x, z;
    ToCell(p, x, z);
    return Open(x, z);
}

bool NavGrid::Nearest(const glm::vec3& p, glm::vec3& out, float reach) const {
    if (open_.empty()) return false;
    int x, z;
    ToCell(p, x, z);
    if (Open(x, z)) {
        out = {p.x, ground_, p.z};
        return true;
    }
    const int rings = static_cast<int>(std::ceil(reach / cell_));
    float     best  = 1e30f;
    bool      found = false;
    for (int r = 1; r <= rings && !found; ++r) {
        for (int dz = -r; dz <= r; ++dz) {
            for (int dx = -r; dx <= r; ++dx) {
                if (std::max(std::abs(dx), std::abs(dz)) != r || !Open(x + dx, z + dz)) continue;
                const glm::vec3 m = Middle(x + dx, z + dz);
                const float     d = glm::distance(Flatten(m), Flatten(p));
                if (d < best) best = d, out = m, found = true;
            }
        }
    }
    return found;
}

int NavGrid::Region(const glm::vec3& p) const {
    int x, z;
    ToCell(p, x, z);
    return Open(x, z) ? region_[static_cast<size_t>(Index(x, z))] : 0;
}

bool NavGrid::LineClear(const glm::vec3& a, const glm::vec3& b) const {
    if (open_.empty()) return false;
    const glm::vec3 d   = Flatten(b - a);
    const float     len = glm::length(d);
    const int       n   = std::max(1, static_cast<int>(std::ceil(len / (cell_ * 0.4f))));
    for (int i = 0; i <= n; ++i) {
        const glm::vec3 p = a + d * (static_cast<float>(i) / static_cast<float>(n));
        int             x, z;
        ToCell(p, x, z);
        if (!Open(x, z)) return false;
    }
    return true;
}

bool NavGrid::FindPath(const glm::vec3& from, const glm::vec3& to, std::vector<glm::vec3>& out, int* expanded) const {
    out.clear();
    if (expanded) *expanded = 0;
    glm::vec3 start, goal;
    if (!Nearest(from, start, 3.0f) || !Nearest(to, goal, 6.0f)) return false;
    if (LineClear(start, goal)) {
        out.push_back(goal);
        return true;
    }
    int sx, sz, gx, gz;
    ToCell(start, sx, sz);
    ToCell(goal, gx, gz);
    // On two pieces of floor there is no way: known now, not after every cell of this one.
    if (region_[static_cast<size_t>(Index(sx, sz))] != region_[static_cast<size_t>(Index(gx, gz))]) return false;
    ++stamp_;
    struct Node {
        float f;
        int   cell;
        bool  operator<(const Node& o) const { return f > o.f; }
    };
    auto heuristic = [&](int x, int z) {
        const float dx = static_cast<float>(std::abs(x - gx)), dz = static_cast<float>(std::abs(z - gz));
        return (std::max(dx, dz) + 0.41421356f * std::min(dx, dz)) * cell_;
    };
    std::priority_queue<Node> queue;
    const int                 first = Index(sx, sz), last = Index(gx, gz);
    seen_[static_cast<size_t>(first)] = stamp_, cost_[static_cast<size_t>(first)] = 0.0f, from_[static_cast<size_t>(first)] = -1;
    queue.push({heuristic(sx, sz), first});
    static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, kDz[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    bool found = false;
    int  looked = 0;
    while (!queue.empty()) {
        const Node n = queue.top();
        queue.pop();
        if (n.cell == last) {
            found = true;
            break;
        }
        const int   x = n.cell % nx_, z = n.cell / nx_;
        const float g = cost_[static_cast<size_t>(n.cell)];
        if (n.f > g + heuristic(x, z) + 1e-3f) continue;  // an older entry of a cell since reached more cheaply
        if (++looked > 60000) break;
        for (int k = 0; k < 8; ++k) {
            const int ax = x + kDx[k], az = z + kDz[k];
            if (!Open(ax, az)) continue;
            // Not through the gap between two shut cells that touch at a corner.
            if (k >= 4 && (!Open(x + kDx[k], z) || !Open(x, z + kDz[k]))) continue;
            const int   c = Index(ax, az);
            const float ng = g + (k >= 4 ? 1.41421356f : 1.0f) * cell_;
            if (seen_[static_cast<size_t>(c)] == stamp_ && cost_[static_cast<size_t>(c)] <= ng) continue;
            seen_[static_cast<size_t>(c)] = stamp_, cost_[static_cast<size_t>(c)] = ng, from_[static_cast<size_t>(c)] = n.cell;
            queue.push({ng + heuristic(ax, az), c});
        }
    }
    if (expanded) *expanded = looked;
    if (!found) return false;
    std::vector<glm::vec3> cells;
    for (int c = last; c >= 0; c = from_[static_cast<size_t>(c)]) cells.push_back(Middle(c % nx_, c / nx_));
    std::reverse(cells.begin(), cells.end());
    cells.back() = goal;
    // Pulled straight: from where one stands, the furthest cell of the way the straight line reaches.
    glm::vec3 at = start;
    size_t    i  = 0;
    while (i < cells.size()) {
        size_t reach = i;
        for (size_t j = cells.size() - 1; j > i; --j) {
            if (LineClear(at, cells[j])) {
                reach = j;
                break;
            }
        }
        out.push_back(cells[reach]);
        at = cells[reach];
        i  = reach + 1;
    }
    return true;
}

float NavGrid::Length(const std::vector<glm::vec3>& path, const glm::vec3& from) {
    float     len = 0.0f;
    glm::vec3 at  = from;
    for (const glm::vec3& p : path) {
        len += glm::distance(Flatten(at), Flatten(p));
        at = p;
    }
    return len;
}

float NavGrid::OpenShare() const {
    if (open_.empty()) return 0.0f;
    size_t n = 0;
    for (uint8_t c : open_) n += c ? 1 : 0;
    return static_cast<float>(n) / static_cast<float>(open_.size());
}

}  // namespace loco
