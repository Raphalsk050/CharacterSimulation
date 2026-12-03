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
    shut_.assign(open_.size(), 0);
    extra_.assign(open_.size(), 0.0f);
    extraAt_.assign(open_.size(), 0);
    stamp_ = 0;
    // The blocks, two cells a side. Each stands as the open cell of it with the most open round it.
    static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, kDz[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    bx_ = (nx_ + 1) / 2, bz_ = (nz_ + 1) / 2;
    const size_t nBlocks = static_cast<size_t>(bx_) * static_cast<size_t>(bz_);
    rep_.assign(nBlocks, -1), links_.assign(nBlocks, 0), blockRegion_.assign(nBlocks, 0);
    for (int bz = 0; bz < bz_; ++bz) {
        for (int bx = 0; bx < bx_; ++bx) {
            int best = -1, most = -1;
            for (int d = 0; d < 4; ++d) {
                const int x = 2 * bx + (d & 1), z = 2 * bz + (d >> 1);
                if (!Open(x, z)) continue;
                int n = 0;
                for (int k = 0; k < 8; ++k) n += Open(x + kDx[k], z + kDz[k]) ? 1 : 0;
                if (n > most) most = n, best = Index(x, z);
            }
            rep_[static_cast<size_t>(bz * bx_ + bx)] = best;
        }
    }
    for (int bz = 0; bz < bz_; ++bz) {
        for (int bx = 0; bx < bx_; ++bx) {
            const int b = bz * bx_ + bx;
            if (rep_[static_cast<size_t>(b)] < 0) continue;
            for (int k = 0; k < 8; ++k) {
                const int ax = bx + kDx[k], az = bz + kDz[k];
                if (ax < 0 || az < 0 || ax >= bx_ || az >= bz_ || rep_[static_cast<size_t>(az * bx_ + ax)] < 0) continue;
                if (LineClear(BlockMiddle(b), BlockMiddle(az * bx_ + ax))) links_[static_cast<size_t>(b)] |= static_cast<uint8_t>(1u << k);
            }
        }
    }
    int pieces = 0;
    for (int start = 0; start < static_cast<int>(nBlocks); ++start) {
        if (rep_[static_cast<size_t>(start)] < 0 || blockRegion_[static_cast<size_t>(start)]) continue;
        blockRegion_[static_cast<size_t>(start)] = ++pieces;
        stack.push_back(start);
        while (!stack.empty()) {
            const int b = stack.back();
            stack.pop_back();
            for (int k = 0; k < 8; ++k) {
                if (!(links_[static_cast<size_t>(b)] & (1u << k))) continue;
                const int n = (b / bx_ + kDz[k]) * bx_ + b % bx_ + kDx[k];
                if (blockRegion_[static_cast<size_t>(n)]) continue;
                blockRegion_[static_cast<size_t>(n)] = pieces;
                stack.push_back(n);
            }
        }
    }
    bCost_.assign(nBlocks, 0.0f), bExtra_.assign(nBlocks, 0.0f), bFrom_.assign(nBlocks, -1);
    bSeen_.assign(nBlocks, 0), bShut_.assign(nBlocks, 0), bExtraAt_.assign(nBlocks, 0);
}

int NavGrid::BlockOf(const glm::vec3& p) const {
    int x, z;
    ToCell(p, x, z);
    if (x < 0 || z < 0 || x >= nx_ || z >= nz_) return -1;
    return (z / 2) * bx_ + x / 2;
}

bool NavGrid::BlockPath(const glm::vec3& start, const glm::vec3& goal, std::vector<glm::vec3>& out, int* expanded, const PathCost& cost) const {
    const int first = BlockOf(start), last = BlockOf(goal);
    if (first < 0 || last < 0 || rep_[static_cast<size_t>(first)] < 0 || rep_[static_cast<size_t>(last)] < 0) return false;
    if (blockRegion_[static_cast<size_t>(first)] != blockRegion_[static_cast<size_t>(last)]) return false;
    ++stamp_;
    static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1}, kDz[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    struct Node {
        float f;
        int   block;
        bool  operator<(const Node& o) const { return f > o.f; }
    };
    // (As on the fine grid: the distance left counted half as much again, each block looked at once.)
    const glm::vec3 end = BlockMiddle(last);
    auto heuristic = [&](int b) { return 1.5f * glm::length(Flatten(BlockMiddle(b) - end)); };
    std::priority_queue<Node> queue;
    bSeen_[static_cast<size_t>(first)] = stamp_, bCost_[static_cast<size_t>(first)] = 0.0f, bFrom_[static_cast<size_t>(first)] = -1;
    queue.push({heuristic(first), first});
    bool found = false;
    int  looked = 0;
    while (!queue.empty()) {
        const Node n = queue.top();
        queue.pop();
        if (n.block == last) {
            found = true;
            break;
        }
        if (bShut_[static_cast<size_t>(n.block)] == stamp_) continue;
        bShut_[static_cast<size_t>(n.block)] = stamp_;
        ++looked;
        const float     g  = bCost_[static_cast<size_t>(n.block)];
        const glm::vec3 at = BlockMiddle(n.block);
        for (int k = 0; k < 8; ++k) {
            if (!(links_[static_cast<size_t>(n.block)] & (1u << k))) continue;
            const int    b  = (n.block / bx_ + kDz[k]) * bx_ + n.block % bx_ + kDx[k];
            const size_t bi = static_cast<size_t>(b);
            if (bShut_[bi] == stamp_) continue;
            const glm::vec3 m = BlockMiddle(b);
            if (bExtraAt_[bi] != stamp_) bExtra_[bi] = cost.At({m.x, m.z}), bExtraAt_[bi] = stamp_;
            const float ng = g + glm::length(Flatten(m - at)) * (1.0f + bExtra_[bi]);
            if (bSeen_[bi] == stamp_ && bCost_[bi] <= ng) continue;
            bSeen_[bi] = stamp_, bCost_[bi] = ng, bFrom_[bi] = n.block;
            queue.push({ng + heuristic(b), b});
        }
    }
    if (expanded) *expanded = looked;
    if (!found) return false;
    std::vector<glm::vec3> mids;
    for (int b = last; b >= 0; b = bFrom_[static_cast<size_t>(b)]) mids.push_back(BlockMiddle(b));
    std::reverse(mids.begin(), mids.end());
    // Into the first block's cell from where one stands, and out of the last's to the goal: straight
    // where the line is open, else the few steps the fine grid finds.
    std::vector<glm::vec3> points{start}, leg;
    if (LineClear(start, mids.front())) {
        points.push_back(mids.front());
    } else {
        if (!FindPath(start, mids.front(), leg)) return false;
        points.insert(points.end(), leg.begin(), leg.end());
    }
    points.insert(points.end(), mids.begin() + 1, mids.end());
    if (LineClear(mids.back(), goal)) {
        points.push_back(goal);
    } else {
        if (!FindPath(mids.back(), goal, leg)) return false;
        points.insert(points.end(), leg.begin(), leg.end());
    }
    // Pulled straight: from each corner, the furthest point of the way the straight line reaches and
    // costs no more to walk than the stretch of the way it stands for (a few dozen tried, not each).
    std::vector<float> upTo(points.size(), 0.0f);
    for (size_t i = 1; i < points.size(); ++i) upTo[i] = upTo[i - 1] + CostAlong(points[i - 1], points[i], &cost);
    size_t at = 0;
    while (at + 1 < points.size()) {
        size_t       reach  = at + 1;
        const size_t stride = std::max<size_t>(1, (points.size() - 2 - at) / 32);
        for (size_t j = points.size() - 1; j > at + 1; j = j > at + 1 + stride ? j - stride : (j == at + 2 ? at + 1 : at + 2)) {
            if (!LineClear(points[at], points[j]) || CostAlong(points[at], points[j], &cost) > (upTo[j] - upTo[at]) * 1.02f + 0.05f) continue;
            reach = j;
            break;
        }
        out.push_back(points[reach]);
        at = reach;
    }
    out.back() = goal;
    return true;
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

float PathCost::At(const glm::vec2& p) const {
    float extra = 0.0f;
    if (radius > 0.0f && weight > 0.0f) {
        const glm::vec2 ab = b - a;
        const float     l2 = glm::dot(ab, ab);
        const float     t  = l2 > 1e-6f ? std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
        const float     d  = glm::length(p - (a + ab * t));
        // (Smoothly: most on the line, nothing at its edge.)
        if (d < radius) extra += weight * (1.0f - d / radius) * (1.0f - d / radius);
    }
    for (const glm::vec4& s : spots) {
        const float d = glm::length(p - glm::vec2(s.x, s.y));
        if (d < s.z) extra += s.w * (1.0f - d / s.z);
    }
    return extra;
}

float NavGrid::CostAlong(const glm::vec3& a, const glm::vec3& b, const PathCost* cost) const {
    const glm::vec3 d   = Flatten(b - a);
    const float     len = glm::length(d);
    if (!cost || !cost->Any() || len < 1e-4f) return len;
    // (Sampled a cell apart, each sample standing for the stretch round it.)
    const int n     = std::max(1, static_cast<int>(std::ceil(len / cell_)));
    float     total = 0.0f;
    for (int i = 0; i < n; ++i) {
        const glm::vec3 p = a + d * ((static_cast<float>(i) + 0.5f) / static_cast<float>(n));
        total += (len / static_cast<float>(n)) * (1.0f + cost->At({p.x, p.z}));
    }
    return total;
}

bool NavGrid::FindPath(const glm::vec3& from, const glm::vec3& to, std::vector<glm::vec3>& out, int* expanded, const PathCost* cost) const {
    out.clear();
    if (expanded) *expanded = 0;
    if (cost && !cost->Any()) cost = nullptr;
    glm::vec3 start, goal;
    if (!Nearest(from, start, 3.0f) || !Nearest(to, goal, 6.0f)) return false;
    // (Straight there, if the straight line is open: and, with a cost, if it costs nothing more
    // than its length.)
    if (LineClear(start, goal) && (!cost || CostAlong(start, goal, cost) <= glm::length(Flatten(goal - start)) * 1.02f + 0.05f)) {
        out.push_back(goal);
        return true;
    }
    int sx, sz, gx, gz;
    ToCell(start, sx, sz);
    ToCell(goal, gx, gz);
    // On two pieces of floor there is no way: known now, not after every cell of this one.
    if (region_[static_cast<size_t>(Index(sx, sz))] != region_[static_cast<size_t>(Index(gx, gz))]) return false;
    // With a cost, over the blocks first.
    if (cost && BlockPath(start, goal, out, expanded, *cost)) return true;
    out.clear();
    ++stamp_;
    struct Node {
        float f;
        int   cell;
        bool  operator<(const Node& o) const { return f > o.f; }
    };
    // (With a cost, the distance left is made to count half as much again: a way out of a dear place
    // is then looked for towards the goal, not in every cheaper cell of the floor first. What is found
    // may cost up to that much more than the cheapest way; a way from the middle of a line of fire
    // across the yard looked at all 30000 cells, 6 ms, without it. Counted twice, it went straight
    // through places that had gone wrong: a way that costs no more than twice the best is all one. Each cell is looked at once: one
    // reached again more cheaply after it is not looked at again, or the weighting costs more than
    // it saves.)
    const float hw        = cost ? 1.5f : 1.0f;
    auto        heuristic = [&](int x, int z) {
        const float dx = static_cast<float>(std::abs(x - gx)), dz = static_cast<float>(std::abs(z - gz));
        return hw * (std::max(dx, dz) + 0.41421356f * std::min(dx, dz)) * cell_;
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
        if (shut_[static_cast<size_t>(n.cell)] == stamp_) continue;  // an older entry of a cell already looked at
        shut_[static_cast<size_t>(n.cell)] = stamp_;
        if (++looked > 60000) break;
        for (int k = 0; k < 8; ++k) {
            const int ax = x + kDx[k], az = z + kDz[k];
            if (!Open(ax, az)) continue;
            // Not through the gap between two shut cells that touch at a corner.
            if (k >= 4 && (!Open(x + kDx[k], z) || !Open(x, z + kDz[k]))) continue;
            const int c    = Index(ax, az);
            if (shut_[static_cast<size_t>(c)] == stamp_) continue;
            float     step = (k >= 4 ? 1.41421356f : 1.0f) * cell_;
            if (cost) {
                // (What a cell costs, worked out once a search: it is reached from up to eight sides.)
                const size_t ci = static_cast<size_t>(c);
                if (extraAt_[ci] != stamp_) {
                    const glm::vec3 m = Middle(ax, az);
                    extra_[ci] = cost->At({m.x, m.z}), extraAt_[ci] = stamp_;
                }
                step *= 1.0f + extra_[ci];
            }
            const float ng = g + step;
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
    // What the way costs up to each of its cells (a cost: what it was found for).
    std::vector<float> upTo;
    if (cost) {
        for (int c = last; c >= 0; c = from_[static_cast<size_t>(c)]) upTo.push_back(cost_[static_cast<size_t>(c)]);
        std::reverse(upTo.begin(), upTo.end());
    }
    // Pulled straight: from where one stands, the furthest cell of the way the straight line reaches
    // (with a cost: and does not cost more to walk than the stretch of the way it stands for).
    glm::vec3 at = start;
    float     atCost = 0.0f;
    size_t    i  = 0;
    while (i < cells.size()) {
        size_t reach = i;
        // (With a cost, a few dozen of the cells ahead are tried, not every one: each try walks the
        // line. A shortcut a cell or two shorter than it might have been is nothing.)
        const size_t stride = cost ? std::max<size_t>(1, (cells.size() - 1 - i) / 32) : 1;
        for (size_t j = cells.size() - 1; j > i; j = j > i + stride ? j - stride : (j == i + 1 ? i : i + 1)) {
            if (!LineClear(at, cells[j])) continue;
            if (cost && CostAlong(at, cells[j], cost) > (upTo[j] - atCost) * 1.02f + 0.05f) continue;
            reach = j;
            break;
        }
        if (cost) atCost = upTo[reach];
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
