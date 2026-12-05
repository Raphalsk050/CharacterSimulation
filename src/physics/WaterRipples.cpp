#include "physics/WaterRipples.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace loco {

namespace {

constexpr float kPi     = 3.14159265f;
constexpr float kG      = 9.81f;
constexpr float kRho    = 1020.0f;  // kg/m^3 (fresh 1000, sea 1025)
constexpr int   kSponge = 14;       // cells along each edge that soak the ripples up
constexpr float kBreak  = 0.16f;    // a ripple's slope over which its crest breaks into foam
constexpr float kOmega2 = kG * 2.0f * kPi;  // omega^2 of a metre-long ripple (to weigh motion against rise)

// The operator's weights for a cell of 0.25 m: the Laplacian's, then the blurs' at 2, 4, 8, 16
// cells, for water this deep. Fitted (least squares, none below 0) so that a plane wave's speed
// sqrt(g f(k)) / k follows sqrt(g / k tanh(k d)) within a tenth, for waves 0.5 to 12 m long, along
// the grid and across it (docs/agua_reacoes.md).
constexpr int   kRows                 = 8;
constexpr float kDepths[kRows]        = {0.05f, 0.1f, 0.2f, 0.4f, 0.8f, 1.6f, 3.2f, 12.8f};
constexpr float kWeights[kRows][5]    = {{0.0572f, 0.0f, 0.0f, 0.0f, 0.0f},
                                         {0.1040f, 0.0f, 0.0f, 0.0f, 0.0f},
                                         {0.0837f, 3.4360f, 0.0f, 0.0195f, 0.0f},
                                         {0.0670f, 3.6772f, 1.2039f, 0.0555f, 0.0f},
                                         {0.0714f, 2.7356f, 1.2050f, 0.6881f, 0.0f},
                                         {0.0693f, 2.9491f, 0.7688f, 0.7507f, 0.2943f},
                                         {0.0719f, 2.6937f, 0.9893f, 0.3060f, 0.6117f},
                                         {0.0732f, 2.5679f, 1.0945f, 0.1672f, 0.6908f}};

// The weights for water `d` m deep (between the rows, by the depth's logarithm; shallower than the
// first row, as shallow water is: in proportion to the depth).
void WeightsAt(float d, float out[5]) {
    if (d <= kDepths[0]) {
        const float t = std::max(d, 0.0f) / kDepths[0];
        for (int b = 0; b < 5; ++b) out[b] = kWeights[0][b] * t;
        return;
    }
    if (d >= kDepths[kRows - 1]) {
        for (int b = 0; b < 5; ++b) out[b] = kWeights[kRows - 1][b];
        return;
    }
    int r = 0;
    while (r + 2 < kRows && d > kDepths[r + 1]) ++r;
    const float t = std::clamp(std::log(d / kDepths[r]) / std::log(kDepths[r + 1] / kDepths[r]), 0.0f, 1.0f);
    for (int b = 0; b < 5; ++b) out[b] = kWeights[r][b] + (kWeights[r + 1][b] - kWeights[r][b]) * t;
}

inline float Hash(int i, int j) {
    uint32_t h = static_cast<uint32_t>(i) * 0x8da6b343u ^ static_cast<uint32_t>(j) * 0xd8163841u;
    h ^= h >> 13, h *= 0x5bd1e995u, h ^= h >> 15;
    return static_cast<float>(h & 0xffffu) / 65535.0f;
}

// A level of the pyramid half as fine: each cell the mean of its four.
void Down(const float* src, int m, float* dst) {
    const int half = m / 2;
    for (int j = 0; j < half; ++j) {
        const float* a = src + static_cast<size_t>(2 * j) * static_cast<size_t>(m);
        const float* b = a + m;
        float*       o = dst + static_cast<size_t>(j) * static_cast<size_t>(half);
        for (int i = 0; i < half; ++i) o[i] = 0.25f * (a[2 * i] + a[2 * i + 1] + b[2 * i] + b[2 * i + 1]);
    }
}

// Back up to twice as fine, between the cells' middles (bilinear), added to `dst` times `scale`:
// each fine row a blend of two coarse rows (3/4 the nearer), then each pair of fine cells a blend
// of a coarse cell and its neighbour on that side.
void UpAdd(const float* src, int m, float* dst, float scale, std::vector<float>& row) {
    const int fine = 2 * m;
    row.resize(static_cast<size_t>(m) + 2);
    for (int j = 0; j < fine; ++j) {
        const int    jc = j >> 1, jn = (j & 1) ? std::min(jc + 1, m - 1) : std::max(jc - 1, 0);
        const float* r0 = src + static_cast<size_t>(jc) * static_cast<size_t>(m);
        const float* r1 = src + static_cast<size_t>(jn) * static_cast<size_t>(m);
        float*       b  = row.data() + 1;
        for (int i = 0; i < m; ++i) b[i] = scale * (0.75f * r0[i] + 0.25f * r1[i]);
        b[-1] = b[0], b[m] = b[m - 1];
        float* o = dst + static_cast<size_t>(j) * static_cast<size_t>(fine);
        for (int i = 0; i < m; ++i) {
            o[2 * i] += 0.75f * b[i] + 0.25f * b[i - 1];
            o[2 * i + 1] += 0.75f * b[i] + 0.25f * b[i + 1];
        }
    }
}

}  // namespace

WaterRipples::WaterRipples(const Settings& s) : s_(s) {
    n_ = std::max(32, (s_.cells + 15) / 16 * 16);
    const size_t count = static_cast<size_t>(n_) * static_cast<size_t>(n_);
    for (std::vector<float>* f : {&h_, &v_, &foam_, &tmp_, &depth_, &sponge_, &press_, &wakeIn_, &wakeOut_, &y_, &acc_, &a0_, &asum_, &nw_, &rate_, &damp_}) f->assign(count, 0.0f);
    for (int l = 1; l <= kLevels; ++l) {
        const size_t m = static_cast<size_t>(n_ >> l) * static_cast<size_t>(n_ >> l);
        lw_[l].assign(m, 0.0f), ly_[l].assign(m, 0.0f), ls_[l].assign(m, 0.0f);
    }
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const int e = std::min(std::min(i, j), std::min(n_ - 1 - i, n_ - 1 - j));
            if (e < kSponge) {
                const float t                             = 1.0f - static_cast<float>(e) / kSponge;
                sponge_[static_cast<size_t>(Index(i, j))] = t * t;
            }
        }
}

void WaterRipples::Reset() {
    for (std::vector<float>* f : {&h_, &v_, &foam_, &depth_, &press_, &wakeIn_, &wakeOut_}) std::fill(f->begin(), f->end(), 0.0f);
    placed_ = false, weighed_ = false, pressed_ = false, texelsStale_ = true, seat_ = true, drift_ = glm::vec2(0.0f);
    stats_  = Stats{};
}

void WaterRipples::Ask(int i0, int i1, int j0, int j1, const WaterAt& water) {
    // Each cell: how deep the water is (0: none; a film under 3 cm is none).
    for (int j = std::max(j0, 0); j < std::min(j1, n_); ++j)
        for (int i = std::max(i0, 0); i < std::min(i1, n_); ++i) {
            const float x = (static_cast<float>(ox_ + i) + 0.5f) * s_.cell, z = (static_cast<float>(oz_ + j) + 0.5f) * s_.cell;
            float       surface = 0.0f, ground = -1e9f, d = 0.0f;
            if (water && water(x, z, surface, ground)) d = surface - ground > 0.03f ? std::min(surface - ground, 1000.0f) : 0.0f;
            const size_t c = static_cast<size_t>(Index(i, j));
            depth_[c]      = d;
            if (d == 0.0f) h_[c] = v_[c] = foam_[c] = 0.0f;
        }
    weighed_ = false;
}

void WaterRipples::Weigh() {
    // The operator for these depths: on the fine grid the Laplacian's weight; on each level of the
    // pyramid the blur's weight for that level's (mean wet) depth. And, per fine cell, what the blurs
    // take off a surface lifted evenly, so that an even lift is no force (it is the same sum of the
    // same weights, brought up the same way).
    const float scale = s_.cell / 0.25f;  // (the table is for 0.25 m cells)
    float       w[5];
    for (size_t c = 0; c < depth_.size(); ++c) {
        WeightsAt(depth_[c] / scale, w);
        a0_[c] = depth_[c] > 0.0f ? w[0] * scale : 0.0f;
    }
    // Depth sums and wet counts down the levels.
    std::vector<float> dsum = depth_, wet(depth_.size());
    for (size_t c = 0; c < depth_.size(); ++c) wet[c] = depth_[c] > 0.0f ? 1.0f : 0.0f;
    int m = n_;
    for (int l = 1; l <= kLevels; ++l) {
        const int          half = m / 2;
        std::vector<float> ds(static_cast<size_t>(half) * static_cast<size_t>(half)), ws(ds.size());
        for (int j = 0; j < half; ++j)
            for (int i = 0; i < half; ++i) {
                float sd = 0.0f, sw = 0.0f;
                for (int b = 0; b < 4; ++b) {
                    const size_t f = static_cast<size_t>(2 * j + (b >> 1)) * static_cast<size_t>(m) + static_cast<size_t>(2 * i + (b & 1));
                    sd += dsum[f], sw += wet[f];
                }
                const size_t o = static_cast<size_t>(j) * static_cast<size_t>(half) + static_cast<size_t>(i);
                ds[o] = sd, ws[o] = sw;
                if (sw > 0.0f) {
                    WeightsAt(sd / sw / scale, w);
                    lw_[l][o] = w[l] / scale;
                } else {
                    lw_[l][o] = 0.0f;
                }
            }
        dsum.swap(ds), wet.swap(ws);
        m = half;
    }
    // asum = sum over the levels of each level's weights brought up to the fine grid.
    for (int l = kLevels; l >= 1; --l) {
        ls_[l] = lw_[l];
        if (l < kLevels) UpAdd(ls_[l + 1].data(), n_ >> (l + 1), ls_[l].data(), 1.0f, row_);
    }
    std::fill(asum_.begin(), asum_.end(), 0.0f);
    UpAdd(ls_[1].data(), n_ >> 1, asum_.data(), 1.0f, row_);
    for (size_t c = 0; c < asum_.size(); ++c)
        if (depth_[c] <= 0.0f) asum_[c] = 0.0f;
    // Each cell's wet neighbours (a dry one, or the square's edge, is a wall: the surface there is
    // taken as here), and how fast it loses its motion: soaked up at the square's edges, and where
    // the water runs out on the beach, by the bottom and the breaking (a few cm deep: gone in half a
    // second).
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            const float  d = depth_[c];
            float        k = 0.0f;
            if (i > 0 && depth_[c - 1] > 0.0f) k += 1.0f;
            if (i + 1 < n_ && depth_[c + 1] > 0.0f) k += 1.0f;
            if (j > 0 && depth_[c - static_cast<size_t>(n_)] > 0.0f) k += 1.0f;
            if (j + 1 < n_ && depth_[c + static_cast<size_t>(n_)] > 0.0f) k += 1.0f;
            nw_[c]   = d > 0.0f ? k : 0.0f;
            rate_[c] = 9.0f * sponge_[c] + (d > 0.0f && d < 0.15f ? 2.0f * (1.0f - d / 0.15f) : 0.0f);
        }
    dampFor_ = -1.0f;
    weighed_ = true;
}

void WaterRipples::Laplace(const std::vector<float>& y, std::vector<float>& out, const float* weight, const float* plus) {
    // out = weight (nw y - the wet neighbours' sum) / cell^2 + plus y (no weight: 1, no plus: 0).
    // y is 0 over dry cells; the square's edges are walls.
    const float  inv2 = 1.0f / (s_.cell * s_.cell);
    const size_t n    = static_cast<size_t>(n_);
    const float* yy   = y.data();
    const float* nw   = nw_.data();
    float*       o    = out.data();
    for (int j = 0; j < n_; ++j) {
        const size_t row = static_cast<size_t>(j) * n;
        const float* up  = j + 1 < n_ ? yy + row + n : nullptr;
        const float* dn  = j > 0 ? yy + row - n : nullptr;
        for (int i = 0; i < n_; ++i) {
            const size_t c   = row + static_cast<size_t>(i);
            float        sum = (i > 0 ? yy[c - 1] : 0.0f) + (i + 1 < n_ ? yy[c + 1] : 0.0f) + (up ? up[i] : 0.0f) + (dn ? dn[i] : 0.0f);
            float        lap = (nw[c] * yy[c] - sum) * inv2;
            o[c]             = (weight ? weight[c] : 1.0f) * lap + (plus ? plus[c] * yy[c] : 0.0f);
        }
    }
}

void WaterRipples::Operate(const std::vector<float>& y, std::vector<float>& out) {
    // out = a0 Lap(y) + asum y - sum_l up^l(w_l down^l y): the vertical pull back to rest of a
    // surface y, per unit of g (y in m, out in 1/m x m).
    // (Where there is no water next to it, or the square ends, the surface is as here: the ripple
    // goes back the way it came, as off a wall. y is 0 over dry cells, so only the wet neighbours
    // count: nw y - their sum.)
    Laplace(y, out, a0_.data(), asum_.data());
    Down(y.data(), n_, ly_[1].data());
    for (int l = 2; l <= kLevels; ++l) Down(ly_[l - 1].data(), n_ >> (l - 1), ly_[l].data());
    for (int l = kLevels; l >= 1; --l) {
        std::vector<float>& s = ls_[l];
        for (size_t k = 0; k < s.size(); ++k) s[k] = lw_[l][k] * ly_[l][k];
        if (l < kLevels) UpAdd(ls_[l + 1].data(), n_ >> (l + 1), s.data(), 1.0f, row_);
    }
    UpAdd(ls_[1].data(), n_ >> 1, out.data(), -1.0f, row_);
}

void WaterRipples::Shift(int di, int dj, const WaterAt& water) {
    // The square moves by (di, dj) cells: what is in the cells it keeps comes along, the new ones
    // are flat and clean, and the water is asked about them.
    auto move = [&](std::vector<float>& f) {
        for (int j = 0; j < n_; ++j)
            for (int i = 0; i < n_; ++i) {
                const int si = i + di, sj = j + dj;
                tmp_[static_cast<size_t>(Index(i, j))] = si >= 0 && si < n_ && sj >= 0 && sj < n_ ? f[static_cast<size_t>(Index(si, sj))] : 0.0f;
            }
        f.swap(tmp_);
    };
    move(h_), move(v_), move(foam_), move(depth_), move(press_);
    ox_ += di, oz_ += dj;
    if (di > 0) Ask(n_ - di, n_, 0, n_, water);
    if (di < 0) Ask(0, -di, 0, n_, water);
    if (dj > 0) Ask(0, n_, n_ - dj, n_, water);
    if (dj < 0) Ask(0, n_, 0, -dj, water);
    weighed_ = false, texelsStale_ = true;
}

void WaterRipples::Follow(float x, float z, const WaterAt& water) {
    // (In steps of 16 cells, so that the pyramid's cells stay where they are in the world.)
    const int cx = (static_cast<int>(std::floor(x / s_.cell)) - n_ / 2) & ~15;
    const int cz = (static_cast<int>(std::floor(z / s_.cell)) - n_ / 2) & ~15;
    if (!placed_) {
        ox_ = cx, oz_ = cz, placed_ = true;
        Ask(0, n_, 0, n_, water);
        texelsStale_ = true;
        return;
    }
    const int di = cx - ox_, dj = cz - oz_;
    // (It moves once the eye is 16 cells off its middle: not every step.)
    if (std::abs(di) < 16 && std::abs(dj) < 16) return;
    if (std::abs(di) >= n_ || std::abs(dj) >= n_) {
        Reset();
        Follow(x, z, water);
        return;
    }
    Shift(di, dj, water);
}

bool WaterRipples::CellOf(float x, float z, int& i, int& j, float& fx, float& fz) const {
    if (!placed_) return false;
    const float gx = x / s_.cell - static_cast<float>(ox_) - 0.5f, gz = z / s_.cell - static_cast<float>(oz_) - 0.5f;
    i = static_cast<int>(std::floor(gx)), j = static_cast<int>(std::floor(gz));
    fx = gx - static_cast<float>(i), fz = gz - static_cast<float>(j);
    return i >= 0 && j >= 0 && i + 1 < n_ && j + 1 < n_;
}

float WaterRipples::Sample(const std::vector<float>& f, float x, float z) const {
    int   i, j;
    float fx, fz;
    if (!CellOf(x, z, i, j, fx, fz)) return 0.0f;
    const float a = f[static_cast<size_t>(Index(i, j))], b = f[static_cast<size_t>(Index(i + 1, j))];
    const float c = f[static_cast<size_t>(Index(i, j + 1))], d = f[static_cast<size_t>(Index(i + 1, j + 1))];
    return (a * (1.0f - fx) + b * fx) * (1.0f - fz) + (c * (1.0f - fx) + d * fx) * fz;
}

float     WaterRipples::Height(float x, float z) const { return Sample(h_, x, z); }
float     WaterRipples::Foam(float x, float z) const { return Sample(foam_, x, z); }
float     WaterRipples::WaterDepth(float x, float z) const {
    int   i, j;
    float fx, fz;
    if (!CellOf(x + 0.5f * s_.cell, z + 0.5f * s_.cell, i, j, fx, fz)) return 0.0f;
    return depth_[static_cast<size_t>(Index(i, j))];
}
glm::vec2 WaterRipples::Slope(float x, float z) const {
    const float e = s_.cell;
    return {(Height(x + e, z) - Height(x - e, z)) / (2.0f * e), (Height(x, z + e) - Height(x, z - e)) / (2.0f * e)};
}

void WaterRipples::Bell(const glm::vec2& at, float r, float amount, std::vector<float>& f, float reach, bool most) {
    int   i0, j0, i1, j1;
    float fr;
    const float span = reach * r;
    CellOf(at.x - span, at.y - span, i0, j0, fr, fr);
    CellOf(at.x + span, at.y + span, i1, j1, fr, fr);
    i0 = std::max(i0, 0), j0 = std::max(j0, 0), i1 = std::min(i1 + 1, n_ - 1), j1 = std::min(j1 + 1, n_ - 1);
    const float inv = 1.0f / (r * r);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            if (depth_[c] <= 0.0f) continue;
            const glm::vec2 q{(static_cast<float>(ox_ + i) + 0.5f) * s_.cell - at.x, (static_cast<float>(oz_ + j) + 0.5f) * s_.cell - at.y};
            const float v = amount * std::exp(-glm::dot(q, q) * inv);
            f[c]          = most ? (amount > 0.0f ? std::max(f[c], v) : std::min(f[c], v)) : f[c] + v;
        }
}

void WaterRipples::Touch(const glm::vec3& p, const glm::vec3& vel, float area, float dip, float dt, bool floats) {
    if (!placed_ || dt <= 0.0f || dip <= 0.0f || area <= 0.0f) return;
    // Its waterline as a bell as wide as it, holding a dent as deep as it is wide, up to a hand.
    const float r = std::clamp(std::sqrt(area / kPi), 0.6f * s_.cell, 3.0f);
    // (A piece smaller than the bell it is spread over presses that much less: many small pieces of
    // one body's skin add up to the body, not to the body times their number.)
    const float     share = std::min(1.0f, area / (kPi * r * r));
    const glm::vec2 at{p.x, p.z};
    if (floats) Bell(at, r, dip * share * std::min(0.3f * r, 0.08f), press_);
    // Moving through the water: it heaps up in front by the head of the speed (v^2 / 2g, where the
    // water meeting it stops), and falls away in its lee. The parts of a person (legs, hips, chest,
    // arms) are one body going through it: where they are side by side the water heaps up by the
    // head of the fastest, not by the sum of them (wakeIn_ / wakeOut_, the most of each this step).
    const glm::vec2 flat{vel.x, vel.z};
    const float     u = glm::length(flat);
    if (u > 0.05f) {
        const glm::vec2 way  = flat / u;
        const float     head = dip * share * std::min(u * u / (2.0f * kG), 0.35f);
        Bell(at + way * (0.8f * r), r, -head, floats ? press_ : wakeOut_, 2.2f, !floats);
        Bell(at - way * (0.8f * r), r, 0.6f * head, floats ? press_ : wakeIn_, 2.2f, !floats);
    }
    // Plunging down through it pushes the water down and out; lifting out pulls it up after it. (As
    // fast as a bob or a stroke: what falls in hard is Impact's, its crater.)
    if (std::abs(vel.y) > 0.05f) {
        const float push = (vel.y < 0.0f ? 1.0f : -0.6f) * dip * share * std::min(vel.y * vel.y / (2.0f * kG), 0.05f);
        Bell(at, r, push, floats ? press_ : push > 0.0f ? wakeIn_ : wakeOut_, 2.2f, !floats);
    }
    pressed_ = true;
    // Churned white where it moves through the surface faster than a slow wade, and where it goes
    // up and down through it fast.
    const float churn = dip * std::sqrt(share) * (2.2f * std::max(u - 0.25f, 0.0f) + 0.8f * std::max(std::abs(vel.y) - 0.4f, 0.0f)) * dt;
    if (churn > 0.0f) {
        int   i0, j0, i1, j1;
        float fr;
        const float span = 2.2f * r;
        CellOf(at.x - span, at.y - span, i0, j0, fr, fr);
        CellOf(at.x + span, at.y + span, i1, j1, fr, fr);
        i0 = std::max(i0, 0), j0 = std::max(j0, 0), i1 = std::min(i1 + 1, n_ - 1), j1 = std::min(j1 + 1, n_ - 1);
        const float inv = 1.0f / (r * r);
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const size_t c = static_cast<size_t>(Index(i, j));
                if (depth_[c] <= 0.0f) continue;
                const glm::vec2 q{(static_cast<float>(ox_ + i) + 0.5f) * s_.cell - at.x, (static_cast<float>(oz_ + j) + 0.5f) * s_.cell - at.y};
                foam_[c] = std::min(foam_[c] + churn * std::exp(-glm::dot(q, q) * inv) * (0.7f + 0.6f * Hash(ox_ + i, oz_ + j)), 1.6f);
            }
    }
    texelsStale_ = true;
}

float WaterRipples::Impact(const glm::vec3& p, float radius, float energy) {
    if (!placed_ || energy <= 0.0f) return 0.0f;
    // The crater: as wide as half again what went in (the cavity opens wider than the body), and as
    // deep as holds the waves' share of the energy, h = -D (1 - s^2/r^2) e^(-s^2/r^2): a hole with
    // a rim round it, as much water heaped up as is pushed out. Its energy (the water lifted and
    // lowered against gravity) is pi rho g r^2 D^2 / 8. No deeper than one and a half times as wide,
    // nor than a metre: past that the energy goes up as spray. No narrower than two cells: a hole
    // narrower than that puts its energy into ripples shorter than the grid carries (they would be
    // gone in a second), so it is spread to the narrowest the grid carries, its energy kept.
    const float r = std::clamp(1.5f * radius, 2.0f * s_.cell, 3.0f);
    float       d = std::sqrt(8.0f * kWaveShare * energy / (kPi * kRho * kG * r * r));
    d             = std::min({d, 1.5f * r, 1.0f});
    const float inv = 1.0f / (r * r);
    int         i0, j0, i1, j1;
    float       fr;
    const float reach = 3.0f * r;
    CellOf(p.x - reach, p.z - reach, i0, j0, fr, fr);
    CellOf(p.x + reach, p.z + reach, i1, j1, fr, fr);
    i0 = std::max(i0, 0), j0 = std::max(j0, 0), i1 = std::min(i1 + 1, n_ - 1), j1 = std::min(j1 + 1, n_ - 1);
    // White water: as far out as the energy reaches (a person dropping in, a metre round; a car,
    // several), as thick as the energy, broken up, not a disc.
    const float foamR = 0.8f * r + 0.02f * std::sqrt(energy), foamInv = 1.0f / (foamR * foamR);
    const float white = std::clamp(0.35f * std::log10(1.0f + energy), 0.15f, 1.6f);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            if (depth_[c] <= 0.0f) continue;
            const glm::vec2 q{(static_cast<float>(ox_ + i) + 0.5f) * s_.cell - p.x, (static_cast<float>(oz_ + j) + 0.5f) * s_.cell - p.z};
            const float     s2 = glm::dot(q, q) * inv;
            h_[c] -= d * (1.0f - s2) * std::exp(-s2);
        }
    {
        const float span = 2.0f * foamR;
        CellOf(p.x - span, p.z - span, i0, j0, fr, fr);
        CellOf(p.x + span, p.z + span, i1, j1, fr, fr);
        i0 = std::max(i0, 0), j0 = std::max(j0, 0), i1 = std::min(i1 + 1, n_ - 1), j1 = std::min(j1 + 1, n_ - 1);
        for (int j = j0; j <= j1; ++j)
            for (int i = i0; i <= i1; ++i) {
                const size_t c = static_cast<size_t>(Index(i, j));
                if (depth_[c] <= 0.0f) continue;
                const glm::vec2 q{(static_cast<float>(ox_ + i) + 0.5f) * s_.cell - p.x, (static_cast<float>(oz_ + j) + 0.5f) * s_.cell - p.z};
                foam_[c] = std::min(foam_[c] + white * std::exp(-glm::dot(q, q) * foamInv) * (0.45f + 1.1f * Hash(ox_ + i + 7, oz_ + j)), 1.6f);
            }
    }
    texelsStale_ = true;
    return kPi * kRho * kG * r * r * d * d / 8.0f;
}

void WaterRipples::Drop(const glm::vec3& p, float mass, float speed) {
    int   i, j;
    float fx, fz;
    if (mass <= 0.0f || !CellOf(p.x - 0.0f, p.z - 0.0f, i, j, fx, fz)) return;
    // It punches a dimple a few times its own volume (more the faster it comes), spread over the four
    // cells round it, and a little white of the air it takes down.
    const float dimple = (3.0f + 0.4f * std::max(speed, 0.0f)) * mass / kRho / (s_.cell * s_.cell);
    const float fleck  = std::min(3.0f * mass, 0.3f);
    const float w[4]   = {(1.0f - fx) * (1.0f - fz), fx * (1.0f - fz), (1.0f - fx) * fz, fx * fz};
    const int   c[4]   = {Index(i, j), Index(i + 1, j), Index(i, j + 1), Index(i + 1, j + 1)};
    for (int k = 0; k < 4; ++k) {
        const size_t q = static_cast<size_t>(c[k]);
        if (depth_[q] <= 0.0f) continue;
        h_[q] -= dimple * w[k];
        foam_[q] = std::min(foam_[q] + fleck * w[k], 1.6f);
    }
    texelsStale_ = true;
}

void WaterRipples::Splash(const glm::vec3& p, float radius, float depth, float foam) {
    if (!placed_ || radius <= 0.0f) return;
    const float r = std::max(radius, 0.7f * s_.cell), reach = 2.5f * r;
    int         i0, j0, i1, j1;
    float       f;
    CellOf(p.x - reach, p.z - reach, i0, j0, f, f);
    CellOf(p.x + reach, p.z + reach, i1, j1, f, f);
    i0 = std::max(i0, 0), j0 = std::max(j0, 0), i1 = std::min(i1 + 1, n_ - 1), j1 = std::min(j1 + 1, n_ - 1);
    const float inv = 1.0f / (r * r), invFoam = 1.0f / (1.96f * r * r);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            if (depth_[c] <= 0.0f) continue;
            const glm::vec2 q{(static_cast<float>(ox_ + i) + 0.5f) * s_.cell - p.x, (static_cast<float>(oz_ + j) + 0.5f) * s_.cell - p.z};
            const float     d2 = glm::dot(q, q);
            h_[c] -= depth * std::exp(-d2 * inv);
            // White water thrown out round it, broken up, not a disc.
            if (foam > 0.0f) foam_[c] = std::min(foam_[c] + foam * std::exp(-d2 * invFoam) * (0.45f + 1.1f * Hash(ox_ + i + 7, oz_ + j)), 1.6f);
        }
    texelsStale_ = true;
}

void WaterRipples::Step(float dt) {
    if (!placed_ || dt <= 0.0f) return;
    const auto t0 = std::chrono::steady_clock::now();
    if (!weighed_) Weigh();
    if (pressed_) {
        for (size_t c = 0; c < press_.size(); ++c) press_[c] += wakeIn_[c] + wakeOut_[c];
        std::fill(wakeIn_.begin(), wakeIn_.end(), 0.0f), std::fill(wakeOut_.begin(), wakeOut_.end(), 0.0f);
    }
    // Fresh (just placed, or Reset): what floats is already sunk in its dent, not dropped onto flat
    // water (every boat and crate in sight would ring at once).
    if (seat_) {
        for (size_t c = 0; c < h_.size(); ++c)
            if (depth_[c] > 0.0f) h_[c] -= press_[c];
        seat_ = false;
    }
    // Substeps of at most 1/60 s (the fastest wave the grid holds turns 0.2 rad in one).
    const int   steps = std::clamp(static_cast<int>(std::ceil(dt * 60.0f - 1e-3f)), 1, 4);
    const float h     = dt / static_cast<float>(steps);
    const float keep  = std::exp(-h / std::max(s_.fade, 0.05f));
    // The short ripples' loss (what the grid cannot carry well, and what a real surface's film and
    // the churn take off the shortest): a hyperviscosity on the surface's motion, nu k^4, set so
    // that the grid's shortest ripple goes in `shortFade` s. It spares the long ones (real water
    // keeps a ripple of a metre for minutes): 0.5 m along the grid ~4 s, 1 m ~16 s, 2 m ~3 min.
    const float c2   = s_.cell * s_.cell;
    const float nu   = c2 * c2 / (64.0f * std::max(s_.shortFade, 0.05f));
    if (std::abs(dampFor_ - h) > 1e-7f) {
        for (size_t c = 0; c < damp_.size(); ++c) damp_[c] = std::exp(-h * rate_[c]);
        dampFor_ = h;
    }
    for (int step = 0; step < steps; ++step) {
        // What pulls the surface back to rest: its height over the rest plus what presses on it.
        for (size_t c = 0; c < h_.size(); ++c) y_[c] = depth_[c] > 0.0f ? h_[c] + press_[c] : 0.0f;
        Operate(y_, acc_);
        // The surface's motion: pulled back by g times that, its short ripples worn down (nu L^2 v,
        // L = - Lap over the wet cells), kept as `keep` and the cell's damping say.
        Laplace(v_, tmp_, nullptr, nullptr);
        for (size_t c = 0; c < h_.size(); ++c)
            if (depth_[c] <= 0.0f) tmp_[c] = 0.0f;
        Laplace(tmp_, y_, nullptr, nullptr);
        const float* dp = damp_.data();
        for (size_t c = 0; c < h_.size(); ++c) {
            const float vel = (v_[c] - kG * acc_[c] * h - nu * y_[c] * h) * keep * dp[c];
            v_[c]           = depth_[c] > 0.0f ? vel : 0.0f;
        }
        for (size_t c = 0; c < h_.size(); ++c) h_[c] = depth_[c] > 0.0f ? (h_[c] + v_[c] * h) * dp[c] : 0.0f;
    }
    // ---- Foam: made where a ripple breaks, spread a little, carried by the current, bursting. ----
    const float life = std::max(s_.foamLife, 0.1f);
    float       most = 0.0f, rise = 0.0f, motion = 0.0f, white = 0.0f;
    int         wet  = 0;
    const float spread = std::min(0.2f, 0.015f * dt / (s_.cell * s_.cell));
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            if (depth_[c] <= 0.0f) {
                tmp_[c] = 0.0f;
                continue;
            }
            float f = foam_[c];
            if (i > 0 && j > 0 && i + 1 < n_ && j + 1 < n_) {
                const float sx = (h_[c + 1] - h_[c - 1]) / (2.0f * s_.cell), sz = (h_[c + static_cast<size_t>(n_)] - h_[c - static_cast<size_t>(n_)]) / (2.0f * s_.cell);
                const float steep = std::sqrt(sx * sx + sz * sz);
                // (Not where something floats: its own dent is no breaking crest.)
                if (steep > kBreak && press_[c] < 0.005f) f += (steep - kBreak) * 4.0f * dt;
                f += spread * (foam_[c - 1] + foam_[c + 1] + foam_[c - static_cast<size_t>(n_)] + foam_[c + static_cast<size_t>(n_)] - 4.0f * foam_[c]);
            }
            // Thick foam lasts; a thin film of it bursts away quickly.
            f       = std::max(0.0f, f * std::exp(-dt / life) - 0.025f * dt);
            tmp_[c] = std::min(f, 1.6f);
            most    = std::max(most, std::abs(h_[c]));
            const float yc = h_[c] + press_[c];
            rise += yc * yc;
            motion += v_[c] * v_[c] / kOmega2;
            white += tmp_[c];
            ++wet;
        }
    foam_.swap(tmp_);
    drift_ += current_ * dt;
    const int si = static_cast<int>(std::trunc(drift_.x / s_.cell)), sj = static_cast<int>(std::trunc(drift_.y / s_.cell));
    if (si != 0 || sj != 0) {
        // Carried a whole cell (or more) by the current: the foam moves on by as many.
        for (int j = 0; j < n_; ++j)
            for (int i = 0; i < n_; ++i) {
                const int from = Index(i - si, j - sj);
                tmp_[static_cast<size_t>(Index(i, j))] = i - si >= 0 && i - si < n_ && j - sj >= 0 && j - sj < n_ && depth_[static_cast<size_t>(Index(i, j))] > 0.0f ? foam_[static_cast<size_t>(from)] : 0.0f;
            }
        foam_.swap(tmp_);
        drift_ -= glm::vec2(static_cast<float>(si), static_cast<float>(sj)) * s_.cell;
    }
    // What pressed on it is pressed anew next step.
    if (pressed_) std::fill(press_.begin(), press_.end(), 0.0f), pressed_ = false;
    const float cellArea = s_.cell * s_.cell;
    stats_.most   = most;
    stats_.moving = 0.5f * kRho * kG * motion * cellArea;
    stats_.energy = 0.5f * kRho * kG * rise * cellArea + stats_.moving;
    stats_.foam   = white * cellArea;
    stats_.wet    = wet;
    stats_.ms     = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
    texelsStale_  = true;
}

const std::vector<float>& WaterRipples::Texels() {
    if (!texelsStale_) return texels_;
    texels_.resize(static_cast<size_t>(n_) * static_cast<size_t>(n_) * 4u);
    const float inv2 = 1.0f / (2.0f * s_.cell);
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            float*       t = &texels_[c * 4u];
            const float  l = h_[static_cast<size_t>(Index(std::max(i - 1, 0), j))], r = h_[static_cast<size_t>(Index(std::min(i + 1, n_ - 1), j))];
            const float  d = h_[static_cast<size_t>(Index(i, std::max(j - 1, 0)))], u = h_[static_cast<size_t>(Index(i, std::min(j + 1, n_ - 1)))];
            t[0] = h_[c], t[1] = foam_[c], t[2] = (r - l) * inv2, t[3] = (u - d) * inv2;
        }
    texelsStale_ = false;
    return texels_;
}

glm::vec4 WaterRipples::Rect() const {
    const float size = static_cast<float>(n_) * s_.cell;
    return {static_cast<float>(ox_) * s_.cell, static_cast<float>(oz_) * s_.cell, 1.0f / size, 1.0f / size};
}

}  // namespace loco
