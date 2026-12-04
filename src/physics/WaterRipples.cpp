#include "physics/WaterRipples.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace loco {

namespace {

constexpr float kPi     = 3.14159265f;
constexpr int   kSponge = 14;     // cells along each edge that soak the ripples up
constexpr float kBreak  = 0.16f;  // a ripple's slope over which its crest breaks into foam

inline float Hash(int i, int j) {
    uint32_t h = static_cast<uint32_t>(i) * 0x8da6b343u ^ static_cast<uint32_t>(j) * 0xd8163841u;
    h ^= h >> 13, h *= 0x5bd1e995u, h ^= h >> 15;
    return static_cast<float>(h & 0xffffu) / 65535.0f;
}

}  // namespace

WaterRipples::WaterRipples(const Settings& s) : s_(s) {
    n_ = std::max(16, s_.cells);
    const size_t count = static_cast<size_t>(n_) * static_cast<size_t>(n_);
    h_.assign(count, 0.0f), v_.assign(count, 0.0f), foam_.assign(count, 0.0f), tmp_.assign(count, 0.0f), wet_.assign(count, 0.0f);
    sponge_.assign(count, 0.0f);
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const int e = std::min(std::min(i, j), std::min(n_ - 1 - i, n_ - 1 - j));
            if (e < kSponge) {
                const float t                      = 1.0f - static_cast<float>(e) / kSponge;
                sponge_[static_cast<size_t>(Index(i, j))] = t * t;
            }
        }
}

void WaterRipples::Reset() {
    std::fill(h_.begin(), h_.end(), 0.0f), std::fill(v_.begin(), v_.end(), 0.0f), std::fill(foam_.begin(), foam_.end(), 0.0f);
    std::fill(wet_.begin(), wet_.end(), 0.0f);
    placed_ = false, texelsStale_ = true, drift_ = glm::vec2(0.0f);
    stats_  = Stats{};
}

void WaterRipples::Ask(int i0, int i1, int j0, int j1, const WaterAt& water) {
    // Each cell: how fast a ripple runs over it, as a share of `speed`, squared (0: no water). In
    // water shallower than a ripple is long, it runs slower (sqrt(g depth)): the rings bunch up and
    // steepen coming into the shore.
    const float c2 = s_.speed * s_.speed;
    for (int j = std::max(j0, 0); j < std::min(j1, n_); ++j)
        for (int i = std::max(i0, 0); i < std::min(i1, n_); ++i) {
            const float x = (static_cast<float>(ox_ + i) + 0.5f) * s_.cell, z = (static_cast<float>(oz_ + j) + 0.5f) * s_.cell;
            float       surface = 0.0f, ground = -1e9f;
            float       k       = 0.0f;
            if (water && water(x, z, surface, ground)) {
                const float depth = surface - ground;
                if (depth > 0.03f) k = std::clamp(9.81f * depth / c2, 0.04f, 1.0f);
            }
            const size_t c = static_cast<size_t>(Index(i, j));
            wet_[c]        = k;
            if (k == 0.0f) h_[c] = v_[c] = foam_[c] = 0.0f;
        }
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
    move(h_), move(v_), move(foam_), move(wet_);
    ox_ += di, oz_ += dj;
    if (di > 0) Ask(n_ - di, n_, 0, n_, water);
    if (di < 0) Ask(0, -di, 0, n_, water);
    if (dj > 0) Ask(0, n_, n_ - dj, n_, water);
    if (dj < 0) Ask(0, n_, 0, -dj, water);
    texelsStale_ = true;
}

void WaterRipples::Follow(float x, float z, const WaterAt& water) {
    const int cx = static_cast<int>(std::floor(x / s_.cell)) - n_ / 2;
    const int cz = static_cast<int>(std::floor(z / s_.cell)) - n_ / 2;
    if (!placed_) {
        ox_ = cx, oz_ = cz, placed_ = true;
        Ask(0, n_, 0, n_, water);
        texelsStale_ = true;
        return;
    }
    const int di = cx - ox_, dj = cz - oz_;
    // (It moves once the eye is 8 cells off its middle: not every step.)
    if (std::abs(di) < 8 && std::abs(dj) < 8) return;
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
glm::vec2 WaterRipples::Slope(float x, float z) const {
    const float e = s_.cell;
    return {(Height(x + e, z) - Height(x - e, z)) / (2.0f * e), (Height(x, z + e) - Height(x, z - e)) / (2.0f * e)};
}

void WaterRipples::Touch(const glm::vec3& p, const glm::vec3& vel, float area, float dip, float dt) {
    if (!placed_ || dt <= 0.0f || dip <= 0.0f || area <= 0.0f) return;
    // The dent its waterline makes (a bell as wide as it), as deep as it is wide, up to a hand.
    const float     r     = std::clamp(std::sqrt(area / kPi), 0.6f * s_.cell, 3.0f);
    // (A piece smaller than the bell it is spread over moves that much less water: many small
    // pieces of one body's skin add up to the body, not to the body times their number.)
    const float     share = std::min(1.0f, area / (kPi * r * r));
    const float     dent  = dip * share * std::min(0.3f * r, 0.08f);
    const glm::vec2 now{p.x, p.z}, was = now - glm::vec2(vel.x, vel.z) * dt;
    // Churned white where it moves through the surface faster than a slow wade, and where it goes
    // up and down through it fast.
    const float churn = dip * std::sqrt(share) * (2.2f * std::max(glm::length(glm::vec2(vel.x, vel.z)) - 0.25f, 0.0f) + 0.8f * std::max(std::abs(vel.y) - 0.4f, 0.0f)) * dt;
    const float reach = 2.2f * r + glm::length(now - was);
    int         i0, j0, i1, j1;
    float       f;
    CellOf(std::min(now.x, was.x) - reach, std::min(now.y, was.y) - reach, i0, j0, f, f);
    CellOf(std::max(now.x, was.x) + reach, std::max(now.y, was.y) + reach, i1, j1, f, f);
    i0 = std::max(i0, 0), j0 = std::max(j0, 0), i1 = std::min(i1 + 1, n_ - 1), j1 = std::min(j1 + 1, n_ - 1);
    const float inv = 1.0f / (r * r);
    for (int j = j0; j <= j1; ++j)
        for (int i = i0; i <= i1; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            if (wet_[c] <= 0.0f) continue;
            const glm::vec2 q{(static_cast<float>(ox_ + i) + 0.5f) * s_.cell, (static_cast<float>(oz_ + j) + 0.5f) * s_.cell};
            const float     gNow = std::exp(-glm::dot(q - now, q - now) * inv), gWas = std::exp(-glm::dot(q - was, q - was) * inv);
            // Moved from `was` to `now`: the dent with it (water heaped up ahead, falling in behind),
            // deeper as it goes down through the surface, shallower as it comes up.
            h_[c] += dent * (gWas - gNow) + 0.25f * dip * share * vel.y * dt * gNow;
            if (churn > 0.0f) foam_[c] = std::min(foam_[c] + churn * gNow * (0.7f + 0.6f * Hash(ox_ + i, oz_ + j)), 1.6f);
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
            if (wet_[c] <= 0.0f) continue;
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
    // (The wave equation is stable while a ripple crosses under half a cell a substep.)
    const int   steps = std::clamp(static_cast<int>(std::ceil(dt * s_.speed / (0.45f * s_.cell))), 1, 6);
    const float h     = dt / static_cast<float>(steps);
    const float c2    = s_.speed * s_.speed / (s_.cell * s_.cell);
    const float keep  = std::exp(-h / std::max(s_.fade, 0.05f));
    for (int step = 0; step < steps; ++step) {
        for (int j = 0; j < n_; ++j)
            for (int i = 0; i < n_; ++i) {
                const size_t c = static_cast<size_t>(Index(i, j));
                const float  k = wet_[c];
                if (k <= 0.0f) continue;
                const float hc = h_[c];
                // (Where there is no water next to it, or the square ends, the surface is as here:
                // the ripple goes back the way it came, as off a wall.)
                auto at = [&](int ii, int jj) {
                    if (ii < 0 || jj < 0 || ii >= n_ || jj >= n_) return hc;
                    const size_t o = static_cast<size_t>(Index(ii, jj));
                    return wet_[o] > 0.0f ? h_[o] : hc;
                };
                const float lap = at(i - 1, j) + at(i + 1, j) + at(i, j - 1) + at(i, j + 1) - 4.0f * hc;
                float       vel = (v_[c] + c2 * k * lap * h) * keep;
                vel *= std::exp(-h * 9.0f * sponge_[c]);
                v_[c] = vel;
            }
        for (size_t c = 0; c < h_.size(); ++c) {
            if (wet_[c] <= 0.0f) continue;
            h_[c] = (h_[c] + v_[c] * h) * std::exp(-h * 9.0f * sponge_[c]);
        }
    }
    // ---- Foam: made where a ripple breaks, spread a little, carried by the current, bursting. ----
    const float life = std::max(s_.foamLife, 0.1f);
    float       most = 0.0f, energy = 0.0f, white = 0.0f;
    int         wet  = 0;
    const float spread = std::min(0.2f, 0.015f * dt / (s_.cell * s_.cell));
    for (int j = 0; j < n_; ++j)
        for (int i = 0; i < n_; ++i) {
            const size_t c = static_cast<size_t>(Index(i, j));
            if (wet_[c] <= 0.0f) {
                tmp_[c] = 0.0f;
                continue;
            }
            float f = foam_[c];
            if (i > 0 && j > 0 && i + 1 < n_ && j + 1 < n_) {
                const float sx = (h_[c + 1] - h_[c - 1]) / (2.0f * s_.cell), sz = (h_[c + static_cast<size_t>(n_)] - h_[c - static_cast<size_t>(n_)]) / (2.0f * s_.cell);
                const float steep = std::sqrt(sx * sx + sz * sz);
                if (steep > kBreak) f += (steep - kBreak) * 4.0f * dt;
                f += spread * (foam_[c - 1] + foam_[c + 1] + foam_[c - static_cast<size_t>(n_)] + foam_[c + static_cast<size_t>(n_)] - 4.0f * foam_[c]);
            }
            // Thick foam lasts; a thin film of it bursts away quickly.
            f       = std::max(0.0f, f * std::exp(-dt / life) - 0.025f * dt);
            tmp_[c] = std::min(f, 1.6f);
            most    = std::max(most, std::abs(h_[c]));
            energy += h_[c] * h_[c] + (v_[c] / s_.speed) * (v_[c] / s_.speed);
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
                tmp_[static_cast<size_t>(Index(i, j))] = i - si >= 0 && i - si < n_ && j - sj >= 0 && j - sj < n_ && wet_[static_cast<size_t>(Index(i, j))] > 0.0f ? foam_[static_cast<size_t>(from)] : 0.0f;
            }
        foam_.swap(tmp_);
        drift_ -= glm::vec2(static_cast<float>(si), static_cast<float>(sj)) * s_.cell;
    }
    stats_.most   = most;
    stats_.energy = energy * s_.cell * s_.cell;
    stats_.foam   = white * s_.cell * s_.cell;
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
