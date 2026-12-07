#include "world/TerrainPaint.h"

#include <algorithm>
#include <cmath>

#include "world/Level.h"

namespace loco {

namespace {

bool HasWeights(const LevelHeightfield& f) {
    return f.weights && f.columns >= 2 && f.rows >= 2 &&
           f.weights->size() == static_cast<size_t>(f.columns) * static_cast<size_t>(f.rows) * LevelHeightfield::kLayers;
}

// Between the four vertices round (fx, fz) (in vertices from the corner, inside the field).
std::array<float, 8> Between(const LevelHeightfield& f, float fx, float fz) {
    const int   i = std::min(static_cast<int>(fx), f.columns - 2), j = std::min(static_cast<int>(fz), f.rows - 2);
    const float u = fx - static_cast<float>(i), v = fz - static_cast<float>(j);
    const uint8_t* w = f.weights->data();
    auto at = [&](int ii, int jj) { return w + (static_cast<size_t>(jj) * f.columns + ii) * LevelHeightfield::kLayers; };
    const uint8_t *a = at(i, j), *b = at(i + 1, j), *c = at(i, j + 1), *d = at(i + 1, j + 1);
    std::array<float, 8> out{};
    float sum = 0.0f;
    for (int k = 0; k < LevelHeightfield::kLayers; ++k) {
        out[k] = (a[k] * (1.0f - u) * (1.0f - v) + b[k] * u * (1.0f - v) + c[k] * (1.0f - u) * v + d[k] * u * v);
        sum += out[k];
    }
    // (Each vertex's bytes sum to 255, give or take the rounding: brought back to 1.)
    if (sum > 0.0f)
        for (float& x : out) x /= sum;
    return out;
}

}  // namespace

std::array<float, 8> TerrainWeights(const LevelHeightfield& f, float x, float z) {
    if (!HasWeights(f) || !f.Covers(x, z)) return {};
    return Between(f, (x - f.corner.x) / f.spacing, (z - f.corner.y) / f.spacing);
}

std::array<float, 8> TerrainAlphas(const std::array<float, 8>& w) {
    std::array<float, 8> a{};
    float under = w[0];
    a[0]        = 1.0f;
    for (int k = 1; k < 8; ++k) {
        under += w[k];
        a[k] = under > 1e-6f ? w[k] / under : 0.0f;
    }
    return a;
}

bool TerrainPaint(const LevelHeightfield& f, int size, std::vector<uint8_t>& first, std::vector<uint8_t>& second) {
    if (!HasWeights(f) || size < 2) return false;
    const size_t texels = static_cast<size_t>(size) * static_cast<size_t>(size);
    first.assign(texels * 4u, 0);
    second.assign(texels * 4u, 0);
    const float sx = static_cast<float>(f.columns - 1) / static_cast<float>(size), sz = static_cast<float>(f.rows - 1) / static_cast<float>(size);
    for (int ty = 0; ty < size; ++ty) {
        const float fz = std::clamp((static_cast<float>(ty) + 0.5f) * sz, 0.0f, static_cast<float>(f.rows - 1));
        for (int tx = 0; tx < size; ++tx) {
            const float                fx = std::clamp((static_cast<float>(tx) + 0.5f) * sx, 0.0f, static_cast<float>(f.columns - 1));
            const std::array<float, 8> a  = TerrainAlphas(Between(f, fx, fz));
            const size_t               o  = (static_cast<size_t>(ty) * size + tx) * 4u;
            for (int k = 0; k < 4; ++k) {
                first[o + k]  = static_cast<uint8_t>(std::lround(std::clamp(a[k], 0.0f, 1.0f) * 255.0f));
                second[o + k] = static_cast<uint8_t>(std::lround(std::clamp(a[k + 4], 0.0f, 1.0f) * 255.0f));
            }
        }
    }
    return true;
}

}  // namespace loco
