#include "world/Marks.h"

#include <algorithm>
#include <cmath>

#include "vehicle/Car.h"

namespace loco {

glm::quat MarkTurn(const glm::vec3& normal, const glm::vec3& along) {
    const glm::vec3 z = glm::normalize(normal);
    glm::vec3       y = along - z * glm::dot(along, z);
    if (glm::dot(y, y) < 1e-8f) y = std::abs(z.y) < 0.9f ? glm::vec3(0.0f, 1.0f, 0.0f) - z * z.y : glm::vec3(1.0f, 0.0f, 0.0f) - z * z.x;
    y = glm::normalize(y);
    return glm::normalize(glm::quat_cast(glm::mat3(glm::cross(y, z), y, z)));
}

void MarkLayer::Clear() {
    marks_.clear();
    skidFrom_.clear();
    next_ = 0;
}

void MarkLayer::Add(const Mark& mark) {
    if (marks_.size() < kKept) marks_.push_back(mark);
    else marks_[next_++ % kKept] = mark;
}

void MarkLayer::AddBulletHole(const glm::vec3& point, const glm::vec3& normal) {
    if (glm::dot(normal, normal) < 0.5f) return;
    Mark d;
    d.pos = point;
    // Turned by where it is: no two holes the same way up.
    d.rot       = MarkTurn(normal, glm::vec3(std::sin(point.x * 37.0f + point.z * 11.0f), std::cos(point.y * 29.0f), std::sin(point.z * 41.0f)));
    d.half      = {0.045f, 0.045f, 0.03f};
    d.color     = {0.012f, 0.011f, 0.010f, 1.0f};
    d.kind      = 0;
    d.roughness = 0.95f;
    Add(d);
}

void MarkLayer::AddBlood(const glm::vec3& point, const glm::vec3& normal, float radius) {
    if (glm::dot(normal, normal) < 0.5f || radius <= 0.0f) return;
    Mark d;
    d.pos = point;
    // On a wall its y is the way up (it runs down the other way); on the ground, any way.
    const bool wall = std::abs(normal.y) < 0.5f;
    d.rot       = MarkTurn(normal, wall ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(std::sin(point.x * 31.0f + point.z * 17.0f), 0.0f, std::cos(point.x * 13.0f - point.z * 23.0f)));
    d.half      = {radius, radius * (wall ? 1.6f : 1.0f), std::max(0.03f, radius * 0.3f)};
    if (wall) d.pos.y -= radius * 0.5f;
    d.color     = {0.085f, 0.004f, 0.004f, 0.92f};
    d.kind      = 3;
    d.roughness = 0.22f;
    Add(d);
}

void MarkLayer::AddScorch(const glm::vec3& point, const glm::vec3& normal, float radius) {
    if (glm::dot(normal, normal) < 0.5f || radius <= 0.0f) return;
    Mark d;
    d.pos       = point;
    d.rot       = MarkTurn(normal, glm::vec3(std::sin(point.x * 37.0f + point.z * 11.0f), std::cos(point.y * 29.0f), std::sin(point.z * 41.0f)));
    d.half      = {radius, radius, std::max(0.08f, radius * 0.25f)};
    d.color     = {0.012f, 0.011f, 0.010f, 0.93f};
    d.kind      = 4;
    d.roughness = 0.96f;
    Add(d);
}

void MarkLayer::UpdateSkids(const std::vector<std::unique_ptr<Car>>& cars) {
    skidFrom_.resize(cars.size() * 4, glm::vec4(0.0f));
    for (size_t c = 0; c < cars.size(); ++c) {
        for (int w = 0; w < 4; ++w) {
            const WheelState& wheel = cars[c]->vehicle.Wheel(w);
            glm::vec4&        from  = skidFrom_[c * 4 + static_cast<size_t>(w)];
            if (!wheel.grounded || wheel.slide < kSlide) {
                from.w = 0.0f;
                continue;
            }
            if (from.w < 0.5f) {
                from = glm::vec4(wheel.contact, 1.0f);
                continue;
            }
            const glm::vec3 gone = wheel.contact - glm::vec3(from);
            const float     len  = glm::length(gone);
            if (len < kSkidPiece) continue;
            if (len < 1.5f) {  // (further: the car was moved, not driven)
                Mark d;
                d.pos       = glm::vec3(from) + gone * 0.5f;
                d.rot       = MarkTurn(wheel.normal, gone);
                d.half      = {0.10f, len * 0.5f + 0.06f, 0.04f};  // each piece runs a little into the next
                d.color     = {0.010f, 0.010f, 0.011f, 0.35f + 0.45f * glm::clamp((wheel.slide - kSlide) / (1.0f - kSlide), 0.0f, 1.0f)};
                d.kind      = 2;
                d.roughness = 0.75f;
                Add(d);
            }
            from = glm::vec4(wheel.contact, 1.0f);
        }
    }
}

std::vector<Mark> MarkLayer::Nearest(const Level& level, const glm::vec3& eye, size_t count, float reach) const {
    std::vector<std::pair<float, Mark>> all;
    all.reserve(marks_.size() + level.decals.size());
    for (const Mark& m : marks_) all.push_back({glm::distance(eye, m.pos), m});
    for (const LevelDecal& l : level.decals) {
        Mark d;
        d.pos       = l.pos;
        d.rot       = MarkTurn(l.normal, l.kind == 2 ? l.along : glm::vec3(std::sin(l.pos.x * 3.1f), 0.2f, std::cos(l.pos.z * 2.3f)));
        d.half      = l.kind == 2 ? glm::vec3(0.10f, l.radius, 0.04f) : glm::vec3(l.radius, l.radius, 0.05f);
        d.color     = glm::vec4(l.color, l.strength);
        d.kind      = l.kind;
        d.roughness = l.roughness;
        all.push_back({glm::distance(eye, l.pos), d});
    }
    // Which of them: the nearest, a large one counting as nearer than a speck at the same distance
    // (a pool under a body is seen from across a street, a drop is not). Ranked by distance alone,
    // a wall's stain went out as soon as sixty-four specks lay nearer the eye.
    auto rank = [](const std::pair<float, Mark>& m) { return m.first / (0.35f + 6.0f * std::max(m.second.half.x, m.second.half.y)); };
    const size_t keep = std::min(all.size(), count), ranked = std::min(all.size(), count + 1);
    std::partial_sort(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(ranked), all.end(), [&](const auto& a, const auto& b) { return rank(a) < rank(b); });
    // None goes out at a stroke: those nearest in rank to the first one left out are faint (as is
    // anything near the end of the reach), so that one giving its place to another does it unseen.
    const float last = all.size() > count ? rank(all[count]) : 1e30f;
    std::vector<Mark> shown;
    for (size_t i = 0; i < keep; ++i) {
        if (all[i].first >= reach) continue;
        Mark m = all[i].second;
        m.color.a *= glm::clamp((reach - all[i].first) / (0.2f * reach), 0.0f, 1.0f);
        if (last < 1e29f) m.color.a *= glm::clamp((last - rank(all[i])) / (0.25f * last), 0.0f, 1.0f);
        shown.push_back(m);
    }
    return shown;
}

}  // namespace loco
