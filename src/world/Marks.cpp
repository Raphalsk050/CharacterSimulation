#include "world/Marks.h"

#include <algorithm>
#include <cstddef>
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

bool MarkView::Sees(const glm::vec3& centre, float radius) const {
    if (!frustum) return true;
    // The frustum's sides and its near end, from the rows of the matrix (clip space -w..w); its
    // far end is the reach's to judge.
    const glm::mat4& m = viewProj;
    auto             row = [&](int r) { return glm::vec4(m[0][r], m[1][r], m[2][r], m[3][r]); };
    const glm::vec4  w = row(3);
    const glm::vec4  planes[5] = {w + row(0), w - row(0), w + row(1), w - row(1), w + row(2)};
    radius += margin * glm::distance(eye, centre);
    for (const glm::vec4& p : planes) {
        const float len = glm::length(glm::vec3(p));
        if (len < 1e-8f) continue;
        if ((glm::dot(glm::vec3(p), centre) + p.w) / len < -radius) return false;
    }
    return true;
}

void MarkLayer::Clear() {
    marks_.clear();
    dying_.clear();
    skidFrom_.clear();
    serial_ = 0;
}

// A mark counts as seen while it is within 60 m of the eye and inside the frustum (when one is known).
static bool Seen(const MarkView& view, const Mark& m) {
    return glm::distance(view.eye, m.pos) < 60.0f && view.Sees(m.pos, glm::length(m.half));
}

void MarkLayer::Add(const Mark& mark) {
    Mark m   = mark;
    m.serial = ++serial_;
    if (marks_.size() < kKept) {
        marks_.push_back(m);
        return;
    }
    // Full: the oldest one out of sight gives way, unseen. Only when every one is in sight does the
    // oldest of all go, and it fades out as it goes (shooting at one wall for long enough).
    size_t unseen = marks_.size(), oldest = 0;
    for (size_t i = 0; i < marks_.size(); ++i) {
        if (marks_[i].serial < marks_[oldest].serial) oldest = i;
        if ((unseen == marks_.size() || marks_[i].serial < marks_[unseen].serial) && !Seen(view_, marks_[i])) unseen = i;
    }
    if (unseen < marks_.size()) {
        marks_[unseen] = m;
        return;
    }
    dying_.push_back({marks_[oldest], time_});
    if (dying_.size() > 256) dying_.erase(dying_.begin());
    marks_[oldest] = m;
}

void MarkLayer::SetView(const MarkView& view, double time) {
    view_ = view;
    time_ = time;
    dying_.erase(std::remove_if(dying_.begin(), dying_.end(), [&](const Dying& d) { return time_ - d.since >= kFadeOut || time_ < d.since; }), dying_.end());
}

int MarkLayer::EraseInside(const glm::vec3& centre, const glm::quat& rot, const glm::vec3& half) {
    const glm::quat inv    = glm::conjugate(rot);
    auto            inside = [&](const Mark& m) {
        const glm::vec3 l = inv * (m.pos - centre);
        return std::abs(l.x) <= half.x && std::abs(l.y) <= half.y && std::abs(l.z) <= half.z;
    };
    const size_t before = marks_.size() + dying_.size();
    marks_.erase(std::remove_if(marks_.begin(), marks_.end(), inside), marks_.end());
    dying_.erase(std::remove_if(dying_.begin(), dying_.end(), [&](const Dying& d) { return inside(d.mark); }), dying_.end());
    return static_cast<int>(before - marks_.size() - dying_.size());
}

void MarkLayer::AddBulletHole(const glm::vec3& point, const glm::vec3& normal, float depth, float size) {
    if (glm::dot(normal, normal) < 0.5f) return;
    Mark d;
    d.pos = point;
    // Turned by where it is: no two holes the same way up.
    d.rot       = MarkTurn(normal, glm::vec3(std::sin(point.x * 37.0f + point.z * 11.0f), std::cos(point.y * 29.0f), std::sin(point.z * 41.0f)));
    d.half      = {size, size, std::max(depth, 0.002f)};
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
    MarkView view;
    view.eye = eye;
    return Shown(level, view, count, reach);
}

std::vector<Mark> MarkLayer::Shown(const Level& level, const MarkView& view, size_t count, float reach) const {
    struct Candidate {
        float d, rank;
        Mark  m;
    };
    // Which of them: the nearest, a large one counting as nearer than a speck at the same distance
    // (a pool under a body is seen from across a street, a drop is not). Ranked by distance alone,
    // a wall's stain went out as soon as sixty-four specks lay nearer the eye.
    auto rank = [](float d, const Mark& m) { return d / (0.35f + 6.0f * std::max(m.half.x, m.half.y)); };
    std::vector<Candidate> all;
    all.reserve(marks_.size() + dying_.size() + level.decals.size());
    auto consider = [&](const Mark& m) {
        const float d = glm::distance(view.eye, m.pos);
        // (Behind the eye or off to the side: not drawn, and it takes no place from one in sight.)
        if (d >= reach || !view.Sees(m.pos, glm::length(m.half))) return;
        all.push_back({d, rank(d, m), m});
    };
    for (const Mark& m : marks_) consider(m);
    for (const Dying& g : dying_) {
        Mark m = g.mark;
        m.color.a *= glm::clamp(1.0f - static_cast<float>(time_ - g.since) / kFadeOut, 0.0f, 1.0f);
        if (m.color.a > 0.0f) consider(m);
    }
    for (const LevelDecal& l : level.decals) {
        Mark d;
        d.pos       = l.pos;
        d.rot       = MarkTurn(l.normal, l.kind == 2 ? l.along : glm::vec3(std::sin(l.pos.x * 3.1f), 0.2f, std::cos(l.pos.z * 2.3f)));
        d.half      = l.kind == 2 ? glm::vec3(0.10f, l.radius, 0.04f) : glm::vec3(l.radius, l.radius, 0.05f);
        d.color     = glm::vec4(l.color, l.strength);
        d.kind      = l.kind;
        d.roughness = l.roughness;
        consider(d);
    }
    const size_t keep = std::min(all.size(), count), ranked = std::min(all.size(), count + 1);
    std::partial_sort(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(ranked), all.end(), [](const Candidate& a, const Candidate& b) { return a.rank < b.rank; });
    // None goes out at a stroke: when there are more than can be drawn, the last few before the cut
    // (a quarter of them at most) fade towards the first one left out, so that one giving its place
    // to another does it unseen. (The band used to be every mark within a quarter of the cut's rank:
    // holes in one wall all lie at about the same rank, and then nearly all of them were faint.)
    float last = 1e30f, band = 1.0f;
    if (all.size() > count && count > 0) {
        last              = all[count].rank;
        const size_t from = count - std::max<size_t>(count / 4, 1);
        band              = std::max(std::min(0.25f * last, last - all[from].rank), 1e-5f);
    }
    std::vector<Mark> shown;
    shown.reserve(keep);
    for (size_t i = 0; i < keep; ++i) {
        Mark m = all[i].m;
        m.color.a *= glm::clamp((reach - all[i].d) / (0.2f * reach), 0.0f, 1.0f);
        if (last < 1e29f) m.color.a *= glm::clamp((last - all[i].rank) / band, 0.0f, 1.0f);
        shown.push_back(m);
    }
    return shown;
}

}  // namespace loco
