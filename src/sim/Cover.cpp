#include "sim/Cover.h"

#include <algorithm>
#include <cmath>

#include "core/Math.h"
#include "physics/PhysicsWorld.h"
#include "sim/Nav.h"

namespace loco {

namespace {

constexpr int kSolid = Layer::Static | Layer::Vehicle | Layer::Prop;

// The places round one obstacle: a rectangle on the floor (centre, half sizes, turned by yaw).
void Around(std::vector<CoverPoint>& out, const NavGrid& nav, const glm::vec2& centre, const glm::vec2& half, float yaw, float height, float ground) {
    const float     c = std::cos(yaw), s = std::sin(yaw);
    const glm::vec2 axes[2] = {{c, s}, {-s, c}};
    const bool      low = height < CoverMap::kLowBelow;
    const float     off = 0.36f + 0.14f;  // half a body and a hand's width off the face
    for (int face = 0; face < 4; ++face) {
        const int       a      = face / 2;                        // the axis the face looks along
        const float     sign   = face % 2 ? -1.0f : 1.0f;
        const glm::vec2 normal = axes[a] * sign, tangent = axes[1 - a];
        const float     depth  = a == 0 ? half.x : half.y, length = a == 0 ? half.y : half.x;
        auto add = [&](float along, const glm::vec2& stepOut) {
            const glm::vec2 p = centre + normal * (depth + off) + tangent * along;
            CoverPoint      cp;
            cp.pos    = {p.x, ground, p.y};
            cp.wall   = {-normal.x, 0.0f, -normal.y};
            cp.side   = {stepOut.x, 0.0f, stepOut.y};
            cp.height = height;
            cp.low    = low;
            if (!nav.Walkable(cp.pos)) return;
            // (Stepping out must be onto open floor too.)
            if (!low && !nav.Walkable(cp.pos + cp.side * CoverMap::kStepOut)) return;
            out.push_back(cp);
        };
        if (low) {
            // All along the face, a metre and a bit apart, clear of its ends.
            const float usable = length - 0.3f;
            if (usable <= 0.15f) {
                add(0.0f, glm::vec2(0.0f));
            } else {
                const int n = std::max(1, static_cast<int>(std::floor(2.0f * usable / 1.2f)));
                for (int i = 0; i <= n; ++i) add(-usable + 2.0f * usable * static_cast<float>(i) / static_cast<float>(n), glm::vec2(0.0f));
            }
        } else {
            // By each end, from where one steps out past it.
            const float at = std::max(length - 0.4f, 0.0f);
            add(at, tangent);
            add(-at, -tangent);
        }
    }
}

}  // namespace

void CoverMap::Build(const Level& level, const NavGrid& nav, float ground) {
    points_.clear();
    if (nav.Empty()) return;
    for (const LevelBox& b : level.boxes) {
        if (!b.collide || b.walkway || b.glass) continue;
        const glm::vec3 up = b.rot * glm::vec3(0.0f, 1.0f, 0.0f);
        if (std::abs(up.y) < 0.999f) continue;  // (upright things only: a ramp is not cover)
        const float bottom = b.center.y - b.half.y, top = b.center.y + b.half.y;
        const float height = top - ground;
        if (height < kLeast || bottom > ground + 0.3f) continue;
        // (Nothing a hundred metres long: that is the edge of the map, with nowhere behind it.)
        if (std::max(b.half.x, b.half.z) > 30.0f) continue;
        const glm::vec3 ax = b.rot * glm::vec3(1.0f, 0.0f, 0.0f);
        Around(points_, nav, {b.center.x, b.center.z}, {b.half.x, b.half.z}, std::atan2(ax.z, ax.x), height, ground);
    }
    for (const CarSpawn& car : level.cars) {
        const bool truck = car.car == "truck";
        Around(points_, nav, {car.pos.x, car.pos.z}, truck ? glm::vec2(1.2f, 3.8f) : glm::vec2(0.92f, 2.2f), -car.yaw, truck ? 2.6f : 1.25f, ground);
    }
}

bool CoverMap::Clear(const glm::vec3& from, const glm::vec3& to, const PhysicsWorld& world) {
    RayHit hit;
    if (!world.Raycast(from, to, hit, kSolid)) return true;
    return glm::distance(from, hit.point) > glm::distance(from, to) - 0.05f;
}

bool CoverMap::Hides(const CoverPoint& c, const glm::vec3& eye, const PhysicsWorld& world) {
    const float head = c.low ? kCrouchEye : kStandEye, trunk = c.low ? 0.5f : 1.0f;
    // (Not hidden by something that only begins beyond the place: the ray must be stopped before it.)
    auto stopped = [&](float h) {
        const glm::vec3 to = c.pos + kUp * h;
        RayHit          hit;
        if (!world.Raycast(eye, to, hit, kSolid)) return false;
        return glm::distance(eye, hit.point) < glm::distance(eye, to) - 0.2f;
    };
    if (!stopped(head) || !stopped(trunk)) return false;
    // A body is wider than a line: its shoulders, either side of the trunk as the eye sees it.
    const glm::vec3 across = SafeNormalize(glm::cross(kUp, Flatten(c.pos - eye)), c.side);
    auto            shoulder = [&](float sign) {
        const glm::vec3 to = c.pos + across * (0.24f * sign) + kUp * (c.low ? 0.72f : 1.35f);
        RayHit          hit;
        if (!world.Raycast(eye, to, hit, kSolid)) return false;
        return glm::distance(eye, hit.point) < glm::distance(eye, to) - 0.1f;
    };
    return shoulder(1.0f) && shoulder(-1.0f);
}

glm::vec3 CoverMap::FiringSpot(const CoverPoint& c) { return c.low ? c.pos : c.pos + c.side * kStepOut; }
glm::vec3 CoverMap::FiringEye(const CoverPoint& c) { return FiringSpot(c) + kUp * kStandEye; }

bool CoverMap::SeesFrom(const CoverPoint& c, const glm::vec3& target, const PhysicsWorld& world) { return Clear(FiringEye(c), target, world); }

}  // namespace loco
