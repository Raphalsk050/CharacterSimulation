#include "world/Ballistics.h"

#include <algorithm>
#include <cmath>

namespace loco {

// What it takes to go through a millimetre of each (a 9 mm pistol's round, ~480 J, goes through five
// boards of pine 25 mm thick and stops in the sixth; through a car's door with ~100 J left, not
// through the far one; a rifle's, ~1750 J, through both). Hard: walls, floors, stone, concrete.
const MatterInfo& InfoOf(Matter m) {
    static const MatterInfo kInfo[] = {
        {"hard", 80.0f, 90.0f, 0.0f, 0.0f},
        {"glass", 6.0f, 6.0f, 2.5f, 0.12f},
        {"wood", 3.5f, 9.0f, 2.0f, 0.05f},
        {"steel", 160.0f, 22.0f, 4.0f, 0.08f},
        {"soft", 0.4f, 0.0f, 0.5f, 0.0f},
    };
    return kInfo[static_cast<int>(m)];
}

Matter MatterOf(const LevelBox& box) {
    if (box.glass) return Matter::Glass;
    switch (box.surface) {
        case Surface::Wood:
        case Surface::Grain: return Matter::Wood;
        case Surface::Metal: return Matter::Steel;
        case Surface::Fabric: return Matter::Soft;
        default: return Matter::Hard;
    }
}

Matter MatterOf(PanelKind kind) { return kind == PanelKind::Glass ? Matter::Glass : Matter::Wood; }

float MuzzleEnergy(const WeaponDef& weapon) {
    switch (weapon.model) {
        case WeaponModel::Pistol: return 480.0f;         // 9 mm
        case WeaponModel::HeavyPistol: return 750.0f;    // .45 and the like
        case WeaponModel::MachinePistol: return 400.0f;
        case WeaponModel::Smg: return 520.0f;
        case WeaponModel::Rifle: return 1750.0f;         // 5.56 mm
        case WeaponModel::Marksman: return 3300.0f;      // 7.62 mm
        case WeaponModel::Shotgun: return 230.0f;        // each pellet of buckshot
        default: return 480.0f;
    }
}

bool ExitBox(const glm::vec3& center, const glm::quat& rot, const glm::vec3& half, const glm::vec3& origin, const glm::vec3& dir, glm::vec3& exit, glm::vec3& exitNormal, float* through) {
    const glm::quat inv = glm::conjugate(rot);
    const glm::vec3 o = inv * (origin - center), d = inv * dir;
    // The far end of the line's way through the slabs: the nearest of the three exits.
    float far_ = 1e30f, near_ = -1e30f;
    int   axis = -1;
    float sign = 1.0f;
    for (int k = 0; k < 3; ++k) {
        if (std::abs(d[k]) < 1e-8f) {
            if (std::abs(o[k]) > half[k] + 1e-4f) return false;
            continue;
        }
        float t0 = (-half[k] - o[k]) / d[k], t1 = (half[k] - o[k]) / d[k];
        if (t0 > t1) std::swap(t0, t1);
        near_ = std::max(near_, t0);
        if (t1 < far_) far_ = t1, axis = k, sign = d[k] > 0.0f ? 1.0f : -1.0f;
    }
    if (axis < 0 || far_ < near_ - 1e-4f || far_ < 0.0f) return false;
    exit = center + rot * (o + d * far_);
    if (through) *through = far_ - std::max(near_, 0.0f);
    glm::vec3 n(0.0f);
    n[axis]    = sign;
    exitNormal = rot * n;
    return true;
}

namespace {
float Hash01(uint32_t x) {
    x ^= x >> 16, x *= 0x7feb352du, x ^= x >> 15, x *= 0x846ca68bu, x ^= x >> 16;
    return static_cast<float>(x & 0xFFFFFFu) / static_cast<float>(0x1000000);
}
}  // namespace

Crossing Cross(Matter matter, const glm::vec3& normal, const glm::vec3& dir, float path, float energy, uint32_t seed) {
    const MatterInfo& info = InfoOf(matter);
    Crossing          c;
    c.dir           = dir;
    c.path          = std::max(path, 0.0f);
    const float cosA = -glm::dot(dir, normal);  // 1 square on, 0 along the surface
    if (matter == Matter::Hard) {
        c.spent = energy;
        return c;
    }
    if (cosA < std::sin(glm::radians(info.grazeDeg))) {
        c.result = Crossing::Glanced;
        return c;
    }
    c.spent = info.joulesPerMm * c.path * 1000.0f;
    if (energy - c.spent < kSpentBelow) {
        c.spent = energy;
        return c;
    }
    c.result = Crossing::Through;
    c.left   = energy - c.spent;
    // Out turned a little: drawn towards the surface's normal as it went in (most where it went in
    // slanting), then off at random in a cone that widens with the share of its energy it lost.
    glm::vec3 way = glm::normalize(dir - normal * (info.bend * (1.0f - cosA)));
    const float lost = c.spent / std::max(energy, 1.0f);
    const float turn = glm::radians(info.turnDeg * (0.5f + lost) + 3.0f * (1.0f - cosA));
    const float spin = Hash01(seed) * kTwoPi, how = turn * std::sqrt(Hash01(seed * 7919u + 17u));
    const glm::vec3 a = SafeNormalize(glm::cross(way, std::abs(way.y) < 0.9f ? kUp : glm::vec3(1.0f, 0.0f, 0.0f)), kFwd);
    const glm::vec3 b = glm::cross(way, a);
    c.dir = glm::normalize(way * std::cos(how) + (a * std::cos(spin) + b * std::sin(spin)) * std::sin(how));
    return c;
}

float EnergyShare(float left, float muzzle) { return std::pow(std::clamp(left / std::max(muzzle, 1.0f), 0.0f, 1.0f), 0.75f); }

}  // namespace loco
