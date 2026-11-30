#pragma once
/**
 * Math.h - Small math toolbox shared by every module.
 *
 * Conventions used across the project ("character space"):
 *   +Y up, +Z forward, +X to the character's left (right-handed), metres, radians.
 *   Yaw is a rotation about +Y; yaw 0 faces +Z.
 */

#include <algorithm>
#include <cmath>

#include <glm.hpp>
#include <gtc/quaternion.hpp>
#include <gtx/quaternion.hpp>

namespace loco {

constexpr float kPi    = 3.14159265358979f;
constexpr float kTwoPi = 6.28318530717959f;

const glm::vec3 kUp{0.0f, 1.0f, 0.0f};
const glm::vec3 kFwd{0.0f, 0.0f, 1.0f};
const glm::vec3 kRightDir{-1.0f, 0.0f, 0.0f};  // the character's right-hand side when facing +Z
const glm::quat kQuatIdentity{1.0f, 0.0f, 0.0f, 0.0f};

inline float Radians(float deg) { return deg * (kPi / 180.0f); }
inline float Degrees(float rad) { return rad * (180.0f / kPi); }
inline float Saturate(float v) { return std::clamp(v, 0.0f, 1.0f); }
inline float Lerp(float a, float b, float t) { return a + (b - a) * t; }
// 0 below 0, 1 above 1, an ease in and out between.
inline float Smooth01(float t) {
    t = Saturate(t);
    return t * t * (3.0f - 2.0f * t);
}
inline float SmoothStep01(float t) {
    t = Saturate(t);
    return t * t * (3.0f - 2.0f * t);
}
inline float Remap(float v, float a, float b, float c, float d) {
    if (std::abs(b - a) < 1e-8f) return c;
    return c + (d - c) * Saturate((v - a) / (b - a));
}

// Wraps an angle to (-pi, pi].
inline float WrapAngle(float a) {
    a = std::fmod(a + kPi, kTwoPi);
    if (a < 0.0f) a += kTwoPi;
    return a - kPi;
}
inline float AngleDiff(float to, float from) { return WrapAngle(to - from); }

inline glm::vec3 Flatten(const glm::vec3& v) { return {v.x, 0.0f, v.z}; }
inline glm::vec3 SafeNormalize(const glm::vec3& v, const glm::vec3& fallback) {
    float len = glm::length(v);
    return len > 1e-6f ? v / len : fallback;
}
inline float     YawOf(const glm::vec3& dir) { return std::atan2(dir.x, dir.z); }
inline glm::vec3 DirFromYaw(float yaw) { return {std::sin(yaw), 0.0f, std::cos(yaw)}; }
inline glm::quat YawQuat(float yaw) { return glm::angleAxis(yaw, kUp); }
inline float     YawOfQuat(const glm::quat& q) { return YawOf(Flatten(q * kFwd)); }

// Frame-rate independent blend factor: fraction to move towards a target in dt.
inline float Damp(float rate, float dt) { return 1.0f - std::exp(-rate * dt); }

// A critically damped spring to `target` (angular frequency w, 1/s), stepped exactly: unlike Damp,
// the velocity never jumps when the target does, so what follows it has no acceleration spike.
template <typename T>
inline void SpringTo(T& x, T& v, const T& target, float w, float dt) {
    const float e = std::exp(-w * dt);
    const T     d = x - target;
    const T     j = (v + d * w) * dt;
    x             = target + (d + j) * e;
    v             = (v - j * w) * e;
}

// Shortest-arc quaternion helpers.
inline glm::quat QuatAbs(const glm::quat& q) { return q.w < 0.0f ? -q : q; }
inline glm::quat NLerp(const glm::quat& a, const glm::quat& b, float t) {
    glm::quat bb = glm::dot(a, b) < 0.0f ? -b : b;
    return glm::normalize(a * (1.0f - t) + bb * t);
}
inline glm::quat FromTo(const glm::vec3& from, const glm::vec3& to) {
    glm::vec3 f = SafeNormalize(from, kFwd), t = SafeNormalize(to, kFwd);
    float     d = glm::dot(f, t);
    if (d > 0.999999f) return kQuatIdentity;
    if (d < -0.999999f) {
        glm::vec3 axis = glm::cross(f, std::abs(f.x) < 0.9f ? glm::vec3(1, 0, 0) : glm::vec3(0, 1, 0));
        return glm::angleAxis(kPi, glm::normalize(axis));
    }
    glm::vec3 c = glm::cross(f, t);
    return glm::normalize(glm::quat(1.0f + d, c.x, c.y, c.z));
}
// Rotation vector (axis * angle) <-> quaternion. Used for angular velocities and inertialization.
inline glm::vec3 QuatToScaledAxis(const glm::quat& qIn) {
    glm::quat q   = QuatAbs(qIn);
    float     len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
    if (len < 1e-7f) return glm::vec3(q.x, q.y, q.z) * 2.0f;
    float angle = 2.0f * std::atan2(len, q.w);
    return glm::vec3(q.x, q.y, q.z) * (angle / len);
}
inline glm::quat QuatFromScaledAxis(const glm::vec3& v) {
    float angle = glm::length(v);
    if (angle < 1e-7f) return glm::normalize(glm::quat(1.0f, v.x * 0.5f, v.y * 0.5f, v.z * 0.5f));
    return glm::angleAxis(angle, v / angle);
}
// Swing-twist: the part of q that rotates about `axis`.
inline glm::quat TwistAbout(const glm::quat& q, const glm::vec3& axis) {
    glm::vec3 r(q.x, q.y, q.z);
    glm::vec3 p = axis * glm::dot(r, axis);
    glm::quat t(q.w, p.x, p.y, p.z);
    float     l = glm::length(t);
    return l > 1e-6f ? t / l : kQuatIdentity;
}

// Launch velocity that carries a projectile from `from` to `to` at the given speed (low arc).
// Falls back to a 40-degree lob along the line when the target is out of range.
inline glm::vec3 BallisticVelocity(const glm::vec3& from, const glm::vec3& to, float speed, float gravity = 9.81f) {
    glm::vec3 d    = to - from;
    glm::vec3 flat = Flatten(d);
    float     x    = glm::length(flat);
    if (x < 1e-3f) return glm::vec3(0.0f, d.y >= 0.0f ? speed : -speed, 0.0f);
    glm::vec3 dir  = flat / x;
    float     v2   = speed * speed;
    float     disc = v2 * v2 - gravity * (gravity * x * x + 2.0f * d.y * v2);
    float     angle = disc >= 0.0f ? std::atan((v2 - std::sqrt(disc)) / (gravity * x)) : Radians(40.0f);
    return dir * (std::cos(angle) * speed) + kUp * (std::sin(angle) * speed);
}

// Rigid transform (rotation + translation). Scale never enters the animation runtime.
struct Xform {
    glm::vec3 pos{0.0f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};

    glm::vec3 Apply(const glm::vec3& p) const { return pos + rot * p; }
    Xform     operator*(const Xform& child) const { return {pos + rot * child.pos, glm::normalize(rot * child.rot)}; }
    Xform     Inverse() const {
        glm::quat inv = glm::conjugate(rot);
        return {inv * -pos, inv};
    }
    glm::mat4 ToMat4() const {
        glm::mat4 m = glm::toMat4(rot);
        m[3]        = glm::vec4(pos, 1.0f);
        return m;
    }
};
inline Xform XformLerp(const Xform& a, const Xform& b, float t) { return {glm::mix(a.pos, b.pos, t), NLerp(a.rot, b.rot, t)}; }

// --- Springs (critically damped, exact integration; see Holden, "Spring-It-On") ---------------
inline float HalflifeToDamping(float halflife) { return (4.0f * 0.69314718056f) / (halflife + 1e-5f); }

template <typename T>
inline void SpringDamper(T& x, T& v, const T& goal, float halflife, float dt) {
    float y    = HalflifeToDamping(halflife) / 2.0f;
    T     j0   = x - goal;
    T     j1   = v + j0 * y;
    float eydt = std::exp(-y * dt);
    x          = eydt * (j0 + j1 * dt) + goal;
    v          = eydt * (v - j1 * y * dt);
}

// Spring that tracks a goal velocity (used for the character's desired velocity): x is velocity,
// a is acceleration.
inline void VelocitySpring(glm::vec3& vel, glm::vec3& acc, const glm::vec3& goalVel, float halflife, float dt) {
    SpringDamper(vel, acc, goalVel, halflife, dt);
}

inline void QuatSpring(glm::quat& x, glm::vec3& v, const glm::quat& goal, float halflife, float dt) {
    float     y    = HalflifeToDamping(halflife) / 2.0f;
    glm::vec3 j0   = QuatToScaledAxis(QuatAbs(x * glm::conjugate(goal)));
    glm::vec3 j1   = v + j0 * y;
    float     eydt = std::exp(-y * dt);
    x              = glm::normalize(QuatFromScaledAxis(eydt * (j0 + j1 * dt)) * goal);
    v              = eydt * (v - j1 * y * dt);
}

// Decay of an offset towards zero (inertialization), critically damped.
inline void DecaySpring(glm::vec3& x, glm::vec3& v, float halflife, float dt) {
    float     y    = HalflifeToDamping(halflife) / 2.0f;
    glm::vec3 j1   = v + x * y;
    float     eydt = std::exp(-y * dt);
    x              = eydt * (x + j1 * dt);
    v              = eydt * (v - j1 * y * dt);
}

}  // namespace loco
