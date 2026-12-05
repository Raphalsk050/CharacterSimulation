#include "physics/WaterSpray.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace loco {

namespace {

constexpr float kG  = 9.81f;
constexpr float kPi = 3.14159265f;
constexpr float kRhoWater = 1000.0f;

}  // namespace

WaterSpray::WaterSpray(const Settings& s) : s_(s) { drops_.reserve(static_cast<size_t>(std::max(s_.most, 16))); }

void WaterSpray::Clear() {
    drops_.clear(), jets_.clear();
    stats_ = Stats{};
}

WaterSpray::Drop* WaterSpray::Add() {
    if (static_cast<int>(drops_.size()) >= s_.most) return nullptr;
    drops_.emplace_back();
    Drop& d = drops_.back();
    d.seed  = R(0.0f, 1.0f);
    return &d;
}

void WaterSpray::Mist(const glm::vec3& at, const glm::vec3& vel, float size, float delay) {
    Drop* d = Add();
    if (!d) return;
    d->pos = at, d->vel = vel, d->mass = 0.0f, d->size = size, d->age = -delay, d->life = R(0.8f, 1.8f), d->drag = 1.5f, d->from = at.y, d->mist = true;
}

void WaterSpray::Impact(const glm::vec3& at, float radius, float energy, float speed) {
    if (energy <= 0.0f || speed <= 0.5f) return;
    const float r = std::max(1.5f * radius, 0.12f);
    // ---- The crown: thrown out of a ring as wide as the hole, at f x the speed in, f from 0.25 up
    // to `fast`, most of it slow, leaning out 8 to 40 degrees off upright, all of it within the
    // first tenth of a second. A narrow thing throws its sheet at up to the speed it went in at; a
    // wide flat one slams the water and squeezes it out sideways faster (a flat bottom's spray
    // roots run at several times the speed in): up to 1.6 times for a hole 1.2 m across and more.
    const float fast  = 0.95f + 0.65f * std::clamp((r - 0.3f) / 0.9f, 0.0f, 1.0f);
    const float span  = fast - 0.25f;
    const float meanF2 = 0.0625f + 0.5f * span / 1.9f + span * span / 2.8f;  // (the mean of f^2, f = 0.25 + span x^0.9)
    // (Slow in, gravity holds the sheet down: at 2.4 m/s, a step off a 30 cm ledge, it rises 30 cm
    // and falls back into the ring. The share thrown grows with v^2 / (v^2 + kSheetSpeed^2).)
    const float sheet = speed * speed / (speed * speed + kSheetSpeed * kSheetSpeed);
    const float crown = sheet * kCrownShare * energy / (0.5f * meanF2 * speed * speed);
    // As many particles as it takes at `parcel` kg each, fewer and heavier for a big splash, and
    // fewer still when the air is full of spray already.
    const int room = std::max(s_.most - static_cast<int>(drops_.size()), 0);
    const int n    = std::min(std::clamp(static_cast<int>(crown / s_.parcel), 6, 900), room);
    if (n > 0) {
        const float each = crown / static_cast<float>(n);
        const float look = std::clamp(0.012f + 0.6f * std::cbrt(each / kRhoWater), 0.012f, 0.09f);
        for (int i = 0; i < n; ++i) {
            Drop* d = Add();
            if (!d) break;
            const float     a    = R(0.0f, 2.0f * kPi);
            const glm::vec3 out  = {std::cos(a), 0.0f, std::sin(a)};
            const float     tilt = R(8.0f, 40.0f) * kPi / 180.0f;
            const float     f    = 0.25f + span * std::pow(R(0.0f, 1.0f), 0.9f);
            d->pos  = at + out * (r * R(0.8f, 1.3f));
            d->vel  = (out * std::sin(tilt) + glm::vec3(0.0f, std::cos(tilt), 0.0f)) * (f * speed);
            d->mass = each, d->size = look * R(0.7f, 1.3f), d->age = -R(0.0f, 0.12f), d->life = 6.0f, d->drag = R(0.08f, 0.18f), d->from = at.y;
        }
        stats_.thrown += each * static_cast<float>(n);
    }
    // The mist that goes up with it and hangs.
    const int mist = std::min(std::clamp(n / 5, 2, 150), std::max(s_.most - static_cast<int>(drops_.size()), 0));
    for (int i = 0; i < mist; ++i) {
        const float     a   = R(0.0f, 2.0f * kPi);
        const glm::vec3 out = {std::cos(a), 0.0f, std::sin(a)};
        Mist(at + out * (r * R(0.6f, 1.4f)), (out * R(0.2f, 0.6f) + glm::vec3(0.0f, R(0.4f, 0.9f), 0.0f)) * speed * 0.6f, std::clamp(0.6f * r, 0.08f, 0.6f) * R(0.6f, 1.2f), R(0.0f, 0.15f));
    }
    // ---- The jet, once the hole has closed (the faster in, the deeper the hole and the later). Only
    // a narrow hole closes on itself and shoots one up: a flat thing (a car) slaps a wide one. ----
    if (r > 0.9f) return;
    Jet j;
    j.at = at, j.wait = 0.25f + 0.06f * speed, j.speed = 0.6f * speed, j.radius = 0.25f * r;
    j.mass = sheet * kJetShare * energy / (0.5f * j.speed * j.speed);
    if (j.speed > 1.0f) jets_.push_back(j);
}

void WaterSpray::Shot(const glm::vec3& at, const glm::vec3& dir) {
    // A round throws up a thin plume of a few hundred grams, half a metre to a metre and a half,
    // leaning the way it went.
    glm::vec3 lean = glm::vec3(dir.x, 0.0f, dir.z);
    lean           = glm::length(lean) > 1e-3f ? glm::normalize(lean) * 0.3f : glm::vec3(0.0f);
    for (int i = 0; i < 14; ++i) {
        Drop* d = Add();
        if (!d) break;
        const float     a    = R(0.0f, 2.0f * kPi);
        const glm::vec3 side = {std::cos(a), 0.0f, std::sin(a)};
        d->pos  = at + side * R(0.0f, 0.04f);
        d->vel  = glm::normalize(glm::vec3(0.0f, 1.0f, 0.0f) + lean + side * R(0.0f, 0.22f)) * R(3.0f, 5.5f);
        d->mass = 0.018f, d->size = R(0.01f, 0.025f), d->age = -R(0.0f, 0.03f), d->life = 4.0f, d->drag = R(0.1f, 0.2f), d->from = at.y;
        stats_.thrown += d->mass;
    }
    for (int i = 0; i < 3; ++i) Mist(at, glm::vec3(0.0f, R(1.0f, 2.0f), 0.0f) + lean * 2.0f, R(0.05f, 0.12f), 0.0f);
}

void WaterSpray::Wade(const glm::vec3& p, const glm::vec3& vel, float area, float dip, float dt) {
    const float u = glm::length(vel);
    // (Past 20 m/s it is no body going through the water but one put somewhere else.)
    if (dip <= 0.0f || area <= 0.0f || dt <= 0.0f || u < 1.0f || u > 20.0f) return;
    // The water meeting it climbs its front and, past a walk, a film of it is torn off: 1 mm thick
    // at 2 m/s, up to 2.5 mm at 3.5 m/s and over, across its width, at its speed.
    const float width = 2.0f * std::sqrt(area / kPi);
    const float film  = 0.001f * std::min(u - 1.0f, 2.5f);
    const float mass  = kRhoWater * width * u * film * dip * dt;
    const float want  = mass / s_.parcel + R(0.0f, 1.0f);
    const int   n     = static_cast<int>(want);
    if (n <= 0) return;
    const glm::vec2 flat{vel.x, vel.z};
    const float     uh  = glm::length(flat);
    glm::vec3       way = uh > 0.2f ? glm::vec3(flat.x / uh, 0.0f, flat.y / uh) : glm::vec3(0.0f);
    for (int i = 0; i < n; ++i) {
        Drop* d = Add();
        if (!d) break;
        const float     a    = R(0.0f, 2.0f * kPi);
        const glm::vec3 side = {std::cos(a), 0.0f, std::sin(a)};
        // Off its front, forward and up (the head of its speed turned upwards), spread to the sides.
        d->pos  = p + way * (0.5f * width) + side * (0.3f * width);
        d->vel  = way * (uh * R(0.4f, 1.0f)) + side * (u * R(0.0f, 0.3f)) + glm::vec3(0.0f, std::max(vel.y, 0.0f) + u * R(0.3f, 0.8f), 0.0f);
        // (A sheet torn off a leg flies at the leg's speed at most, and no faster than 5.5 m/s: 1.5 m up.)
        const float most = std::min(u, 5.5f);
        if (glm::length(d->vel) > most) d->vel *= most / glm::length(d->vel);
        d->mass = s_.parcel, d->size = R(0.012f, 0.03f), d->age = 0.0f, d->life = 4.0f, d->drag = R(0.1f, 0.2f), d->from = p.y;
        stats_.thrown += d->mass;
    }
}

void WaterSpray::Step(float dt, const SurfaceAt& surface, const Landing& land) {
    if (dt <= 0.0f) return;
    const auto t0 = std::chrono::steady_clock::now();
    // The jets whose time has come: a column out of the middle of the closed hole.
    for (size_t k = 0; k < jets_.size();) {
        Jet& j = jets_[k];
        j.wait -= dt;
        if (j.wait > 0.0f) {
            ++k;
            continue;
        }
        const int room = std::max(s_.most - static_cast<int>(drops_.size()), 0);
        const int n    = std::min(std::clamp(static_cast<int>(j.mass / s_.parcel), 4, 250), room);
        for (int i = 0; i < n; ++i) {
            Drop* d = Add();
            if (!d) break;
            const float     a    = R(0.0f, 2.0f * kPi);
            const glm::vec3 side = {std::cos(a), 0.0f, std::sin(a)};
            d->pos  = j.at + side * (j.radius * R(0.0f, 1.0f));
            d->vel  = glm::normalize(glm::vec3(0.0f, 1.0f, 0.0f) + side * R(0.0f, 0.09f)) * (j.speed * R(0.8f, 1.15f));
            d->mass = j.mass / static_cast<float>(n), d->size = std::clamp(0.012f + 0.6f * std::cbrt(d->mass / kRhoWater), 0.012f, 0.07f), d->age = -R(0.0f, 0.15f);
            d->life = 6.0f, d->drag = R(0.06f, 0.12f), d->from = j.at.y;
            stats_.thrown += d->mass;
        }
        jets_[k] = jets_.back();
        jets_.pop_back();
    }
    float aloft = 0.0f, highest = 0.0f;
    for (size_t k = 0; k < drops_.size();) {
        Drop& d = drops_[k];
        bool  gone = false;
        if (d.age < 0.0f) {
            d.age += dt;
            ++k;
            continue;
        }
        d.age += dt;
        // Gravity, and the air: a drop slows as the square of its speed (a mist at once).
        const float sp = glm::length(d.vel);
        d.vel.y -= kG * dt;
        d.vel *= 1.0f / (1.0f + d.drag * sp * dt);
        d.pos += d.vel * dt;
        if (d.mist) {
            gone = d.age >= d.life;
        } else {
            float s = 0.0f;
            if (d.vel.y < 0.0f && surface && surface(d.pos.x, d.pos.z, s)) {
                if (d.pos.y <= s) {
                    if (land) land(glm::vec3(d.pos.x, s, d.pos.z), d.mass, glm::length(d.vel));
                    stats_.landed += d.mass;
                    gone = true;
                }
            } else if (d.pos.y < d.from - 0.3f) {
                gone = true;  // (into the sand, under a deck: no water to land on)
            }
            gone = gone || d.age >= d.life;
        }
        if (gone) {
            d = drops_.back();
            drops_.pop_back();
            continue;
        }
        if (!d.mist) aloft += d.mass, highest = std::max(highest, d.pos.y - d.from);
        ++k;
    }
    stats_.count   = static_cast<int>(drops_.size());
    stats_.aloft   = aloft;
    stats_.highest = highest;
    stats_.ms      = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace loco
