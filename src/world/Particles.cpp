#include "world/Particles.h"

#include "core/Math.h"
#include "physics/PhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace loco {

using PD = se::SceneRenderer;

Particles::P& Particles::Add(int kind) {
    if (ps_.size() >= kMax) {
        // Full: the one nearest its end makes room (an old puff, not a fresh spark).
        size_t worst = 0;
        float  most  = -1.0f;
        for (size_t i = 0; i < ps_.size(); i += 7) {
            const float done = ps_[i].age / std::max(ps_[i].life, 1e-3f);
            if (done > most) most = done, worst = i;
        }
        ps_[worst] = P{};
        ps_[worst].kind = kind, ps_[worst].seed = R(0.0f, 1.0f), ps_[worst].rot = R(0.0f, 6.2832f);
        return ps_[worst];
    }
    P p;
    p.kind = kind, p.seed = R(0.0f, 1.0f), p.rot = R(0.0f, 6.2832f);
    ps_.push_back(p);
    return ps_.back();
}

glm::vec3 Particles::RandomDir() {
    const float z = R(-1.0f, 1.0f), a = R(0.0f, 6.2832f), r = std::sqrt(std::max(0.0f, 1.0f - z * z));
    return {r * std::cos(a), z, r * std::sin(a)};
}

glm::vec3 Particles::InCone(const glm::vec3& dir, float spread) {
    const glm::vec3 d = SafeNormalize(dir, kUp);
    const glm::vec3 a = std::abs(d.y) < 0.9f ? glm::normalize(glm::cross(d, kUp)) : glm::normalize(glm::cross(d, glm::vec3(1, 0, 0)));
    const glm::vec3 b = glm::cross(d, a);
    const float     t = std::acos(1.0f - R(0.0f, 1.0f) * (1.0f - std::cos(spread))), phi = R(0.0f, 6.2832f);
    return d * std::cos(t) + (a * std::cos(phi) + b * std::sin(phi)) * std::sin(t);
}

int Particles::Count(float rate, float dt) {
    const float n = std::max(rate * dt, 0.0f);
    int         k = static_cast<int>(n);
    if (R(0.0f, 1.0f) < n - static_cast<float>(k)) ++k;
    return k;
}

size_t Particles::CountKind(int kind) const {
    return static_cast<size_t>(std::count_if(ps_.begin(), ps_.end(), [&](const P& p) { return p.kind == kind; }));
}

// ---- effects -------------------------------------------------------------------------------

void Particles::Muzzle(const glm::vec3& at, const glm::vec3& dir, float power) {
    // A shotgun's pellets are shots of their own from the same muzzle: one flash for all of them.
    if (time_ - lastMuzzleTime_ < 0.02f && glm::length(at - lastMuzzle_) < 0.05f) return;
    lastMuzzleTime_ = time_, lastMuzzle_ = at;
    const glm::vec3 d = SafeNormalize(dir, kUp);
    power             = std::clamp(power, 0.4f, 3.0f);
    {
        P& f    = Add(PD::kParticleFlash);
        f.pos   = at + d * 0.03f;
        f.size  = R(0.07f, 0.11f) * std::sqrt(power);
        f.life  = 0.05f;
        f.glow  = 22.0f;
        f.color = {1.0f, 0.85f, 0.6f};
        f.gravity = 0.0f;
    }
    for (int i = 0; i < 3; ++i) {  // the tongue of burning powder out of the barrel
        P& f      = Add(PD::kParticleFire);
        f.pos     = at + d * R(0.02f, 0.10f) * power;
        f.vel     = InCone(d, 0.25f) * R(4.0f, 9.0f);
        f.size    = R(0.035f, 0.06f) * std::sqrt(power);
        f.life    = R(0.04f, 0.07f);
        f.glow    = 10.0f;
        f.drag    = 12.0f;
        f.gravity = 0.0f;
    }
    for (int i = 0; i < 6; ++i) {  // and the gas after it, grey, slow, curling up
        P& s       = Add(PD::kParticleSmoke);
        s.pos      = at + d * R(0.0f, 0.08f);
        s.vel      = d * R(0.4f, 3.0f) * power + RandomDir() * 0.25f;
        s.color    = glm::vec3(R(0.55f, 0.68f));
        s.size     = R(0.025f, 0.045f);
        s.grow     = R(0.18f, 0.32f);
        s.life     = R(0.9f, 2.0f);
        s.drag     = 4.5f;
        s.gravity  = -0.04f;
        s.opacity  = 0.22f * std::min(power, 1.5f);
        s.spin     = R(-0.8f, 0.8f);
        s.fadeIn   = 0.04f;
    }
    for (int i = 0; i < 2; ++i) {
        P& k      = Add(PD::kParticleSpark);
        k.pos     = at;
        k.vel     = InCone(d, 0.35f) * R(12.0f, 26.0f);
        k.size    = 0.004f;
        k.life    = R(0.05f, 0.12f);
        k.glow    = 10.0f;
        k.streak  = 0.02f;
        k.gravity = 1.0f;
    }
}

void Particles::Impact(const glm::vec3& at, const glm::vec3& normal, const glm::vec3& incoming, Surface surface) {
    const glm::vec3 n   = SafeNormalize(normal, kUp);
    const glm::vec3 in  = SafeNormalize(incoming, -n);
    const glm::vec3 out = SafeNormalize(glm::reflect(in, n) + n * 0.6f, n);
    glm::vec3       dust{0.56f, 0.54f, 0.50f}, chip{0.42f, 0.41f, 0.39f};
    int             puffs = 4, chips = 9, sparks = 1;
    float           chipSize = 0.010f;
    switch (surface) {
        case Surface::Concrete: break;
        case Surface::Earth: dust = {0.46f, 0.39f, 0.30f}, chip = {0.30f, 0.25f, 0.19f}, puffs = 6, chips = 10, sparks = 0; break;
        case Surface::Wood: dust = {0.62f, 0.53f, 0.40f}, chip = {0.58f, 0.44f, 0.28f}, puffs = 3, chips = 8, sparks = 0, chipSize = 0.016f; break;
        case Surface::Metal: dust = {0.45f, 0.45f, 0.45f}, chip = {0.30f, 0.30f, 0.32f}, puffs = 1, chips = 3, sparks = 12; break;
        case Surface::Glass: dust = {0.8f, 0.82f, 0.85f}, chip = {0.75f, 0.85f, 0.9f}, puffs = 1, chips = 0, sparks = 0; break;
    }
    for (int i = 0; i < puffs; ++i) {
        P& s      = Add(PD::kParticleSmoke);
        s.pos     = at + n * 0.03f;
        s.vel     = InCone(out, 0.7f) * R(0.6f, 2.6f);
        s.color   = dust * R(0.9f, 1.1f);
        s.size    = R(0.04f, 0.07f);
        s.grow    = R(0.35f, 0.6f);
        s.life    = R(0.9f, 2.0f);
        s.drag    = 3.5f;
        s.gravity = 0.03f;
        s.opacity = 0.5f;
        s.spin    = R(-1.0f, 1.0f);
        s.fadeIn  = 0.03f;
    }
    for (int i = 0; i < chips; ++i) {
        P& c       = Add(PD::kParticleChip);
        c.pos      = at + n * 0.01f;
        c.vel      = InCone(out, 0.9f) * R(1.5f, 6.0f);
        c.color    = chip * R(0.8f, 1.15f);
        c.size     = chipSize * R(0.5f, 1.4f);
        c.life     = R(1.5f, 3.5f);
        c.collide  = true;
        c.bounce   = 0.3f;
        c.friction = 0.5f;
        c.drag     = 0.3f;
    }
    if (surface == Surface::Glass) {
        for (int i = 0; i < 10; ++i) {
            P& g       = Add(PD::kParticleGlint);
            g.pos      = at + n * 0.01f;
            g.vel      = InCone(-n * 0.3f + in, 1.0f) * R(1.0f, 4.0f);
            g.color    = {0.85f, 0.92f, 0.95f};
            g.size     = R(0.006f, 0.016f);
            g.life     = R(1.5f, 3.0f);
            g.collide  = true, g.bounce = 0.2f, g.friction = 0.6f;
        }
    }
    for (int i = 0; i < sparks; ++i) {
        P& k       = Add(PD::kParticleSpark);
        k.pos      = at + n * 0.01f;
        k.vel      = InCone(out, 0.8f) * R(3.0f, 12.0f);
        k.size     = R(0.003f, 0.006f);
        k.life     = R(0.12f, 0.45f);
        k.glow     = 14.0f;
        k.streak   = 0.025f;
        k.collide  = true, k.bounce = 0.45f, k.friction = 0.3f;
    }
}

void Particles::Blood(const glm::vec3& at, const glm::vec3& dir, float damage, const glm::vec3* exit) {
    const glm::vec3 d = SafeNormalize(dir, kUp);
    const float     k = std::clamp(damage / 35.0f, 0.4f, 2.5f);
    const glm::vec3 blood{0.22f, 0.012f, 0.012f};
    auto drop = [&](const glm::vec3& from, const glm::vec3& vel, float size, float life, float drag) -> P& {
        P& b      = Add(PD::kParticleDrop);
        b.pos     = from;
        b.vel     = vel;
        b.color   = blood * R(0.8f, 1.2f);
        b.size    = size;
        b.life    = life;
        b.streak  = 0.02f;
        b.collide = true, b.dieOnHit = true;
        b.drag    = drag;
        return b;
    };
    auto mist = [&](const glm::vec3& from, const glm::vec3& vel, float size, float life, float opacity) {
        P& m      = Add(PD::kParticleSmoke);
        m.pos     = from;
        m.vel     = vel;
        m.color   = glm::vec3(0.32f, 0.03f, 0.03f) * R(0.85f, 1.1f);
        m.size    = size;
        m.grow    = 0.9f;
        m.life    = life;
        m.drag    = 9.0f;
        m.gravity = 0.25f;
        m.opacity = opacity;
    };
    // Back out of the hole it made going in: a little, slow, towards where the bullet came from.
    // (All there is of it when the bullet stays inside.)
    const int back = static_cast<int>((exit ? 6.0f : 9.0f) * k);
    for (int i = 0; i < back; ++i) drop(at, InCone(-d, 0.7f) * R(0.8f, 2.6f), R(0.005f, 0.011f), R(0.6f, 1.2f), 0.8f);
    for (int i = 0; i < (exit ? 1 : 3); ++i) mist(at - d * R(0.0f, 0.05f), InCone(-d, 0.7f) * R(0.5f, 1.6f), R(0.035f, 0.06f) * std::sqrt(k), R(0.2f, 0.4f), 0.4f);
    if (!exit) return;
    const glm::vec3 out = *exit;
    // Out of the far side, with the bullet. First the mist: the finest of it, thrown fast and
    // stopped by the air within an arm's length, hanging there for a moment.
    const int puffs = 4 + static_cast<int>(7.0f * k);
    for (int i = 0; i < puffs; ++i) mist(out + d * R(0.0f, 0.07f), InCone(d, 0.45f) * R(3.0f, 10.0f), R(0.03f, 0.06f) * std::sqrt(k), R(0.22f, 0.5f), R(0.35f, 0.6f));
    // The spray: fine drops in a narrow cone, the fastest thing there. The air takes the speed
    // off them within a metre or two; what reaches a wall behind leaves it speckled.
    const int fine = static_cast<int>(46.0f * k);
    for (int i = 0; i < fine; ++i) {
        const float fast = R(0.0f, 1.0f);
        P&          b    = drop(out, InCone(d, 0.34f) * (5.0f + 10.0f * fast * fast), R(0.0028f, 0.0052f), R(0.4f, 0.9f), 3.0f);
        b.streak         = 0.035f;
        b.stain          = R(0.0f, 1.0f) < 0.08f;  // (a few specks; what the spray leaves on a wall is one spatter, laid where it lands)
    }
    // Heavier drops, slower and wider: they keep their speed, arc and fall, and splash where they land.
    const int heavy = static_cast<int>(9.0f * k);
    for (int i = 0; i < heavy; ++i) drop(out, InCone(d, 0.65f) * R(1.5f, 5.5f) + kUp * R(0.0f, 0.8f), R(0.006f, 0.014f), R(0.9f, 1.6f), 0.5f).streak = 0.03f;
    // Threads: a few drops that leave together along one line, the first of them the fastest, so
    // that they draw out into a string as they go.
    const int threads = 1 + static_cast<int>(2.0f * k);
    for (int t = 0; t < threads; ++t) {
        const glm::vec3 line = InCone(d, 0.42f);
        const float     v0   = R(4.0f, 8.0f);
        for (int j = 0; j < 6; ++j) drop(out, line * (v0 * (1.0f - 0.13f * static_cast<float>(j))), R(0.0045f, 0.008f) * (1.0f - 0.08f * static_cast<float>(j)), R(0.8f, 1.4f), 0.7f).streak = 0.045f;
    }
    // And bits of what it went through.
    const int bits = 1 + static_cast<int>(2.0f * k);
    for (int i = 0; i < bits; ++i) {
        P& c       = Add(PD::kParticleChip);
        c.pos      = out;
        c.vel      = InCone(d, 0.5f) * R(2.0f, 6.0f);
        c.color    = glm::vec3(0.17f, 0.02f, 0.02f) * R(0.8f, 1.2f);
        c.size     = R(0.004f, 0.009f);
        c.life     = R(1.5f, 3.0f);
        c.collide  = true;
        c.bounce   = 0.08f;
        c.friction = 0.85f;
        c.drag     = 0.4f;
    }
}

void Particles::Tracer(const glm::vec3& from, const glm::vec3& to, float speed, bool tracer) {
    const glm::vec3 d    = to - from;
    const float     dist = glm::length(d);
    if (dist < kTraceStarts + 0.3f || speed < 1.0f) return;  // (point blank: there is no path to see)
    const glm::vec3 dir = d / dist;
    P&              t   = Add(PD::kParticleTracer);
    t.pos     = from;  // (it does not move: where the round is comes from its age, in Fill)
    t.vel     = dir * speed;
    t.reach   = dist;
    t.life    = dist / speed + kShutter + 1e-3f;
    t.gravity = 0.0f;
    // An ordinary round: the faint warm line of something small, hot and very fast. A tracer: the
    // compound in its base burning, strontium red, many times brighter.
    t.color = tracer ? glm::vec3(1.0f, 0.30f, 0.09f) : glm::vec3(1.0f, 0.84f, 0.60f);
    t.glow  = tracer ? 30.0f : 9.0f;
    t.size  = tracer ? 0.034f : 0.022f;
    if (tracer) TracerSmoke(from, to);
}

void Particles::TracerSmoke(const glm::vec3& from, const glm::vec3& to) {
    const glm::vec3 d    = to - from;
    const float     dist = glm::length(d);
    if (dist < kTraceStarts + 0.3f) return;
    const glm::vec3 dir = d / dist;
    // The thread of smoke a tracer leaves: thin, grey, gone in half a second.
    const int puffs = std::min(static_cast<int>((dist - kTraceStarts) / 3.5f), 10);
    for (int i = 0; i < puffs; ++i) {
        P& m      = Add(PD::kParticleSmoke);
        m.pos     = from + dir * (kTraceStarts + 1.0f + 3.5f * (static_cast<float>(i) + R(0.0f, 1.0f)));
        m.vel     = RandomDir() * 0.08f;
        m.color   = glm::vec3(0.55f, 0.53f, 0.50f);
        m.size    = R(0.02f, 0.035f);
        m.grow    = 0.12f;
        m.life    = R(0.35f, 0.6f);
        m.fadeIn  = 0.05f;
        m.drag    = 2.0f;
        m.gravity = -0.02f;
        m.opacity = 0.10f;
    }
}

void Particles::Ricochet(const glm::vec3& at, const glm::vec3& normal, const glm::vec3& incoming, bool tracer) {
    const glm::vec3 n  = SafeNormalize(normal, kUp), in = SafeNormalize(incoming, -n);
    // Off the surface as a stone skips off water: mostly along it, lifted a little, never exactly.
    const glm::vec3 off = SafeNormalize(in - n * (glm::dot(in, n) * R(1.25f, 1.7f)), n);
    P&              k   = Add(PD::kParticleSpark);
    k.pos      = at + n * 0.02f;
    glm::vec3 way = InCone(off, 0.12f);
    if (glm::dot(way, n) < 0.04f) way = glm::normalize(way + n * (0.04f - glm::dot(way, n)));  // (off the surface, never into it)
    k.vel      = way * R(60.0f, 120.0f);
    k.color    = tracer ? glm::vec3(1.0f, 0.45f, 0.2f) : glm::vec3(1.0f, 0.8f, 0.5f);
    k.size     = tracer ? 0.012f : 0.007f;
    k.life     = R(0.22f, 0.5f);
    k.streak   = 0.014f;
    k.glow     = tracer ? 22.0f : 9.0f;
    k.glowFall = tracer ? 2.5f : 5.0f;
    k.drag     = 0.6f;
    k.gravity  = 1.0f;
    k.collide  = true, k.dieOnHit = true;
}

void Particles::Explosion(const glm::vec3& at, float radius) {
    const float k = std::clamp(radius / 6.5f, 0.3f, 2.0f);
    {
        P& f      = Add(PD::kParticleFlash);
        f.pos     = at + kUp * 0.4f;
        f.size    = 2.6f * k;
        f.life    = 0.12f;
        f.glow    = 30.0f;
        f.gravity = 0.0f;
        f.color   = {1.0f, 0.8f, 0.55f};
    }
    for (int i = 0; i < 30; ++i) {  // the fireball: out fast, slowed by the air, rising, gone in a second
        P&        f   = Add(PD::kParticleFire);
        glm::vec3 dir = RandomDir();
        dir.y         = std::abs(dir.y) * 0.8f + 0.2f;
        f.pos         = at + RandomDir() * R(0.0f, 0.5f) * k + kUp * 0.3f;
        f.vel         = glm::normalize(dir) * R(5.0f, 14.0f) * k;
        f.size        = R(0.7f, 1.3f) * k;
        f.grow        = R(0.8f, 1.6f) * k;
        f.life        = R(0.45f, 1.05f);
        f.drag        = 4.0f;
        f.gravity     = -0.35f;
        f.glow        = R(10.0f, 16.0f);
        f.glowFall    = 1.5f;
        f.spin        = R(-1.5f, 1.5f);
    }
    // The smoke after it: a body of it over the burst, black, rising and spreading for a quarter
    // of a minute (a volume, marched like a cloud) ...
    SmokeBody(at + kUp * (2.2f * k), 2.8f * k, 16.0f, 1.6f, {0.034f, 0.032f, 0.03f});
    for (int i = 0; i < 12; ++i) {  // ... and the first puffs thrown out with the fire, gone in a few seconds
        P&        s   = Add(PD::kParticleSmoke);
        glm::vec3 dir = RandomDir();
        dir.y         = std::abs(dir.y) * 0.6f + 0.25f;
        s.pos         = at + RandomDir() * R(0.0f, 0.8f) * k + kUp * 0.4f;
        s.vel         = glm::normalize(dir) * R(2.0f, 8.0f) * k + kUp * R(1.0f, 3.0f);
        s.color       = glm::vec3(R(0.06f, 0.11f), R(0.055f, 0.10f), R(0.05f, 0.09f));
        s.size        = R(0.8f, 1.5f) * k;
        s.grow        = R(0.5f, 1.0f) * k;
        s.life        = R(1.5f, 3.2f);
        s.drag        = 1.6f;
        s.gravity     = -0.10f;
        s.opacity     = 0.85f;
        s.glow        = 8.0f;
        s.glowFall    = 2.5f;
        s.spin        = R(-0.4f, 0.4f);
        s.fadeIn      = 0.12f;
    }
    for (int i = 0; i < 26; ++i) {  // dust thrown along the ground in a ring
        P&        s = Add(PD::kParticleSmoke);
        const float a = R(0.0f, 6.2832f);
        const glm::vec3 out{std::cos(a), 0.05f, std::sin(a)};
        s.pos     = at + out * R(0.3f, 1.2f) * k + kUp * 0.2f;
        s.vel     = out * R(6.0f, 13.0f) * k;
        s.color   = glm::vec3(0.40f, 0.36f, 0.31f) * R(0.85f, 1.1f);
        s.size    = R(0.5f, 0.9f) * k;
        s.grow    = R(0.7f, 1.2f) * k;
        s.life    = R(2.0f, 4.5f);
        s.drag    = 2.4f;
        s.gravity = -0.02f;
        s.opacity = 0.55f;
        s.fadeIn  = 0.05f;
    }
    for (int i = 0; i < 70; ++i) {  // burning bits
        P&        e   = Add(PD::kParticleSpark);
        glm::vec3 dir = RandomDir();
        dir.y         = std::abs(dir.y) * 0.9f + 0.1f;
        e.pos         = at + kUp * 0.3f;
        e.vel         = glm::normalize(dir) * R(8.0f, 28.0f) * k;
        e.size        = R(0.006f, 0.014f);
        e.life        = R(0.6f, 1.8f);
        e.glow        = 13.0f;
        e.streak      = 0.035f;
        e.drag        = 0.5f;
        e.collide     = true, e.bounce = 0.35f, e.friction = 0.4f;
    }
    for (int i = 0; i < 46; ++i) {  // earth and concrete
        P&        c   = Add(PD::kParticleChip);
        glm::vec3 dir = RandomDir();
        dir.y         = std::abs(dir.y) * 0.8f + 0.2f;
        c.pos         = at + kUp * 0.2f;
        c.vel         = glm::normalize(dir) * R(5.0f, 17.0f) * k;
        c.color       = glm::vec3(0.28f, 0.25f, 0.21f) * R(0.7f, 1.3f);
        c.size        = R(0.012f, 0.045f);
        c.life        = R(3.0f, 6.0f);
        c.drag        = 0.25f;
        c.collide     = true, c.bounce = 0.25f, c.friction = 0.6f;
    }
}

void Particles::Crash(const glm::vec3& at, const glm::vec3& carVel, float speed) {
    if (speed < 2.0f) return;
    const float k      = std::clamp((speed - 2.0f) / 14.0f, 0.1f, 2.0f);
    const int   sparks = static_cast<int>(70.0f * k);
    for (int i = 0; i < sparks; ++i) {  // metal scraped on metal and on the road
        P& s       = Add(PD::kParticleSpark);
        s.pos      = at + RandomDir() * 0.15f;
        s.vel      = carVel * R(0.3f, 0.8f) + RandomDir() * R(2.0f, 8.0f) + kUp * R(0.5f, 3.0f);
        s.size     = R(0.003f, 0.007f);
        s.life     = R(0.25f, 0.8f);
        s.glow     = 14.0f;
        s.streak   = 0.03f;
        s.collide  = true, s.bounce = 0.4f, s.friction = 0.35f;
    }
    if (speed > 7.0f) {
        const int shards = static_cast<int>(40.0f * k);
        for (int i = 0; i < shards; ++i) {  // safety glass, in little cubes
            P& g      = Add(PD::kParticleGlint);
            g.pos     = at + RandomDir() * 0.3f + kUp * 0.5f;
            g.vel     = carVel * R(0.4f, 0.9f) + RandomDir() * R(1.0f, 4.0f) + kUp * R(0.5f, 2.5f);
            g.color   = {0.82f, 0.9f, 0.92f};
            g.size    = R(0.006f, 0.014f);
            g.life    = R(4.0f, 8.0f);
            g.collide = true, g.bounce = 0.25f, g.friction = 0.7f;
        }
        for (int i = 0; i < static_cast<int>(20.0f * k); ++i) {  // paint and plastic
            P& c      = Add(PD::kParticleChip);
            c.pos     = at + RandomDir() * 0.2f;
            c.vel     = carVel * R(0.3f, 0.9f) + RandomDir() * R(1.0f, 5.0f) + kUp * R(0.5f, 2.0f);
            c.color   = glm::vec3(R(0.05f, 0.4f));
            c.size    = R(0.008f, 0.025f);
            c.life    = R(4.0f, 8.0f);
            c.collide = true, c.bounce = 0.3f, c.friction = 0.6f;
        }
    }
    Dust(at - kUp * 0.3f, carVel * 0.3f, 0.6f * k);
}

void Particles::Dust(const glm::vec3& at, const glm::vec3& vel, float amount) {
    const int n = std::clamp(static_cast<int>(6.0f * amount), 1, 14);
    for (int i = 0; i < n; ++i) {
        P&          s = Add(PD::kParticleSmoke);
        const float a = R(0.0f, 6.2832f);
        s.pos         = at + glm::vec3(std::cos(a), 0.0f, std::sin(a)) * R(0.0f, 0.25f) + kUp * 0.08f;
        s.vel         = vel + glm::vec3(std::cos(a), R(0.1f, 0.5f), std::sin(a)) * R(0.6f, 2.0f) * std::sqrt(amount);
        s.color       = glm::vec3(0.50f, 0.46f, 0.41f) * R(0.9f, 1.1f);
        s.size        = R(0.10f, 0.18f) * std::sqrt(amount);
        s.grow        = R(0.3f, 0.6f);
        s.life        = R(1.2f, 2.5f);
        s.drag        = 3.0f;
        s.gravity     = 0.0f;
        s.opacity     = 0.35f;
        s.spin        = R(-0.6f, 0.6f);
        s.fadeIn      = 0.05f;
    }
}

void Particles::TyreSmoke(const glm::vec3& at, const glm::vec3& vel, float amount, float dt) {
    const int n = Count(32.0f * amount, dt);
    for (int i = 0; i < n; ++i) {
        P& s      = Add(PD::kParticleSmoke);
        s.pos     = at + kUp * 0.12f + RandomDir() * 0.08f;
        s.vel     = vel * 0.25f + kUp * R(0.2f, 0.8f) + RandomDir() * 0.5f;
        s.color   = glm::vec3(R(0.74f, 0.82f));
        s.size    = R(0.18f, 0.28f);
        s.grow    = R(1.0f, 1.7f);
        s.life    = R(1.8f, 3.4f);
        s.drag    = 1.4f;
        s.gravity = -0.03f;
        s.opacity = std::clamp(0.30f * amount, 0.05f, 0.40f);
        s.spin    = R(-0.5f, 0.5f);
        s.fadeIn  = 0.12f;
    }
}

void Particles::Exhaust(const glm::vec3& at, const glm::vec3& dir, const glm::vec3& carVel, float load, float dt) {
    const int n = Count(6.0f + 14.0f * load, dt);
    for (int i = 0; i < n; ++i) {
        P& s      = Add(PD::kParticleSmoke);
        s.pos     = at;
        s.vel     = carVel + dir * R(1.0f, 2.5f) + RandomDir() * 0.2f;
        s.color   = glm::vec3(R(0.45f, 0.55f));
        s.size    = R(0.035f, 0.05f);
        s.grow    = R(0.35f, 0.55f);
        s.life    = R(0.6f, 1.2f);
        s.drag    = 3.0f;
        s.gravity = -0.03f;
        s.opacity = 0.035f + 0.05f * load;
        s.fadeIn  = 0.05f;
    }
}

void Particles::EngineSmoke(const glm::vec3& at, const glm::vec3& carVel, float health, float dt) {
    if (health > 0.65f) return;
    const float hurt = Saturate((0.65f - health) / 0.65f);
    // Steam first (white, thin), black smoke once the engine is badly hit, fire at the end.
    const int n = Count(6.0f + 26.0f * hurt, dt);
    for (int i = 0; i < n; ++i) {
        P& s      = Add(PD::kParticleSmoke);
        s.pos     = at + RandomDir() * 0.15f;
        s.vel     = carVel * 0.6f + kUp * R(0.6f, 1.6f) + RandomDir() * 0.3f;
        s.color   = glm::mix(glm::vec3(0.82f), glm::vec3(0.07f), Saturate((hurt - 0.35f) / 0.4f)) * R(0.9f, 1.1f);
        s.size    = R(0.10f, 0.18f);
        s.grow    = R(0.5f, 0.9f);
        s.life    = R(1.8f, 3.6f);
        s.drag    = 1.2f;
        s.gravity = -0.08f;
        s.opacity = 0.18f + 0.45f * hurt;
        s.spin    = R(-0.5f, 0.5f);
        s.fadeIn  = 0.1f;
    }
    if (health < 0.12f) {
        const int fires = Count(30.0f, dt);
        for (int i = 0; i < fires; ++i) {
            P& f      = Add(PD::kParticleFire);
            f.pos     = at + RandomDir() * 0.25f;
            f.vel     = carVel * 0.7f + kUp * R(1.0f, 2.2f);
            f.size    = R(0.18f, 0.32f);
            f.grow    = 0.2f;
            f.life    = R(0.35f, 0.7f);
            f.glow    = 9.0f;
            f.drag    = 2.0f;
            f.gravity = -0.2f;
        }
    }
}

void Particles::SmokeBody(const glm::vec3& at, float radius, float life, float density, const glm::vec3& color) {
    if (smokes_.size() >= 16) smokes_.erase(smokes_.begin());
    Smoke s;
    s.pos = at, s.radius = radius, s.life = life, s.density = density, s.color = color;
    s.grow = 0.28f * radius, s.rise = 1.3f;
    s.seed = R(0.0f, 1.0f);
    smokes_.push_back(s);
}

void Particles::SmokeColumn(int key, const glm::vec3& at, float strength, float dt) {
    for (Smoke& s : smokes_) {
        if (s.key != key) continue;
        // It stands over what burns, and leans after it as that moves.
        s.pos += (at - s.pos) * Damp(3.0f, dt);
        s.density = 0.5f * Saturate(strength);
        s.fed     = 0.0f;
        s.age     = 0.0f;
        return;
    }
    Smoke s;
    s.pos = at, s.radius = 1.7f, s.life = 5.0f, s.density = 0.5f * Saturate(strength), s.color = {0.06f, 0.055f, 0.05f};
    s.grow = 0.0f, s.rise = 0.0f, s.key = key, s.seed = R(0.0f, 1.0f);
    if (smokes_.size() >= 16) smokes_.erase(smokes_.begin());
    smokes_.push_back(s);
}

// ---- motion --------------------------------------------------------------------------------

void Particles::Update(float dt, const PhysicsWorld& world) {
    rays_ = 0;
    if (dt <= 0.0f) return;
    time_ += dt;
    for (Smoke& s : smokes_) {
        // A column lives while it is fed, then goes as any smoke does.
        s.fed += dt;
        if (s.key < 0 || s.fed > 0.4f) s.age += dt;
        const float t = Saturate(s.age / std::max(s.life, 1e-3f));
        s.pos += (kUp * (s.rise * (1.0f - 0.6f * t)) + wind * 0.6f) * dt;
        s.radius += s.grow * (1.0f - 0.5f * t) * dt;
        s.drift += glm::vec3(0.15f, -(s.key >= 0 ? 2.4f : 1.2f), 0.1f) * dt;  // the noise slides down through it: the smoke boils up
    }
    smokes_.erase(std::remove_if(smokes_.begin(), smokes_.end(), [](const Smoke& s) { return s.age >= s.life; }), smokes_.end());
    // The most rays a step. Past that, what would need one waits where it is for its turn (it
    // was let fly on without one: under sixty blasts at once, chips fell through the ground). The
    // turn goes round: the list is gone through from another place each step.
    constexpr int   kRays = 700;
    const glm::vec3 g{0.0f, -9.81f, 0.0f};
    const size_t    count = ps_.size();
    turn_ = count > 0 ? (turn_ + 389) % count : 0;
    for (size_t k = 0; k < count; ++k) {
        P& p = ps_[(turn_ + k) % count];
        p.age += dt;
        if (p.age >= p.life) continue;
        p.size = std::max(p.size + p.grow * dt * (1.0f - 0.5f * p.age / p.life), 1e-4f);
        p.rot += p.spin * dt;
        if (p.resting || p.kind == PD::kParticleTracer) continue;  // (a tracer's place is worked out from its age)
        // The air: what floats goes with the wind; what is heavy is barely slowed.
        const glm::vec3 air = p.kind == PD::kParticleSmoke || p.kind == PD::kParticleFire ? wind : glm::vec3(0.0f);
        p.vel               = air + (p.vel - air) * std::exp(-p.drag * dt) + g * (p.gravity * dt);
        const glm::vec3 step = p.vel * dt;
        if (p.collide && rays_ >= kRays) continue;
        if (p.collide && glm::dot(step, step) > 1e-8f) {
            ++rays_;
            RayHit hit;
            // The ray is not the step itself. A ray a few millimetres long that starts a few
            // millimetres off a surface is one the physics takes for already touching, and reports
            // nothing: chips and sparks sliding along the ground sank into it a little at every
            // step and then fell through. So the ray starts well off whatever the particle is
            // about to meet: behind it along its way, and, while it falls, lifted 8 cm too (the
            // ground is what a falling thing meets). It ends past the step; a hit counts only
            // within the step, from the side the particle comes from.
            const float     len  = glm::length(step);
            const glm::vec3 dir  = step / len;
            const glm::vec3 from = p.pos - dir * 0.06f + (p.vel.y < 0.0f ? kUp * 0.08f : glm::vec3(0.0f));
            const glm::vec3 to   = p.pos + dir * (len + 0.05f);
            if (world.Raycast(from, to, hit, Layer::Static | Layer::Vehicle | Layer::Prop) && glm::dot(hit.point - p.pos, dir) <= len + 0.02f &&
                glm::dot(hit.normal, to - from) < 0.0f) {
                if (p.dieOnHit) {
                    if (p.kind == PD::kParticleDrop && p.stain && hit.tag.kind == BodyKind::World && landed_.size() < 64) landed_.push_back({hit.point, hit.normal, p.size});
                    p.pos = hit.point;
                    p.age = p.life;
                    continue;
                }
                const glm::vec3 n  = hit.normal;
                const float     vn = glm::dot(p.vel, n);
                glm::vec3       vt = p.vel - n * vn;
                vt *= 1.0f - p.friction;
                p.vel = vt - n * (vn * p.bounce);
                p.pos = hit.point + n * 0.01f;
                p.spin *= 0.5f;
                // Lying still on something flat.
                if (n.y > 0.6f && glm::length(p.vel) < 0.35f) p.resting = true, p.vel = glm::vec3(0.0f);
                continue;
            }
        }
        p.pos += step;
    }
    ps_.erase(std::remove_if(ps_.begin(), ps_.end(), [](const P& p) { return p.age >= p.life; }), ps_.end());
}

void Particles::Fill(std::vector<se::SceneRenderer::ParticleData>& out) const {
    out.reserve(out.size() + ps_.size());
    for (const P& p : ps_) {
        const float t = Saturate(p.age / std::max(p.life, 1e-3f));
        float       a = p.opacity;
        // In over fadeIn seconds; out over the last part of its life (smoke thins as it spreads).
        if (p.fadeIn > 0.0f) a *= Saturate(p.age / p.fadeIn);
        if (p.kind == PD::kParticleSmoke) a *= 1.0f - t * t;
        else if (p.kind == PD::kParticleChip || p.kind == PD::kParticleGlint || p.kind == PD::kParticleDrop) a *= Saturate((1.0f - t) / 0.2f);
        se::SceneRenderer::ParticleData d;
        if (p.kind == PD::kParticleTracer) {
            // Where the round is now, and where it was a shutter's time ago: the streak between
            // the two, cut where the path begins (clear of the muzzle) and where it ends.
            const float speed = glm::length(p.vel);
            const float head  = std::min(p.age * speed, p.reach), tail = std::clamp(p.age * speed - kShutter * speed, kTraceStarts, p.reach);
            if (head - tail < 0.05f) continue;
            const glm::vec3 dir = p.vel / speed;
            d.Position = p.pos + dir * head;
            d.Size     = p.size;
            d.Color    = glm::vec4(p.color, 1.0f);
            d.Light    = glm::vec3(0.0f);
            d.Glow     = p.glow;
            d.Velocity = p.vel;
            d.Kind     = static_cast<float>(p.kind);
            d.Rotation = 0.0f;
            d.Age      = t;
            d.Seed     = p.seed;
            d.Streak   = (head - tail) / speed;
            out.push_back(d);
            continue;
        }
        d.Position = p.pos;
        d.Size     = p.size;
        d.Color    = glm::vec4(p.color, a);
        d.Light    = glm::vec3(0.0f);
        d.Glow     = p.glow * (p.glowFall > 0.0f ? std::exp(-p.glowFall * p.age) : 1.0f);
        d.Velocity = p.vel;
        d.Kind     = static_cast<float>(p.kind);
        d.Rotation = p.rot;
        d.Age      = t;
        d.Seed     = p.seed;
        d.Streak   = p.resting ? 0.0f : p.streak;
        out.push_back(d);
    }
}

}  // namespace loco
