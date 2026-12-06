#pragma once
// What flies off, burns and drifts: smoke, fire, sparks, chips, drops of blood, glass, a muzzle's
// flash. Each effect is a handful of particles with the motion of the real thing (sparks fall and
// bounce off the ground, smoke rises, spreads and drifts with the wind, chips skip and lie still,
// drops fall until they meet something). Drawn by the engine (SceneRenderer::ParticleData,
// effects/particle.frag), lit as the scene is.

#include <engine/renderer/SceneRenderer.h>

#include <glm.hpp>
#include <random>
#include <vector>

namespace loco {

class PhysicsWorld;

class Particles {
   public:
    enum class Surface { Concrete, Earth, Wood, Metal, Glass };

    // Effects. `power` and the like scale the effect, 1 being the usual size.
    void Muzzle(const glm::vec3& at, const glm::vec3& dir, float power);
    void Impact(const glm::vec3& at, const glm::vec3& normal, const glm::vec3& incoming, Surface surface);
    // A bullet's trace from the muzzle to where the round ended, at the round's own speed (m/s):
    // what a shutter open a sixtieth of a second has of it, so that one frame's streak begins where
    // the last one's ended. `tracer`: a tracer round (it burns: red, bright, a thread of smoke
    // behind it); otherwise the faint hot line of an ordinary one.
    void Tracer(const glm::vec3& from, const glm::vec3& to, float speed, bool tracer);
    // The thread of smoke a tracer round leaves along its way (its light: world/Tracers.h).
    void TracerSmoke(const glm::vec3& from, const glm::vec3& to);
    // A round that glances off something hard: what is left of it, off along the surface, tumbling.
    void Ricochet(const glm::vec3& at, const glm::vec3& normal, const glm::vec3& incoming, bool tracer);
    static constexpr float kShutter     = 1.0f / 60.0f;  // s of a bullet's path in one picture
    static constexpr float kTraceStarts = 1.2f;          // m from the muzzle: nothing of it nearer (the flash is there)
    // A bullet in a body. `at`: where it went in; `dir`: the way it was going. `exit`: where it
    // came out, if it did: most of the blood leaves there, with the bullet, as a cone of fine
    // spray and a mist that hangs a moment, with heavier drops and threads that arc and fall
    // behind it; a little comes back out of the hole it made going in.
    void Blood(const glm::vec3& at, const glm::vec3& dir, float damage, const glm::vec3* exit = nullptr);
    void Explosion(const glm::vec3& at, float radius);
    void Crash(const glm::vec3& at, const glm::vec3& carVel, float speed);
    void Dust(const glm::vec3& at, const glm::vec3& vel, float amount);
    // Kept up while it lasts: call each step with its dt.
    void TyreSmoke(const glm::vec3& at, const glm::vec3& vel, float amount, float dt);
    void Exhaust(const glm::vec3& at, const glm::vec3& dir, const glm::vec3& carVel, float load, float dt);
    void EngineSmoke(const glm::vec3& at, const glm::vec3& carVel, float health, float dt);

    // Smoke as a volume (drawn by the engine's cloud march, CloudVolume): a body of it that rises,
    // spreads and thins, where a handful of flat puffs would show their edges.
    struct Smoke {
        glm::vec3 pos{0.0f};          // its middle
        float     radius = 1.0f, grow = 0.5f, rise = 1.0f;  // m, m/s, m/s
        float     life = 10.0f, age = 0.0f;
        float     density = 0.4f;     // extinction per metre at its thickest
        glm::vec3 color{0.07f};       // the share of the light it scatters
        float     seed = 0.0f;
        glm::vec3 drift{0.0f};        // m its noise has moved (it boils upwards)
        int       key = -1;           // a column kept up by something (a burning car): its id
        float     fed = 0.0f;         // s since it was last fed
    };
    void SmokeBody(const glm::vec3& at, float radius, float life, float density, const glm::vec3& color);
    // Kept up while it lasts: call each step. It thins away once it is no longer fed.
    void SmokeColumn(int key, const glm::vec3& at, float strength, float dt);
    const std::vector<Smoke>& Smokes() const { return smokes_; }

    void   Update(float dt, const PhysicsWorld& world);
    void   Fill(std::vector<se::SceneRenderer::ParticleData>& out) const;
    void   Clear() { ps_.clear(), smokes_.clear(); }
    size_t Count() const { return ps_.size(); }
    size_t CountKind(int kind) const;
    int    RaysLastStep() const { return rays_; }
    // Where drops of blood met something since this was last emptied (for the marks they leave).
    struct Landed {
        glm::vec3 pos, normal;
        float     size;
    };
    std::vector<Landed>& Landings() { return landed_; }

    glm::vec3 wind{0.45f, 0.0f, 0.25f};  // m/s the air moves (smoke drifts with it)

   private:
    struct P {
        glm::vec3 pos{0.0f}, vel{0.0f}, color{1.0f};
        float     size = 0.1f, grow = 0.0f, life = 1.0f, age = 0.0f, rot = 0.0f, spin = 0.0f;
        float     drag = 0.0f, gravity = 1.0f, seed = 0.0f, streak = 0.0f, glow = 0.0f, glowFall = 0.0f;
        float     opacity = 1.0f, bounce = 0.0f, friction = 0.4f, fadeIn = 0.0f;
        int       kind    = 0;
        bool      collide = false, resting = false, dieOnHit = false;
        bool      stain = true;  // a drop: it leaves a mark where it lands
        float     reach = 0.0f;  // a tracer: m from where it began (pos) to where the round ended; its speed is |vel|
    };
    P&        Add(int kind);
    float     R(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng_); }
    glm::vec3 RandomDir();
    glm::vec3 InCone(const glm::vec3& dir, float spread);  // spread: radians from dir
    int       Count(float rate, float dt);                 // how many of a stream to emit this step

    std::vector<P> ps_;
    std::vector<Landed> landed_;
    std::vector<Smoke>  smokes_;
    std::mt19937   rng_{20261201u};
    float          lastMuzzleTime_ = -1.0f, time_ = 0.0f;
    glm::vec3      lastMuzzle_{0.0f};
    int            rays_ = 0;
    size_t         turn_ = 0;  // where the list is gone through from, this step
    static constexpr size_t kMax = 7000;
};

}  // namespace loco
