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
    void Blood(const glm::vec3& at, const glm::vec3& dir, float damage);
    void Explosion(const glm::vec3& at, float radius);
    void Crash(const glm::vec3& at, const glm::vec3& carVel, float speed);
    void Dust(const glm::vec3& at, const glm::vec3& vel, float amount);
    // Kept up while it lasts: call each step with its dt.
    void TyreSmoke(const glm::vec3& at, const glm::vec3& vel, float amount, float dt);
    void Exhaust(const glm::vec3& at, const glm::vec3& dir, const glm::vec3& carVel, float load, float dt);
    void EngineSmoke(const glm::vec3& at, const glm::vec3& carVel, float health, float dt);

    void   Update(float dt, const PhysicsWorld& world);
    void   Fill(std::vector<se::SceneRenderer::ParticleData>& out) const;
    void   Clear() { ps_.clear(); }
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
    };
    P&        Add(int kind);
    float     R(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng_); }
    glm::vec3 RandomDir();
    glm::vec3 InCone(const glm::vec3& dir, float spread);  // spread: radians from dir
    int       Count(float rate, float dt);                 // how many of a stream to emit this step

    std::vector<P> ps_;
    std::vector<Landed> landed_;
    std::mt19937   rng_{20261201u};
    float          lastMuzzleTime_ = -1.0f, time_ = 0.0f;
    glm::vec3      lastMuzzle_{0.0f};
    int            rays_ = 0;
    static constexpr size_t kMax = 7000;
};

}  // namespace loco
