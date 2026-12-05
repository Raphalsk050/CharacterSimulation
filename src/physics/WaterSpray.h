#pragma once
/**
 * WaterSpray - the water thrown up into the air by what goes into it or through it: the crown of a
 * splash, the jet that comes up out of its middle when the hole closes, the plume of a round, the
 * sheets that fly off the legs of someone running in the water. For any level with water, beside
 * WaterRipples (what comes down lands on it: a dimple and a fleck of white each).
 *
 * Each particle is a handful of water (a parcel of `parcel` kg, drawn as the drops it is broken
 * into) flying as drops fly: gravity and the air's drag on a drop a few mm across. A fine mist
 * goes up with the crown and hangs a moment.
 *
 * How much is thrown and how fast follows from the energy that goes in (docs/agua_reacoes.md):
 *   - a splash's crown takes kCrownShare of the fall's energy, thrown out of a ring as wide as the
 *     hole at up to the speed it went in at (a person dropping in from 1.5 m at 5.4 m/s: some 14 kg
 *     of water, the highest of it 1.3 m up);
 *   - the jet comes up from the middle once the hole has closed, at about 0.6 of the speed in;
 *   - water meeting something that moves through it climbs its front by v^2 / 2g; past a walk, a
 *     film of it a millimetre or two thick is torn off and flies (a run in the shallows: a litre or
 *     two a second off each leg, knee to waist high).
 */
#include <functional>
#include <random>
#include <vector>

#include <glm.hpp>

namespace loco {

class WaterSpray {
   public:
    struct Settings {
        int   most   = 6000;   // particles at once (past it, a splash throws fewer, heavier ones)
        float parcel = 0.03f;  // kg of water a particle is, as a rule
    };
    static constexpr float kCrownShare = 0.08f;  // of a fall's energy into the crown's spray
    static constexpr float kJetShare   = 0.02f;  // and into the jet
    static constexpr float kSheetSpeed = 3.0f;   // m/s in at which half of those shares fly (estimate)

    struct Drop {
        glm::vec3 pos{0.0f}, vel{0.0f};
        float     mass = 0.0f;   // kg (0: mist, nothing lands)
        float     size = 0.02f;  // m, how big it looks (half across)
        float     age  = 0.0f;   // s (below 0: not thrown yet)
        float     life = 6.0f;   // s
        float     drag = 0.12f;  // 1/m: the air's pull back, per m/s, per m/s
        float     from = 0.0f;   // m: the surface it was thrown from
        float     seed = 0.0f;
        bool      mist = false;
    };
    // The water's surface at (x, z); false where there is none (a drop there is gone once it falls
    // past the surface it came from: into the sand, under a deck).
    using SurfaceAt = std::function<bool(float x, float z, float& surface)>;
    // Where a drop comes down on the water, with its kg and its speed.
    using Landing = std::function<void(const glm::vec3& at, float mass, float speed)>;

    explicit WaterSpray(const Settings& s = Settings{});

    // Something falling in at `speed` m/s down, bringing `energy` J, through a hole `radius` m
    // across its middle, at `at` (on the surface).
    void Impact(const glm::vec3& at, float radius, float energy, float speed);
    // A round into the water at `at`, going `dir`.
    void Shot(const glm::vec3& at, const glm::vec3& dir);
    // Something going through the surface (as WaterRipples::Touch: at the surface, its speed through
    // the water, its waterline area, 1 at the surface .. 0 clear of it), over dt.
    void Wade(const glm::vec3& p, const glm::vec3& vel, float area, float dip, float dt);

    void Step(float dt, const SurfaceAt& surface, const Landing& land);
    void Clear();

    const std::vector<Drop>& Drops() const { return drops_; }

    struct Stats {
        int   count   = 0;     // particles in the air (mist too)
        float aloft   = 0.0f;  // kg of water in the air
        float highest = 0.0f;  // m: the highest over the surface it came from
        float thrown  = 0.0f;  // kg thrown since Clear
        float landed  = 0.0f;  // kg come down onto water since Clear
        float ms      = 0.0f;  // the last Step's cost
    };
    const Stats& GetStats() const { return stats_; }

   private:
    struct Jet {
        glm::vec3 at{0.0f};
        float     wait = 0.0f, speed = 0.0f, mass = 0.0f, radius = 0.1f;
    };
    float R(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng_); }
    Drop* Add();
    void  Mist(const glm::vec3& at, const glm::vec3& vel, float size, float delay);

    Settings          s_;
    std::vector<Drop> drops_;
    std::vector<Jet>  jets_;
    std::mt19937      rng_{20261204u};
    Stats             stats_;
};

}  // namespace loco
