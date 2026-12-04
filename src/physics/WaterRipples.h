#pragma once
/**
 * WaterRipples - the small waves and the foam that what goes on in the water leaves on it: the
 * wake of someone wading or swimming, the rings of a stone thrown in, the crater and the white
 * water of something big falling in, the bow wave and the trail of foam of a floating thing
 * pushed along. For any level with water (Water); the swells are Water's, these ride on them.
 *
 * A square of the surface that follows the eye, in cells of a fixed size: it moves by whole cells,
 * so what is on the water stays where it is in the world while the square slides over it.
 *
 * The surface's height in each cell obeys the wave equation (a disturbance runs out as a ring at
 * `speed`, losing itself over `fade` seconds); it is held at rest where there is no water (the
 * shore, a rock: the rings bounce off it) and soaked up towards the square's edges, so nothing
 * comes back from them. Something at the surface presses a dent into it as big as its waterline;
 * the dent moves with it, so water is pushed up ahead of it and falls in behind it (a bow wave, a
 * wake), and goes in and out with it as it bobs (rings).
 *
 * Foam is an amount in each cell (0 none, 1 a white sheet): made where the water is churned (by
 * something moving through the surface fast, by a splash, where a ripple is so steep that it
 * breaks), carried by the water's current, spreading a little and bursting away over `foamLife`
 * seconds, thin foam faster.
 */
#include <functional>
#include <vector>

#include <glm.hpp>

namespace loco {

class WaterRipples {
   public:
    struct Settings {
        int   cells    = 256;    // across the square (each way)
        float cell     = 0.25f;  // m
        float speed    = 1.1f;   // m/s the rings run out at (a ripple of a metre or so)
        float fade     = 2.4f;   // s a ripple loses itself in (to 1/e)
        float foamLife = 5.0f;   // s foam lasts (to 1/e; thin foam goes sooner)
    };
    // Where there is water over a point of the ground plan: its surface at rest, and the ground
    // under it (false: no water there).
    using WaterAt = std::function<bool(float x, float z, float& surface, float& ground)>;

    explicit WaterRipples(const Settings& s = Settings{});

    // The square's middle; `water` is asked about the cells that come into it (and all of them the
    // first time, or after Reset).
    void Follow(float x, float z, const WaterAt& water);
    void Reset();  // flat and clean, and the water asked again everywhere

    // Something at the surface, at p (its height: where it crosses the surface), moving at `vel`
    // (relative to the water), its waterline `area` m^2, over the last dt seconds. A part well over
    // or under the surface is left out by the caller (or by `dip`: 1 at the surface, 0 clear of it).
    void Touch(const glm::vec3& p, const glm::vec3& vel, float area, float dip, float dt);
    // Something going in: a crater of `radius` m, `depth` m deep, and foam (0..1+) over 1.4 radius.
    void Splash(const glm::vec3& p, float radius, float depth, float foam);

    // The water's own drift (m/s, x and z): foam is carried with it.
    void SetCurrent(const glm::vec2& c) { current_ = c; }
    void Step(float dt);

    // Read back (world x, z): the ripple's height over the surface at rest (m), the foam (0..1+),
    // the slope (dh/dx, dh/dz). Zero off the square.
    float     Height(float x, float z) const;
    float     Foam(float x, float z) const;
    glm::vec2 Slope(float x, float z) const;

    // For the renderer: cells x cells texels of RGBA (height, foam, slope x, slope z), row by row
    // from the low z side, and the square's place: x0, z0, 1/size, 1/size.
    const std::vector<float>& Texels();
    glm::vec4                 Rect() const;
    int                       Cells() const { return n_; }
    const Settings&           GetSettings() const { return s_; }

    struct Stats {
        float energy = 0.0f;  // sum of height^2 + (vel/speed)^2 over the cells, m^2 (a measure, for the tests)
        float foam   = 0.0f;  // sum of foam over the cells times a cell's area: m^2 of white
        float most   = 0.0f;  // the highest ripple, m
        int   wet    = 0;     // cells over water
        float ms     = 0.0f;  // the last Step's cost
    };
    const Stats& GetStats() const { return stats_; }

   private:
    int   Index(int i, int j) const { return j * n_ + i; }
    bool  CellOf(float x, float z, int& i, int& j, float& fx, float& fz) const;
    float Sample(const std::vector<float>& f, float x, float z) const;
    void  Ask(int i0, int i1, int j0, int j1, const WaterAt& water);
    void  Shift(int di, int dj, const WaterAt& water);

    Settings           s_;
    int                n_ = 0;
    int                ox_ = 0, oz_ = 0;  // the square's corner, in cells from the world's origin
    bool               placed_ = false;
    std::vector<float> h_, v_, foam_, tmp_, wet_, sponge_;
    std::vector<float> texels_;
    bool               texelsStale_ = true;
    glm::vec2          current_{0.0f}, drift_{0.0f};
    Stats              stats_;
};

}  // namespace loco
