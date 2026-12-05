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
 * The surface's height in each cell moves as water waves do: a wave's speed follows from its
 * length and the depth under it (omega^2 = g k tanh(k d)). In deep water a metre-long ripple runs
 * at 1.25 m/s and a 4 m one at 2.5 m/s, so a splash sends out a train of rings, the long ones in
 * front; over the beach all of them slow to sqrt(g d) and bunch up. (The operator that does it is
 * a Laplacian plus four blurs of the surface at 2, 4, 8 and 16 cells, weighted per depth so that
 * their sum follows k tanh(k d) within a tenth of the speed for waves 0.5 to 12 m long:
 * docs/agua_reacoes.md.) The water is held at rest where there is none (the shore, a rock) and the
 * ripples are soaked up towards the square's edges, so nothing comes back from them. Short ripples
 * fade in seconds, long ones go on for tens of seconds and leave the square.
 *
 * What is at the surface presses on it (Touch): its waterline holds a dent, water heaps up in front
 * of what moves through it by the head of its speed (v^2 / 2g: 5 cm at a walk, 46 cm at a run in
 * the water) and falls away behind, and what plunges or lifts pushes it down or pulls it up. Moved,
 * those pressures send out a wake; bobbing, rings. Something falling in (Impact) leaves a crater
 * with a rim, as much of its energy put into it as goes into waves in a real splash (a few in a
 * hundred), and white water as wide as the energy.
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
        int   cells    = 256;    // across the square (each way); rounded up to a multiple of 16
        float cell     = 0.25f;  // m
        float fade     = 60.0f;  // s the longest ripples lose themselves in (to 1/e); short ones go sooner
        float shortFade = 1.0f;  // s the grid's shortest ripple (a checkerboard of cells) loses itself in
        float foamLife = 6.0f;   // s foam lasts (to 1/e; thin foam goes sooner)
    };
    // Where there is water over a point of the ground plan: its surface at rest, and the ground
    // under it (false: no water there).
    using WaterAt = std::function<bool(float x, float z, float& surface, float& ground)>;

    // The share of a fall's energy that the water keeps as waves (the rest goes into the spray,
    // the jet, the churning and heat). A few in a hundred: an estimate, set so that someone
    // dropping in from 1.5 m sends out rings of 2 to 4 cm at 2 m (docs/agua_reacoes.md).
    static constexpr float kWaveShare = 0.06f;

    explicit WaterRipples(const Settings& s = Settings{});

    // The square's middle; `water` is asked about the cells that come into it (and all of them the
    // first time, or after Reset).
    void Follow(float x, float z, const WaterAt& water);
    void Reset();  // flat and clean, and the water asked again everywhere

    // Something at the surface, at p (its height: where it crosses the surface), moving at `vel`
    // (relative to the water), its waterline `area` m^2, over the last dt seconds. A part well over
    // or under the surface is left out by the caller (or by `dip`: 1 at the surface, 0 clear of it).
    // It presses on the surface until the next Step. `floats`: its waterline holds a dent (a crate,
    // a hull); a leg standing in the water does not, only its motion moves the water.
    void Touch(const glm::vec3& p, const glm::vec3& vel, float area, float dip, float dt, bool floats = true);
    // Something falling in: `energy` J it brings down into the water (half its mass by its speed
    // down, squared), over a hole `radius` m across its middle. A crater with a rim (as much water
    // heaped round as is pushed out), kWaveShare of the energy in it, white water round it. Returns
    // the energy put into the waves, J.
    float Impact(const glm::vec3& p, float radius, float energy);
    // A drop (or a handful of spray) of `mass` kg coming down onto the water at `speed` m/s: a
    // dimple and a fleck of white.
    void Drop(const glm::vec3& p, float mass, float speed);
    // A crater of `radius` m, `depth` m deep, and foam (0..1+) over 1.4 radius (a set piece).
    void Splash(const glm::vec3& p, float radius, float depth, float foam);

    // The water's own drift (m/s, x and z): foam is carried with it.
    void SetCurrent(const glm::vec2& c) { current_ = c; }
    void Step(float dt);

    // Read back (world x, z): the ripple's height over the surface at rest (m), the foam (0..1+),
    // the slope (dh/dx, dh/dz), the water's depth there (0: none, or off the square).
    float     Height(float x, float z) const;
    float     Foam(float x, float z) const;
    glm::vec2 Slope(float x, float z) const;
    float     WaterDepth(float x, float z) const;

    // For the renderer: cells x cells texels of RGBA (height, foam, slope x, slope z), row by row
    // from the low z side, and the square's place: x0, z0, 1/size, 1/size.
    const std::vector<float>& Texels();
    glm::vec4                 Rect() const;
    int                       Cells() const { return n_; }
    const Settings&           GetSettings() const { return s_; }

    struct Stats {
        float energy = 0.0f;  // J in the ripples (their rise and their motion; a measure)
        float moving = 0.0f;  // J in their motion only (0 on water at rest, even with something floating on it)
        float foam   = 0.0f;  // sum of foam over the cells times a cell's area: m^2 of white
        float most   = 0.0f;  // the highest ripple, m
        int   wet    = 0;     // cells over water
        float ms     = 0.0f;  // the last Step's cost
    };
    const Stats& GetStats() const { return stats_; }

   private:
    static constexpr int kLevels = 4;  // blurs at 2, 4, 8, 16 cells
    int   Index(int i, int j) const { return j * n_ + i; }
    bool  CellOf(float x, float z, int& i, int& j, float& fx, float& fz) const;
    float Sample(const std::vector<float>& f, float x, float z) const;
    void  Ask(int i0, int i1, int j0, int j1, const WaterAt& water);
    void  Shift(int di, int dj, const WaterAt& water);
    void  Weigh();  // the operator's weights from the depths
    void  Operate(const std::vector<float>& y, std::vector<float>& out);
    void  Laplace(const std::vector<float>& y, std::vector<float>& out, const float* weight, const float* plus);
    // A bell of `amount` at its middle into f: added, or (`most`) kept where it is more than f has.
    void  Bell(const glm::vec2& at, float r, float amount, std::vector<float>& f, float reach = 2.2f, bool most = false);

    Settings           s_;
    int                n_ = 0;
    int                ox_ = 0, oz_ = 0;  // the square's corner, in cells from the world's origin
    bool               placed_ = false, weighed_ = false;
    std::vector<float> h_, v_, foam_, tmp_, depth_, sponge_, press_, y_, acc_;
    std::vector<float> wakeIn_, wakeOut_;  // the parts of people moving through it, this step: the deepest hollow, the highest heap
    // The operator: the Laplacian's weight and the blurs' (fine), and each level's blur weights and
    // pyramid of the surface (coarse).
    std::vector<float> a0_, asum_;
    std::vector<float> nw_, rate_, damp_, row_;  // wet neighbours; loss of motion (1/s) and its factor over a substep
    float              dampFor_ = -1.0f;
    std::vector<float> lw_[kLevels + 1], ly_[kLevels + 1], ls_[kLevels + 1];
    std::vector<float> texels_;
    bool               texelsStale_ = true, pressed_ = false;
    bool               seat_ = true;  // the next Step starts what floats already sunk in its dent
    glm::vec2          current_{0.0f}, drift_{0.0f};
    Stats              stats_;
};

}  // namespace loco
