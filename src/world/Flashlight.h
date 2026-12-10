#pragma once
// A torch: one spot with a bright core and a dimmer spill round it (the renderer draws it, with a
// shadow map), and the light its beam sends on off what it falls on.
//
// The beam is cut into cells by angle: rings round the axis, three in the core and three in the
// spill. Each cell carries the share of the beam's light that leaves through it (the spot's
// profile summed over the cell, as the shaders draw it), and one ray down it finds what that light
// falls on. What it falls on sends that light on, times its colour, as a matte patch facing out
// of the surface: white light on a blue wall leaves it blue.
//
// The light is then followed further. Each patch sends one ray on, in a direction of its own
// (spread by the cosine off its face, the same ray every frame), and what that meets is a patch in
// its turn, carrying all the first one sends times the colour of what it met: the second bounce.
// And once more for the third. A patch standing for light spread wide is taken as a wide disc.
//
// The renderer does not draw the patches as lamps: it sums them into probes round the player
// (the engine's LocalGiPass), each probe taking a patch only if it sees it.
//
// Only what the bake lit sends light on here: what moves (props, cars, characters) is bounced by
// the screen-space pass already (BouncePass), from what it shows. Glass lets the beam through.
#include <functional>
#include <glm.hpp>
#include <vector>

namespace loco {

struct FlashlightSettings {
    float     coreAngle   = 10.0f;   // degrees, half angle of the bright core
    float     spillAngle  = 30.0f;   // degrees, half angle of the whole beam
    float     spill       = 0.12f;   // the spill's brightness next to the core's (0.06 left it unseen at night)
    float     intensity   = 30.0f;   // the core's, as the sun's at 1 m (renderer units)
    float     range       = 28.0f;   // m: the beam falls to nothing here
    glm::vec3 color{1.0f, 0.94f, 0.84f};  // a cool-white LED, a little warm
    int       bounces     = 3;       // how many times the light is followed off a surface (0: the beam alone)
    // A patch reaches as far as it lights what faces it with this much. Its light fades out over
    // the last half of that reach, so the reach has to lie well past where it still counts: at
    // 0.0005 a 4 x 4 m room lost a quarter of its bounced light to the fade (torch_room), at
    // 0.00002 it loses 1 to 4%.
    float     faint       = 0.00002f;
};

// What a ray of the beam met (the caller's world: glass, the holder's own body are its business).
struct FlashlightHit {
    glm::vec3 point{0.0f}, normal{0.0f, 1.0f, 0.0f};
    glm::vec3 albedo{0.0f};  // the share of each colour it sends back (0 to 1)
    float     through = 1.0f;  // the share of the beam that reached it (glass on the way)
    int       surface = -1;  // the same number for one flat surface (the level box)
    bool      sends   = false;  // false: it stops the beam but sends nothing on here
};
using FlashlightCast = std::function<bool(const glm::vec3& from, const glm::vec3& to, FlashlightHit& hit)>;

class PhysicsWorld;
struct Level;
struct LevelBox;
// The share of each colour a level box sends back, as the bake takes it (LightBake.cpp): its
// colour capped at 0.92, metal 0.6 of that; glass none (the beam goes through it).
glm::vec3 BoxAlbedo(const LevelBox& box);
// For each body of the physics world, the level box it is (-1: none). Once per level.
std::vector<int> BoxesByBody(const Level& level);
// What the beam meets in a level: a box by its colour as the bake takes it (glass lets 85%
// through), other ground a mid grey, what moves stopping it without sending, the body of
// character `holder` passed through.
FlashlightCast LevelFlashlightCast(const PhysicsWorld& physics, const Level& level, const std::vector<int>& boxOfBody, int holder);

// A lit patch of a surface, sending its light on by the cosine off its face.
struct BouncePatch {
    glm::vec3 pos{0.0f}, face{0.0f, 1.0f, 0.0f};  // 5 cm off the surface
    glm::vec3 intensity{0.0f};  // what it sends straight out of its face at 1 m, each colour
    float     radius2 = 0.01f;  // m2: its radius squared (nearer than its radius it lights as a disc)
    float     range   = 1.0f;   // m: nothing beyond
    int       bounce  = 1;      // 1: lit by the beam itself; 2, 3: by the patch before it
    int       surface = -1;
    // All it sends out, each colour (intensity x pi).
    glm::vec3 Power() const { return intensity * 3.14159265f; }
};

// The light the patches give a face at `p` looking along `n`, each colour, as the renderer's
// probes sum it (local_gi_gather.frag: the same cosine, disc and window), with the cosine at the
// face itself. `hidden(from, to)`: whether something stands between (empty: nothing does).
glm::vec3 PatchLight(const std::vector<BouncePatch>& patches, const glm::vec3& p, const glm::vec3& n,
                     const std::function<bool(const glm::vec3&, const glm::vec3&)>& hidden = {});

class Flashlight {
public:
    explicit Flashlight(const FlashlightSettings& s = {}) { Configure(s); }
    void Configure(const FlashlightSettings& s);
    const FlashlightSettings& Settings() const { return settings_; }

    // The beam's profile at `cosAngle` off its axis, as the shaders draw it (1 in the core).
    float Profile(float cosAngle) const;
    // All the light the beam sends out (renderer units: intensity x steradians).
    float BeamFlux() const { return beamFlux_; }
    int   Cells() const { return static_cast<int>(cells_.size()); }

    // The beam from `pos` along `dir` (unit), lit or not: what it lights, bounce after bounce.
    // The same beam in the same place gives the same patches.
    void Update(const glm::vec3& pos, const glm::vec3& dir, bool on, const FlashlightCast& cast);
    const std::vector<BouncePatch>& Patches() const { return patches_; }
    // The beam's light that fell on something that sends it on (renderer units), and what the
    // patches of one bounce send out in all (the colours' mean). For checks.
    float FluxLanded() const { return fluxLanded_; }
    float FluxSent(int bounce) const;
    void  Clear();

private:
    struct Cell {
        glm::vec3 local{0.0f, 0.0f, 1.0f};  // its ray, in the beam's frame (z along the axis)
        float     flux  = 0.0f;              // the beam's light that leaves through it
        float     solid = 0.0f;              // steradians it fills
        glm::vec2 onward[2];                 // where on the unit disc its light goes on from, the second bounce and the third
    };
    void Follow(const BouncePatch& from, const glm::vec2& disc, int bounce, const FlashlightCast& cast);
    void Add(const FlashlightHit& hit, const glm::vec3& power, float radius2, int bounce);

    FlashlightSettings settings_;
    float              cosOuter_ = 0.0f, cosInner_ = 0.0f, cosCore_ = 0.0f, cosHot_ = 0.0f;
    float              beamFlux_ = 0.0f;
    std::vector<Cell>  cells_;
    std::vector<BouncePatch> patches_;
    float              fluxLanded_ = 0.0f;
};

}  // namespace loco
