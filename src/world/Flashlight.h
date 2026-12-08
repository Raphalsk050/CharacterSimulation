#pragma once
// A torch: one spot with a bright core and a dimmer spill round it (the renderer draws it, with a
// shadow map), and the light its beam sends on off what it falls on (one bounce).
//
// The beam is cut into cells by angle: a disc round the axis, a ring of 6 out to the core's edge
// and a ring of 8 in the spill. Each cell carries the share of the beam's light that leaves
// through it (the spot's profile summed over the cell, as the shaders draw it), and one ray down
// it finds what that light falls on. What it falls on sends that light on, times its colour, as a
// matte patch: a lamp without a shadow at the hit, facing out of the surface, as bright as the
// patch reflects (flux times albedo, over pi, by the cosine off its face). Patches of one surface
// lying close together are summed into one lamp, so a torch held to a wall makes one or two lamps
// and a corner makes one per side.
//
// Only what the bake lit sends light on here: what moves (props, cars, characters) is bounced by
// the screen-space pass already (BouncePass), from what it shows. Glass lets the beam through.
//
// A ray that leaves one surface for another far off (the beam's edge passing a door frame) does
// not jump: the old lamp fades out and the new one in, over a few hundredths of a second.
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
    int       maxLamps    = 12;      // bounce lamps at most
    float     mergeDistance = 0.8f;  // m: patches of one surface closer than this make one lamp
    float     mergeShare    = 0.25f; // ... or closer than this share of their distance from the torch
    float     fade        = 0.05f;   // s: a jumping patch fades out and in over about this
};

// What a ray of the beam met (the caller's world: glass, the holder's own body are its business).
struct FlashlightHit {
    glm::vec3 point{0.0f}, normal{0.0f, 1.0f, 0.0f};
    glm::vec3 albedo{0.0f};  // the share of each colour it sends back (0 to 1)
    float     through = 1.0f;  // the share of the beam that reached it (glass on the way)
    int       surface = -1;  // the same number for one flat surface (the level box), for merging
    bool      sends   = false;  // false: it stops the beam but sends nothing on here
};
using FlashlightCast = std::function<bool(const glm::vec3& from, const glm::vec3& to, FlashlightHit& hit)>;

class PhysicsWorld;
struct Level;
// For each body of the physics world, the level box it is (-1: none). Once per level.
std::vector<int> BoxesByBody(const Level& level);
// What the beam meets in a level: a box by its colour as the bake takes it (glass lets 85%
// through), other ground a mid grey, what moves stopping it without sending, the body of
// character `holder` passed through.
FlashlightCast LevelFlashlightCast(const PhysicsWorld& physics, const Level& level, const std::vector<int>& boxOfBody, int holder);

// A lamp standing for a lit patch (renderer: PointLightData with Bounce, Direction the face,
// ConeCos 0, no shadow).
struct BounceLamp {
    glm::vec3 pos{0.0f}, face{0.0f, 1.0f, 0.0f};
    glm::vec3 color{1.0f};
    float     intensity = 0.0f;  // at 1 m straight out of the face
    float     range     = 1.0f;
    float     flux      = 0.0f;  // what the patch sends out in all (intensity x pi x the colour's mean)
};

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

    // One step: the beam from `pos` along `dir` (unit), `dt` s after the last. Off: the lamps fade.
    void Update(const glm::vec3& pos, const glm::vec3& dir, bool on, float dt, const FlashlightCast& cast);
    const std::vector<BounceLamp>& Lamps() const { return lamps_; }
    // The light that left the beam and fell on something that sends it on, and what the lamps
    // send out in all, this step (renderer units). For checks.
    float FluxLanded() const { return fluxLanded_; }
    float FluxSent() const { return fluxSent_; }
    void  Clear();

private:
    struct Cell {
        glm::vec3 local{0.0f, 0.0f, 1.0f};  // its ray, in the beam's frame (z along the axis)
        float     flux = 0.0f;               // the beam's light that leaves through it
    };
    struct Patch {
        bool      live = false;
        glm::vec3 point{0.0f}, normal{0.0f, 1.0f, 0.0f}, albedo{0.0f};
        float     flux = 0.0f, weight = 0.0f;  // flux landed; how far it has faded in (0 to 1)
        float     dist = 0.0f;                 // m from the torch
        int       surface = -1;
    };
    void Emit();

    FlashlightSettings settings_;
    float              cosOuter_ = 0.0f, cosInner_ = 0.0f, cosCore_ = 0.0f, cosHot_ = 0.0f;
    float              beamFlux_ = 0.0f;
    std::vector<Cell>  cells_;
    std::vector<Patch> patches_;  // one per cell
    std::vector<Patch> fading_;   // the ones left behind by a jump, fading out
    std::vector<BounceLamp> lamps_;
    float              fluxLanded_ = 0.0f, fluxSent_ = 0.0f;
};

}  // namespace loco
