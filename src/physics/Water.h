#pragma once
/**
 * Water - what a body feels in water, for any level that has some (a sea, a lake, a pool).
 *
 * A volume of water is a region of the ground plan with a surface at a height, moved by a few
 * swells and a current. Each swell is a deep-water wave: its speed follows from its length
 * (omega^2 = g k), and the water under it turns in circles that shrink with depth (e^-kz).
 *
 * A body in it is held up by the weight of the water it puts aside (Archimedes), worked out point
 * by point over its volume: it floats at the depth its density gives and turns as its shape says
 * (a plank lies flat, a log rolls onto its side, a boat with its weight low stays upright). It is
 * slowed by the water pushing on the faces it moves against (pressure drag, the square of the
 * speed on the area facing the flow) and dragging along the faces it slides past (skin friction):
 * a fall is braked at the surface, a stone sinks at its own steady speed, a crate stops bobbing.
 *
 * A hollow body (a car) floats on the air inside it and goes down as water comes in through its
 * gaps, as fast as the depth of the gap drives it (Torricelli: v = sqrt(2 g h)); a part of it open
 * to the water (an engine bay) floods at once, and the water inside lies at its bottom, so a car
 * goes nose first. Out of the water, what came in runs out the same way.
 *
 * Water::Tick runs at every physics substep (PhysicsWorld::SetWater); what went in fast enough to
 * throw water up is kept as a splash for the game to show and play (TakeSplashes).
 */
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

#include "engine/physics/OceanWaves.h"
#include "physics/PhysicsWorld.h"

namespace loco {

// A swell: a deep-water wave along `dir`. `height` is from the middle to a crest (m). The waves
// are Gerstner waves (se::OceanWaves): the water goes round as they pass, so their crests are
// sharper than their troughs, as the renderer draws them (the same sums).
using WaterWave = se::OceanWave;

struct WaterVolume {
    glm::vec2 min{-1e6f}, max{1e6f};  // where it is, in x and z
    float     level   = 0.0f;         // m: the surface at rest
    float     density = 1025.0f;      // kg/m^3: sea water (fresh: 1000)
    std::vector<WaterWave> waves;
    float     chop     = 1.0f;        // the water's sideways reach over its rise (1: a real swell)
    float     foamFold = -1e9f;       // whitecaps where a crest's face folds past this (se::OceanWaves)
    se::OceanFloor floor;             // the ground under it, for the waves to feel (empty: deep)
    glm::vec2 current{0.0f};          // m/s the water moves at, as a whole
    bool      drawn = true;           // the game draws its surface (false: the level draws it itself)
    // Its look, for the renderer: the colour light takes on going through a metre of it, and how
    // far one sees in it (m: where what is seen is down to 1/e of itself).
    glm::vec3 tint{0.10f, 0.45f, 0.42f};
    float     clarity = 18.0f;
};

// Its waves as one description, for the renderer as for Water (shaped by its floor).
se::OceanWaves Swell(const WaterVolume& v, float gravity = 9.81f);
// How many of a sea's waves (the highest) what floats in it feels.
constexpr int kFeltWaves = 32;
// Waves the wind raises, from `speed` m/s blowing towards `way` (se::OceanWaves::FromWind).
void WindWaves(WaterVolume& v, float speed, glm::vec2 way, uint32_t seed = 1);

// A room of a hollow body (a box, body-local): its cells take their water through its own gaps, and
// keep it apart from the rest (a car's boot fills long after its cabin; a boat's holds one by one).
struct WaterRoom {
    glm::vec3 min{0.0f}, max{0.0f};
    float     share   = 0.9f;   // of its volume that is room for water
    float     gapArea = 0.0f;   // m^2 its water comes in by, at its lowest point
    bool      open    = false;  // open to the water (an engine bay, wheel arches): as full as it is under, at once
};

// How a body takes to water, where its kind's own rule is not it (Water::SetBody).
struct WaterBodyParams {
    // m^3 of water it puts aside when all of it is under (below 0: from its kind and shape).
    float displaced = -1.0f;
    // A hollow body: the share of its volume water can come into, and the gaps it comes in by (m^2,
    // all of them together, at its lowest point: a car's doors and floor are not watertight).
    // That is its main room: every part of it not in one of `rooms` (the first room that holds a
    // part has it).
    float hollow = 0.0f, gapArea = 0.0f;
    std::vector<WaterRoom> rooms;
    float                  drag = 1.0f;  // the pressure drag's share (a streamlined thing: less than 1)
};

// What a body is doing in the water, as of the last substep.
struct WaterState {
    float     volume    = 0.0f;  // m^3 of its shape
    float     submerged = 0.0f;  // its share under the surface
    float     flooded   = 0.0f;  // m^3 of water inside it
    float     depth     = -1e9f; // m from the surface down to its lowest point (below 0: clear of the water)
    float     surface   = 0.0f;  // m: the surface's height over its middle
    glm::vec3 lift{0.0f};        // N: the water's push up on it, all of it together
    glm::vec3 drag{0.0f};        // N: and against its motion
    float     wet = 0.0f;        // s it has been touching the water (0: not now)
};

// A piece of a body's skin where it crosses the surface, as of the last substep: where (on the
// surface), how fast it goes through the water (less the water's own motion), how big it is, and
// how much of it is at the surface (1 across it .. 0 clear of it). What makes the ripples and the
// foam of a wake (WaterRipples).
struct WaterTouch {
    glm::vec3 point{0.0f};
    glm::vec3 vel{0.0f};
    float     area = 0.0f;
    float     dip  = 0.0f;
};

// Something going in fast enough to throw water up.
struct WaterSplash {
    glm::vec3 point{0.0f};
    float     speed = 0.0f;  // m/s it went in at, down through the surface
    float     area  = 0.0f;  // m^2 of it that hit the surface at that speed
    float     mass  = 0.0f;  // kg of the body
    int       body  = -1;
};

class Water {
   public:
    explicit Water(PhysicsWorld& physics);
    ~Water();
    Water(const Water&)            = delete;
    Water& operator=(const Water&) = delete;

    int                             Add(const WaterVolume& v);
    void                            Clear();  // the volumes (what is known of each body stays)
    const std::vector<WaterVolume>& Volumes() const { return volumes_; }
    // The volume over a point of the ground plan (-1: none).
    int   VolumeAt(float x, float z) const;
    // The surface's height there now (swells and all); false where there is no water.
    bool  Surface(float x, float z, float& height) const;
    // m under the surface (below 0: above it; -1e9 where there is no water).
    float Depth(const glm::vec3& p) const;
    // The water's own velocity at a point (current and the swells' circling).
    glm::vec3 Flow(const glm::vec3& p) const;
    float Time() const { return time_; }
    float Gravity() const;

    void              SetBody(int id, const WaterBodyParams& p);
    const WaterState* State(int id) const;  // null: not in the water lately (or never)

    void Tick(float dt);  // one substep (PhysicsWorld calls it)
    std::vector<WaterSplash> TakeSplashes();
    const std::vector<WaterTouch>& Touches() const { return touches_; }

    struct Stats {
        int   bodies = 0, wet = 0, samples = 0;  // bodies looked at, in the water, points worked out
        float ms     = 0.0f;                     // the last Tick's cost
        int   points = 0;                        // ... the surface worked out at (the bodies' grids)
        float gridMs = 0.0f, prepMs = 0.0f;      // ... of it on those, on bodies measured afresh
    };
    const Stats& GetStats() const { return stats_; }

    // The points a shape's volume and skin are measured by (body-local). Public for the tests.
    struct Cell {
        glm::vec3 p{0.0f};
        float     v = 0.0f, h = 0.1f;  // m^3; m across (as the body sits upright)
        glm::vec3 size{0.1f};          // m along the body's own axes (all cells of a body alike)
        int       room = 0;            // a hollow body's: 0 its main room, else 1 + its index in WaterBodyParams::rooms
        float     water = 0.0f;        // m^3 of water in it (a hollow body's)
    };
    struct Patch {
        glm::vec3 p{0.0f}, n{0.0f, 1.0f, 0.0f};
        float     a = 0.0f, h = 0.1f;  // m^2; m across
        float     was = -1e9f;         // its depth at the last substep
    };
    static float MakeCells(const ShapeDesc& shape, std::vector<Cell>& cells, std::vector<Patch>& skin);

   private:
    struct Body {
        uint32_t           serial = 0;
        std::vector<Cell>  cells;
        std::vector<Patch> skin;
        float              volume = 0.0f, skinArea = 0.0f;
        float              lowY = 0.0f, highY = 0.0f;  // body-local extent along y (for the inside water's height)
        WaterBodyParams    params;
        bool               own = false;  // params set by SetBody
        uint32_t           ownSerial = 0;
        float              mass = 0.0f;  // what it was when measured (a body made anew on its id is another)
        int                kind = -1, owner = -1;
        float              share = 1.0f; // of each cell's volume that puts water aside
        std::vector<float> inside;         // m^3 of water in each room (the main one first)
        bool               splashed = false;  // its splash going in is out (one each time it goes in)
        WaterState         state;
        std::shared_ptr<struct SurfaceGrid> grid;  // the surface over it (Water.cpp), made afresh every few substeps
    };
    void Prepare(int id, Body& b);
    void Wave(const WaterVolume& v, float x, float z, float& height, glm::vec3* flowTop, float depth, glm::vec3* flow) const;

    PhysicsWorld&                 physics_;
    std::vector<WaterVolume>      volumes_;
    std::vector<se::OceanWaves>   swells_;  // each volume's
    std::unordered_map<int, Body> bodies_;
    std::unordered_map<int, WaterBodyParams> pending_;  // SetBody before the body was first seen
    std::vector<WaterSplash>      splashes_;
    std::vector<WaterTouch>       touches_;
    float                         time_ = 0.0f;
    uint32_t                      tick_ = 0;                // substeps so far
    static constexpr uint32_t     kGridEvery = 4;           // substeps a body's surface grid is kept for
    Stats                         stats_;
};

}  // namespace loco
