#pragma once
/**
 * Islands - The archipelago level (SimOptions::level = "islands"): a bay of shallow turquoise
 * water closed on the ocean side by a chain of low keys, the keys joined by a highway on long
 * causeway bridges, a larger island with a harbour town at the chain's south-west end, mangrove
 * islets and sandbars in the bay, a reef on the ocean side and deep water all round.
 *
 * All of it is made here from a seed: the layout (islands as overlapping ellipses with ragged
 * coasts, roads, bridges, the town's streets and lots), a height map of the whole map (sea floor
 * included), and the plants scattered over it. The height map and the plants are kept on disk
 * (cache/islands_<key>.bin): the first load makes them (cold), the next reads them (warm).
 *
 * Size and density: LOCO_ISLANDS_KM (the map's side, km; 8 by default), LOCO_ISLANDS_DENSITY
 * (plants and buildings, 1 by default), LOCO_ISLANDS_GRID (m between height samples, 2),
 * LOCO_ISLANDS_SEED, LOCO_ISLANDS_CACHE=0 (always make it anew, keep nothing), =new (make it anew
 * and keep that).
 *
 * The ground the physics stands on is the same height map, in tiles made near what moves
 * (IslandGround); the renderer draws it in tiles at the level of detail their distance asks
 * (app/IslandsRender).
 */

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "core/Math.h"
#include "world/Level.h"

namespace loco {

class PhysicsWorld;

struct IslandParams {
    float    sizeKm   = 8.0f;
    float    density  = 1.0f;
    float    gridM    = 2.0f;
    uint32_t seed     = 7;
    bool     useCache = true;
    bool     remakeCache = false;  // make it anew and write it over the kept one (LOCO_ISLANDS_CACHE=new)
    static IslandParams FromEnv();
    std::string         Key() const;  // what the kept file is named by
};

enum class IslandKind : uint8_t { Town, Key, Hammock, Mangrove, Sandbar };

// A piece of land: an ellipse (centre, half axes, turned by `angle` about y), its top `top` m over
// the water. An island is one or more of them.
struct IslandBlob {
    glm::vec2  c{0.0f}, r{100.0f};
    float      angle = 0.0f, top = 2.0f;
    IslandKind kind  = IslandKind::Key;
    int        island = 0;
};
struct IslandInfo {
    std::string name;
    glm::vec2   c{0.0f};
    IslandKind  kind = IslandKind::Key;
};

enum class PlantKind : uint8_t { Palm, Mangrove, Broadleaf, Shrub, Count };
struct PlantInstance {
    glm::vec3 pos{0.0f};
    float     yaw = 0.0f, scale = 1.0f, lean = 0.0f;  // lean: rad, towards yaw
    PlantKind kind  = PlantKind::Palm;
    uint8_t   shade = 0;  // 0..255: its own colour, within its kind's range
    uint8_t   pad[2]{};
};

// A road on land: its middle line, y on its surface, `width` m across.
struct IslandRoad {
    std::vector<glm::vec3> pts;
    float                  width   = 7.5f;
    bool                   highway = false;
};
// A bridge's deck, straight from a to b (the road surface's middle at each end).
struct IslandBridge {
    glm::vec3 a{0.0f}, b{0.0f};
    float     width = 9.0f;
    bool      old   = false;  // the low causeway of the north (concrete railings, no lamps)
};
struct IslandBoat {
    glm::vec3 pos{0.0f};  // on the water, under the middle of the hull
    float     yaw = 0.0f, length = 7.0f;
    int       style = 0;  // 0 a centre-console skiff, 1 a cabin cruiser, 2 a flat skiff
};
// The tour's camera: where it is and what it looks at, at t seconds.
struct CameraKey {
    float     t = 0.0f;
    glm::vec3 eye{0.0f}, target{0.0f};
};

class IslandMap {
   public:
    IslandParams params;
    float        half    = 4000.0f;  // m from the middle to the map's edge
    int          samples = 0;        // height samples a side
    float        spacing = 2.0f;     // m between them
    std::vector<float> heights;      // samples x samples, x fastest, the first at (-half, -half)

    // The ground (the sea floor under the water) at (x, z), as the physics has it: each square of
    // samples split from (x, z+1) to (x+1, z). Off the map: the deep floor.
    float     Height(float x, float z) const;
    float     Sample(int ix, int iz) const;  // clamped to the map
    glm::vec3 Normal(float x, float z) const;
    // How far (m) a point is inside the nearest coast (negative: out in the water), from the
    // layout alone; and the kind of island it is on or nearest.
    float LandMetres(float x, float z, IslandKind* kind = nullptr) const;
    // The way a road or bridge runs nearest (x, z): the distance to its middle line, m.
    float RoadDistance(float x, float z) const;

    std::vector<IslandBlob>   blobs;
    std::vector<IslandInfo>   islands;
    std::vector<IslandRoad>   roads;
    std::vector<IslandBridge> bridges;
    std::vector<IslandBoat>   boats;
    // Plants, sorted by cell (cellSize m square, cells a side): those of cell (cx, cz) are
    // plants[cellStart[cx + cells * cz] .. cellStart[cx + cells * cz + 1]).
    std::vector<PlantInstance> plants;
    float                      cellSize = 256.0f;
    int                        cells    = 0;
    std::vector<uint32_t>      cellStart;
    std::vector<CameraKey>     flight;  // the fly-over (the tour and the perf run's moving part)
    glm::vec2                  townCentre{0.0f};
    float                      townAngle = 0.0f;
    glm::vec2                  marina{0.0f}, marinaDir{0.0f, 1.0f};  // the harbour's quay, the way out from it
    glm::vec2                  lighthouse{0.0f};

    struct Timing {
        double layout = 0.0, heights = 0.0, plants = 0.0, cacheRead = 0.0, cacheWrite = 0.0;
        bool   fromCache = false;
        size_t cacheBytes = 0;
        int    threads = 1;
    } timing;
    size_t Bytes() const;  // what the map holds in memory

    static std::shared_ptr<IslandMap> Make(const IslandParams& p);
    CameraKey FlightAt(float t) const;  // eased between the keys
    float     FlightLength() const { return flight.empty() ? 0.0f : flight.back().t; }

    // ---- made by Make --------------------------------------------------------------------------
    // (Public so the level builder can read them; nothing else should need them.)
    struct Segment {
        glm::vec2 a, b;
        float     halfWidth;
        float     ya, yb;  // road surface at each end
    };
    std::vector<Segment> roadSegments;  // on land only (bridges are not ground)
    std::unordered_map<int64_t, std::vector<int>> roadCells;  // 64 m cells -> segments near them
    std::unordered_map<int64_t, std::vector<int>> blobCells;  // 128 m cells -> blobs reaching them
    std::vector<glm::vec2> spine;     // the chain of keys' middle line
    std::vector<glm::vec2> channel;   // the dredged channel from the harbour to the ocean
    // The coarse fields under the height map (32 m apart): which side of the chain, how far from
    // the channel.
    int                 coarseN = 0;
    float               coarseStep = 32.0f;
    std::vector<float>  sideField, channelField;
    float               RawHeight(float x, float z) const;   // before the roads are laid
    float               SeaFloor(float x, float z) const;
    float               Coarse(const std::vector<float>& f, float x, float z) const;
};

// The archipelago as a level: its zone (sky, fog to the horizon, clouds), the boxes of the
// bridges, the town, the harbour and the lighthouse, its markers. Level::islands holds the map.
Level BuildIslandsLevel();
Level BuildIslandsLevel(const IslandParams& p);

// The ground under what moves: tiles of the height map made into the physics near the points
// given, and let go of far from all of them.
class IslandGround {
   public:
    static constexpr int   kTileSamples = 33;   // 32 squares a side
    void  Keep(PhysicsWorld& physics, const IslandMap& map, const std::vector<glm::vec3>& around, float reach = 100.0f);
    void  Clear() { tiles_.clear(); }
    int   Tiles() const { return static_cast<int>(tiles_.size()); }
    int   Made() const { return made_; }      // tiles made since the start
    float LastMs() const { return lastMs_; }  // the last Keep's time
    float WorstMs() const { return worstMs_; }

   private:
    struct Tile {
        int body = -1;
    };
    std::unordered_map<int64_t, Tile> tiles_;
    int   made_ = 0;
    float lastMs_ = 0.0f, worstMs_ = 0.0f;
};

}  // namespace loco
