#pragma once
/**
 * Level - Static geometry, prop spawns and NPC spawns. Pure data: the simulation turns it into
 * physics bodies and the app turns it into meshes.
 *
 * BuildAnimationTestLevel() is the animation gym: every station exists to exercise one part of
 * the character (gait, slopes, stairs, rough ground, pickups at several heights, a shooting
 * range with people in it, and a pile of physics props).
 */

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "physics/Water.h"
#include "world/DayCycle.h"
#include "world/Props.h"

namespace loco {

// From Stone on, the finishes of a place made to look real, each with a colour, a relief and a
// roughness map drawn in code (app/Surfaces.h): stone tiles with veins, the same stone as one
// slab (a worktop), wood showing its grain, woven cloth, a plastered wall, asphalt, cast concrete.
enum class Surface { Floor, Concrete, Paint, Metal, Wood, Rubber, Water, Stone, Slab, Grain, Fabric, Plaster, Asphalt, Cast, Brick, Grass };

// How a box is drawn. It collides as a box whatever this says: a round table is a drawn cylinder
// and two unseen boxes making an octagon.
enum class BoxShape { Box, Cylinder, Sphere };  // Cylinder: axis Y, radius half.x; Sphere: radius half.x

struct LevelBox {
    glm::vec3 center{0.0f}, half{0.5f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 color{0.5f};
    Surface   surface  = Surface::Concrete;
    bool      collide  = true;   // false: decal-like marking
    bool      walkway  = false;  // invisible ramp for character capsules only (laid over stairs)
    float     friction = 0.9f;   // 0.9 is dry tarmac; tyres read it as their grip (ice 0.1, wet 0.55)
    bool      climbable = true;  // false: the edge of the map, never climbed or vaulted
    bool      visible  = true;   // false: collides but is not drawn as a solid (glass, the bars' one collider)
    bool      glass    = false;  // drawn as clear glass (not visible as a solid: the light's bake sees through it)
    glm::vec3 glow{0.0f};        // emitted light (lamps, LED strips), HDR
    BoxShape  shape    = BoxShape::Box;
    bool      shade    = false;  // casts a shadow though it is not solid (the drawn part of a round thing)
    float     bevel    = 0.0f;   // m cut off each edge as it is drawn (a worktop 0.004, a cushion 0.04); it collides as a sharp box
    // The material, where the surface's own is not it (the validation lab's spheres): metallic and
    // roughness (below 0: the surface's), a clear coat over it, highlights stretched along the
    // texture's u (brushed metal), the soft glow of cloth at grazing angles.
    float     metallic = -1.0f, roughness = -1.0f;
    float     clearCoat = 0.0f, clearCoatRoughness = 0.05f, anisotropy = 0.0f;
    glm::vec3 sheen{0.0f};
    int       body     = -1;
    // A mass light goes partly through (a tree's crown): the share of the rays that cross it
    // unstopped, each time. Above 0 the bake sees it, drawn or not (it is not drawn: the leaves
    // are); 0: a box like any other.
    float     porosity = 0.0f;
};

// A lamp: a point light without shadows (the renderer draws the nearest ones).
struct LevelLight {
    glm::vec3 pos{0.0f};
    glm::vec3 color{1.0f};
    float     intensity = 6.0f;  // as the sun's at 1 m
    float     range     = 8.0f;  // m: nothing beyond
    // A spot (a ceiling downlight, a street lamp's head): the way it points and its cone's half
    // angle in degrees. 0: shines all round.
    glm::vec3 dir{0.0f, -1.0f, 0.0f};
    float     cone = 0.0f;
    float     haze = 1.0f;  // how much of it the air scatters where the zone has haze (0: none)
};

// A pad on the floor: standing on it on foot takes the player to the marker `to`.
struct LevelPortal {
    std::string name;
    glm::vec3   pos{0.0f};  // centre, on the floor
    float       radius = 0.55f;
    std::string to;         // a marker of this level; or "level:<name>": another level altogether ("level:" the test level)
};

// A part of the level with its own light: day or night, and whether its climbable edges carry a
// band (the interiors look like real places: no bands, their edges are found all the same).
// A room's reflection of itself (LightBake.h, BakePanorama): the box the room fills, wall to wall
// and floor to ceiling, and the point its picture is made from (in the open, about eye height).
struct LevelReflection {
    glm::vec3 min{0.0f}, max{0.0f}, pos{0.0f};
};

// A hole the sky comes in by (a window's, glazed or not): the box it makes through its wall, the
// wall's thickness its thinnest side. The bake adds the sky seen through it as a whole, as it adds
// what glows, not ray by ray: a small window is met by a few rays of each texel, or by none, and
// the light it lets in comes out grainy (LightBake.cpp).
struct LevelOpening {
    glm::vec3 min{0.0f}, max{0.0f};
};

struct LevelZone {
    std::string name;
    glm::vec3   min{0.0f}, max{0.0f};
    bool        night = false;
    bool        bands = true;
    bool        openSky = false;  // a plain sky down to a sea horizon, in place of the gym's panorama (its hills and trees)
    float       ambient = 1.0f;   // the sky's light, scaled (where no probes are baked)
    // Baked light (LightBake.h): a box of probes, this far apart. No spacing: none, and the place
    // is lit by the sky as if nothing stood over it. Put the box's sides one spacing outside the
    // walls: the probes then sit half a spacing either side of each wall, none in it.
    glm::vec3   probeMin{0.0f}, probeMax{0.0f}, probeSpacing{0.0f};
    float       skyLight = 1.0f;  // the sky's light, as a share of what the skybox draws (1: what is seen is what lights)
    float       lightTexel = 0.0f;  // m: the surfaces inside the probes' box carry baked light, a texel this size (0: none; a room 0.1)
    float       haze     = 0.0f;  // how much the air scatters light, per metre (0: clear; a misty night 0.03)
    // Fog that thins with height: per metre at `fogBase` (a world height), thinning by e every
    // 1 / fogFalloff metres above it. A mist lying on the ground: 0.05, 0.6. Haze over the sea
    // seen from a tower: 0.0025, 0.03.
    float       fogDensity = 0.0f, fogFalloff = 0.2f, fogBase = 0.0f;
    float       fogFar = 600.0f;  // m the fog is summed to for the sky and what is farther (an open sea seen to its horizon: 20 km)
    float       dust     = 0.0f;  // specks in the air that catch the light (0: none; a lived-in room 1)
    // The light from all round that the air scatters, besides the sun's (linear). Negative: the
    // open day's sky. Under trees far less, and not blue: the crowns hide most of the sky.
    glm::vec3   airLight{-1.0f};
    // An open sky's colours (linear, HDR): straight up, at the horizon, below it; and how much of
    // the sun the place has (0: none, a test under an even light).
    glm::vec3   skyZenith{0.10f, 0.26f, 0.62f}, skyHorizon{0.50f, 0.66f, 0.86f}, skyBelow{0.03f, 0.14f, 0.22f};
    float       sun = 1.0f;
    // An open sky by day worked out from the air itself (LightBake.h, BakeSky): blue overhead,
    // pale at the horizon, bright round the sun, as bright on the whole as the three colours
    // above say. false: those three colours as they are (a test under an even grey).
    bool        skyPhysical = true;
    float       exposure = 0.0f;  // the camera's, in this place (0: the settings')
    std::vector<LevelReflection> reflections;  // its rooms' reflections (the renderer shows four at most)
    std::vector<LevelOpening>    openings;     // the holes its rooms see the sky by
    bool        Contains(const glm::vec3& p) const { return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z; }
};

// A fixture: a thing fixed in the level that the interact key works. A hand reaches to its handle
// and touches it; then a door opens or closes, a dispenser starts making what it gives. Its
// moving pieces are boxes that turn about a hinge and / or slide as it opens.
struct FixturePart {
    glm::vec3 center{0.0f}, half{0.1f};  // in the fixture's frame, closed
    glm::vec3 color{0.5f};
    Surface   surface = Surface::Paint;
    float     bevel   = 0.0f;
    glm::vec3 pivot{0.0f}, axis{0.0f, 1.0f, 0.0f};
    float     angle = 0.0f;   // radians turned about the axis through the pivot, fully open
    glm::vec3 slide{0.0f};    // and moved by this
    bool      collide = true;
    glm::vec3 glow{0.0f};
};

enum class FixtureKind { Door, Dispenser };

struct LevelFixture {
    std::string name;  // what a mission names ("fridge", "coffee_machine")
    std::string noun;  // what the prompt calls it ("fridge", "coffee machine")
    FixtureKind kind = FixtureKind::Door;
    Xform       pose;
    std::vector<FixturePart> parts;  // the first carries the handle
    glm::vec3   handle{0.0f};        // where the hand goes, in the fixture's frame, closed
    float       reach   = 1.05f;     // m from the chest to the handle at most
    float       seconds = 0.7f;      // a door: to open or close; a dispenser: to make what it gives
    PropDef     gives;               // a dispenser: what it makes ...
    glm::vec3   givesAt{0.0f};       // ... and where it puts it, in its frame
};

// A mark on the ground or a wall, there from the start (an oil stain where lorries park).
struct LevelDecal {
    glm::vec3 pos{0.0f}, normal{0.0f, 1.0f, 0.0f};
    float     radius = 0.4f;
    glm::vec3 color{0.02f, 0.018f, 0.015f};
    float     strength = 0.8f, roughness = 0.25f;  // an oil stain shines
    int       kind = 1;                  // 0 a bullet hole, 1 a stain, 2 a tyre skid (along `along`, `radius` half its length)
    glm::vec3 along{0.0f, 0.0f, 1.0f};
};

// A flat thing that breaks where it is struck (world/Breakables.h): a pane of glass, a board, a
// panel. Its own x is its width, y its height, z its thickness; the edges its frame holds keep the
// pieces that still touch them (through the others) in place.
enum class PanelKind { Glass, Wood, Board };  // Board: a sheet of plywood or chipboard
struct LevelPanel {
    glm::vec3 center{0.0f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec2 size{1.0f, 1.0f};   // m: width (x), height (y)
    float     thickness = 0.006f; // m (z)
    PanelKind kind = PanelKind::Glass;
    glm::vec3 color{0.45f, 0.32f, 0.2f};  // wood and board (glass is clear)
    int       held = 0xF;         // the edges held: 1 left (-x), 2 right (+x), 4 bottom (-y), 8 top (+y)
    float     strength = 0.0f;    // J it takes in all before it breaks (below 0: the kind's own)
    std::string name;
};

struct LevelLabel {
    glm::vec3   pos{0.0f};
    std::string text;
};

enum class NpcBehaviour { Idle, Patrol, Talk, Police };  // Police: armed, and after the player (sim/Police.h)

struct NpcSpawn {
    glm::vec3              pos{0.0f};
    float                  yaw = 0.0f;
    NpcBehaviour           behaviour = NpcBehaviour::Idle;
    std::vector<glm::vec3> waypoints;
    glm::vec3              tint{0.6f};
    bool                   immortal = false;  // knocked down like anyone, never killed (CharacterTuning::immortal)
    WeaponModel            weapon = WeaponModel::None;  // what a police officer carries
};

struct PropSpawn {
    PropDef def;
    Xform   pose;
};

struct CarSpawn {
    std::string car;         // "hatchback", "pickup", "sports", "suv", "truck"
    glm::vec3   pos{0.0f};   // on the ground, under the middle of the car
    float       yaw = 0.0f;
    bool        driver = false;  // someone sits at the wheel (to be pulled out)
    glm::vec3   paint{-1.0f};    // negative: the car's own colour
};

// Cloud that is there, to be seen from outside and gone into: a layer over the whole sky between
// two heights (min.y, max.y), or a bank of it inside a box.
struct LevelClouds {
    bool      bank = false;
    glm::vec3 min{0.0f, 900.0f, 0.0f}, max{0.0f, 2000.0f, 0.0f};
    float     coverage = 0.5f;          // 0 a clear sky .. 1 overcast
    float     density  = 0.045f;        // per metre, where it is thickest (a bank to walk into: 0.1)
    float     billow   = 5200.0f;       // m: the size its shapes repeat at (a bank: 90)
    glm::vec3 wind{6.0f, 0.0f, 2.5f};   // m/s
    float     seed = -1.0f;             // a bank: its cut of the noise (two banks of a size with the same seed are the same cloud); below 0: its own
};

class IslandMap;  // world/Islands.h
struct LevelScene;  // world/SceneFormat.h

// One material of a terrain painted in Blender: a nature ground set (assets/nature.json's ground.*
// roles) and how many metres one repeat of its textures covers.
struct LevelGroundLayer {
    std::string role;
    float       tile = 4.0f;
};

// Ground made from a height map (a beach, a basin under water): `columns` x `rows` heights, x
// fastest, `spacing` m apart, the first at `corner` (x, z). It collides as Bullet's heightfield
// (each square split from (x, z+1) to (x+1, z)) and is drawn as open ground: dry and wet sand,
// the sea floor under the water with the light the waves throw on it.
struct LevelHeightfield {
    glm::vec2 corner{0.0f};
    int       columns = 0, rows = 0;
    float     spacing = 1.0f;
    std::shared_ptr<std::vector<float>> heights;
    // How it is drawn: "" the water lab's sand and sea floor, "forest" the forest's floor
    // (app/GroundLayers). A forest floor's paint: RGBA, paintSize x paintSize texels over the whole
    // field, row by row from the corner; R the trail, G the clearing's grass, B the mud round the
    // puddles, A the rocky ground (LayeredMaterialDesc::paint).
    std::string                           look;
    std::shared_ptr<std::vector<uint8_t>> paint;
    int                                   paintSize = 0;
    // Look "terrain" (shaped and painted in Blender, world/SceneFormat): its materials, the first
    // under all, and how much of each lies at each vertex: kLayers bytes a vertex, one a layer,
    // summing to 255, x fastest (world/TerrainPaint). No layers: grass, rock where steep.
    static constexpr int                  kLayers = 8;
    std::vector<LevelGroundLayer>         layers;
    std::shared_ptr<std::vector<uint8_t>> weights;
    bool Covers(float x, float z) const {
        const float fx = (x - corner.x) / spacing, fz = (z - corner.y) / spacing;
        return heights && fx >= 0.0f && fz >= 0.0f && fx <= static_cast<float>(columns - 1) && fz <= static_cast<float>(rows - 1);
    }
    float At(int i, int j) const { return (*heights)[static_cast<size_t>(std::clamp(j, 0, rows - 1) * columns + std::clamp(i, 0, columns - 1))]; }
    float Height(float x, float z) const {
        const float fx = std::clamp((x - corner.x) / spacing, 0.0f, static_cast<float>(columns - 1)), fz = std::clamp((z - corner.y) / spacing, 0.0f, static_cast<float>(rows - 1));
        const int   i = std::min(static_cast<int>(fx), columns - 2), j = std::min(static_cast<int>(fz), rows - 2);
        const float u = fx - static_cast<float>(i), v = fz - static_cast<float>(j);
        const float h00 = At(i, j), h10 = At(i + 1, j), h01 = At(i, j + 1), h11 = At(i + 1, j + 1);
        return u + v <= 1.0f ? h00 + (h10 - h00) * u + (h01 - h00) * v : h11 + (h01 - h11) * (1.0f - u) + (h10 - h11) * (1.0f - v);
    }
};

// A model of the nature set put in the level (a tree, a fern, a rock: assets/nature.json's model.*
// roles, world/NatureModels.h): one of its variants, at its own origin, turned about y and scaled.
// Drawn by app/NatureRender; it collides by the boxes the level adds for it, if any.
struct LevelPlant {
    std::string role;
    int         variant = 0;
    glm::vec3   pos{0.0f};
    float       yaw = 0.0f, scale = 1.0f;
    bool        shadows = true;  // casts any (the ground cover does not: too small to be missed)
};

// A figure of the crowd: drawn and posed, nothing more (no body, no mind, no collision). It plays
// one clip in place, from its own point in it (app/RenderWorld, SyncExtras).
struct LevelExtra {
    glm::vec3   pos{0.0f};
    float       yaw   = 0.0f;
    std::string clip  = "idle";  // an animset slot
    float       phase = 0.0f;    // 0..1 of the clip
    int         look  = 0;       // which of the crowd's tints
};

struct Level {
    std::vector<LevelClouds> clouds;
    std::vector<LevelPlant>  plants;
    // The ground cover: grass, moss, seedlings by the ten thousand (drawn by se::GroundCover,
    // thinned with distance; nothing collides with them, none casts a shadow). From the level's
    // code, or painted in Blender (scene.json "foliage", its kinds marked cover).
    std::vector<LevelPlant>  cover;
    // Open ground and sea made from a height map (world/Islands.h): the archipelago level. Null elsewhere.
    std::shared_ptr<const IslandMap> islands;
    // Data-driven scene authored in Blender (world/SceneFormat.h): archetypes, LODs, GUID instances,
    // MILO interiors (rooms/portals) and occluders. Null for procedural C++ levels.
    std::shared_ptr<LevelScene>      scene;
    std::vector<LevelHeightfield>    fields;  // ground from height maps (the water lab's basin)
    std::vector<WaterVolume>         water;   // seas, lakes and pools (physics/Water.h)
    // A place made to look like one: every finish is drawn with its maps (Surfaces.h). false: the
    // test level, whose floors and walls stay the plain checker that speed and stride are read by.
    bool                    finished = false;
    // Its solid plants (rocks, logs: no leaves) drawn as cluster geometry, their detail chosen
    // cluster by cluster on the GPU (app/NatureRender, se::ClusterRenderer). LOCO_CLUSTER_LOD=0
    // or 1 over it.
    bool                    clusterLod = false;
    std::vector<CarSpawn>   cars;
    std::vector<LevelBox>   boxes;
    std::vector<LevelLabel> labels;
    std::vector<PropSpawn>  props;
    std::vector<NpcSpawn>   npcs;
    std::vector<LevelExtra> extras;  // the crowd: figures only drawn and posed
    std::vector<LevelLight>  lights;
    std::vector<LevelPortal> portals;
    std::vector<LevelZone>   zones;
    std::vector<LevelFixture> fixtures;
    std::vector<LevelDecal>   decals;
    std::vector<LevelPanel>   panels;  // what breaks where it is struck (world/Breakables.h)
    const LevelZone*         ZoneAt(const glm::vec3& p) const {
        for (const auto& z : zones) {
            if (z.Contains(p)) return &z;
        }
        return nullptr;
    }
    glm::vec3               playerSpawn{0.0f};
    float                   playerYaw = 0.0f;
    // Where the sun is, its height and its bearing in degrees (as RenderSettings::sunAngles).
    // Height 0: the settings' (the test level's).
    glm::vec2               sunAngles{0.0f};
    // The sun's strength (0: the renderer's own), the sky worked out from where the sun is (off:
    // the photographed one, its sun painted in), and the day's clock (with it on, sunAngles is
    // where the sun stands at noon).
    float                   sunIntensity = 0.0f;
    bool                    physicalSky  = false;
    DayCycleSettings        day;
    // Named spots the tests teleport to.
    struct Marker {
        std::string name;
        glm::vec3   pos;
        float       yaw;
    };
    std::vector<Marker> markers;
    const Marker*       FindMarker(const std::string& name) const {
        for (const auto& m : markers) {
            if (m.name == name) return &m;
        }
        return nullptr;
    }
    // Points on the lab rooms' surfaces where the checks read the picture (docs/lab_pbr.md): at
    // each capture the game prints "## reading" with the scene's radiance there, before the post.
    struct Reading {
        std::string name;
        glm::vec3   pos;
        int         r = 2;  // the mean of 2 r + 1 pixels a side round where it lands
        glm::vec3   normal{0.0f};  // the way its surface faces, where a check needs it (0: not given)
    };
    std::vector<Reading> readings;
};

Level BuildAnimationTestLevel();
// The vehicle proving ground on its own (what the vehicle tests load: no gym, no bystanders in the way).
Level BuildVehicleTestLevel();
// Where the proving ground sits when it is attached to the gym (through a gate in its east wall).
constexpr float kProvingGroundX = 50.0f;
// Bare floor, for unit-style tests.
Level BuildFlatLevel();
// The city (SimOptions::level = "city"): streets, pavements, buildings, a park, a car park.
Level BuildCityLevel();
// The police yard (SimOptions::level = "police"): cover of every height, and a squad to use it.
Level BuildPoliceLevel();
// The water lab (SimOptions::level = "water"): a small bay to test water in (world/WaterLab.cpp):
// a beach to wade in from, a basin deep enough to sink in, a pier, a tower to jump from, a ramp a
// car can roll into the sea from, things that float and things that sink.
Level BuildWaterLevel();
// The forest (SimOptions::level = "forest"): a small wood, about 50 m across, a trail through it
// from south to north past a clearing, puddles in its hollows (world/ForestLevel.cpp).
Level BuildForestLevel();
// The two places reached through the pads by the spawn (each is its own zone of the level):
// a flat by the sea on a 10th floor, by day, and a container yard by night, entered through a
// drain pipe, seen through night vision.
constexpr float kApartmentX = -140.0f, kApartmentFloor = 30.0f, kNightYardX = -320.0f, kNightYardZ = -80.0f;
// The shooting lab (SimOptions::level = "range", world/RangeLevel.cpp): what a round goes through,
// what breaks, the trails rounds leave, a wall to fill with holes.
Level BuildRangeLevel();
// The torch's lab (SimOptions::level = "gi", world/GiLab.cpp): scenes in the dark where the
// torch is the only light, for the light it sends on off what it falls on.
Level BuildGiLabLevel();
// The cluster geometry's lab (SimOptions::level = "clusters", world/ClusterLab.cpp): rocks and
// logs near and as far as the eye goes, drawn as cluster geometry (Level::clusterLod).
Level BuildClusterLabLevel();
// The crowd's lab (SimOptions::level = "crowd", world/CrowdLab.cpp): hundreds of figures, each
// posed every frame, in rows in front of the spawn, for what drawing and posing them costs.
Level BuildCrowdLevel();
// The validation lab (Level.cpp, AddPbrLab): scenes that show what the renderer does with light
// and materials, each built to be checked. Its stations stand in a row along x from here; the
// white furnace is a zone of its own beside it.
constexpr float kPbrLabX = -140.0f, kPbrLabZ = -300.0f;
// The bake's test rooms (Level.cpp, AddBakeLab), in a row along x from here.
constexpr float kBakeLabX = -140.0f, kBakeLabZ = -340.0f;
// The lab's rooms with a known answer (docs/lab_pbr.md): one thing each, readings where the closed
// form says what the light is. In a row along x from here, 40 m apart (Level.cpp, AddLabAo...).
constexpr float kLabRowX = -140.0f, kLabRowZ = -200.0f;

}  // namespace loco
