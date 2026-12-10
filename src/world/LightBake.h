#pragma once
/**
 * LightBake - The light a place holds when nothing in it moves, worked out once: a box of light
 * probes on a regular grid, each the light arriving there from every side (from the sky through
 * the windows, off the walls the sun and the lamps fall on, off what those walls light in turn).
 *
 * Pure CPU, no renderer: rays are traced against the level's boxes (a BVH of them), on every
 * core. The renderer reads the probes as three 3D textures (se::SceneRenderer::SetLightProbes);
 * the tests read them here.
 *
 * A probe is, for each of red, green and blue, four numbers: the irradiance from all round, and
 * its lean towards +X, +Y, +Z. A surface facing n receives a + dot(lean, n).
 */

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "world/Level.h"

namespace loco {

// How far off a surface the game's shaders read the probes for what has no lightmap (a body, a
// thing that moves). Small: such a surface stands in the open air, and a point read 30 cm off it
// along its normal (as the bake reads a wall's, to keep clear of the wall behind) lands behind
// the wall a body stands next to, where no probe sees it: the side of the body facing the wall
// came out black in blotches.
inline constexpr float kProbeSurfaceOffset = 0.06f;

struct ProbeVolume {
    glm::vec3          min{0.0f}, max{0.0f};  // the first and the last probe
    int                nx = 0, ny = 0, nz = 0;
    std::vector<float> r, g, b;               // 4 floats a probe; x fastest, then y, then z
    float              skyRef = 0.0f;         // the ambient luma of a probe under the open sky
    // How far each probe sees, each way: for every probe a small picture (reachTile x reachTile
    // texels, the directions folded onto a square, an octahedral map) of the mean distance to what
    // stands round it and the mean of that distance squared, no further than reachMax. A probe
    // inside something holds -1. Reading between probes, one that cannot see the point (a wall
    // stands between) is left out: the light of the far side of a wall does not come through it.
    int                reachTile = 8;
    float              reachMax  = 0.0f;
    std::vector<float> reach;                 // 2 floats a texel, reachTile * reachTile texels a probe
    std::vector<float> reachNear;             // the nearest thing each texel's rays met (for the bake itself: within it, the point is seen for certain)
    // A world volume (BakeWorldProbes): coarse probes over a whole open place, which do not hold the
    // sky's light itself but how much of the sky each probe sees. `sky`: four numbers a probe, as
    // r's, of the sky's light (luma) that arrives there; `skyOpen`: the same four for a probe with
    // nothing round it. r, g, b then hold only the light that comes off surfaces (what the sun and
    // the sky put on them, bounced). The game's own sky light on a surface facing n is cut by
    // (sky . n) / (skyOpen . n), and the bounce added: the sky stays the one the game draws.
    std::vector<float> sky;
    glm::vec4          skyOpen{0.0f};
    bool               World() const { return !sky.empty(); }
    // Finer probes where the grid's own are too far apart for the light there (BakeWorldProbes, as
    // Unreal's volumetric lightmaps and Unity's adaptive probe volumes do it): some cells of the
    // grid hold a brick of brickSide^3 probes of their own, corner to corner (brickSide 4: a third
    // of the spacing apart). `cells`: for each cell ((nx - 1) * (ny - 1) * (nz - 1), x fastest)
    // the brick it holds, -1 none; `brickCell`: each brick's cell. The bricks' probes come after
    // the grid's in r, g, b, sky and reach, a brick's x fastest.
    int                  brickSide = 0;
    std::vector<int32_t> cells, brickCell;
    size_t               Bricks() const { return brickCell.size(); }
    size_t               BrickProbes() const { return static_cast<size_t>(brickSide) * static_cast<size_t>(brickSide) * static_cast<size_t>(brickSide); }
    size_t               Total() const { return Count() + Bricks() * BrickProbes(); }  // the grid's probes and the bricks'
    glm::vec3            CellSize() const;
    // What the probes give a surface at p facing n there, the sky's own light on it being skyE:
    // skyE cut by how much of the sky is seen that way, plus the bounce.
    glm::vec3 WorldIrradiance(const glm::vec3& p, const glm::vec3& n, const glm::vec3& skyE, float offset = kProbeSurfaceOffset) const;
    // ... and the first factor alone (1 in the open, 0 where nothing of the sky is seen).
    float     SkySeen(const glm::vec3& p, const glm::vec3& n, float offset = kProbeSurfaceOffset) const;
    // What the bake found (not stored): probes in the open, probes inside something (filled from
    // their neighbours), rays traced, seconds it took; cells a brick was tried in and cells the
    // grid alone was too far off in (more than the budget kept, when it ran short).
    int    open = 0, buried = 0;
    size_t bricksTried = 0, bricksWanted = 0;
    size_t rays = 0;
    float  seconds = 0.0f;

    bool   Empty() const { return nx <= 0 || ny <= 0 || nz <= 0; }
    size_t Count() const { return static_cast<size_t>(nx) * static_cast<size_t>(ny) * static_cast<size_t>(nz); }
    // As the shaders read it: the irradiance on a surface at p facing n (read `offset` metres off
    // the surface), and the light there from all round.
    glm::vec3 Irradiance(const glm::vec3& p, const glm::vec3& n, float offset = 0.3f) const;
    bool      Open(size_t probe) const { return reach.empty() || reach[probe * static_cast<size_t>(reachTile * reachTile) * 2] >= 0.0f; }  // not inside something
    glm::vec3 Position(size_t probe) const;
    glm::vec3 Ambient(const glm::vec3& p) const;
    bool      Covers(const glm::vec3& p) const;  // whether p is inside the volume (or within a cell of it)
};

struct BakeSun {
    glm::vec3 toSun{0.0f, 1.0f, 0.0f};
    glm::vec3 color{1.0f};
    float     intensity = 0.0f;
};

// The sky as the bake sees it: straight up, at the horizon and below it (what the skybox draws
// for a zone with an open sky), times `scale`.
struct BakeSky {
    glm::vec3 zenith{0.10f, 0.26f, 0.62f}, horizon{0.50f, 0.66f, 0.86f}, below{0.03f, 0.14f, 0.22f};
    float     scale = 0.5f;
    // A sky worked out from the air (sunlight scattered once by its molecules and its haze, the
    // earth round): a table of it over the upper half, made by `Physical`. Empty: the three
    // colours above. Below the horizon it goes from the table's horizon to `below`, as before.
    std::shared_ptr<const std::vector<glm::vec3>> table;
    // A photographed sky (the test level's): an equirectangular picture, rgb, the first row the
    // lowest, each texel looking along PanoramaDirection. Takes the place of everything above.
    std::shared_ptr<const std::vector<float>> panorama;
    int       panoramaW = 0, panoramaH = 0;
    glm::vec3 Radiance(const glm::vec3& dir) const;
    // That sky from a picture as stbi loads it (rows from the lowest, `channels` floats a texel),
    // shrunk to `width` across, no texel brighter than `cap` (the sun's disc in a photo is the sun,
    // a light of its own: as SkyIrradiance takes it).
    static BakeSky FromPanorama(const float* picture, int width, int height, int channels, float cap, int shrunkWidth = 512);
    // Fills the table for a sun that way: the air's colours, scaled so that level ground under
    // the open sky gets as much light (luminance) as under the three colours.
    void      Physical(const glm::vec3& toSun);
    // The same table at `gain` times the air's own light, not scaled to the three colours: the
    // skies of one day in step with each other (DayCycle), dimming as the sun goes down. The
    // sun may be under the horizon (the earth's shadow takes the air it covers). Rows over
    // `threads` threads.
    void      PhysicalAt(const glm::vec3& toSun, float gain, int threads = 1);
    static constexpr int kTableW = 256, kTableH = 64;
};

// A zone's sky as the bakes and the skybox take it: its three colours, or the air's (by day, under
// an open sky, where the zone asks for it), times `scale`.
BakeSky SkyOfZone(const LevelZone& zone, const glm::vec3& toSun, float scale);

// Raise it when a change to the bake's code changes what it makes: the files kept from before
// (cache\light_*.bin) are then not used again. Nothing else makes a kept bake stale but the level
// and the sun themselves.
constexpr int kBakeVersion = 8;

struct BakeOptions {
    glm::vec3 spacing{0.5f, 0.45f, 0.5f};  // m between probes
    int       rays    = 128;               // from each probe
    int       bounces = 3;                 // times the light is followed off a surface
    float     normalOffset = 0.3f;
    int       threads = 0;                 // 0: every core
    // A world volume's bricks: probes to a brick's side (0: none), the most probes all bricks
    // together may hold, and how far off (a share of the sky seen, any way) the grid alone must be
    // somewhere in a cell for the cell to get one. Where the budget is short, the cells the grid
    // gets least wrong go without. None by default: for the same probes, a grid that much finer
    // measured as close to the path-traced light as the bricks in the city and the test level.
    int       brickSide   = 4;
    size_t    brickBudget = 0;
    float     refineError = 0.1f;
};

// Bakes the probes of the box lo..hi (probes start half a spacing in from lo).
ProbeVolume BakeProbes(const Level& level, const glm::vec3& lo, const glm::vec3& hi, const BakeSun& sun, const BakeSky& sky, const BakeOptions& options);

// A world volume (ProbeVolume::World) over the box lo..hi: coarse probes for a whole open place
// (streets, a yard, a field), each how much of the sky it sees and the light the surfaces round it
// send (the sun's and the sky's, bounced `options.bounces` times). Rays are traced again for each
// bounce, nothing kept per ray: a city's tens of thousands of probes take no more memory than
// their own numbers.
ProbeVolume BakeWorldProbes(const Level& level, const glm::vec3& lo, const glm::vec3& hi, const BakeSun& sun, const BakeSky& sky, const BakeOptions& options);

// Where a world volume goes for the place lo..hi (a zone's box, or the whole level): the box round
// what stands in it (boxes and grounds), cut to `maxHeight` over its lowest ground, and probes as
// far apart as `spacing`, more where that would make more than `budget` of them. False where
// nothing stands there or the probes would be more than `widest` apart (a sea, an archipelago).
bool WorldVolumeBox(const Level& level, const glm::vec3& lo, const glm::vec3& hi, const std::vector<std::pair<glm::vec3, glm::vec3>>& skip, glm::vec3& outLo, glm::vec3& outHi,
                    glm::vec3& spacing, size_t budget = 160000, float maxHeight = 36.0f, float widest = 8.0f);

// The places that get a world volume: each zone with no probes of its own (and not a night: a
// night's light is its lamps'), and all that lies outside every zone (zone -1); where each goes.
struct WorldPlace {
    int       zone = -1;
    glm::vec3 lo{0.0f}, hi{0.0f}, spacing{0.0f};
};
std::vector<WorldPlace> WorldPlaces(const Level& level, size_t budget = 160000);

// The photographed sky the game lights the open with where a zone has no sky of its own, as the
// bake takes it, times `scale` (empty, the three colours, where the file cannot be read).
inline constexpr const char* kDaySkyHdr = "assets/textures/ibl/lilienstein_4k.hdr";
BakeSky PanoramaSky(const char* hdrPath, float scale);
// The sky a world volume of that place is lit by, as the game lights the place: the zone's own
// (an open sky by day), else the photographed one (`daySky`) at the game's sky light (`iblIntensity`),
// times the zone's ambient.
BakeSky WorldSkyOf(const Level& level, int zone, const glm::vec3& toSun, float iblIntensity, const BakeSky& daySky);

// The light falling on a surface worked out the slow, sure way (paths traced through the level),
// to measure the probes against: from the sky and from everything the sun, the lamps and the sky
// light, bounced; not the sun's and the lamps' own rays on the surface itself (the game draws
// those with their shadows).
class LightReference {
   public:
    LightReference(const Level& level, const BakeSun& sun, const BakeSky& sky);
    ~LightReference();
    LightReference(const LightReference&)            = delete;
    LightReference& operator=(const LightReference&) = delete;
    // Irradiance on a surface at p facing n: `paths` paths, each followed `bounces` times.
    glm::vec3 Indirect(const glm::vec3& p, const glm::vec3& n, int paths, int bounces, uint32_t seed = 1) const;
    // The share of the sky's light a surface at p facing n gets (1 in the open): luma, no bounce.
    float     SkySeen(const glm::vec3& p, const glm::vec3& n, int paths) const;
    // The first thing a ray meets: where, which way it faces. False: nothing within tMax.
    bool      Cast(const glm::vec3& o, const glm::vec3& d, float tMax, glm::vec3& at, glm::vec3& normal) const;
    bool      Inside(const glm::vec3& p) const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// Baked light on the level's own surfaces (a lightmap): for each face of each box inside a baked
// place, a small grid of the light that falls on it from everything but the sun's and the lamps'
// own rays (those are worked out as the picture is drawn, with their shadows): the sky through
// the windows, what glows, and all of it bounced. Where the probes say what light a place holds
// for whatever moves through it, this says it for the walls themselves, texel by texel: a tube's
// light on the wall it hangs on, the dark under a cupboard, and nothing through a wall.
struct Lightmap {
    struct Chart {
        int x = 0, y = 0, w = 0, h = 0;  // its texels in the map (w = 0: this face has none)
    };
    int                width = 0, height = 0;
    std::vector<float> rgb;     // irradiance: width * height * 3
    std::vector<Chart> charts;  // six for each of the level's boxes: -x, +x, -y, +y, -z, +z
    int                texels = 0, unseen = 0;  // texels baked; of them, inside something (given their neighbours' light)
    size_t             rays = 0;
    float              seconds = 0.0f;
    // Where the bake's time went, summed over its threads (s): which patches light each face,
    // what glows and the lit faces (shadow rays to each), the sky through the holes, the bounce
    // gathered, and the rest (filling, evening, parting by walls).
    float              lightersSeconds = 0.0f, glowSeconds = 0.0f, skySeconds = 0.0f, bounceSeconds = 0.0f, restSeconds = 0.0f;
    // The faces made finer (LightmapPlace::refine): how many, their small texels, and of those the
    // ones worked out again (near the detail; the rest read between the face's own texels).
    int                fineFaces = 0, fineTexels = 0, fineWorked = 0;
    // What worked the texels out: "processor", or the graphics card's ray tracing (its name);
    // on the processor though a card was wanted, why in brackets.
    std::string        device;

    bool Empty() const { return width <= 0 || height <= 0; }
    // Which of a box's faces a piece of its surface reads (0..5 as the charts; -1: none has a
    // chart): the face it lies on or nearest, of those that have one. `normal` and `centre`: the
    // piece's (a triangle's), in the box's own frame. A bevel between two faces reads one of them
    // whole; one beside a face without a chart reads the face that has one.
    int FaceFor(size_t box, const glm::vec3& normal, const glm::vec3& centre, const glm::vec3& half) const;
    // Where a point of that face reads the map (0..1 across it).
    glm::vec2 Uv(size_t box, int face, const glm::vec3& point, const glm::vec3& half) const;
    // The light at a point of a face: a, b from 0 to 1 across it, along the two axes after the
    // face's own (x: y, z; y: z, x; z: x, y). For tests and for looking at the bake.
    glm::vec3 At(size_t box, int face, float a, float b) const;
};

// One place to bake: the box whose surfaces are baked, a texel's size on them, the light.
struct LightmapPlace {
    glm::vec3          lo{0.0f}, hi{0.0f};
    float              texel = 0.1f;
    // Where a face has detail its texels would blur (a thing standing on it, a corner, the edge
    // of a shadow), its texels are split refine x refine there: the light of what glows worked
    // out again at each small texel near the detail, the bounced light read between the texels.
    // A face with none keeps the texel above. 1: none split.
    int                refine = 1;
    int                part   = 0;  // what the map holds: 0 all the light, 1 what glows alone, 2 the bounce alone (the light tool)
    BakeSun            sun;
    BakeSky            sky;
    const ProbeVolume* probes = nullptr;  // the light the surfaces round a texel send it (the bounces)
    // Its rooms, where it names them (low and high corner of each): then only the faces inside
    // one are baked. A place's outer walls and roofs, lit by the open sky, need no map.
    std::vector<std::pair<glm::vec3, glm::vec3>> rooms;
};
Lightmap BakeLightmap(const Level& level, const std::vector<LightmapPlace>& places, int rays = 48, int threads = 0);
// Where BakeLightmap works its texels out: "cpu", "vulkan" (ray queries), "optix", or "auto" (the
// first of vulkan and optix that runs here, else the processor). Empty: LOCO_BAKE_DEVICE, else
// auto. On the card each texel's bounce is followed surface to surface (LOCO_BAKE_BOUNCES at most,
// 12) with LOCO_BAKE_RAYS paths (else 128 to 2048 by `rays`), the faces made finer worked out whole.
void SetLightmapDevice(const std::string& which);

// The light the probes give a surface at p facing n as the bake itself reads it (whether each
// probe sees the point is traced, not estimated as the picture does). For tests and tools.
glm::vec3 BakedIrradiance(const Level& level, const ProbeVolume& probes, const glm::vec3& p, const glm::vec3& n);

// The bake's own rays, for tests and tools: how many of `rays` sent every way from `from` travel
// further than `reach` before they meet anything (from inside a closed room: none may). `first`:
// one of them, where there is one.
int RaysEscaping(const Level& level, const glm::vec3& from, float reach, int rays, glm::vec3* first = nullptr);

// A picture of everything round a point, for reflections: what an eye at `eye` sees each way, the
// level lit by the sun, the lamps, what glows and (where `probes` covers a surface) the light that
// bounces. width * height RGB floats as se::IBLProcessor::ProcessEquirect takes them: the first
// row the lowest, each texel looking along PanoramaDirection.
glm::vec3          PanoramaDirection(int x, int y, int width, int height);

// The light a sky gives a surface, whichever way it faces, as the nine numbers the characters'
// shader adds up (the engine's irradianceSH: out[0] + out[1] n.y + out[2] n.z + out[3] n.x + ...).
// From a panorama of the sky (rows from the lowest, `channels` floats a texel, the first three its
// colour; every `step`th texel is read). No texel counts for more than `cap`: the sun's disc in a
// photographed sky is the sun, which is a light of its own.
void      SkyIrradiance(const float* panorama, int width, int height, int channels, int step, float cap, glm::vec3 out[9]);
// What those nine numbers say falls on a surface facing n.
glm::vec3 SkyIrradianceAt(const glm::vec3 nine[9], const glm::vec3& n);
std::vector<float> BakePanorama(const Level& level, const glm::vec3& eye, const BakeSun& sun, const BakeSky& sky, const ProbeVolume* probes, int width, int height, int threads = 0);

}  // namespace loco
