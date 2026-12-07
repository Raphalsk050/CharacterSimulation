// Terrain shaped and painted in Blender (tools/blender/loco_map_editor/terrain.py), read from
// scene.json (world/SceneFormat) and drawn with its painted layers (world/TerrainPaint):
//   e2e   scene_terrain   a hill in a scene file: its heights where Blender put them, the ground
//                         the body walks up, the paint's weights between vertices and laid in
//                         order; what is left out (and said) when its files are missing, short or
//                         wrong; NaN heights; too many layers; a reload after an edit
//   e2e   scene_foliage   plants painted on it: ground cover and plants apart, posts round trunks
//                         and boxes in rocks (walked into, rayed across), shrubs gone through; a
//                         reload after the brush moved one; bad copies and files left out, said
//   e2e   scene_terrain_demo  assets/maps/terrain_demo as the add-on made it: loads clean, grass,
//                         plants, solids off the path, a walk along the path from the spawn
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "TestKit.h"
#include "world/NatureModels.h"
#include "world/SceneFormat.h"
#include "world/TerrainPaint.h"

namespace fs = std::filesystem;
using namespace kit;
using namespace loco;

namespace {

constexpr int   kSide    = 65;     // vertices a side
constexpr float kSpacing = 0.5f;   // m
constexpr float kCorner  = -16.0f; // x and z of the first vertex: the hill's top at the origin

float Hill(int i, int j, float top) {
    const float x = kCorner + static_cast<float>(i) * kSpacing, z = kCorner + static_cast<float>(j) * kSpacing;
    return top * std::exp(-(x * x + z * z) / (2.0f * 5.0f * 5.0f));
}

void WriteHeights(const fs::path& path, float top, size_t count = static_cast<size_t>(kSide) * kSide, bool nan = false) {
    std::vector<float> h(count, 0.0f);
    for (size_t k = 0; k < count; ++k) h[k] = Hill(static_cast<int>(k % kSide), static_cast<int>(k / kSide), top);
    if (nan) h[5] = std::nanf("");
    fs::create_directories(path.parent_path());
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(h.data()), static_cast<std::streamsize>(h.size() * sizeof(float)));
}

// Layer 0 everywhere, but a disc (radius 3 m round (8, 8) m) all layer 2, and the strip
// x = -12..-8 m half layer 0, half layer 5.
void WriteWeights(const fs::path& path, size_t bytes = static_cast<size_t>(kSide) * kSide * 8) {
    std::vector<uint8_t> w(bytes, 0);
    for (int j = 0; j < kSide; ++j)
        for (int i = 0; i < kSide; ++i) {
            const size_t o = (static_cast<size_t>(j) * kSide + i) * 8;
            if (o + 8 > bytes) continue;
            const float x = kCorner + i * kSpacing, z = kCorner + j * kSpacing;
            if (std::hypot(x - 8.0f, z - 8.0f) <= 3.0f) w[o + 2] = 255;
            else if (x >= -12.0f && x <= -8.0f) w[o + 0] = 128, w[o + 5] = 127;
            else w[o + 0] = 255;
        }
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(w.data()), static_cast<std::streamsize>(w.size()));
}

// scene.json with one terrain entry; `extra` goes inside the entry (",\"key\": value").
void WriteScene(const fs::path& path, const std::string& heights, const std::string& extra, int columns = kSide) {
    std::ofstream out(path);
    out << "{\n  \"formatVersion\": 1,\n  \"name\": \"terrain_test\",\n  \"finished\": true,\n"
        << "  \"playerSpawn\": [-12.0, 0.2, 0.0],\n  \"playerYaw\": 1.5708,\n  \"terrain\": [{\n"
        << "    \"guid\": \"t1\", \"name\": \"Hill\", \"corner\": [" << kCorner << ", " << kCorner << "],\n"
        << "    \"columns\": " << columns << ", \"rows\": " << kSide << ", \"spacing\": " << kSpacing << ",\n"
        << "    \"heights\": \"" << heights << "\"" << extra << "\n  }]\n}\n";
}

const char* kLayers = ", \"layers\": [{\"role\": \"ground.leafy_grass\", \"tile\": 3}, {\"role\": \"ground.forest_soil\", \"tile\": 4},"
                      " {\"role\": \"ground.rock\", \"tile\": 6}, {\"role\": \"ground.mud\"}, {\"role\": \"ground.beach\"},"
                      " {\"role\": \"ground.mossy_rock\", \"tile\": 5}]";

bool AnyProblem(const Level& L, const char* part) {
    if (!L.scene) return false;
    for (const std::string& p : L.scene->problems)
        if (p.find(part) != std::string::npos) return true;
    return false;
}

void SceneTerrain(Simulation& sim, Report& r) {
    const fs::path dir   = fs::temp_directory_path() / "loco_scene_terrain";
    const fs::path scene = dir / "scene.json";
    std::error_code ec;
    fs::remove_all(dir, ec);
    fs::create_directories(dir / "terrain");
    WriteHeights(dir / "terrain/t1.r32", 3.0f);
    WriteWeights(dir / "terrain/t1.w8");
    WriteScene(scene, "terrain/t1.r32", std::string(kLayers) + ", \"weights\": \"terrain/t1.w8\"");

    // ---- read
    Level       L;
    std::string err;
    r.True("scene with a terrain loads", LoadSceneFromFile(scene.string(), L, &err));
    r.True("one height field, look terrain", L.fields.size() == 1 && L.fields[0].look == "terrain");
    if (L.fields.size() != 1) return;
    const LevelHeightfield& f = L.fields[0];
    r.True("its grid as written (65 x 65 every 0.5 m, corner -16, -16)", f.columns == kSide && f.rows == kSide && f.spacing == kSpacing && f.corner == glm::vec2(kCorner));
    r.Near("height at the hill's top (0, 0)", f.Height(0.0f, 0.0f), 3.0f, 1e-4f, "m");
    r.Near("height 5 m out along +z (rows run along +z)", f.Height(0.0f, 5.0f), Hill(32, 42, 3.0f), 1e-4f, "m");
    r.True("six layers, the weights read, nothing said", f.layers.size() == 6 && f.layers[2].role == "ground.rock" && f.layers[3].tile == 4.0f && f.weights && L.scene->problems.empty());

    // ---- the paint
    const auto in  = TerrainWeights(f, 8.0f, 8.0f);
    const auto mix = TerrainWeights(f, -10.0f, 0.0f);
    r.Near("in the disc all layer 2", in[2], 1.0f, 1e-3f);
    r.Near("in the strip half layer 0", mix[0], 0.5f, 0.01f);
    r.Near("... and half layer 5", mix[5], 0.5f, 0.01f);
    const auto edge = TerrainWeights(f, 11.25f, 8.0f);  // (between the last painted vertex, 3 m out, and the next)
    r.True("at the disc's edge some of each, summing to 1", edge[2] > 0.05f && edge[2] < 0.95f && std::abs(edge[0] + edge[2] - 1.0f) < 1e-3f);
    r.True("off the field no weights", TerrainWeights(f, 40.0f, 0.0f)[0] == 0.0f);
    // Laid in order, each over those before by its alpha, every layer comes out at its weight.
    const std::array<float, 8> w{0.2f, 0.3f, 0.0f, 0.1f, 0.0f, 0.15f, 0.0f, 0.25f};
    const auto                 a = TerrainAlphas(w);
    float worst = 0.0f;
    for (int k = 0; k < 8; ++k) {
        float shows = a[k];
        for (int m = k + 1; m < 8; ++m) shows *= 1.0f - a[m];
        worst = std::max(worst, std::abs(shows - w[k]));
    }
    r.Max("layers laid by their alphas: off their weight by", worst, 1e-5f);
    std::vector<uint8_t> p0, p1;
    r.True("paint pictures made, 64 texels a side", TerrainPaint(f, 64, p0, p1) && p0.size() == 64u * 64u * 4u && p1.size() == p0.size());
    auto texel = [&](const std::vector<uint8_t>& p, float x, float z, int ch) {
        const int tx = static_cast<int>((x - kCorner) / 32.0f * 64.0f), tz = static_cast<int>((z - kCorner) / 32.0f * 64.0f);
        return p[(static_cast<size_t>(tz) * 64 + tx) * 4 + ch];
    };
    r.True("paint: the disc's texel all layer 2 (first picture's blue)", texel(p0, 8.0f, 8.0f, 2) == 255);
    r.True("paint: the strip half layer 5 (second picture's green)", std::abs(texel(p1, -10.0f, 0.0f, 1) - 128) <= 2);
    r.True("paint: elsewhere none of either", texel(p0, 0.0f, -10.0f, 2) == 0 && texel(p1, 0.0f, -10.0f, 1) == 0);

    // ---- walking on it
    SimOptions opt = sim.Options();
    opt.level      = "scene:" + scene.string();
    opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    r.True("sim on the terrain scene", sim.Init(opt, &err));
    RayHit hit;
    sim.Physics().Raycast({0.0f, 10.0f, 0.0f}, {0.0f, -5.0f, 0.0f}, hit, Layer::Static);
    r.True("a ray down hits the hill", hit.hit);
    r.Near("... at its top", hit.point.y, 3.0f, 0.02f, "m");
    sim.TeleportPlayer({-12.0f, f.Height(-12.0f, 0.0f) + 0.05f, 0.0f}, 1.5707963f);
    Run(sim, 0.5f, nullptr);
    Run(sim, 4.0f, [](float) {
        PlayerControls c;
        c.move = {0.0f, 1.0f};
        return c;
    });
    Run(sim, 0.5f, nullptr);
    const glm::vec3 p = sim.Player().Position();
    r.Min("walked up the hill (x)", p.x, -6.0f, "m");
    r.Near("standing on the ground there", p.y, f.Height(p.x, p.z), 0.08f, "m");

    // ---- an edit in Blender: heights written again, the scene reloaded
    WriteHeights(dir / "terrain/t1.r32", 1.0f);
    r.True("reload after the heights changed", sim.ReloadSceneFromDisk(&err));
    RayHit after;
    sim.Physics().Raycast({0.0f, 10.0f, 0.0f}, {0.0f, -5.0f, 0.0f}, after, Layer::Static);
    r.Near("the hill is 1 m now", after.hit ? after.point.y : -1.0f, 1.0f, 0.02f, "m");
    WriteHeights(dir / "terrain/t1.r32", 3.0f);

    // ---- left out, and said
    auto loads = [&](const char* what, const std::string& heights, const std::string& extra, int columns, const char* says, size_t fields) {
        WriteScene(scene, heights, extra, columns);
        Level       M;
        std::string e;
        const bool  ok = LoadSceneFromFile(scene.string(), M, &e);
        r.True(what, ok && M.fields.size() == fields && (!says || AnyProblem(M, says)));
        return M;
    };
    loads("heights file missing: no terrain, the rest loads, said", "terrain/none.r32", "", kSide, "missing", 0);
    WriteHeights(dir / "terrain/short.r32", 3.0f, 100);
    loads("heights file short: no terrain, said", "terrain/short.r32", "", kSide, "4225 heights", 0);
    WriteHeights(dir / "terrain/long.r32", 3.0f, static_cast<size_t>(kSide) * kSide + 3);
    loads("heights file too long: no terrain, said", "terrain/long.r32", "", kSide, "missing or not", 0);
    loads("a grid one vertex wide: no terrain, said", "terrain/t1.r32", "", 1, "grid 1 x 65", 0);
    WriteHeights(dir / "terrain/nan.r32", 3.0f, static_cast<size_t>(kSide) * kSide, true);
    {
        const Level M = loads("a height not a number: set to 0, said", "terrain/nan.r32", "", kSide, "not numbers", 1);
        r.True("... and every height a number", M.fields.size() == 1 && std::isfinite(M.fields[0].At(5, 0)) && M.fields[0].At(5, 0) == 0.0f);
    }
    WriteWeights(dir / "terrain/short.w8", 1000);
    {
        const Level M = loads("weights file short: terrain kept, drawn with its first layer, said", "terrain/t1.r32",
                              std::string(kLayers) + ", \"weights\": \"terrain/short.w8\"", kSide, "first layer", 1);
        r.True("... no weights on it", M.fields.size() == 1 && !M.fields[0].weights && M.fields[0].layers.size() == 6);
    }
    {
        std::string nine = ", \"layers\": [";
        for (int k = 0; k < 9; ++k) nine += std::string(k ? ", " : "") + "{\"role\": \"ground.mud\"}";
        const Level M = loads("nine layers: the first eight kept, said", "terrain/t1.r32", nine + "]", kSide, "first 8", 1);
        r.True("... eight", M.fields.size() == 1 && M.fields[0].layers.size() == 8);
    }
    {
        const Level M = loads("no layers, no weights: plain terrain, nothing said", "terrain/t1.r32", "", kSide, nullptr, 1);
        r.True("... and no problem lines", M.scene && M.scene->problems.empty() && M.fields[0].layers.empty());
    }
    fs::remove_all(dir, ec);
}

// ---- foliage painted on it ----

// One copy: x, y, z (game axes), yaw, scale, kind, variant.
using Copy = std::array<float, 7>;

void WritePoints(const fs::path& path, const std::vector<Copy>& copies, size_t extraBytes = 0) {
    std::vector<char> bytes(copies.size() * sizeof(Copy) + extraBytes, 0);
    if (!copies.empty()) std::memcpy(bytes.data(), copies.data(), copies.size() * sizeof(Copy));
    std::ofstream(path, std::ios::binary).write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

// Kinds: 0 grass (cover), 1 slim tree, 2 boulder, 3 round shrub, 4 small stone, 5 a role the
// nature set does not have.
const char* kKinds = ", \"foliage\": [{\"guid\": \"f1\", \"name\": \"Plants\", \"ground\": \"t1\", \"kinds\": ["
                     "{\"role\": \"model.ground.grass_tuft\", \"cover\": true}, {\"role\": \"model.tree.slim\"},"
                     " {\"role\": \"model.rock.boulder\"}, {\"role\": \"model.shrub.round\"}, {\"role\": \"model.rock.stone_1\"},"
                     " {\"role\": \"model.tree.made_up\"}], \"points\": \"foliage/f1.f32\"}]";

// scene.json with a flat terrain and the foliage entry (`foliage` replaces it: "" for none).
void WriteFoliageScene(const fs::path& path, const std::string& foliage) {
    WriteScene(path, "terrain/t1.r32", "");
    std::ifstream     in(path);
    std::string       s((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();
    const size_t      end = s.rfind('}');
    std::ofstream(path) << s.substr(0, end) << foliage << "\n}\n";
}

int SolidAt(const Level& L, glm::vec2 at, float within) {
    int n = 0;
    for (const LevelBox& b : L.boxes)
        if (!b.visible && b.collide && glm::length(glm::vec2(b.center.x, b.center.z) - at) < within) ++n;
    return n;
}

void SceneFoliage(Simulation& sim, Report& r) {
    const fs::path dir   = fs::temp_directory_path() / "loco_scene_foliage";
    const fs::path scene = dir / "scene.json";
    std::error_code ec;
    fs::remove_all(dir, ec);
    fs::create_directories(dir / "terrain");
    fs::create_directories(dir / "foliage");
    WriteHeights(dir / "terrain/t1.r32", 0.0f);  // flat
    const Copy tree{4.0f, 0.0f, 4.0f, 0.5f, 2.6f, 1.0f, 0.0f}, boulder{-6.0f, 0.0f, 6.0f, 0.0f, 1.1f, 2.0f, 9.0f};
    const Copy shrub{-6.0f, 0.0f, -6.0f, 0.0f, 1.0f, 3.0f, 0.0f}, stone{6.0f, 0.0f, -6.0f, 1.0f, 0.4f, 4.0f, 0.0f};
    std::vector<Copy> copies{{1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f}, {1.5f, 0.0f, 1.0f, 2.0f, 0.8f, 0.0f, 1.0f}, {1.0f, 0.0f, 1.5f, 4.0f, 1.2f, 0.0f, 2.0f},
                             tree, boulder, shrub, stone,
                             {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 7.0f, 0.0f},            // kind 7: none
                             {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, std::nanf(""), 0.0f},   // kind not a number
                             {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f},            // scale 0
                             {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 5.0f, 0.0f}};           // a role not in the set
    WritePoints(dir / "foliage/f1.f32", copies);
    WriteFoliageScene(scene, kKinds);

    // ---- read
    Level       L;
    std::string err;
    r.True("scene with foliage loads", LoadSceneFromFile(scene.string(), L, &err));
    r.True("the grass goes to the ground cover (3), casting no shadow", L.cover.size() == 3 && std::none_of(L.cover.begin(), L.cover.end(), [](const LevelPlant& p) { return p.shadows; }));
    r.True("tree, boulder, shrub and stone go to the plants (4), casting shadows",
           L.plants.size() == 4 && std::all_of(L.plants.begin(), L.plants.end(), [](const LevelPlant& p) { return p.shadows; }));
    if (L.plants.size() != 4) return;
    const LevelPlant& t = L.plants[0];
    r.True("the tree where it was painted, turned and sized as painted", t.role == "model.tree.slim" && t.pos == glm::vec3(4.0f, 0.0f, 4.0f) && t.yaw == 0.5f && t.scale == 2.6f);
    r.True("a variant the game has fewer of: taken round to one it has", L.plants[1].variant >= 0 && L.plants[1].variant < static_cast<int>(NatureModelFor("model.rock.boulder").variants.size()));
    r.True("four copies of no kind, not numbers, scale 0 or not in the set: left out, said", AnyProblem(L, "4 copies"));
    r.True("a post round the tree's trunk", SolidAt(L, {4.0f, 4.0f}, 1.0f) == 1);
    r.True("a box in the boulder", SolidAt(L, {-6.0f, 6.0f}, 1.5f) == 1);
    r.True("nothing round the shrub, the stone or the grass",
           SolidAt(L, {-6.0f, -6.0f}, 1.5f) == 0 && SolidAt(L, {6.0f, -6.0f}, 1.5f) == 0 && SolidAt(L, {1.0f, 1.0f}, 1.0f) == 0);

    // ---- in the world
    SimOptions opt = sim.Options();
    opt.level      = "scene:" + scene.string();
    opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    r.True("sim on the foliage scene", sim.Init(opt, &err));
    auto across = [&](glm::vec2 at) {  // a ray at knee height, along +x past the spot
        RayHit h;
        sim.Physics().Raycast({at.x - 3.0f, 0.6f, at.y}, {at.x + 3.0f, 0.6f, at.y}, h, Layer::Static);
        return h;
    };
    const RayHit atTree = across({4.0f, 4.0f});
    r.True("a ray across hits the tree", atTree.hit);
    r.Near("... at its trunk", atTree.hit ? atTree.point.x : 0.0f, 4.0f, 0.6f, "m");
    r.True("a ray across the shrub goes through", !across({-6.0f, -6.0f}).hit);
    auto walk = [&](glm::vec2 from) {
        sim.TeleportPlayer({from.x, 0.05f, from.y}, 1.5707963f);
        Run(sim, 0.5f, nullptr);
        Run(sim, 4.0f, [](float) {
            PlayerControls c;
            c.move = {0.0f, 1.0f};
            return c;
        });
        return sim.Player().Position();
    };
    const glm::vec3 stopped = walk({-12.0f, 6.0f});
    r.Max("walking into the boulder: stopped before it (x)", stopped.x, -6.3f, "m");
    const glm::vec3 through = walk({-12.0f, -6.0f});
    r.Min("walking into the shrub: through it (x)", through.x, -4.0f, "m");

    // ---- an edit in Blender: the tree moved, the scene reloaded
    copies[3][0] = -2.0f, copies[3][2] = 10.0f;
    WritePoints(dir / "foliage/f1.f32", copies);
    r.True("reload after the foliage changed", sim.ReloadSceneFromDisk(&err));
    r.True("the tree's post where it went", SolidAt(sim.GetLevel(), {-2.0f, 10.0f}, 1.0f) == 1 && SolidAt(sim.GetLevel(), {4.0f, 4.0f}, 1.0f) == 0);
    r.True("... and a ray across hits it there", across({-2.0f, 10.0f}).hit && !across({4.0f, 4.0f}).hit);

    // ---- left out, and said
    auto loads = [&](const char* what, const char* says, size_t plants) {
        Level       M;
        std::string e;
        const bool  ok = LoadSceneFromFile(scene.string(), M, &e);
        r.True(what, ok && M.fields.size() == 1 && M.plants.size() == plants && (!says || AnyProblem(M, says)));
        return M;
    };
    fs::remove(dir / "foliage/f1.f32", ec);
    loads("points file missing: no foliage, the terrain loads, said", "missing", 0);
    WritePoints(dir / "foliage/f1.f32", copies, 5);
    loads("points file not whole copies: no foliage, said", "not 7 numbers", 0);
    WritePoints(dir / "foliage/f1.f32", {});
    {
        const Level M = loads("points file empty: nothing painted, nothing said", nullptr, 0);
        r.True("... no problem lines", M.scene && M.scene->problems.empty() && M.cover.empty());
    }
    WritePoints(dir / "foliage/f1.f32", copies);
    WriteFoliageScene(scene, ", \"foliage\": [{\"guid\": \"f1\", \"name\": \"Plants\", \"kinds\": [], \"points\": \"foliage/f1.f32\"}]");
    loads("no kinds: every copy left out, said", "11 copies", 0);
    WriteFoliageScene(scene, "");
    {
        const Level M = loads("no foliage entry: none, nothing said", nullptr, 0);
        r.True("... no problem lines", M.scene && M.scene->problems.empty());
    }
    fs::remove_all(dir, ec);
}

// The map tools/blender/make_terrain_demo.py makes: shaped, painted and planted with the add-on's
// brushes. Whatever a change to the tools or the loader does to it shows here.
void SceneTerrainDemo(Simulation& sim, Report& r) {
    SimOptions opt = sim.Options();
    opt.level      = "scene:maps/terrain_demo/scene.json";
    opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    std::string err;
    r.True("the terrain demo loads", sim.Init(opt, &err));
    const Level& L = sim.GetLevel();
    r.True("one terrain, five layers and their weights, nothing said", L.fields.size() == 1 && L.fields[0].layers.size() == 5 && L.fields[0].weights
           && L.scene && L.scene->problems.empty());
    r.Min("ground cover copies (grass)", static_cast<float>(L.cover.size()), 10000.0f);
    r.Min("plants (ferns, shrubs, trees, rocks, logs)", static_cast<float>(L.plants.size()), 300.0f);
    // The path along the valley (the script's PATH, in game axes): nothing solid on it.
    const std::vector<glm::vec2> path{{-34, 30}, {-22, 18}, {-12, 12}, {-2, 9}, {8, 2}, {16, -8}, {22, -20}, {30, -32}};
    auto offPath = [&](glm::vec2 q) {
        float best = 1e9f;
        for (size_t k = 0; k + 1 < path.size(); ++k) {
            const glm::vec2 a = path[k], d = path[k + 1] - a;
            const float     u = std::clamp(glm::dot(q - a, d) / glm::dot(d, d), 0.0f, 1.0f);
            best              = std::min(best, glm::length(q - a - u * d));
        }
        return best;
    };
    int   solid   = 0;
    float nearest = 1e9f;
    for (const LevelBox& b : L.boxes)
        if (!b.visible && b.collide && (b.shape == BoxShape::Cylinder || b.surface == Surface::Concrete || b.surface == Surface::Wood))
            ++solid, nearest = std::min(nearest, offPath({b.center.x, b.center.z}) - std::max(b.half.x, b.half.z));
    r.Min("trees, rocks and logs to bump into", static_cast<float>(solid), 100.0f);
    r.Min("... none of them on the path (nearest edge from its middle)", nearest, 1.0f, "m");
    const glm::vec3 start = sim.Player().Position();
    Run(sim, 0.5f, nullptr);
    Run(sim, 5.0f, [](float) {  // (walking: the path's first leg is 17 m long)
        PlayerControls c;
        c.move = {0.0f, 1.0f};
        c.walk = true;
        return c;
    });
    Run(sim, 0.5f, nullptr);
    const glm::vec3 p = sim.Player().Position();
    r.Min("walked along the path from the spawn", glm::length(glm::vec2(p.x - start.x, p.z - start.z)), 5.0f, "m");
    r.Max("... staying on it", offPath({p.x, p.z}), 1.5f, "m");
    r.Near("... standing on the ground", p.y, L.fields[0].Height(p.x, p.z), 0.1f, "m");
}

}  // namespace

std::vector<kit::Scenario> TerrainScenarios() {
    return {
        {"scene_terrain", SceneTerrain},
        {"scene_foliage", SceneFoliage},
        {"scene_terrain_demo", SceneTerrainDemo},
    };
}
