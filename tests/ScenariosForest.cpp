// The forest (LOCO_LEVEL=forest, world/ForestLevel.cpp), checked without drawing:
//   - forest_layout: it is smaller than the test level's main floor; its plants are all of the
//     nature set (every role found, every variant there); the start is on the ground; no trunk
//     stands on the trail; the wood is thick enough (trees per hectare of a wood, not a park).
//   - forest_puddles: each puddle holds water only in its hollow (no water standing on open
//     ground round it); standing in the one on the trail is standing in water a few centimetres
//     deep; a step off it is dry.
//   - forest_walk: the trail can be walked from the start to the crest, past every turn, by
//     someone just heading for the next bend (nothing in the way, nothing too steep).
//   - forest_bake: the bake sees the ground and the crowns: probes under the ground are left out,
//     under the trees the sky's light is less than in the clearing, rays from just over the
//     ground meet it.
//   - forest_offpath: a model file that is not there gives nothing (and the level is not stopped
//     by it); a file's own coarser levels are not taken as plants; a variant asked past the last
//     is the last; walking off the trail into the undergrowth is not stopped by it (plants are
//     not walls), but trunks and rocks are.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "TestKit.h"
#include "physics/Water.h"
#include "world/LightBake.h"
#include "world/Nature.h"
#include "world/NatureModels.h"

using namespace kit;
using namespace loco;

namespace {

bool Load(Simulation& sim, Report& r) {
    SimOptions  opt;
    std::string err;
    opt.level = "forest";
    if (!sim.Init(opt, &err)) {
        r.True(("the forest loads: " + err).c_str(), false);
        return false;
    }
    return true;
}

// The trail's bends, from the start to the crest (ForestLevel.cpp's Ground::trail).
const glm::vec2 kBends[] = {{2.0f, -24.0f}, {-2.0f, -18.0f}, {-7.5f, -9.0f}, {-4.0f, 1.0f}, {2.0f, 6.0f}, {7.5f, 13.5f}, {6.5f, 21.0f}, {5.5f, 27.0f}};

float SegmentDistance(const glm::vec2& p, const glm::vec2& a, const glm::vec2& b) {
    const glm::vec2 ab = b - a;
    const float     t  = std::clamp(glm::dot(p - a, ab) / std::max(glm::dot(ab, ab), 1e-6f), 0.0f, 1.0f);
    return glm::length(p - (a + ab * t));
}
float ToTrail(const glm::vec2& p) {
    float best = SegmentDistance(p, {2.0f, -30.0f}, kBends[0]);  // (where it starts, by the wall, to its first bend)
    for (size_t i = 0; i + 1 < std::size(kBends); ++i) best = std::min(best, SegmentDistance(p, kBends[i], kBends[i + 1]));
    return best;
}

bool IsTree(const std::string& role) { return role.rfind("model.tree.", 0) == 0; }

void ForestLayout(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    const Level& L = sim.GetLevel();
    r.True("it has ground from a height map", !L.fields.empty());
    r.True("it has puddles", L.water.size() >= 4);
    // Smaller than the test level's main floor (92 m across): the part one walks in.
    float lo = 1e9f, hi = -1e9f, south = 1e9f, north = -1e9f;
    for (const LevelBox& b : L.boxes)
        if (!b.visible && b.collide && b.half.y >= 15.0f) lo = std::min(lo, b.center.x), hi = std::max(hi, b.center.x), south = std::min(south, b.center.z), north = std::max(north, b.center.z);
    r.Max("walled in: across (m)", hi - lo, 60.0f, "m");
    r.Max("walled in: along (m)", north - south, 60.0f, "m");
    // Its plants: all of the set, all there.
    int missing = 0, badVariant = 0, trees = 0, inside = 0, kinds = 0;
    std::vector<std::string> roles;
    for (const LevelPlant& p : L.plants) {
        const NatureModel& m = NatureModelFor(p.role);
        if (m.Empty()) ++missing;
        else if (p.variant < 0 || p.variant >= static_cast<int>(m.variants.size())) ++badVariant;
        if (std::find(roles.begin(), roles.end(), p.role) == roles.end()) roles.push_back(p.role), ++kinds;
        if (IsTree(p.role)) {
            ++trees;
            if (p.pos.x > lo && p.pos.x < hi && p.pos.z > south && p.pos.z < north) ++inside;
        }
    }
    r.Info("plants", static_cast<float>(L.plants.size()));
    r.Min("kinds of model used", static_cast<float>(kinds), 25.0f);
    r.Max("plants whose model is not there", static_cast<float>(missing), 0.0f);
    r.Max("plants asking a variant not there", static_cast<float>(badVariant), 0.0f);
    // A wood: some 300 to 1000 trees a hectare (a park: under 100).
    const float hectares = (hi - lo) * (north - south) / 10000.0f;
    r.Min("trees a hectare inside the walls", static_cast<float>(inside) / std::max(hectares, 1e-3f), 250.0f);
    // The start: on the ground, on the trail.
    const float ground = L.fields[0].Height(L.playerSpawn.x, L.playerSpawn.z);
    r.Near("the start stands on the ground", L.playerSpawn.y - ground, 0.05f, 0.05f, "m");
    r.Max("the start is on the trail", ToTrail({L.playerSpawn.x, L.playerSpawn.z}), 1.0f, "m");
    // No trunk on the trail: every post (a trunk's collider) clear of its middle by its own
    // radius and half a metre.
    float worst = 1e9f;
    for (const LevelBox& b : L.boxes) {
        if (b.visible || !b.collide || b.shape != BoxShape::Cylinder) continue;
        worst = std::min(worst, ToTrail({b.center.x, b.center.z}) - b.half.x);
    }
    r.Min("the nearest trunk's side to the trail's middle", worst, 0.5f, "m");
    // The crowns are there for the bake, not drawn, not hit.
    int crowns = 0, solidCrowns = 0;
    for (const LevelBox& b : L.boxes)
        if (b.porosity > 0.0f) ++crowns, solidCrowns += (b.collide || b.visible) ? 1 : 0;
    r.Min("crowns the bake sees", static_cast<float>(crowns), static_cast<float>(trees) * 0.9f);
    r.Max("crowns drawn or collided with", static_cast<float>(solidCrowns), 0.0f);
}

void ForestPuddles(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    const Level&            L = sim.GetLevel();
    const LevelHeightfield& f = L.fields[0];
    // Water only in the hollow: every point of each puddle's box where the ground is under its
    // water is near its middle (within the hollow's reach).
    float strayWorst = 0.0f, deepest = 0.0f;
    for (const WaterVolume& w : L.water) {
        const glm::vec2 c = 0.5f * (w.min + w.max);
        const float     radius = 0.5f * std::min(w.max.x - w.min.x, w.max.y - w.min.y) / 1.3f;  // (the box is 1.3 radii)
        for (float z = w.min.y; z <= w.max.y; z += 0.1f)
            for (float x = w.min.x; x <= w.max.x; x += 0.1f) {
                const float depth = w.level - f.Height(x, z);
                if (depth <= 0.0f) continue;
                deepest    = std::max(deepest, depth);
                strayWorst = std::max(strayWorst, glm::length(glm::vec2(x, z) - c) / radius);
            }
    }
    r.Max("water out from a puddle's middle (radii)", strayWorst, 1.35f);
    r.Near("the deepest puddle (m)", deepest, 0.22f, 0.13f, "m");
    // Standing in the one on the trail, and a step off it.
    sim.TeleportPlayerTo("floresta_poca_dentro");
    Run(sim, 1.0f, nullptr);
    const glm::vec3 feet = sim.Player().Position();
    const float     in   = sim.WaterDepth(feet + glm::vec3(0.0f, 0.02f, 0.0f));
    r.Info("water at the feet, standing in the puddle (m)", in, "m");
    r.True("standing in the puddle is standing in water", in > 0.03f);
    r.Max("and it is a puddle, not a pond (m)", in, 0.35f, "m");
    sim.TeleportPlayerTo("floresta_poca");
    Run(sim, 1.0f, nullptr);
    r.True("a step off it is dry", sim.WaterDepth(sim.Player().Position() + glm::vec3(0.0f, 0.02f, 0.0f)) <= 0.0f);
}

// Heads for each bend in turn; how far it got.
int WalkTrail(Simulation& sim, Report& r, float& seconds) {
    const Level& L = sim.GetLevel();
    sim.TeleportPlayer(L.playerSpawn, 0.0f);
    Run(sim, 0.5f, nullptr);
    seconds   = 0.0f;
    int reached = 0;
    for (const glm::vec2& bend : kBends) {
        const glm::vec3 to{bend.x, L.fields[0].Height(bend.x, bend.y), bend.y};
        float           limit = 4.0f + glm::length(Flatten(to - sim.Player().Position())) / 1.0f;
        bool            there = false;
        for (float t = 0.0f; t < limit; t += kDt) {
            const glm::vec3 d = Flatten(to - sim.Player().Position());
            if (glm::length(d) < 1.2f) {
                there = true;
                break;
            }
            sim.Camera().SetAngles(YawOf(d), -0.2f);
            sim.Step(Move(1.0f), kDt);
            seconds += kDt;
        }
        if (!there) {
            const glm::vec3 p = sim.Player().Position();
            std::printf("##   stuck at (%.1f, %.1f, %.1f) heading for (%.1f, %.1f)\n", p.x, p.y, p.z, bend.x, bend.y);
            break;
        }
        ++reached;
    }
    return reached;
}

void ForestWalk(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    float     seconds = 0.0f;
    const int reached = WalkTrail(sim, r, seconds);
    r.Min("bends of the trail reached, start to crest", static_cast<float>(reached), static_cast<float>(std::size(kBends)));
    r.Info("time to walk it (s)", seconds, "s");
    // The trail is not steep anywhere: its middle rises no more than 1 in 4 over half a metre.
    // (Out of the puddles: a hollow of water on the trail is not a climb.)
    const LevelHeightfield& f = sim.GetLevel().fields[0];
    auto wet = [&](const glm::vec2& q) {
        for (const WaterVolume& w : sim.GetLevel().water)
            if (q.x >= w.min.x && q.x <= w.max.x && q.y >= w.min.y && q.y <= w.max.y) return true;
        return false;
    };
    // (Only where the paint says the trail's middle is: the straight line from bend to bend cuts
    // across the curve at each bend, off the trail.)
    auto middle = [&](const glm::vec2& q) {
        if (!f.paint || f.paintSize <= 0) return true;
        const int u = static_cast<int>((q.x - f.corner.x) / (static_cast<float>(f.columns - 1) * f.spacing) * static_cast<float>(f.paintSize));
        const int v = static_cast<int>((q.y - f.corner.y) / (static_cast<float>(f.rows - 1) * f.spacing) * static_cast<float>(f.paintSize));
        if (u < 0 || v < 0 || u >= f.paintSize || v >= f.paintSize) return false;
        return (*f.paint)[(static_cast<size_t>(v) * f.paintSize + u) * 4] >= 200;
    };
    float     steepest = 0.0f;
    glm::vec2 where{0.0f};
    int       samples = 0, all = 0;
    for (size_t i = 0; i + 1 < std::size(kBends); ++i)
        for (float s = 0.0f; s < 1.0f; s += 0.02f) {
            const glm::vec2 a = glm::mix(kBends[i], kBends[i + 1], s), d = glm::normalize(kBends[i + 1] - kBends[i]) * 0.5f;
            if (wet(a) || wet(a + d)) continue;
            ++all;
            if (!middle(a) || !middle(a + d)) continue;
            ++samples;
            const float rise = std::abs(f.Height(a.x + d.x, a.y + d.y) - f.Height(a.x, a.y)) / 0.5f;
            if (rise > steepest) steepest = rise, where = a;
        }
    r.Max("the trail's steepest rise", steepest, 0.25f);
    r.Min("  of it measured on the trail's middle (share)", static_cast<float>(samples) / static_cast<float>(std::max(all, 1)), 0.6f);
    r.Info("  where it is (x)", where.x, "m");
    r.Info("  where it is (z)", where.y, "m");
}

void ForestBake(Simulation& sim, Report& r) {
    if (!Load(sim, r)) return;
    const Level& L = sim.GetLevel();
    const LevelZone* zone = nullptr;
    for (const LevelZone& z : L.zones)
        if (z.probeSpacing.x > 0.0f) zone = &z;
    r.True("the forest has probes to bake", zone != nullptr);
    if (!zone) return;
    BakeSun sun;
    sun.toSun     = glm::normalize(glm::vec3(0.3f, 0.5f, 0.4f));
    sun.intensity = 3.0f;
    const BakeSky sky = SkyOfZone(*zone, sun.toSun, 1.0f);
    BakeOptions   o;
    o.spacing = zone->probeSpacing;
    o.rays    = 64;
    o.bounces = 1;
    const ProbeVolume v = BakeProbes(L, zone->probeMin, zone->probeMax, sun, sky, o);
    r.Info("probes open", static_cast<float>(v.open));
    r.Info("probes under the ground", static_cast<float>(v.buried));
    r.Min("probes under the ground, left out", static_cast<float>(v.buried), 0.1f * static_cast<float>(v.open + v.buried));
    // The sky's light on the ground: under the crowns, against the clearing's middle.
    const LevelHeightfield& f = L.fields[0];
    auto lightAt = [&](float x, float z) {
        const glm::vec3 e = v.Irradiance({x, f.Height(x, z) + 1.0f, z}, {0.0f, 1.0f, 0.0f});
        return glm::dot(e, glm::vec3(0.2126f, 0.7152f, 0.0722f));
    };
    const float clearing = lightAt(2.0f, 6.0f);
    float       under    = 0.0f;
    int         n        = 0;
    for (const LevelBox& b : L.boxes) {
        if (b.porosity <= 0.0f || std::abs(b.center.x) > 22.0f || b.center.z < -24.0f || b.center.z > 24.0f) continue;
        if (glm::length(glm::vec2(b.center.x - 2.0f, b.center.z - 6.0f)) < 10.0f) continue;  // (the clearing's old tree)
        under += lightAt(b.center.x, b.center.z), ++n;
    }
    under /= std::max(n, 1);
    r.Info("sky light in the clearing", clearing);
    r.Info("sky light under the crowns", under);
    r.Max("under the crowns against the clearing", under / std::max(clearing, 1e-4f), 0.8f);
    // Rays from just over the ground: about half of them meet it.
    const glm::vec3 from{-12.0f, f.Height(-12.0f, -12.0f) + 0.3f, -12.0f};
    const int       escaped = RaysEscaping(L, from, 300.0f, 256);
    r.Max("rays escaping from 30 cm over the ground (of 256)", static_cast<float>(escaped), 150.0f);
}

void ForestOffPath(Simulation& sim, Report& r) {
    // A file that is not there: nothing, no stop.
    r.True("a model file that is not there gives no variants", ReadNatureModel("C:/nowhere/none.gltf").Empty());
    r.True("a role that is not there gives no variants", NatureModelFor("model.none").Empty());
    // A file with its own coarser levels (searsia: *_LOD0 .. *_LOD2): only the finest are plants.
    const NatureModel& searsia = NatureModelFor("model.small_tree.searsia");
    bool               lod     = false;
    for (const NatureVariant& v : searsia.variants) lod = lod || v.name.find("LOD") != std::string::npos;
    r.True("searsia's variants read", !searsia.Empty());
    r.True("no variant is a file's coarser level", !lod);
    r.Info("searsia variants", static_cast<float>(searsia.variants.size()));
    // Bark and leaves of one plant are one variant (pachira: bark_a + leaves_a).
    const NatureModel& pachira = NatureModelFor("model.small_tree.pachira");
    int                both    = 0;
    for (const NatureVariant& v : pachira.variants) both += v.nodes.size() >= 2 ? 1 : 0;
    r.True("a plant's bark and leaves are one variant", both == static_cast<int>(pachira.variants.size()) && both > 0);
    if (!Load(sim, r)) return;
    // Into the undergrowth: ferns and grass do not stop anyone; the trunks do.
    const Level& L = sim.GetLevel();
    const LevelBox* trunk = nullptr;
    for (const LevelBox& b : L.boxes)
        if (!b.visible && b.collide && b.shape == BoxShape::Cylinder && std::abs(b.center.x) < 18.0f && std::abs(b.center.z) < 18.0f &&
            ToTrail({b.center.x, b.center.z}) > 3.0f) {
            trunk = &b;
            break;
        }
    r.True("a trunk off the trail to walk into", trunk != nullptr);
    if (!trunk) return;
    const glm::vec3 c{trunk->center.x, 0.0f, trunk->center.z};
    const glm::vec3 start = c + glm::vec3(0.0f, 0.0f, -4.0f);
    sim.TeleportPlayer({start.x, L.fields[0].Height(start.x, start.z) + 0.05f, start.z}, 0.0f);
    Run(sim, 0.5f, nullptr);
    for (float t = 0.0f; t < 4.0f; t += kDt) {
        sim.Camera().SetAngles(YawOf(Flatten(c - sim.Player().Position())), -0.2f);
        sim.Step(Move(1.0f), kDt);
    }
    const float gap = glm::length(Flatten(sim.Player().Position() - c)) - trunk->half.x;
    r.Info("walking into a trunk: stopped this far from its side (m)", gap, "m");
    r.True("a trunk stops the walker", gap > 0.1f && gap < 1.0f);
}

}  // namespace

std::vector<kit::Scenario> ForestScenarios() {
    return {
        {"forest_layout", ForestLayout},
        {"forest_puddles", ForestPuddles},
        {"forest_walk", ForestWalk},
        {"forest_bake", ForestBake},
        {"forest_offpath", ForestOffPath},
    };
}
