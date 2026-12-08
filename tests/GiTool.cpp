//   loco_tests gi [-zone name|outside] [-points n] [-paths n] [-rays n] [-bounces n] [-worst n]
//                 [-spacing m] [-bricks n] [-refine e] [-side n]
//       How true the light from all round (not the sun's and the lamps' own rays) is in the open
//       places of a level (LOCO_LEVEL), as numbers: points on floors and walls picked at random,
//       each lit several ways and set against paths traced through the level (the truth):
//         sky     what the game gives where nothing is baked: the sky's light as if nothing stood
//                 round, plus the ground's light thrown up (uGroundBounce)
//         grid    the world volume's grid alone (BakeWorldProbes with no bricks): the sky cut by
//                 how much of it is seen, plus the light the surfaces round send
//         bricks  the same with its finer bricks where the grid is too far apart (as the game)
//         own     a zone's own probes (BakeProbes at its probeSpacing), where it has them
//       -zone <a zone with probes of its own> (the GI labs: bake_lab, pbr_lab): a world volume is
//       put over it all the same, to set it against the zone's own probes, and the points are
//       picked inside the box of those probes (the labs' rooms).
//       Each line: how many points, and model / truth (luma) at the middle point, at one tenth and
//       nine tenths of them, and the share within 25 %. Points by how much of the sky they see
//       (open, part, closed) and which way they face (floor, wall).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "TestKit.h"
#include "anim/AnimSet.h"
#include "world/Level.h"
#include "world/LightBake.h"

using namespace kit;

namespace {

float GiLuma(const glm::vec3& c) { return glm::dot(c, glm::vec3(0.2126f, 0.7152f, 0.0722f)); }

enum GiModel { kSky, kGrid, kBricks, kOwn, kModels };
const char* const kModelName[kModels] = {"sky", "grid", "bricks", "own"};

struct GiPoint {
    glm::vec3 p, n;
    float     seen = 0.0f;  // the share of the sky's light it gets (traced)
    glm::vec3 truth{0.0f}, model[kModels];
};

struct Spread {
    int   n = 0;
    float mid = 0.0f, low = 0.0f, high = 0.0f, within = 0.0f;
};
Spread SpreadOf(std::vector<float> r) {
    Spread s;
    s.n = static_cast<int>(r.size());
    if (r.empty()) return s;
    std::sort(r.begin(), r.end());
    s.mid  = r[r.size() / 2];
    s.low  = r[r.size() / 10];
    s.high = r[std::min(r.size() - 1, r.size() * 9 / 10)];
    int in = 0;
    for (float x : r) in += (x > 0.8f && x < 1.25f) ? 1 : 0;
    s.within = static_cast<float>(in) / static_cast<float>(r.size());
    return s;
}

}  // namespace

int RunGiTool(int argc, char** argv) {
    std::string only;
    int         points = 300, paths = 256, rays = 96, bounces = 3, worst = 6, side = -1;
    float       spacing = 0.0f;   // m between probes across (0: as the game puts them); up 5/8 of it
    long long   bricks  = -1;     // probes the bake may add in bricks (-1: as the game)
    float       refine  = -1.0f;  // how far off the grid may be before a cell gets a brick (-1: as the game)
    // -line x0 y0 z0 x1 y1 z1 nx ny nz steps: the world volume against the truth point by point from
    // the first point to the second, surfaces facing n (where a pattern along a wall shows).
    float       line[9]   = {};
    float       offset    = kProbeSurfaceOffset;  // -offset m: how far off the surface the world volume is read
    int         lineSteps = 0;
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "-zone") == 0 && i + 1 < argc) only = argv[++i];
        else if (std::strcmp(argv[i], "-points") == 0 && i + 1 < argc) points = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-paths") == 0 && i + 1 < argc) paths = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-rays") == 0 && i + 1 < argc) rays = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-bounces") == 0 && i + 1 < argc) bounces = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-worst") == 0 && i + 1 < argc) worst = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-spacing") == 0 && i + 1 < argc) spacing = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-bricks") == 0 && i + 1 < argc) bricks = std::atoll(argv[++i]);
        else if (std::strcmp(argv[i], "-refine") == 0 && i + 1 < argc) refine = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-side") == 0 && i + 1 < argc) side = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-offset") == 0 && i + 1 < argc) offset = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-line") == 0 && i + 10 < argc) {
            for (int k = 0; k < 9; ++k) line[k] = static_cast<float>(std::atof(argv[++i]));
            lineSteps = std::atoi(argv[++i]);
        }
    }
    Simulation sim;
    SimOptions opt;
    if (const char* lv = std::getenv("LOCO_LEVEL")) opt.level = lv;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Level& level = sim.GetLevel();
    // The sun and the sky as the app has them (RenderSettings: sun 48, -38 at 3.6; sky light 0.85).
    const glm::vec3 toSun = glm::normalize(glm::vec3(0.412f, 0.743f, -0.527f));
    const glm::vec3 sunColor(1.0f, 0.93f, 0.82f);
    const float     sunIntensity = 3.6f, iblIntensity = 0.85f;
    std::string     hdr = kDaySkyHdr;
    if (!std::filesystem::exists(hdr)) hdr = AssetPath("textures/ibl/lilienstein_4k.hdr");
    const BakeSky daySky = PanoramaSky(hdr.c_str(), 1.0f);
    std::printf("## gi: level %s, day sky %s\n", opt.level.empty() ? "test" : opt.level.c_str(), daySky.panorama ? hdr.c_str() : "(not read: the three colours)");

    std::vector<WorldPlace> places = WorldPlaces(level);
    // A zone the game gives probes of its own (a lab): a world volume over it all the same.
    if (!only.empty() && std::none_of(places.begin(), places.end(), [&](const WorldPlace& p) { return p.zone >= 0 && level.zones[static_cast<size_t>(p.zone)].name == only; }))
        for (size_t i = 0; i < level.zones.size(); ++i) {
            if (level.zones[i].name != only) continue;
            WorldPlace p;
            p.zone = static_cast<int>(i);
            if (WorldVolumeBox(level, level.zones[i].min, level.zones[i].max, {}, p.lo, p.hi, p.spacing)) places = {p};
        }
    if (places.empty()) std::printf("## gi: no open place to put a world volume in\n");
    for (const WorldPlace& place : places) {
        const LevelZone*  zone = place.zone >= 0 ? &level.zones[static_cast<size_t>(place.zone)] : nullptr;
        const std::string name = zone ? zone->name : "outside";
        if (!only.empty() && only != name) continue;
        const bool hasOwn = zone && zone->probeSpacing.x > 0.0f && zone->probeSpacing.y > 0.0f && zone->probeSpacing.z > 0.0f;
        BakeSun    sun;
        sun.toSun     = toSun;
        sun.color     = sunColor;
        sun.intensity = sunIntensity * (zone ? zone->sun : 1.0f);
        const BakeSky sky = WorldSkyOf(level, place.zone, toSun, iblIntensity, daySky);
        BakeOptions   options;
        options.spacing = spacing > 0.0f ? glm::vec3(spacing, spacing * 0.625f, spacing) : place.spacing;
        options.rays    = rays;
        options.bounces = bounces;
        if (bricks >= 0) options.brickBudget = static_cast<size_t>(bricks);
        if (refine >= 0.0f) options.refineError = refine;
        if (side >= 2) options.brickSide = side;
        BakeOptions gridOnly = options;
        gridOnly.brickBudget = 0;
        const ProbeVolume grid = BakeWorldProbes(level, place.lo, place.hi, sun, sky, gridOnly);
        const ProbeVolume v    = BakeWorldProbes(level, place.lo, place.hi, sun, sky, options);
        std::printf("## gi %s: box %.0f %.0f %.0f .. %.0f %.0f %.0f, spacing %.2f %.2f %.2f, %dx%dx%d probes (%.2f s) + %zu bricks of %d^3 (%zu tried, %zu wanted) = %zu, %zuk rays, %.2f s\n",
                    name.c_str(), place.lo.x, place.lo.y, place.lo.z, place.hi.x, place.hi.y, place.hi.z, options.spacing.x, options.spacing.y, options.spacing.z, v.nx, v.ny, v.nz,
                    grid.seconds, v.Bricks(), v.brickSide, v.bricksTried, v.bricksWanted, v.Total(), v.rays / 1000, v.seconds);
        // The zone's own probes, as the game bakes them (the same sun and sky here).
        ProbeVolume own;
        if (hasOwn) {
            BakeOptions o;
            o.spacing = zone->probeSpacing;
            o.rays    = 128;
            own       = BakeProbes(level, zone->probeMin, zone->probeMax, sun, sky, o);
            std::printf("## gi %s: its own probes %dx%dx%d, %.2f m apart, %.2f s\n", name.c_str(), own.nx, own.ny, own.nz, zone->probeSpacing.x, own.seconds);
        }

        // The sky's own light on a surface, as the game's sky gives it (nine numbers of it).
        glm::vec3 nine[9];
        {
            const int          w = 128, h = 64;
            std::vector<float> rgb(static_cast<size_t>(w) * h * 3);
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w; ++x) {
                    const glm::vec3 c = sky.Radiance(PanoramaDirection(x, y, w, h));
                    float*          o = &rgb[(static_cast<size_t>(y) * w + static_cast<size_t>(x)) * 3];
                    o[0] = c.r, o[1] = c.g, o[2] = c.b;
                }
            SkyIrradiance(rgb.data(), w, h, 3, 1, 1e9f, nine);
        }
        const glm::vec3 ground = sunColor * sunIntensity * (zone ? zone->sun : 1.0f) * (0.4f * std::max(toSun.y, 0.0f));
        if (lineSteps >= 2) {
            const LightReference ref(level, sun, sky);
            const glm::vec3      a(line[0], line[1], line[2]), b(line[3], line[4], line[5]), n = glm::normalize(glm::vec3(line[6], line[7], line[8]));
            std::printf("   along the line: where | truth (sky seen) | world (sky seen) | world over truth\n");
            for (int s = 0; s < lineSteps; ++s) {
                const glm::vec3 p     = glm::mix(a, b, static_cast<float>(s) / static_cast<float>(lineSteps - 1));
                const glm::vec3 truth = ref.Indirect(p, n, paths, 4, static_cast<uint32_t>(s) + 1u);
                const glm::vec3 skyE  = glm::max(SkyIrradianceAt(nine, n), glm::vec3(0.0f));
                const glm::vec3 world = grid.WorldIrradiance(p, n, skyE, offset);
                std::printf("   %7.2f %6.2f %7.2f | %6.3f (%4.2f) | %6.3f (%4.2f) | %5.2f\n", p.x, p.y, p.z, GiLuma(truth), ref.SkySeen(p, n, 256), GiLuma(world), grid.SkySeen(p, n, offset),
                            GiLuma(world) / std::max(GiLuma(truth), 1e-4f));
            }
            continue;
        }

        // Points: floors under random spots of the box, and walls seen level from 1.2 m over them;
        // in a zone with probes of its own, floors and walls seen from random spots in the air of
        // its probes' box (inside its rooms as much as round them).
        const LightReference ref(level, sun, sky);
        uint32_t             seed = 12345u;
        auto                 rnd  = [&]() {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<float>(seed >> 8) / 16777216.0f;
        };
        auto ours = [&](const glm::vec3& p) {
            const LevelZone* z = level.ZoneAt(p);
            return zone ? z == zone : z == nullptr;
        };
        auto inOwn = [&](const glm::vec3& p) { return glm::all(glm::greaterThanEqual(p, zone->probeMin - 0.05f)) && glm::all(glm::lessThanEqual(p, zone->probeMax + 0.05f)); };
        std::vector<GiPoint> pts;
        for (int tries = 0; tries < points * 40 && static_cast<int>(pts.size()) < points; ++tries) {
            const bool floor = pts.size() % 2 == 0;
            if (hasOwn) {
                const glm::vec3 from = zone->probeMin + glm::vec3(rnd(), 0.1f + 0.8f * rnd(), rnd()) * (zone->probeMax - zone->probeMin);
                if (ref.Inside(from)) continue;
                const float     a = rnd() * 6.2831853f;
                const glm::vec3 d = floor ? glm::vec3(0.0f, -1.0f, 0.0f) : glm::vec3(std::cos(a), 0.0f, std::sin(a));
                glm::vec3       at, n;
                if (!ref.Cast(from, d, 8.0f, at, n) || (floor ? n.y < 0.5f : std::abs(n.y) > 0.3f) || !inOwn(at) || !ours(at)) continue;
                pts.push_back({at, n});
                continue;
            }
            const glm::vec3 top(place.lo.x + rnd() * (place.hi.x - place.lo.x), place.hi.y + 1.0f, place.lo.z + rnd() * (place.hi.z - place.lo.z));
            glm::vec3       at, n;
            if (!ref.Cast(top, {0.0f, -1.0f, 0.0f}, place.hi.y - place.lo.y + 2.0f, at, n) || n.y < 0.5f) continue;
            if (!ours(at + glm::vec3(0.0f, 0.5f, 0.0f))) continue;
            if (floor) {
                pts.push_back({at, n});
            } else {
                const float     a = rnd() * 6.2831853f;
                const glm::vec3 from = at + glm::vec3(0.0f, 1.2f, 0.0f), d(std::cos(a), 0.0f, std::sin(a));
                glm::vec3       wat, wn;
                if (ref.Inside(from) || !ref.Cast(from, d, 15.0f, wat, wn) || std::abs(wn.y) > 0.3f || !ours(wat)) continue;
                pts.push_back({wat, wn});
            }
        }
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t i = 0; i < pts.size(); ++i) {
            GiPoint& q = pts[i];
            q.truth    = ref.Indirect(q.p, q.n, paths, 4, static_cast<uint32_t>(i) + 1u);
            q.seen     = ref.SkySeen(q.p, q.n, 256);
            const glm::vec3 skyE = glm::max(SkyIrradianceAt(nine, q.n), glm::vec3(0.0f));
            q.model[kSky]    = skyE + ground * (0.5f * (1.0f - q.n.y));
            q.model[kGrid]   = grid.WorldIrradiance(q.p, q.n, skyE, offset);
            q.model[kBricks] = v.WorldIrradiance(q.p, q.n, skyE, offset);
            q.model[kOwn]    = hasOwn ? own.Irradiance(q.p, q.n, kProbeSurfaceOffset) : glm::vec3(0.0f);
        }
        const float traceSeconds = std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count();
        std::printf("## gi %s: %zu points (%d paths, 4 bounces each), traced in %.1f s\n", name.c_str(), pts.size(), paths, traceSeconds);

        // The table.
        const int models = hasOwn ? kModels : kOwn;
        std::printf("   %-14s %4s", "points", "n");
        for (int m = 0; m < models; ++m) std::printf(" | %-6s mid (p10..p90)  in25%%", kModelName[m]);
        std::printf("\n");
        const char* sees[3]  = {"open", "part", "closed"};
        const char* faces[2] = {"floor", "wall"};
        auto        row      = [&](const char* label, auto pick) {
            std::vector<float> r[kModels];
            for (const GiPoint& q : pts) {
                if (!pick(q)) continue;
                const float t = std::max(GiLuma(q.truth), 1e-4f);
                for (int m = 0; m < models; ++m) r[m].push_back(GiLuma(q.model[m]) / t);
            }
            if (r[0].empty()) return;
            std::printf("   %-14s %4zu", label, r[0].size());
            for (int m = 0; m < models; ++m) {
                const Spread s = SpreadOf(r[m]);
                std::printf(" | %5.2f (%4.2f..%5.2f) %4.0f%%", s.mid, s.low, s.high, s.within * 100.0f);
            }
            std::printf("\n");
        };
        row("all", [](const GiPoint&) { return true; });
        for (int f = 0; f < 2; ++f)
            for (int k = 0; k < 3; ++k) {
                char label[32];
                std::snprintf(label, sizeof label, "%s %s", faces[f], sees[k]);
                row(label, [&](const GiPoint& q) {
                    const bool floor = q.n.y > 0.5f;
                    const int  c     = q.seen >= 0.85f ? 0 : q.seen >= 0.5f ? 1 : 2;
                    return (f == 0) == floor && c == k;
                });
            }
        // The points the world volume (with its bricks) is furthest off at.
        std::vector<size_t> order(pts.size());
        for (size_t i = 0; i < order.size(); ++i) order[i] = i;
        auto off = [&](size_t i) { return std::abs(std::log(std::max(GiLuma(pts[i].model[kBricks]), 1e-4f) / std::max(GiLuma(pts[i].truth), 1e-4f))); };
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return off(a) > off(b); });
        for (int k = 0; k < worst && k < static_cast<int>(order.size()); ++k) {
            const GiPoint& q = pts[order[static_cast<size_t>(k)]];
            std::printf("   worst %d: at %.2f %.2f %.2f facing %.2f %.2f %.2f, sky seen %.2f | truth %.3f grid %.3f bricks %.3f%s (seen %.2f, grid %.2f)\n", k + 1, q.p.x, q.p.y, q.p.z, q.n.x,
                        q.n.y, q.n.z, q.seen, GiLuma(q.truth), GiLuma(q.model[kGrid]), GiLuma(q.model[kBricks]),
                        hasOwn ? (" own " + std::to_string(GiLuma(q.model[kOwn])).substr(0, 5)).c_str() : "", v.SkySeen(q.p, q.n), grid.SkySeen(q.p, q.n));
            // How far the nearest thing stands each way from just off the surface (the room it is in).
            const glm::vec3 axes[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
            std::printf("            free way:");
            for (const glm::vec3& d : axes) {
                glm::vec3   at, nn;
                const float gap = ref.Cast(q.p + q.n * 0.06f, d, 60.0f, at, nn) ? glm::length(at - q.p - q.n * 0.06f) : 60.0f;
                std::printf(" %c%c %.2f", d.x + d.y + d.z > 0.0f ? '+' : '-', d.x != 0.0f ? 'x' : d.y != 0.0f ? 'y' : 'z', gap);
            }
            std::printf("\n");
        }
    }
    return 0;
}
