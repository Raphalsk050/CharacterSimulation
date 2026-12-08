// The world volume (world/LightBake.h, BakeWorldProbes) by numbers, in the city: how much of the
// sky a surface sees and what the surfaces round send it, from a grid 2.5 m apart (and, when asked
// for, finer bricks where the grid is too far apart), set against paths traced through the level
// (LightReference). In the open it changes nothing; under awnings and in recesses it takes the sky
// away as the truth does. The bricks are off unless asked for; asked for, they take it no further
// from the truth than the grid alone, meet the grid with no step, keep to their budget, and the
// bake is the same every time. Where it does not go: zones with probes of their own, night. In the
// test level's occlusion room, no black stars along a wall's foot.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "TestKit.h"
#include "world/Level.h"
#include "world/LightBake.h"

using namespace kit;

namespace {

float WorldLuma(const glm::vec3& c) { return glm::dot(c, glm::vec3(0.2126f, 0.7152f, 0.0722f)); }

struct TruthPoint {
    glm::vec3 p, n;
    float     seen = 0.0f;  // the share of the sky's light it gets (traced)
    glm::vec3 truth{0.0f};
};

float Within(const std::vector<float>& ratios) {
    if (ratios.empty()) return 0.0f;
    int in = 0;
    for (float x : ratios) in += (x > 0.8f && x < 1.25f) ? 1 : 0;
    return static_cast<float>(in) / static_cast<float>(ratios.size());
}
float Middle(std::vector<float> v) {
    if (v.empty()) return 0.0f;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
}

// The nine numbers of the light a sky gives a surface (SkyIrradiance), from the sky itself.
void NineOf(const BakeSky& sky, glm::vec3 nine[9]) {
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

}  // namespace

void LightWorld(Simulation& sim, Report& r) {
    // Where world volumes go: not in a zone with probes of its own, not at night.
    {
        r.prefix                              = "places";
        const Level&                  test    = sim.GetLevel();
        const std::vector<WorldPlace> placed  = WorldPlaces(test);
        int                           wrong   = 0;
        for (const WorldPlace& p : placed) {
            if (p.zone < 0) continue;
            const LevelZone& z = test.zones[static_cast<size_t>(p.zone)];
            if (z.probeSpacing.x > 0.0f || z.night) ++wrong;
        }
        r.Max("world volumes in a zone with probes of its own or at night (test level)", static_cast<float>(wrong), 0.0f);
    }

    // The occlusion room (lab_ao, Level.cpp AddLabAo): grey walls on a grey floor under an even
    // grey sky, no sun. Along the foot of its far wall (face at z -2 of the room, x 14..22) the
    // world volume went black in stars round each probe column, 0.01 of the truth: every probe in
    // front of the wall failed the foot at once (the floor before it comes first that way), and a
    // point no probe saw was left dark. Now: none under 0.6 of the truth, no step between points
    // 10 cm apart over 0.3 (the truth itself is even along the wall).
    {
        r.prefix                              = "wall foot";
        const Level&                  test    = sim.GetLevel();
        const std::vector<WorldPlace> placed  = WorldPlaces(test);
        const auto                    room    = std::find_if(placed.begin(), placed.end(),
                                                             [&](const WorldPlace& p) { return p.zone >= 0 && test.zones[static_cast<size_t>(p.zone)].name == "lab_ao"; });
        r.True("the occlusion room gets a world volume", room != placed.end());
        if (room != placed.end()) {
            const LevelZone& z = test.zones[static_cast<size_t>(room->zone)];
            BakeSun          sun;
            sun.toSun     = glm::normalize(glm::vec3(0.412f, 0.743f, -0.527f));
            sun.color     = {1.0f, 0.93f, 0.82f};
            sun.intensity = 3.6f * z.sun;
            const BakeSky sky = WorldSkyOf(test, room->zone, sun.toSun, 0.85f, BakeSky{});
            BakeOptions   o;
            o.spacing = room->spacing;
            o.rays    = 64;
            o.bounces = 3;
            const ProbeVolume    v = BakeWorldProbes(test, room->lo, room->hi, sun, sky, o);
            const LightReference ref(test, sun, sky);
            glm::vec3            nine[9];
            NineOf(sky, nine);
            const glm::vec3 up(0.0f, 1.0f, 0.0f);
            const glm::vec3 skyE = glm::max(SkyIrradianceAt(nine, up), glm::vec3(0.0f));
            float           least = 1e9f, step = 0.0f, before = -1.0f;
            for (int s = 0; s < 81; ++s) {
                const glm::vec3 p(kLabRowX + 14.0f + 0.1f * static_cast<float>(s), 0.0f, kLabRowZ - 2.0f + 0.03f);
                const float     ratio = WorldLuma(v.WorldIrradiance(p, up, skyE)) / std::max(WorldLuma(ref.Indirect(p, up, 192, 4, static_cast<uint32_t>(s) + 1u)), 1e-4f);
                least                 = std::min(least, ratio);
                if (before >= 0.0f) step = std::max(step, std::abs(ratio - before));
                before = ratio;
            }
            std::printf("##   wall foot: world over truth at least %.2f, largest step %.2f\n", least, step);
            r.Min("world over truth, the least of 81 points 10 cm apart along the far wall's foot", least, 0.6f);
            r.Max("... the largest step from one point to the next", step, 0.3f);
        }
    }

    const Level                   city   = BuildCityLevel();
    const std::vector<WorldPlace> places = WorldPlaces(city);
    r.prefix                             = "city";
    r.True("the city gets one world volume", places.size() == 1 && places[0].zone >= 0);
    if (places.size() != 1 || places[0].zone < 0) return;
    const WorldPlace& place = places[0];
    const LevelZone&  zone  = city.zones[static_cast<size_t>(place.zone)];
    {
        const glm::vec3 n = glm::floor((place.hi - place.lo) / place.spacing);
        r.Max("its grid: probes (budget 160000)", n.x * n.y * n.z, 160000.0f);
        r.Max("... metres apart across", place.spacing.x, 2.6f);
        r.True("bricks are off unless asked for", BakeOptions{}.brickBudget == 0);
    }

    // The sun and the sky as the app has them (RenderSettings: sun 48, -38 at 3.6; sky light 0.85).
    BakeSun sun;
    sun.toSun     = glm::normalize(glm::vec3(0.412f, 0.743f, -0.527f));
    sun.color     = {1.0f, 0.93f, 0.82f};
    sun.intensity = 3.6f * zone.sun;
    const BakeSky sky = WorldSkyOf(city, place.zone, sun.toSun, 0.85f, BakeSky{});
    BakeOptions   options;
    options.spacing = place.spacing;
    options.rays    = 64;  // as the game bakes them at "normal"
    options.bounces = 3;

    const ProbeVolume coarse = BakeWorldProbes(city, place.lo, place.hi, sun, sky, options);
    options.brickBudget      = 160000;
    const auto        t0     = std::chrono::steady_clock::now();
    const ProbeVolume fine   = BakeWorldProbes(city, place.lo, place.hi, sun, sky, options);
    const float       took   = std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count();
    std::printf("##   city: %dx%dx%d probes, %.2f s; with bricks: + %zu bricks of %d^3 (%zu tried, %zu wanted), %.2f s\n", coarse.nx, coarse.ny, coarse.nz, coarse.seconds,
                fine.Bricks(), fine.brickSide, fine.bricksTried, fine.bricksWanted, took);
    r.prefix = "city";
    r.Max("bake seconds, the grid (64 rays)", coarse.seconds, 10.0f);

    // The bricks: where they are wanted, within the budget, the same every time.
    {
        r.prefix = "bricks";
        r.Min("bricks made", static_cast<float>(fine.Bricks()), 200.0f);
        r.Max("probes in bricks (budget)", static_cast<float>(fine.Total() - fine.Count()), static_cast<float>(options.brickBudget));
        r.Max("bake seconds, grid and bricks (64 rays)", took, 20.0f);
        r.True("each brick's cell points back to it", [&] {
            for (size_t b = 0; b < fine.Bricks(); ++b)
                if (fine.cells[static_cast<size_t>(fine.brickCell[b])] != static_cast<int32_t>(b)) return false;
            return true;
        }());
        const ProbeVolume again = BakeWorldProbes(city, place.lo, place.hi, sun, sky, options);
        r.True("baked twice: the same bricks and the same numbers", again.brickCell == fine.brickCell && again.r == fine.r && again.sky == fine.sky && again.reach == fine.reach);
        r.True("no budget: no bricks", coarse.Bricks() == 0 && coarse.Total() == coarse.Count() && coarse.r.size() == coarse.Count() * 4);
        BakeOptions small = options;
        small.brickBudget = static_cast<size_t>(options.brickSide * options.brickSide * options.brickSide) - 1;
        BakeOptions lax   = options;
        lax.refineError   = 2.0f;
        const ProbeVolume none = BakeWorldProbes(city, place.lo, place.hi, sun, sky, small), loose = BakeWorldProbes(city, place.lo, place.hi, sun, sky, lax);
        r.True("a budget smaller than one brick: no bricks", none.Bricks() == 0 && none.Total() == none.Count());
        r.True("the grid never off by more than 2: no brick wanted", loose.bricksWanted == 0 && loose.Bricks() == 0);
    }

    // Against the truth: points on floors and walls at random, as `loco_tests gi` picks them.
    const LightReference ref(city, sun, sky);
    glm::vec3            nine[9];
    NineOf(sky, nine);
    std::vector<TruthPoint> pts;
    {
        uint32_t seed = 12345u;
        auto     rnd  = [&]() {
            seed = seed * 1664525u + 1013904223u;
            return static_cast<float>(seed >> 8) / 16777216.0f;
        };
        for (int tries = 0; tries < 4000 && pts.size() < 200; ++tries) {
            const glm::vec3 top(place.lo.x + rnd() * (place.hi.x - place.lo.x), place.hi.y + 1.0f, place.lo.z + rnd() * (place.hi.z - place.lo.z));
            glm::vec3       at, n;
            if (!ref.Cast(top, {0.0f, -1.0f, 0.0f}, place.hi.y - place.lo.y + 2.0f, at, n) || n.y < 0.5f || city.ZoneAt(at + glm::vec3(0.0f, 0.5f, 0.0f)) != &zone) continue;
            if (pts.size() % 2 == 0) {
                pts.push_back({at, n});
            } else {
                const float     a = rnd() * 6.2831853f;
                const glm::vec3 from = at + glm::vec3(0.0f, 1.2f, 0.0f), d(std::cos(a), 0.0f, std::sin(a));
                glm::vec3       wat, wn;
                if (ref.Inside(from) || !ref.Cast(from, d, 15.0f, wat, wn) || std::abs(wn.y) > 0.3f || city.ZoneAt(wat) != &zone) continue;
                pts.push_back({wat, wn});
            }
        }
        for (size_t i = 0; i < pts.size(); ++i) {
            pts[i].truth = ref.Indirect(pts[i].p, pts[i].n, 192, 4, static_cast<uint32_t>(i) + 1u);
            pts[i].seen  = ref.SkySeen(pts[i].p, pts[i].n, 256);
        }
    }
    auto ratios = [&](const ProbeVolume& v, auto pick) {
        std::vector<float> out;
        for (const TruthPoint& q : pts) {
            if (!pick(q)) continue;
            const glm::vec3 skyE = glm::max(SkyIrradianceAt(nine, q.n), glm::vec3(0.0f));
            out.push_back(WorldLuma(v.WorldIrradiance(q.p, q.n, skyE)) / std::max(WorldLuma(q.truth), 1e-4f));
        }
        return out;
    };
    {
        r.prefix         = "against the truth";
        const auto all   = [](const TruthPoint&) { return true; };
        const auto open  = [](const TruthPoint& q) { return q.seen >= 0.85f; };
        const auto shut  = [](const TruthPoint& q) { return q.seen < 0.5f; };
        const auto walls = [](const TruthPoint& q) { return q.seen < 0.5f && std::abs(q.n.y) < 0.5f; };
        r.Min("points picked", static_cast<float>(pts.size()), 150.0f);
        r.Near("in the open (sees 85 % of the sky or more): world over truth, middle", Middle(ratios(coarse, open)), 1.0f, 0.08f);
        r.Min("all points: within 25 % of the truth", Within(ratios(coarse, all)), 0.8f);
        r.Min("closed (sees under half the sky): within 25 %", Within(ratios(coarse, shut)), 0.72f);
        r.Min("closed walls: within 25 %", Within(ratios(coarse, walls)), 0.65f);
        r.Near("closed: world over truth, middle", Middle(ratios(coarse, shut)), 1.0f, 0.15f);
        r.Min("with bricks: all points within 25 %, no fewer than the grid alone (less 0.02)", Within(ratios(fine, all)) - Within(ratios(coarse, all)), -0.02f);
        r.Near("with bricks, in the open: middle", Middle(ratios(fine, open)), 1.0f, 0.08f);
        std::printf("##   within 25 %%: all %.2f (with bricks %.2f), closed %.2f (%.2f), closed walls %.2f (%.2f)\n", Within(ratios(coarse, all)), Within(ratios(fine, all)),
                    Within(ratios(coarse, shut)), Within(ratios(fine, shut)), Within(ratios(coarse, walls)), Within(ratios(fine, walls)));
    }

    // Where a brick meets a cell with none: no step in how much of the sky is seen, a centimetre
    // either side of the face (the brick's face takes the grid's numbers there), past the step
    // the grid alone has at the same place. (The grid has its own: where the four probes of the
    // face are buried, each side reads the four of its own far face.)
    {
        r.prefix         = "seams";
        const int  cx    = fine.nx - 1, cy = fine.ny - 1, cz = fine.nz - 1;
        const glm::vec3 cell = fine.CellSize();
        float      worst = 0.0f, gridWorst = 0.0f, extra = 0.0f;
        int        faces = 0;
        const glm::vec3 ways[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        for (size_t b = 0; b < fine.Bricks() && faces < 600; ++b) {
            const int c = fine.brickCell[b], x = c % cx, y = (c / cx) % cy, z = c / (cx * cy);
            for (int axis = 0; axis < 3; ++axis)
                for (int side : {-1, 1}) {
                    glm::ivec3 o(x, y, z);
                    o[axis] += side;
                    if (o.x < 0 || o.y < 0 || o.z < 0 || o.x >= cx || o.y >= cy || o.z >= cz || fine.cells[static_cast<size_t>((o.z * cy + o.y) * cx + o.x)] >= 0) continue;
                    ++faces;
                    const glm::vec3 lo = fine.min + glm::vec3(x, y, z) * cell;
                    for (int s = 0; s < 9; ++s) {
                        glm::vec3 f(0.0f);
                        f[(axis + 1) % 3]   = 0.1f + 0.4f * static_cast<float>(s % 3);
                        f[(axis + 2) % 3]   = 0.1f + 0.4f * static_cast<float>(s / 3);
                        f[axis]             = side > 0 ? 1.0f : 0.0f;
                        const glm::vec3 p   = lo + cell * f;
                        const glm::vec3 d = ways[axis] * 0.01f;
                        if (ref.Inside(p - d) || ref.Inside(p + d)) continue;
                        for (const glm::vec3& n : {glm::vec3(0, 1, 0), ways[axis], -ways[axis]}) {
                            const float step = std::abs(fine.SkySeen(p - d, n, 0.0f) - fine.SkySeen(p + d, n, 0.0f));
                            const float own  = std::abs(coarse.SkySeen(p - d, n, 0.0f) - coarse.SkySeen(p + d, n, 0.0f));
                            worst = std::max(worst, step), gridWorst = std::max(gridWorst, own), extra = std::max(extra, step - own);
                        }
                    }
                }
        }
        std::printf("##   seams: largest step %.3f, the grid alone there %.3f, most past the grid's %.3f\n", worst, gridWorst, extra);
        r.Min("brick faces against a cell with no brick, looked at", static_cast<float>(faces), 50.0f);
        r.Max("the largest step in the sky seen across one, 2 cm apart, past the grid's own there", extra, 0.02f);
    }
}
