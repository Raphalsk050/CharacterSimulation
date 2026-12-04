//   loco_tests light <marker> [-y m] [-face +x|-x|+y|-y|+z|-z] [-rays n] [-texel m] [-all]
//       The baked light of the room round a marker, as numbers: the probes at one height (a grid,
//       x across, z down) and each big face's lightmap (floor, ceiling, walls) as a grid, with
//       what tells a good bake from a bad one: the darkest, the mean and the brightest texel, how
//       much a texel differs from its neighbours (noise: a few percent at most where light is
//       even), and the light's colour. Numbers are irradiance: 3.14 is a white wall as bright as
//       a sky of 1. The room is the zone's reflection box the marker stands in (else 3 m round it).
//       -y: the probes' height above the marker (1.5). -face: only faces looking that way.
//       -all: every face with a chart, not the eight biggest.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "TestKit.h"
#include "world/Level.h"
#include "world/LightBake.h"

using namespace kit;

namespace {

float Luma(const glm::vec3& c) { return glm::dot(c, glm::vec3(0.2126f, 0.7152f, 0.0722f)); }

}  // namespace

// How uneven a face's baked light is from texel to texel: for each texel inside the chart, how far
// it is from the mean of its four neighbours, as a share of that mean; the middle one of those and
// the one nine tenths of them are below. Light that is even gives a percent or two; a hard shadow's
// edge raises the second, not the first.
void LightmapNoise(const Lightmap& lm, const Lightmap::Chart& c, float& median, float& high) {
    std::vector<float> rel;
    for (int j = 1; j + 1 < c.h; ++j) {
        for (int i = 1; i + 1 < c.w; ++i) {
            auto at = [&](int x, int y) {
                const float* v = &lm.rgb[(static_cast<size_t>(c.y + y) * static_cast<size_t>(lm.width) + static_cast<size_t>(c.x + x)) * 3];
                return Luma({v[0], v[1], v[2]});
            };
            const float mean = 0.25f * (at(i - 1, j) + at(i + 1, j) + at(i, j - 1) + at(i, j + 1));
            if (mean > 1e-4f) rel.push_back(std::abs(at(i, j) - mean) / mean);
        }
    }
    median = high = 0.0f;
    if (rel.empty()) return;
    std::sort(rel.begin(), rel.end());
    median = rel[rel.size() / 2];
    high   = rel[std::min(rel.size() - 1, rel.size() * 9 / 10)];
}

// The sun as the app has it (RenderSettings: sunAngles 48, -38; the bake prints "## sun").
BakeSun AppSun(const LevelZone& z) {
    BakeSun sun;
    sun.toSun     = glm::normalize(glm::vec3(0.412f, 0.743f, -0.527f));
    sun.color     = z.night ? glm::vec3(0.55f, 0.66f, 1.0f) : glm::vec3(1.0f, 0.93f, 0.82f);
    sun.intensity = (z.night ? 0.12f : 3.6f) * z.sun;
    return sun;
}
BakeSky AppSky(const LevelZone& z) {
    return SkyOfZone(z, glm::normalize(glm::vec3(0.412f, 0.743f, -0.527f)), z.skyLight);
}

int RunLightTool(int argc, char** argv) {
    if (argc < 3) {
        std::puts("usage: loco_tests light <marker> [-y m] [-face +x|-x|+y|-y|+z|-z] [-rays n] [-texel m] [-all]");
        return 1;
    }
    float       height = 1.5f, texel = 0.0f;
    int         rays = 64, only = -1;
    bool        all = false;
    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "-y") == 0 && i + 1 < argc) height = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-rays") == 0 && i + 1 < argc) rays = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-texel") == 0 && i + 1 < argc) texel = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-all") == 0) all = true;
        else if (std::strcmp(argv[i], "-face") == 0 && i + 1 < argc) {
            const char* f = argv[++i];
            const int   axis = f[1] == 'x' ? 0 : f[1] == 'y' ? 1 : 2;
            only             = axis * 2 + (f[0] == '+' ? 1 : 0);
        }
    }
    Simulation  sim;
    SimOptions  opt;
    if (const char* lv = std::getenv("LOCO_LEVEL")) opt.level = lv;  // (the forest, the islands: their markers)
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Level&         level  = sim.GetLevel();
    const Level::Marker* marker = level.FindMarker(argv[2]);
    if (!marker) {
        std::printf("## FAIL no marker '%s'\n", argv[2]);
        return 1;
    }
    const LevelZone* zone = level.ZoneAt(marker->pos + glm::vec3(0.0f, 1.0f, 0.0f));
    if (!zone || zone->probeSpacing.x <= 0.0f) {
        std::printf("## FAIL the marker's place ('%s') has no baked light\n", zone ? zone->name.c_str() : "none");
        return 1;
    }
    // The room: the zone's reflection box the marker stands in, a little over; else 3 m round it.
    glm::vec3 lo = marker->pos - glm::vec3(3.0f, 0.2f, 3.0f), hi = marker->pos + glm::vec3(3.0f, 3.5f, 3.0f);
    for (const LevelReflection& r : zone->reflections) {
        const glm::vec3 p = marker->pos + glm::vec3(0.0f, 1.0f, 0.0f);
        if (p.x >= r.min.x && p.x <= r.max.x && p.y >= r.min.y && p.y <= r.max.y && p.z >= r.min.z && p.z <= r.max.z) lo = r.min - glm::vec3(0.6f, 0.0f, 0.6f), hi = r.max + glm::vec3(0.6f, 0.3f, 0.6f);
    }
    lo = glm::max(lo, zone->probeMin);
    hi = glm::min(hi, zone->probeMax);
    const BakeSun sun = AppSun(*zone);
    const BakeSky sky = AppSky(*zone);
    BakeOptions   options;
    options.spacing = zone->probeSpacing;
    const ProbeVolume v = BakeProbes(level, lo, hi, sun, sky, options);
    LightmapPlace     place;
    place.lo = lo, place.hi = hi;
    place.texel  = texel > 0.0f ? texel : (zone->lightTexel > 0.0f ? zone->lightTexel : 0.1f);
    place.sun    = sun;
    place.sky    = sky;
    place.probes = &v;
    for (const LevelReflection& r : zone->reflections) place.rooms.push_back({r.min, r.max});
    const Lightmap lm = BakeLightmap(level, {place}, rays);
    std::printf("## light %s (%s): x %.2f..%.2f, y %.2f..%.2f, z %.2f..%.2f\n", argv[2], zone->name.c_str(), lo.x, hi.x, lo.y, hi.y, lo.z, hi.z);
    std::printf("## probes %dx%dx%d, %d open, %d inside something, %.3f s | lightmap %dx%d, %d texels (%d unseen), %zuk rays, %.3f s\n", v.nx, v.ny, v.nz, v.open, v.buried, v.seconds, lm.width,
                lm.height, lm.texels, lm.unseen, lm.rays / 1000, lm.seconds);

    // The probes at one height.
    const float y  = marker->pos.y + height;
    const int   iy = std::clamp(static_cast<int>(std::lround((y - v.min.y) / std::max((v.max.y - v.min.y) / static_cast<float>(std::max(v.ny - 1, 1)), 1e-6f))), 0, v.ny - 1);
    std::printf("## probes at y = %.2f: light from all round (luma x 100; '..' inside something). x from %.2f to %.2f across, z down.\n", v.Position(static_cast<size_t>(iy) * static_cast<size_t>(v.nx)).y,
                v.min.x, v.max.x);
    for (int iz = v.nz - 1; iz >= 0; --iz) {
        std::printf("##  z %7.2f |", v.Position((static_cast<size_t>(iz) * static_cast<size_t>(v.ny) + static_cast<size_t>(iy)) * static_cast<size_t>(v.nx)).z);
        for (int ix = 0; ix < v.nx; ++ix) {
            const size_t i = (static_cast<size_t>(iz) * static_cast<size_t>(v.ny) + static_cast<size_t>(iy)) * static_cast<size_t>(v.nx) + static_cast<size_t>(ix);
            if (!v.Open(i)) std::printf("  ..");
            else std::printf("%4d", static_cast<int>(std::lround(std::min(100.0f * Luma({v.r[i * 4], v.g[i * 4], v.b[i * 4]}), 9999.0f))));
        }
        std::printf("\n");
    }

    // The faces, biggest first.
    struct Face {
        size_t box;
        int    face, texels;
    };
    std::vector<Face> faces;
    for (size_t box = 0; box * 6 + 5 < lm.charts.size(); ++box) {
        for (int face = 0; face < 6; ++face) {
            const Lightmap::Chart& c = lm.charts[box * 6 + static_cast<size_t>(face)];
            if (c.w > 0 && (only < 0 || only == face)) faces.push_back({box, face, c.w * c.h});
        }
    }
    std::sort(faces.begin(), faces.end(), [](const Face& a, const Face& b) { return a.texels > b.texels; });
    if (!all && faces.size() > 8) faces.resize(8);
    const char* names[6] = {"-x", "+x", "-y", "+y", "-z", "+z"};
    for (const Face& f : faces) {
        const Lightmap::Chart& c  = lm.charts[f.box * 6 + static_cast<size_t>(f.face)];
        const LevelBox&        lb = level.boxes[f.box];
        const int              axis = f.face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
        glm::vec3              ln(0.0f);
        ln[axis] = f.face & 1 ? 1.0f : -1.0f;
        const glm::vec3 centre = lb.center + lb.rot * (ln * lb.half[axis]);
        float           lowest = 1e30f, highest = 0.0f;
        glm::vec3       sum(0.0f);
        for (int j = 0; j < c.h; ++j) {
            for (int i = 0; i < c.w; ++i) {
                const float*    t = &lm.rgb[(static_cast<size_t>(c.y + j) * static_cast<size_t>(lm.width) + static_cast<size_t>(c.x + i)) * 3];
                const glm::vec3 e(t[0], t[1], t[2]);
                lowest  = std::min(lowest, Luma(e));
                highest = std::max(highest, Luma(e));
                sum += e;
            }
        }
        const glm::vec3 mean = sum / static_cast<float>(c.w * c.h);
        float           median, high;
        LightmapNoise(lm, c, median, high);
        const float top = std::max(mean.r, std::max(mean.g, std::max(mean.b, 1e-6f)));
        std::printf("## face %s of box %zu at (%.2f, %.2f, %.2f), %.2f x %.2f m, %dx%d texels: darkest %.4f mean %.4f brightest %.4f | noise %.1f%% (9 in 10 under %.1f%%) | colour %.2f %.2f %.2f\n",
                    names[f.face], f.box, centre.x - marker->pos.x, centre.y - marker->pos.y, centre.z - marker->pos.z, 2.0f * lb.half[u], 2.0f * lb.half[w], c.w, c.h, lowest, Luma(mean), highest,
                    100.0f * median, 100.0f * high, mean.r / top, mean.g / top, mean.b / top);
        // The grid: the first of the face's two axes across, the second down (luma x 100).
        const int step = std::max(1, (c.w + 31) / 32), stepJ = std::max(1, (c.h + 23) / 24);
        const char axes[3] = {'x', 'y', 'z'};
        std::printf("##   %c across, %c down, every %d and %d texels (luma x 100):\n", axes[u], axes[w], step, stepJ);
        for (int j = c.h - 1; j >= 0; j -= stepJ) {
            std::printf("##   ");
            for (int i = 0; i < c.w; i += step) {
                const float* t = &lm.rgb[(static_cast<size_t>(c.y + j) * static_cast<size_t>(lm.width) + static_cast<size_t>(c.x + i)) * 3];
                std::printf("%4d", static_cast<int>(std::lround(std::min(100.0f * Luma({t[0], t[1], t[2]}), 9999.0f))));
            }
            std::printf("\n");
        }
    }
    return 0;
}
