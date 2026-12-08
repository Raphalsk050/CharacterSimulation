//   loco_tests light <marker> [-y m] [-face +x|-x|+y|-y|+z|-z] [-box n] [-rays n] [-texel m] [-refine k] [-part 1|2] [-all]
//   loco_tests light <marker> -compare k [-texel m] [-rays n] [-part 1|2]
//       The baked light of the room round a marker, as numbers: the probes at one height (a grid,
//       x across, z down) and each big face's lightmap (floor, ceiling, walls) as a grid, with
//       what tells a good bake from a bad one: the darkest, the mean and the brightest texel, how
//       much a texel differs from its neighbours (noise: a few percent at most where light is
//       even), and the light's colour. Numbers are irradiance: 3.14 is a white wall as bright as
//       a sky of 1. The room is the zone's reflection box the marker stands in (else 3 m round it).
//       -y: the probes' height above the marker (1.5). -face: only faces looking that way.
//       -all: every face with a chart, not the eight biggest. -box: that box's faces only.
//       -refine: texels split k x k round detail (LightmapPlace::refine). -part: the map holds
//       what glows alone (1) or the bounce alone (2).
//       -compare: the map split k x k against the map baked k times finer everywhere and the
//       map at the texel alone: how far each reads from the finer one, the faces off the most,
//       and the time each took.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "LightCompare.h"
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

MapOff LightmapOff(const Level& level, const Lightmap& map, const Lightmap& whole, const glm::vec3& lo, const glm::vec3& hi) {
    MapOff out;
    std::vector<size_t> solid;
    for (size_t bi = 0; bi < level.boxes.size(); ++bi) {
        const LevelBox& lb = level.boxes[bi];
        if (!lb.visible || lb.walkway || lb.shape != BoxShape::Box) continue;
        const float r = glm::length(lb.half);
        if (lb.center.x + r < lo.x - 0.5f || lb.center.y + r < lo.y - 0.5f || lb.center.z + r < lo.z - 0.5f || lb.center.x - r > hi.x + 0.5f || lb.center.y - r > hi.y + 0.5f ||
            lb.center.z - r > hi.z + 0.5f)
            continue;
        solid.push_back(bi);
    }
    const auto hidden = [&](size_t box, int face, int i, int j, int w, int h) {
        const LevelBox& lb   = level.boxes[box];
        const int       axis = face / 2, u = (axis + 1) % 3, v = (axis + 2) % 3;
        glm::vec3       l(0.0f);
        l[axis]           = (face & 1 ? 1.0f : -1.0f) * (lb.half[axis] + 0.01f);
        l[u]              = -lb.half[u] + 2.0f * lb.half[u] * (static_cast<float>(i) + 0.5f) / static_cast<float>(w);
        l[v]              = -lb.half[v] + 2.0f * lb.half[v] * (static_cast<float>(j) + 0.5f) / static_cast<float>(h);
        const glm::vec3 p = lb.center + lb.rot * l;
        for (const size_t other : solid) {
            if (other == box) continue;
            const LevelBox& ob = level.boxes[other];
            const glm::vec3 q  = glm::abs(glm::conjugate(ob.rot) * (p - ob.center));
            if (q.x < ob.half.x && q.y < ob.half.y && q.z < ob.half.z) return true;
        }
        return false;
    };
    std::vector<float> offs;
    double             sumOff = 0.0, sumLight = 0.0;
    for (size_t box = 0; box * 6 + 5 < whole.charts.size() && box * 6 + 5 < map.charts.size(); ++box) {
        for (int face = 0; face < 6; ++face) {
            const Lightmap::Chart& c  = whole.charts[box * 6 + static_cast<size_t>(face)];
            const Lightmap::Chart& mc = map.charts[box * 6 + static_cast<size_t>(face)];
            if (c.w <= 0 || mc.w <= 0) continue;
            MapOff::Face       fo{box, face, c.w, c.h, mc.w, mc.h, 0, 0.0, 0.0, 0.0};
            std::vector<float> truths, gots;
            std::vector<size_t> where;
            for (int j = 0; j < c.h; ++j) {
                for (int i = 0; i < c.w; ++i) {
                    if (hidden(box, face, i, j, c.w, c.h)) {
                        ++out.hidden;
                        continue;
                    }
                    const float* t     = &whole.rgb[(static_cast<size_t>(c.y + j) * static_cast<size_t>(whole.width) + static_cast<size_t>(c.x + i)) * 3];
                    const float  truth = Luma({t[0], t[1], t[2]});
                    const float  got   = Luma(map.At(box, face, (static_cast<float>(i) + 0.5f) / static_cast<float>(c.w), (static_cast<float>(j) + 0.5f) / static_cast<float>(c.h)));
                    truths.push_back(truth);
                    gots.push_back(got);
                    where.push_back(static_cast<size_t>(j * c.w + i));
                    fo.light += truth;
                    fo.got += got;
                    fo.off += std::abs(got - truth);
                    ++fo.count;
                }
            }
            if (truths.empty()) continue;
            const float mean = static_cast<float>(fo.light / static_cast<double>(truths.size()));
            for (size_t q = 0; q < truths.size(); ++q) {
                const float off = std::abs(gots[q] - truths[q]) / std::max(truths[q], std::max(0.25f * mean, 1e-3f));
                if (offs.empty() || off > 0.01f * out.worst) {
                    out.worst = 100.0f * off, out.worstBox = box, out.worstFace = face, out.worstGot = gots[q], out.worstTruth = truths[q];
                    out.worstI = static_cast<int>(where[q] % static_cast<size_t>(c.w)), out.worstJ = static_cast<int>(where[q] / static_cast<size_t>(c.w));
                }
                offs.push_back(off);
            }
            sumOff += fo.off;
            sumLight += fo.light;
            out.faces.push_back(fo);
        }
    }
    if (offs.empty()) return out;
    std::sort(offs.begin(), offs.end());
    const auto at = [&](float q) { return 100.0f * offs[std::min(offs.size() - 1, static_cast<size_t>(q * static_cast<float>(offs.size())))]; };
    out.texels     = static_cast<int>(offs.size());
    out.mean       = static_cast<float>(100.0 * sumOff / std::max(sumLight, 1e-9));
    out.half       = at(0.5f);
    out.nine       = at(0.9f);
    out.ninetyNine = at(0.99f);
    std::sort(out.faces.begin(), out.faces.end(), [](const MapOff::Face& a, const MapOff::Face& b) { return a.off > b.off; });
    return out;
}

// The room's map made finer only round its detail (texel t, split k x k) against the whole map
// baked at t / k: how far it reads from the whole map, and how far the map at t alone does, the
// faces off the most, and the time each took.
int CompareFiner(const Level& level, LightmapPlace place, int rays, int k) {
    LightmapPlace fine = place, coarse = place;
    fine.texel         = place.texel / static_cast<float>(k);
    fine.refine        = 1;
    coarse.refine      = 1;
    place.refine       = k;
    const Lightmap split = BakeLightmap(level, {place}, rays);
    const Lightmap plain = BakeLightmap(level, {coarse}, rays);
    const Lightmap whole = BakeLightmap(level, {fine}, rays);
    std::printf("## split: texel %.3f m split %d x %d where there is detail: %dx%d map, %d faces split, %d small texels (%d worked out again), %.3f s\n", place.texel, k, k, split.width,
                split.height, split.fineFaces, split.fineTexels, split.fineWorked, split.seconds);
    std::printf("## plain: texel %.3f m: %dx%d map, %d texels, %.3f s\n", place.texel, plain.width, plain.height, plain.texels, plain.seconds);
    std::printf("## whole: texel %.4f m everywhere: %dx%d map, %d texels, %.3f s\n", fine.texel, whole.width, whole.height, whole.texels, whole.seconds);
    const char* names[6] = {"-x", "+x", "-y", "+y", "-z", "+z"};
    for (const auto& [m, name] : {std::pair<const Lightmap*, const char*>{&split, "split"}, {&plain, "plain"}}) {
        const MapOff off = LightmapOff(level, *m, whole, place.lo, place.hi);
        if (off.mean < 0.0f) {
            std::printf("## FAIL nothing to compare (%s)\n", name);
            return 1;
        }
        std::printf("## off, the %s map from the whole (%d texels, %d in something left out): mean %.2f%% of the light; small texels: half under %.2f%%, 9 in 10 under %.2f%%, 99 in 100 under %.2f%%, worst %.1f%%\n",
                    name, off.texels, off.hidden, off.mean, off.half, off.nine, off.ninetyNine, off.worst);
        std::printf("## worst: box %zu face %d texel %d,%d: %.4f against %.4f\n", off.worstBox, off.worstFace, off.worstI, off.worstJ, off.worstGot, off.worstTruth);
        double all = 0.0;
        for (const MapOff::Face& fo : off.faces) all += fo.off;
        for (size_t q = 0; q < off.faces.size() && q < 5; ++q) {
            const MapOff::Face& fo = off.faces[q];
            const LevelBox&     lb = level.boxes[fo.box];
            const double        n  = static_cast<double>(std::max(fo.count, 1));
            std::printf("## %s face: box %zu %s at %.2f %.2f %.2f, half %.2f %.2f %.2f: %dx%d (this map %dx%d), mean %.4f against %.4f, %.1f%% of all that is off\n", name, fo.box,
                        names[fo.face], lb.center.x, lb.center.y, lb.center.z, lb.half.x, lb.half.y, lb.half.z, fo.w, fo.h, fo.mw, fo.mh, fo.got / n, fo.light / n,
                        100.0 * fo.off / std::max(all, 1e-9));
        }
    }
    return 0;
}

int RunLightTool(int argc, char** argv) {
    if (argc < 3) {
        std::puts("usage: loco_tests light <marker> [-y m] [-face +x|-x|+y|-y|+z|-z] [-rays n] [-texel m] [-refine k] [-compare k] [-part 1|2] [-box n] [-all] [-truth paths] [-devices]");
        return 1;
    }
    float       height = 1.5f, texel = 0.0f;
    int         rays = 64, only = -1, refine = 1, compare = 0, part = 0, onlyBox = -1, truth = 0;
    bool        all = false, devices = false;
    for (int i = 3; i < argc; ++i) {
        if (std::strcmp(argv[i], "-y") == 0 && i + 1 < argc) height = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-rays") == 0 && i + 1 < argc) rays = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-texel") == 0 && i + 1 < argc) texel = static_cast<float>(std::atof(argv[++i]));
        else if (std::strcmp(argv[i], "-all") == 0) all = true;
        else if (std::strcmp(argv[i], "-devices") == 0) devices = true;
        else if (std::strcmp(argv[i], "-refine") == 0 && i + 1 < argc) refine = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-compare") == 0 && i + 1 < argc) compare = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-part") == 0 && i + 1 < argc) part = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-truth") == 0 && i + 1 < argc) truth = std::atoi(argv[++i]);
        else if (std::strcmp(argv[i], "-box") == 0 && i + 1 < argc) onlyBox = std::atoi(argv[++i]);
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
    place.refine = refine;
    place.part   = part;
    if (compare > 1) return CompareFiner(level, place, rays, compare);
    if (devices) {
        // The place baked on the processor and on the card: where the two differ most, texel by
        // texel (as a share of the larger, no less than a quarter of the map's mean).
        SetLightmapDevice("cpu");
        const Lightmap cpu = BakeLightmap(level, {place}, rays);
        SetLightmapDevice("vulkan");
        const Lightmap gpu = BakeLightmap(level, {place}, rays);
        SetLightmapDevice("");
        std::printf("## devices: processor %dx%d %.3f s, card (%s) %dx%d %.3f s\n", cpu.width, cpu.height, cpu.seconds, gpu.device.c_str(), gpu.width, gpu.height, gpu.seconds);
        if (cpu.width != gpu.width || cpu.height != gpu.height) return 1;
        double mean = 0.0;
        for (size_t i = 0; i < cpu.rgb.size(); i += 3) mean += Luma({cpu.rgb[i], cpu.rgb[i + 1], cpu.rgb[i + 2]});
        mean /= static_cast<double>(cpu.rgb.size() / 3);
        struct Off {
            float  off, a, b;
            size_t box;
            int    face, i, j;
        };
        std::vector<Off> offs;
        const char*      names[6] = {"-x", "+x", "-y", "+y", "-z", "+z"};
        for (size_t box = 0; box * 6 + 5 < cpu.charts.size(); ++box) {
            for (int face = 0; face < 6; ++face) {
                const Lightmap::Chart& c = cpu.charts[box * 6 + static_cast<size_t>(face)];
                for (int j = 0; j < c.h; ++j) {
                    for (int i = 0; i < c.w; ++i) {
                        const size_t at = (static_cast<size_t>(c.y + j) * static_cast<size_t>(cpu.width) + static_cast<size_t>(c.x + i)) * 3;
                        const float  a  = Luma({cpu.rgb[at], cpu.rgb[at + 1], cpu.rgb[at + 2]}), b = Luma({gpu.rgb[at], gpu.rgb[at + 1], gpu.rgb[at + 2]});
                        offs.push_back({std::abs(a - b) / std::max({a, b, 0.25f * static_cast<float>(mean)}), a, b, box, face, i, j});
                    }
                }
            }
        }
        std::sort(offs.begin(), offs.end(), [](const Off& x, const Off& y) { return x.off > y.off; });
        for (size_t k = 0; k < offs.size() && k < 16; ++k) {
            const Off&             o  = offs[k];
            const Lightmap::Chart& c  = cpu.charts[o.box * 6 + static_cast<size_t>(o.face)];
            const LevelBox&        lb = level.boxes[o.box];
            const int              axis = o.face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
            glm::vec3              l(0.0f);
            l[axis] = (o.face & 1 ? 1.0f : -1.0f) * lb.half[axis];
            l[u]    = -lb.half[u] + 2.0f * lb.half[u] * (static_cast<float>(o.i) + 0.5f) / static_cast<float>(c.w);
            l[w]    = -lb.half[w] + 2.0f * lb.half[w] * (static_cast<float>(o.j) + 0.5f) / static_cast<float>(c.h);
            const glm::vec3 p = lb.center + lb.rot * l;
            std::printf("##   %.0f%% box %zu %s texel %d,%d of %dx%d at (%.3f, %.3f, %.3f): processor %.4f card %.4f\n", 100.0f * o.off, o.box, names[o.face], o.i, o.j, c.w, c.h, p.x, p.y, p.z, o.a, o.b);
        }
        return 0;
    }
    const Lightmap lm = BakeLightmap(level, {place}, rays);
    std::printf("## light %s (%s): x %.2f..%.2f, y %.2f..%.2f, z %.2f..%.2f\n", argv[2], zone->name.c_str(), lo.x, hi.x, lo.y, hi.y, lo.z, hi.z);
    std::printf("## probes %dx%dx%d, %d open, %d inside something, %.3f s | lightmap %dx%d, %d texels (%d unseen), %zuk rays, %.3f s\n", v.nx, v.ny, v.nz, v.open, v.buried, v.seconds, lm.width,
                lm.height, lm.texels, lm.unseen, lm.rays / 1000, lm.seconds);
    if (lm.fineFaces > 0)
        std::printf("## finer: %d faces split %d x %d, %d small texels, %d of them worked out again\n", lm.fineFaces, refine, refine, lm.fineTexels, lm.fineWorked);
    std::printf("## baked on: %s\n", lm.device.c_str());
    std::printf("## lightmap time over its threads: which patches light a face %.2f s, what glows and the lit faces %.2f s, the sky through the holes %.2f s, the bounce %.2f s, the rest %.2f s\n",
                lm.lightersSeconds, lm.glowSeconds, lm.skySeconds, lm.bounceSeconds, lm.restSeconds);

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
            if (c.w > 0 && (only < 0 || only == face) && (onlyBox < 0 || static_cast<size_t>(onlyBox) == box)) faces.push_back({box, face, c.w * c.h});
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
    // Against the reference path tracer (LightReference::Indirect, 12 surfaces a path, as the card's): the light
    // of each face at a 4 x 4 spread of its points, baked and true (all but the sun's and the
    // lamps' own rays on the point, which the map does not hold either).
    if (truth > 0 && part == 0) {
        const LightReference ref(level, sun, sky);
        double               bakedAll = 0.0, trueAll = 0.0;
        std::vector<float>   ratios;
        for (const Face& f : faces) {
            const LevelBox& lb   = level.boxes[f.box];
            const int       axis = f.face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
            glm::vec3       ln(0.0f);
            ln[axis]          = f.face & 1 ? 1.0f : -1.0f;
            const glm::vec3 n = lb.rot * ln;
            double          bakedSum = 0.0, trueSum = 0.0;
            int             points = 0;
            for (int a = 0; a < 4; ++a) {
                for (int b = 0; b < 4; ++b) {
                    const float fa = (static_cast<float>(a) + 0.5f) / 4.0f, fb = (static_cast<float>(b) + 0.5f) / 4.0f;
                    glm::vec3   l = ln * lb.half[axis];
                    l[u]          = (2.0f * fa - 1.0f) * lb.half[u];
                    l[w]          = (2.0f * fb - 1.0f) * lb.half[w];
                    const glm::vec3 p = lb.center + lb.rot * l;
                    if (ref.Inside(p + n * 0.02f)) continue;
                    const float baked = Luma(lm.At(f.box, f.face, fa, fb));
                    const float want  = Luma(ref.Indirect(p, n, truth, 12, static_cast<uint32_t>(f.box * 97 + static_cast<size_t>(a * 4 + b))));
                    bakedSum += baked, trueSum += want, ++points;
                    if (want > 0.02f) ratios.push_back(baked / want);
                }
            }
            bakedAll += bakedSum, trueAll += trueSum;
            if (points > 0)
                std::printf("## truth face %s of box %zu: baked %.4f, true %.4f (mean luma of %d points): %.2f of it\n", names[f.face], f.box, bakedSum / points, trueSum / points, points,
                            trueSum > 0.0 ? bakedSum / trueSum : 0.0);
        }
        std::sort(ratios.begin(), ratios.end());
        if (!ratios.empty())
            std::printf("## truth: baked %.2f of the true light over the faces; point by point %.2f (1 in 10 under), %.2f (half), %.2f (9 in 10 under)\n",
                        trueAll > 0.0 ? bakedAll / trueAll : 0.0, ratios[ratios.size() / 10], ratios[ratios.size() / 2], ratios[ratios.size() * 9 / 10]);
    }
    return 0;
}
