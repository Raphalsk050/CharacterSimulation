// The baked light (world/LightBake.h), by numbers: the probes of the flat hold more light where
// more gets in (the balcony, then by the glass, then the middle of the room, then the hall), none
// leaks in through a wall, lamps light a room with no sky, and the bake is quick and the same
// every time.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include "LightCompare.h"
#include "TestKit.h"
#include "world/Level.h"
#include "world/LightBake.h"
#include "engine/renderer/IBLProcessor.h"

using namespace kit;

BakeSun AppSun(const LevelZone& z);  // (LightTool.cpp: the sun and the sky as the app has them)
BakeSky AppSky(const LevelZone& z);
void    LightmapNoise(const Lightmap& lm, const Lightmap::Chart& c, float& median, float& high);
void    LightWorld(Simulation& sim, Report& r);  // (ScenariosLightWorld.cpp: the world volume in the city)

namespace {

float Luma(const glm::vec3& c) { return glm::dot(c, glm::vec3(0.2126f, 0.7152f, 0.0722f)); }

void LightBake(Simulation& sim, Report& r) {
    const Level&     level = sim.GetLevel();
    const LevelZone* flat  = nullptr;
    const LevelZone* yard  = nullptr;
    for (const LevelZone& z : level.zones) {
        if (z.name == "apartment") flat = &z;
        if (z.name == "night_yard") yard = &z;
    }
    r.True("the flat and the yard ask for baked light", flat && yard && flat->probeSpacing.x > 0.0f && yard->probeSpacing.x > 0.0f);
    if (!flat || !yard) return;
    const glm::vec3 O{kApartmentX, kApartmentFloor, 0.0f};

    BakeSun sun;
    sun.toSun     = glm::normalize(glm::vec3(0.3f, 0.74f, 0.6f));  // high, over the sea: in through the glass
    sun.color     = {1.0f, 0.93f, 0.82f};
    sun.intensity = 3.6f;
    BakeSky sky;
    sky.scale = flat->skyLight;
    BakeOptions options;
    options.spacing = flat->probeSpacing;

    // The sky worked out from the air: blue overhead and pale at the horizon, brighter round the
    // sun than away from it, and as much light on level ground as the three colours it stands for.
    {
        r.prefix = "sky from the air";
        BakeSky plain, air;
        plain.scale = air.scale = 1.0f;
        const glm::vec3 toSun = glm::normalize(glm::vec3(0.412f, 0.743f, -0.527f));
        air.Physical(toSun);
        const auto luma = [](const glm::vec3& c) { return 0.2126f * c.r + 0.7152f * c.g + 0.0722f * c.b; };
        const glm::vec3 up = air.Radiance({0.0f, 1.0f, 0.0f}), level = air.Radiance(glm::normalize(glm::vec3(-0.41f, 0.03f, 0.53f)));
        r.Min("overhead: blue over red", up.b / std::max(up.r, 1e-6f), 2.0f);
        r.Min("the horizon away from the sun: brighter than overhead", luma(level) / std::max(luma(up), 1e-6f), 1.2f);
        r.Max("... and paler (blue over red)", level.b / std::max(level.r, 1e-6f), up.b / std::max(up.r, 1e-6f) * 0.75f);
        const glm::vec3 nearSun = air.Radiance(glm::normalize(toSun + glm::vec3(0.0f, 0.12f, 0.0f)));
        const glm::vec3 across  = air.Radiance(glm::normalize(glm::vec3(-toSun.x, toSun.y, -toSun.z)));
        r.Min("round the sun: brighter than across the sky", luma(nearSun) / std::max(luma(across), 1e-6f), 1.5f);
        double lit[2] = {0.0, 0.0};
        float  least  = 1e9f;
        for (int i = 0; i < 4000; ++i) {
            const float     y = (static_cast<float>(i) + 0.5f) / 4000.0f, phi = 2.39996323f * static_cast<float>(i), q = std::sqrt(1.0f - y * y);
            const glm::vec3 d(q * std::cos(phi), y, q * std::sin(phi));
            lit[0] += static_cast<double>(luma(plain.Radiance(d)) * y);
            lit[1] += static_cast<double>(luma(air.Radiance(d)) * y);
            const glm::vec3 c = air.Radiance(d);
            least             = std::min(least, std::min(c.r, std::min(c.g, c.b)));
        }
        r.Near("light on level ground, over the three colours'", static_cast<float>(lit[1] / lit[0]), 1.0f, 0.03f);
        r.Min("no direction dark or negative", least, 1e-4f);
    }

    // What a sky gives a body (the nine numbers the characters' shader adds up): as much whichever
    // way a standing surface faces under a sky that is the same all round (it once depended on the
    // heading: a back turned one way along z went black), more facing up than level, least down.
    {
        r.prefix = "sky light on a body";
        const int          w = 256, h = 128;
        std::vector<float> even(static_cast<size_t>(w) * h * 3, 1.0f), half(static_cast<size_t>(w) * h * 3);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const float up = PanoramaDirection(x, y, w, h).y > 0.0f ? 1.0f : 0.05f;  // bright above the horizon, a dark ground
                for (int c = 0; c < 3; ++c) half[(static_cast<size_t>(y) * w + x) * 3 + c] = up;
            }
        }
        glm::vec3 nine[9];
        SkyIrradiance(even.data(), w, h, 3, 1, 8.0f, nine);
        float least = 1e9f, most = 0.0f;
        for (const glm::vec3& n : {glm::vec3(0, 1, 0), glm::vec3(0, -1, 0), glm::vec3(1, 0, 0), glm::vec3(-1, 0, 0), glm::vec3(0, 0, 1), glm::vec3(0, 0, -1), glm::normalize(glm::vec3(1, 1, 1))}) {
            least = std::min(least, SkyIrradianceAt(nine, n).g), most = std::max(most, SkyIrradianceAt(nine, n).g);
        }
        r.Near("an even sky of 1: pi on every face (least)", least, 3.14159f, 0.03f);
        r.Near("... (most)", most, 3.14159f, 0.03f);
        SkyIrradiance(half.data(), w, h, 3, 1, 8.0f, nine);
        const float up = SkyIrradianceAt(nine, {0, 1, 0}).g, down = SkyIrradianceAt(nine, {0, -1, 0}).g;
        float sideLeast = 1e9f, sideMost = 0.0f;
        for (const glm::vec3& n : {glm::vec3(1, 0, 0), glm::vec3(-1, 0, 0), glm::vec3(0, 0, 1), glm::vec3(0, 0, -1), glm::normalize(glm::vec3(1, 0, 1))}) {
            sideLeast = std::min(sideLeast, SkyIrradianceAt(nine, n).g), sideMost = std::max(sideMost, SkyIrradianceAt(nine, n).g);
        }
        r.Near("a bright sky over a dark ground: facing up, nearly all of it (pi)", up, 3.14159f, 0.25f);
        r.Near("... standing faces: the same whichever way they look (most over least)", sideMost / std::max(sideLeast, 1e-4f), 1.0f, 0.02f);
        r.Near("... and half of it (pi / 2, a little more for the ground)", sideLeast, 1.65f, 0.15f);
        r.Max("... facing down: little", down, 0.45f);
    }

    r.prefix = "flat by day";
    const ProbeVolume v = BakeProbes(level, flat->probeMin, flat->probeMax, sun, sky, options);
    r.Max("the bake takes (s)", v.seconds, 3.0f, "s");
    r.Min("probes in the open", static_cast<float>(v.open), 500.0f);
    r.Min("probes inside walls and furniture, filled from their neighbours", static_cast<float>(v.buried), 100.0f);
    const float balcony = Luma(v.Ambient(O + glm::vec3(2.1f, 1.2f, 7.6f)));
    const float glass   = Luma(v.Ambient(O + glm::vec3(2.1f, 1.2f, 6.2f)));
    const float middle  = Luma(v.Ambient(O + glm::vec3(3.0f, 1.2f, 3.4f)));
    const float hall    = Luma(v.Ambient(O + glm::vec3(6.3f, 1.2f, -3.0f)));
    r.Info("light from all round on the balcony", balcony);
    r.Info("... by the glass, inside", glass);
    r.Info("... in the middle of the room", middle);
    r.Info("... at the end of the hall", hall);
    r.Info("... under the open sky (the reference)", v.skyRef);
    r.True("more light the nearer the sky: balcony > by the glass > middle > hall", balcony > glass && glass > middle && middle > hall);
    r.Min("the hall is not black (some light reaches it)", hall, 0.004f);
    // (The middle of the room can hold as much as the open sky does: the sun on a pale floor by
    // the glass throws a lot of light back up. Deep in the hall, with no window, much less.)
    r.Max("deep in the hall there is a part of the balcony's light (hall / balcony)", hall / balcony, 0.6f);
    r.Min("the balcony holds most of it (balcony / open sky)", balcony / v.skyRef, 0.45f);
    // Inside the neighbours' solid flats the probes are filled from the room: nothing bright
    // waits behind a wall to leak through it.
    const float behind = Luma(v.Ambient(O + glm::vec3(2.0f, 1.2f, -0.25f)));
    r.Max("behind the back wall: no brighter than by the glass (no sky leaking in)", behind, glass);
    // A floor in the sun bounces light up: under the ceiling by the glass the light leans upwards
    // less than it does on the open balcony, but the floor's side of it is not nothing.
    const glm::vec3 up = v.Irradiance(O + glm::vec3(2.1f, 1.0f, 6.2f), kUp, 0.0f), down = v.Irradiance(O + glm::vec3(2.1f, 1.0f, 6.2f), -kUp, 0.0f);
    r.Min("light arriving from below by the glass (the floor's bounce), as a share of from above", Luma(down) / std::max(Luma(up), 1e-6f), 0.05f);

    const ProbeVolume again = BakeProbes(level, flat->probeMin, flat->probeMax, sun, sky, options);
    float diff = 0.0f;
    for (size_t i = 0; i < v.r.size() && i < again.r.size(); ++i) diff = std::max(diff, std::abs(v.r[i] - again.r[i]));
    r.Max("baked again: the same (largest difference)", diff, 1e-6f);

    r.prefix = "flat, lamps alone";
    BakeSun none;
    BakeSky dark;
    dark.scale = 0.0f;
    const ProbeVolume lamps = BakeProbes(level, flat->probeMin, flat->probeMax, none, dark, options);
    const float table = Luma(lamps.Ambient(O + glm::vec3(4.4f, 1.0f, 1.75f)));
    const float out   = Luma(lamps.Ambient(O + glm::vec3(2.1f, 1.2f, 7.9f)));
    r.Min("no sun, no sky: by the dining table the lamps' light is there", table, 0.01f);
    r.True("... and more than out on the balcony, where there is no lamp", table > out);

    r.prefix = "yard by night";
    BakeSun moon;
    moon.toSun     = sun.toSun;
    moon.color     = {0.55f, 0.66f, 1.0f};
    moon.intensity = 0.12f;
    BakeSky night;
    night.scale = yard->skyLight;
    BakeOptions coarse;
    coarse.spacing = yard->probeSpacing;
    coarse.rays    = 64;
    const ProbeVolume n = BakeProbes(level, yard->probeMin, yard->probeMax, moon, night, coarse);
    const glm::vec3   Y{kNightYardX, 0.0f, kNightYardZ};
    r.Max("the bake takes (s)", n.seconds, 3.0f, "s");
    const float lamp = Luma(n.Ambient(Y + glm::vec3(8.3f, 1.2f, 14.5f))), corner = Luma(n.Ambient(Y + glm::vec3(30.0f, 1.2f, 58.0f)));
    r.Info("light from all round under a lamp post", lamp);
    r.Info("... in a far corner", corner);
    r.Min("under a lamp post there is several times the light of a far corner (ratio)", lamp / std::max(corner, 1e-6f), 3.0f);
    r.prefix.clear();
}

// The bake's test rooms (world/Level.cpp, AddBakeLab), by numbers: each room is baked by itself, as
// loco_tests light does it, and what its light must be is checked.

struct BakedRoom {
    glm::vec3     lo{0.0f}, hi{0.0f};  // the room, inside
    ProbeVolume   probes;
    Lightmap      map;
    LightmapPlace place;  // as baked (its probes: set it to &probes again where it is used)
    bool          found = false;
};

BakedRoom BakeRoom(const Level& level, const char* marker, int refine = 1) {
    BakedRoom            out;
    const Level::Marker* m = level.FindMarker(marker);
    if (!m) return out;
    const glm::vec3  at   = m->pos + glm::vec3(0.0f, 1.0f, 0.0f);
    const LevelZone* zone = level.ZoneAt(at);
    if (!zone) return out;
    for (const LevelReflection& r : zone->reflections) {
        if (at.x >= r.min.x && at.x <= r.max.x && at.y >= r.min.y && at.y <= r.max.y && at.z >= r.min.z && at.z <= r.max.z) out.lo = r.min, out.hi = r.max, out.found = true;
    }
    if (!out.found) return out;
    const glm::vec3 lo = glm::max(out.lo - glm::vec3(0.6f, 0.0f, 0.6f), zone->probeMin), hi = glm::min(out.hi + glm::vec3(0.6f, 0.3f, 0.6f), zone->probeMax);
    BakeOptions     options;
    options.spacing = zone->probeSpacing;
    out.probes      = BakeProbes(level, lo, hi, AppSun(*zone), AppSky(*zone), options);
    LightmapPlace place;
    place.lo = lo, place.hi = hi;
    place.texel  = zone->lightTexel;
    place.sun    = AppSun(*zone);
    place.sky    = AppSky(*zone);
    place.probes = &out.probes;
    place.rooms.push_back({out.lo, out.hi});
    place.refine = refine;
    out.map      = BakeLightmap(level, {place});
    out.place    = place;
    return out;
}

// The baked light at a point of a wall, a floor or a ceiling (the face it lies on, facing n).
glm::vec3 LightAt(const Level& level, const Lightmap& lm, const glm::vec3& p, const glm::vec3& n) {
    for (size_t box = 0; box * 6 + 5 < lm.charts.size(); ++box) {
        const LevelBox& lb = level.boxes[box];
        const glm::vec3 l  = glm::conjugate(lb.rot) * (p - lb.center), ln = glm::conjugate(lb.rot) * n;
        for (int face = 0; face < 6; ++face) {
            if (lm.charts[box * 6 + static_cast<size_t>(face)].w <= 0) continue;
            const int   axis = face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
            const float side = face & 1 ? 1.0f : -1.0f;
            if (ln[axis] * side < 0.9f || std::abs(l[axis] - side * lb.half[axis]) > 0.01f || std::abs(l[u]) > lb.half[u] || std::abs(l[w]) > lb.half[w]) continue;
            return lm.At(box, face, (l[u] + lb.half[u]) / (2.0f * lb.half[u]), (l[w] + lb.half[w]) / (2.0f * lb.half[w]));
        }
    }
    return glm::vec3(-1.0f);
}

// Every baked face of the room: the brightest texel, the mean, and how uneven the big ones are.
struct RoomLight {
    float brightest = 0.0f, mean = 0.0f, noise = 0.0f, noiseHigh = 0.0f;
    int   faces = 0;
};
RoomLight Measure(const Lightmap& lm) {
    RoomLight out;
    double    sum = 0.0;
    size_t    n   = 0;
    for (const Lightmap::Chart& c : lm.charts) {
        if (c.w <= 0) continue;
        ++out.faces;
        for (int j = 0; j < c.h; ++j) {
            for (int i = 0; i < c.w; ++i) {
                const float* t = &lm.rgb[(static_cast<size_t>(c.y + j) * static_cast<size_t>(lm.width) + static_cast<size_t>(c.x + i)) * 3];
                const float  l = Luma({t[0], t[1], t[2]});
                out.brightest  = std::max(out.brightest, l);
                sum += l;
                ++n;
            }
        }
        if (c.w * c.h >= 400) {
            float median, high;
            LightmapNoise(lm, c, median, high);
            out.noise     = std::max(out.noise, median);
            out.noiseHigh = std::max(out.noiseHigh, high);
        }
    }
    out.mean = n ? static_cast<float>(sum / static_cast<double>(n)) : 0.0f;
    return out;
}

void LightRooms(Simulation& sim, Report& r) {
    const Level&    level = sim.GetLevel();
    const glm::vec3 O{kBakeLabX, 0.0f, kBakeLabZ};
    const float     pitch = 7.0f;

    r.prefix = "noise room";
    {
        const BakedRoom room = BakeRoom(level, "bake_noise");
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        const RoomLight light = Measure(room.map);
        r.Min("baked faces", static_cast<float>(light.faces), 7.0f);
        r.Min("it is lit (mean light on its faces)", light.mean, 0.3f);
        // (Even: a texel within a hundredth of the mean of the four beside it. An eye tells two
        // greys apart from about one or two parts in a hundred.)
        r.Max("a texel differs from the four beside it by (the worst big face's middle texel)", light.noise, 0.01f);
        r.Max("... nine texels in ten by less than", light.noiseHigh, 0.03f);
        // The light by the formula: a panel 0.4 m square glowing 38 (luma), 3 m over the floor,
        // puts 38 x 0.16 / 9 = 0.68 on the floor under it. The bake holds that and the bounce.
        const glm::vec3 c     = 0.5f * (room.lo + room.hi);
        const float     under = Luma(LightAt(level, room.map, {c.x, room.lo.y, c.z}, kUp)), corner = Luma(LightAt(level, room.map, {room.lo.x + 0.3f, room.lo.y, room.lo.z + 0.3f}, kUp));
        r.Min("under the panel: at least what the panel sends straight down (0.68 by the formula)", under, 0.66f);
        r.Max("... and no more than three times that with the walls' bounce", under, 2.0f);
        r.True("less light in the floor's corner than under the panel", corner < under);
        // Where the pillar meets the floor: the floor 4 cm off each of its corners holds much the
        // light it holds 30 cm off (a pillar takes some of the sky a floor sees, not most of it;
        // a dark blot at its foot is the bake reading the floor under it).
        const float x0 = O.x, px[2] = {x0 + 2.9f, x0 + 3.3f}, pz[2] = {O.z + 0.6f, O.z + 1.0f};
        float       least = 1e9f;
        for (int a = 0; a < 2; ++a) {
            for (int b = 0; b < 2; ++b) {
                const glm::vec3 out(a == 0 ? -1.0f : 1.0f, 0.0f, b == 0 ? -1.0f : 1.0f);
                const float     at   = Luma(LightAt(level, room.map, glm::vec3(px[a], room.lo.y, pz[b]) + out * 0.04f, kUp));
                const float     away = Luma(LightAt(level, room.map, glm::vec3(px[a], room.lo.y, pz[b]) + out * 0.30f, kUp));
                least = std::min(least, at / std::max(away, 1e-6f));
            }
        }
        r.Min("the floor at the pillar's foot, as a share of the floor 30 cm off (the least of its four corners)", least, 0.6f);
    }

    // A body next to a wall: the side of it that faces the wall is lit by that wall, which the
    // lamp lights. Read as the game's shaders read the probes for a body (kProbeSurfaceOffset off
    // its surface), from a hand's width off each wall to the middle of the room, at head height:
    // never much less than the light from all round there. (Read 30 cm off the surface, as it
    // was, the point fell behind the wall, no probe saw it, and the head came out black in blotches.)
    r.prefix = "mirror room";
    {
        const BakedRoom room = BakeRoom(level, "bake_mirror");
        r.True("the room is there and bakes", room.found && !room.probes.Empty());
        const glm::vec3 c = 0.5f * (room.lo + room.hi);
        float           least = 1e9f, leastAt = 0.0f, old = 1e9f;
        int             read = 0;
        for (int wall = 0; wall < 4; ++wall) {
            const glm::vec3 to(wall == 0 ? -1.0f : wall == 1 ? 1.0f : 0.0f, 0.0f, wall == 2 ? -1.0f : wall == 3 ? 1.0f : 0.0f);
            const float     half = wall < 2 ? 0.5f * (room.hi.x - room.lo.x) : 0.5f * (room.hi.z - room.lo.z);
            for (float off = 0.10f; off <= half; off += 0.05f) {
                for (float side = -0.6f; side <= 0.61f; side += 0.3f) {
                    const glm::vec3 p      = glm::vec3(c.x, room.lo.y + 1.65f, c.z) + to * (half - off) + glm::vec3(to.z, 0.0f, to.x) * side;
                    const float     around = Luma(room.probes.Irradiance(p, glm::vec3(0.0f), 0.0f));
                    if (around < 1e-3f) continue;
                    const float share = Luma(room.probes.Irradiance(p, to, kProbeSurfaceOffset)) / around;
                    if (share < least) least = share, leastAt = off;
                    old = std::min(old, Luma(room.probes.Irradiance(p, to, 0.3f)) / around);
                    ++read;
                }
            }
        }
        r.Min("points read by the walls", static_cast<float>(read), 100.0f);
        r.Min("a body's side facing a wall: its light as a share of the light from all round there (the least)", least, 0.25f);
        r.Max("... that least one, this far off the wall", leastAt, 5.0f, "m");
        r.Max("(read 30 cm off, as it was: the least share, for the record)", old, 10.0f);
    }

    r.prefix = "dark room";
    {
        const BakedRoom room  = BakeRoom(level, "bake_dark");
        const RoomLight light = Measure(room.map);
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        r.Max("no light at all inside, walls 5 cm thin in the sun: the mean on its faces", light.mean, 0.0005f);
        r.Max("... and the brightest texel", light.brightest, 0.02f);
        float inside = 0.0f, outside = 0.0f;
        for (size_t i = 0; i < room.probes.Count(); ++i) {
            if (!room.probes.Open(i)) continue;
            const glm::vec3 p = room.probes.Position(i);
            const float     l = Luma({room.probes.r[i * 4], room.probes.g[i * 4], room.probes.b[i * 4]});
            const bool      in = p.x > room.lo.x && p.x < room.hi.x && p.y > room.lo.y && p.y < room.hi.y && p.z > room.lo.z && p.z < room.hi.z;
            (in ? inside : outside) = std::max(in ? inside : outside, l);
        }
        // No ray sent from inside gets out: from its middle, and from 15 cm off a corner.
        glm::vec3 way(0.0f);
        const int out = RaysEscaping(level, 0.5f * (room.lo + room.hi), 8.0f, 20000, &way) + RaysEscaping(level, room.lo + glm::vec3(0.15f), 8.0f, 20000, &way);
        if (out > 0) std::printf("##   (a ray that gets out goes %.4f %.4f %.4f)\n", way.x, way.y, way.z);
        r.Max("rays that get out of the closed room, of 40000 sent from inside it", static_cast<float>(out), 0.0f);
        // The bake's own reading of the probes all over the room's faces, to 2.5 mm from every
        // edge (a ray that meets a wall beside a corner reads the light there).
        float most = 0.0f;
        for (int face = 0; face < 6; ++face) {
            const int axis = face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
            glm::vec3 n(0.0f);
            n[axis] = face & 1 ? -1.0f : 1.0f;  // into the room
            for (int a = 0; a < 40; ++a) {
                for (int b = 0; b < 40; ++b) {
                    // (closer together towards the edges: 2.5 mm, 1 cm, 2 cm ... from each)
                    const float fa = a < 4 ? 0.0006f * static_cast<float>((a + 1) * (a + 1)) : a >= 36 ? 1.0f - 0.0006f * static_cast<float>((40 - a) * (40 - a)) : (static_cast<float>(a) - 3.5f) / 32.0f;
                    const float fb = b < 4 ? 0.0006f * static_cast<float>((b + 1) * (b + 1)) : b >= 36 ? 1.0f - 0.0006f * static_cast<float>((40 - b) * (40 - b)) : (static_cast<float>(b) - 3.5f) / 32.0f;
                    glm::vec3   p  = room.lo;
                    p[axis] = face & 1 ? room.hi[axis] : room.lo[axis];
                    p[u] += (room.hi[u] - room.lo[u]) * fa;
                    p[w] += (room.hi[w] - room.lo[w]) * fb;
                    most = std::max(most, Luma(BakedIrradiance(level, room.probes, p, n)));
                }
            }
        }
        r.Max("the bake reads no light on any of its faces, to 2.5 mm from every edge (the most)", most, 0.0005f);
        r.Max("the probes inside hold none (the brightest)", inside, 0.002f);
        r.Min("... the probes outside, in the sun, a lot (the brightest)", outside, 0.5f);
        // What a character against a wall would be lit by: read as the picture reads it (each
        // probe counted as far as it is thought to see the point), 5 cm from the walls.
        const glm::vec3 c = 0.5f * (room.lo + room.hi);
        float           worst = 0.0f;
        for (const glm::vec3& at : {glm::vec3(room.lo.x + 0.05f, 1.0f, c.z), glm::vec3(room.hi.x - 0.05f, 1.0f, c.z), glm::vec3(c.x, 1.0f, room.lo.z + 0.05f), glm::vec3(c.x, 1.0f, room.hi.z - 0.05f),
                                    glm::vec3(room.lo.x + 0.1f, 0.3f, room.lo.z + 0.1f), glm::vec3(room.hi.x - 0.1f, 2.7f, room.hi.z - 0.1f), glm::vec3(c.x, room.hi.y - 0.05f, c.z)}) {
            worst = std::max(worst, Luma(room.probes.Ambient({at.x, room.lo.y + at.y - (at.y > 2.9f ? room.lo.y : 0.0f), at.z})));
        }
        r.Info("light on something 5 to 10 cm from its walls and corners (the most)", worst);
        r.Max("... as a share of the light outside", worst / std::max(outside, 1e-6f), 0.03f);
    }

    r.prefix = "window room";
    {
        const BakedRoom room  = BakeRoom(level, "bake_window");
        const RoomLight light = Measure(room.map);
        const glm::vec3 c     = 0.5f * (room.lo + room.hi);
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        const float ceiling = Luma(LightAt(level, room.map, {c.x, room.hi.y, c.z}, -kUp)), floor = Luma(LightAt(level, room.map, {room.lo.x + 0.6f, room.lo.y, c.z}, kUp));
        r.Min("the sun's patch lights the ceiling off the floor (baked light there)", ceiling, 0.03f);
        r.Min("the far end of the floor is lit too", floor, 0.01f);
        r.Max("a texel differs from the four beside it by (the worst big face's middle texel)", light.noise, 0.01f);
    }

    r.prefix = "partition";
    {
        const BakedRoom room = BakeRoom(level, "bake_partition");
        const float     x0   = O.x + 3.0f * pitch;
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        const float lit  = Luma(LightAt(level, room.map, {x0 + 1.0f, 0.0f, O.z}, kUp)), dark = Luma(LightAt(level, room.map, {x0 + 3.0f, 0.0f, O.z}, kUp));
        const float edge = Luma(LightAt(level, room.map, {x0 + 2.06f, 0.0f, O.z}, kUp));
        r.Min("the lamp's side of the floor holds its bounced light", lit, 0.02f);
        r.Max("the other side, behind 4 cm of wall, holds next to none (as a share of it)", dark / std::max(lit, 1e-6f), 0.02f);
        r.Max("... 4 cm from the wall on the dark side too", edge / std::max(lit, 1e-6f), 0.05f);
        const float pl = Luma(room.probes.Ambient({x0 + 1.0f, 1.2f, O.z})), pd = Luma(room.probes.Ambient({x0 + 3.0f, 1.2f, O.z}));
        r.Max("the probes: the dark side's light as a share of the lit side's", pd / std::max(pl, 1e-6f), 0.02f);
    }

    r.prefix = "lamp on a red wall";
    {
        const BakedRoom room = BakeRoom(level, "bake_lamps");
        const float     x0   = O.x + 4.0f * pitch;
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        const glm::vec3 white = LightAt(level, room.map, {x0 + 4.0f, 1.0f, O.z}, {-1.0f, 0.0f, 0.0f});
        r.Min("the white wall opposite is lit by what the red wall sends back", Luma(white), 0.005f);
        r.Min("... and that light is red (red over blue)", white.r / std::max(white.b, 1e-6f), 1.5f);
        // The spot's own light is not in the bake (it is added as the picture is drawn): where it
        // falls on the red wall the baked light is a fraction of it (14 at 2 m: about 5).
        const glm::vec3 hot = LightAt(level, room.map, {x0, 1.6f, O.z}, {1.0f, 0.0f, 0.0f});
        r.Max("where the spot falls the bake holds only bounced light", Luma(hot), 1.0f);
    }

    r.prefix = "ladder of lights";
    {
        const BakedRoom room = BakeRoom(level, "bake_ladder");
        const float     x0   = O.x + 5.0f * pitch;
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        float e[4];
        for (int i = 0; i < 4; ++i) e[i] = Luma(LightAt(level, room.map, {x0 + 0.6f + 0.9f * static_cast<float>(i), 1.15f, O.z + 2.0f}, {0.0f, 0.0f, -1.0f}));
        r.Info("light on the wall 5 cm under the square giving 1", e[0]);
        r.Info("... 64", e[3]);
        r.True("brighter under each brighter square", e[0] < e[1] && e[1] < e[2] && e[2] < e[3]);
        // (Each point is lit by all four squares and by the walls: the step from one to the
        // next is not 4. What is checked is the order, and that the room's light is the sum.)
        const float floor = Luma(LightAt(level, room.map, {x0 + 2.0f, 0.0f, O.z}, kUp));
        r.Min("the floor in the middle is lit by them", floor, 0.2f);
    }
    r.prefix = "cornell box";
    {
        const BakedRoom room = BakeRoom(level, "pbr_cornell");
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        const glm::vec3 c = 0.5f * (room.lo + room.hi);
        // Lit by the panel in its ceiling alone: the floor by the red wall is redder than by the
        // green one, which is greener. (Red at the low-x wall, green at the high-x one.)
        const glm::vec3 byRed = LightAt(level, room.map, {room.lo.x + 0.25f, room.lo.y, c.z}, kUp), byGreen = LightAt(level, room.map, {room.hi.x - 0.25f, room.lo.y, c.z}, kUp);
        r.Min("the floor is lit (by the red wall)", Luma(byRed), 0.2f);
        r.Min("by the red wall the floor's light is red (red over green)", byRed.r / std::max(byRed.g, 1e-6f), 1.08f);
        r.Min("by the green wall it is green (green over red)", byGreen.g / std::max(byGreen.r, 1e-6f), 1.02f);
        const RoomLight light = Measure(room.map);
        r.Max("a texel differs from the four beside it by (the worst big face's middle texel)", light.noise, 0.01f);
    }
    r.prefix.clear();
}

// The lightmap split 4 x 4 round its detail (LightmapPlace::refine), as the processor bakes it
// (the card traces a split face whole, light_gpu): against the same room baked 4 times finer
// everywhere it must read much closer than the map at its own texel does, for a small part of
// that bake's time, and no light may come through a wall.
void LightFiner(Simulation& sim, Report& r) {
    const Level&    level = sim.GetLevel();
    const glm::vec3 O{kBakeLabX, 0.0f, kBakeLabZ};
    const float     pitch = 7.0f;  // (as LightRooms)
    SetLightmapDevice("cpu");
    for (const char* marker : {"bake_partition", "pbr_cornell"}) {
        r.prefix        = std::string("finer, ") + marker;
        BakedRoom room  = BakeRoom(level, marker, 4);
        room.place.probes = &room.probes;
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        if (!room.found || room.map.Empty()) continue;
        r.Min("faces split", static_cast<float>(room.map.fineFaces), 1.0f);
        bool clean = true;
        for (const float v : room.map.rgb) clean = clean && std::isfinite(v) && v >= 0.0f;
        r.True("every texel a number, none below zero", clean);
        LightmapPlace plainPlace = room.place, wholePlace = room.place;
        plainPlace.refine        = 1;
        wholePlace.refine        = 1;
        wholePlace.texel         = room.place.texel / 4.0f;
        const Lightmap plain = BakeLightmap(level, {plainPlace}), whole = BakeLightmap(level, {wholePlace});
        const MapOff   split = LightmapOff(level, room.map, whole, room.place.lo, room.place.hi), alone = LightmapOff(level, plain, whole, room.place.lo, room.place.hi);
        r.Info("the map at its own texel: off from the finer one, mean (% of the light)", alone.mean);
        r.Max("off from the map baked 4 times finer everywhere, mean (% of the light)", split.mean, 1.5f);
        r.Max("... 99 texels in 100 off by less than (%)", split.ninetyNine, 12.0f);
        r.Max("... the mean as a share of the map at its own texel's", split.mean / std::max(alone.mean, 1e-3f), 0.75f);
        r.Max("time, as a share of the finer map's", room.map.seconds / std::max(whole.seconds, 1e-3f), 0.3f);
        r.Max("time, as a share of the map at its own texel's", room.map.seconds / std::max(plain.seconds, 1e-3f), 2.5f);
        if (std::string(marker) == "bake_partition") {
            const float x0  = O.x + 3.0f * pitch;
            const float lit = Luma(LightAt(level, room.map, {x0 + 1.0f, 0.0f, O.z}, kUp)), dark = Luma(LightAt(level, room.map, {x0 + 3.0f, 0.0f, O.z}, kUp));
            const float edge = Luma(LightAt(level, room.map, {x0 + 2.06f, 0.0f, O.z}, kUp));
            r.Min("the lamp's side of the floor holds its bounced light", lit, 0.02f);
            r.Max("the other side, behind 4 cm of wall, holds next to none (as a share of it)", dark / std::max(lit, 1e-6f), 0.02f);
            r.Max("... 4 cm from the wall on the dark side too", edge / std::max(lit, 1e-6f), 0.05f);
            // Asked for no split, or a split below one: the map at its own texel, number for number.
            LightmapPlace none = room.place;
            none.refine        = 0;
            const Lightmap same = BakeLightmap(level, {none});
            r.True("split 0: none split, and the same map as split 1", same.fineFaces == 0 && same.rgb == plain.rgb);
            const Lightmap again = BakeLightmap(level, {room.place});
            r.True("baked twice: the same map, number for number", again.rgb == room.map.rgb && again.width == room.map.width && again.height == room.map.height);
        }
    }
    SetLightmapDevice("");
    r.prefix.clear();
}

// A map's light against the reference path tracer (LightReference::Indirect, 12 surfaces a path,
// 4096 paths a point), at a 3 x 3 spread of points of each face of a square metre or more: baked
// over true, all of it, and point by point (1 in 10 under, half, 9 in 10 under).
struct TruthOff {
    float all = 0.0f, low = 0.0f, half = 0.0f, high = 0.0f;
    int   points = 0;
};
TruthOff AgainstTruth(const Level& level, const Lightmap& lm, const LightReference& ref) {
    struct Point {
        glm::vec3 p, n;
        float     got, want = 0.0f;
        uint32_t  seed;
    };
    std::vector<Point> points;
    for (size_t box = 0; box * 6 + 5 < lm.charts.size(); ++box) {
        for (int face = 0; face < 6; ++face) {
            if (lm.charts[box * 6 + static_cast<size_t>(face)].w <= 0) continue;
            const LevelBox& lb   = level.boxes[box];
            const int       axis = face / 2, u = (axis + 1) % 3, w = (axis + 2) % 3;
            if (4.0f * lb.half[u] * lb.half[w] < 1.0f) continue;
            glm::vec3 ln(0.0f);
            ln[axis]          = face & 1 ? 1.0f : -1.0f;
            const glm::vec3 n = lb.rot * ln;
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b < 3; ++b) {
                    const float fa = (static_cast<float>(a) + 0.5f) / 3.0f, fb = (static_cast<float>(b) + 0.5f) / 3.0f;
                    glm::vec3   l = ln * lb.half[axis];
                    l[u]          = (2.0f * fa - 1.0f) * lb.half[u];
                    l[w]          = (2.0f * fb - 1.0f) * lb.half[w];
                    const glm::vec3 p = lb.center + lb.rot * l;
                    if (ref.Inside(p + n * 0.02f)) continue;
                    points.push_back({p, n, Luma(lm.At(box, face, fa, fb)), 0.0f, static_cast<uint32_t>(box * 97 + static_cast<size_t>(a * 3 + b))});
                }
            }
        }
    }
    std::atomic<size_t>      next{0};
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t) {
        pool.emplace_back([&]() {
            for (size_t i; (i = next.fetch_add(1)) < points.size();) points[i].want = Luma(ref.Indirect(points[i].p, points[i].n, 4096, 12, points[i].seed));
        });
    }
    for (std::thread& t : pool) t.join();
    TruthOff           out;
    double             baked = 0.0, truth = 0.0;
    std::vector<float> ratios;
    for (const Point& q : points) {
        baked += q.got, truth += q.want, ++out.points;
        if (q.want > 0.02f) ratios.push_back(q.got / q.want);
    }
    out.all = truth > 0.0 ? static_cast<float>(baked / truth) : 0.0f;
    std::sort(ratios.begin(), ratios.end());
    if (!ratios.empty()) out.low = ratios[ratios.size() / 10], out.half = ratios[ratios.size() / 2], out.high = ratios[ratios.size() * 9 / 10];
    return out;
}

// The bake on the graphics card (world/BakeGpu.h, SetLightmapDevice), by numbers: its light against
// the reference path tracer, what glows the same as on the processor's, the same map every time,
// the processor taking over where the card cannot do it, and quicker than the processor.
void LightGpu(Simulation& sim, Report& r) {
    const Level& level = sim.GetLevel();
    for (const char* marker : {"pbr_cornell", "bake_partition"}) {
        r.prefix = std::string("card, ") + marker;
        SetLightmapDevice("vulkan");
        BakedRoom room = BakeRoom(level, marker, 4);
        r.True("the room is there and bakes", room.found && !room.map.Empty());
        if (!room.found || room.map.Empty()) continue;
        room.place.probes = &room.probes;
        r.True("baked on the card", room.map.device.rfind("Vulkan", 0) == 0);
        bool clean = true;
        for (const float v : room.map.rgb) clean = clean && std::isfinite(v) && v >= 0.0f;
        r.True("every texel a number, none below zero", clean);
        const LightReference ref(level, room.place.sun, room.place.sky);
        const TruthOff       off = AgainstTruth(level, room.map, ref);
        r.Min("points weighed against the reference", static_cast<float>(off.points), 9.0f);
        r.Min("all of it, as a share of the reference's", off.all, 0.94f);
        r.Max("... ", off.all, 1.06f);
        r.Min("point by point, half under", off.half, 0.95f);
        r.Max("... ", off.half, 1.05f);
        r.Min("... 1 in 10 under", off.low, 0.85f);
        r.Max("... 9 in 10 under", off.high, 1.15f);
        const Lightmap again = BakeLightmap(level, {room.place});
        r.True("baked twice: the same map, number for number", again.rgb == room.map.rgb && again.width == room.map.width);

        // Through OptiX, where it is built in: the same paths on the same cores, so the map
        // through Vulkan's, texel for texel (only the rounding differs).
        SetLightmapDevice("optix");
        const Lightmap optix = BakeLightmap(level, {room.place});
        SetLightmapDevice("vulkan");
        if (optix.device.rfind("OptiX", 0) == 0) {
            double off = 0.0, all = 0.0;
            if (optix.rgb.size() == room.map.rgb.size()) {
                for (size_t i = 0; i < optix.rgb.size(); ++i) off += std::abs(optix.rgb[i] - room.map.rgb[i]), all += room.map.rgb[i];
            }
            r.True("OptiX: one layout with Vulkan's", optix.rgb.size() == room.map.rgb.size() && optix.width == room.map.width);
            r.Max("OptiX: off from Vulkan's map (% of its light)", static_cast<float>(100.0 * off / std::max(all, 1e-9)), 0.05f);
        } else {
            std::printf("##   %s: no OptiX here: %s\n", r.prefix.c_str(), optix.device.c_str());
        }

        // What glows and the lit faces: the same light as the processor's (only the bounce differs).
        LightmapPlace glowOnly = room.place;
        glowOnly.part          = 1;
        glowOnly.refine        = 1;
        const Lightmap card    = BakeLightmap(level, {glowOnly});
        SetLightmapDevice("cpu");
        const Lightmap cpu = BakeLightmap(level, {glowOnly});
        double         diff = 0.0, sum = 0.0;
        if (card.rgb.size() == cpu.rgb.size()) {
            for (size_t i = 0; i < cpu.rgb.size(); ++i) diff += std::abs(card.rgb[i] - cpu.rgb[i]), sum += cpu.rgb[i];
        }
        r.True("what glows: one layout on both", card.rgb.size() == cpu.rgb.size() && card.width == cpu.width);
        r.Max("what glows: off from the processor's (% of its light)", static_cast<float>(100.0 * diff / std::max(sum, 1e-9)), 0.2f);

        // The processor takes over: asked for it, asked for a card there is none of.
        r.True("asked for the processor: baked there", cpu.device == "processor");
        SetLightmapDevice("nothing");
        const Lightmap none = BakeLightmap(level, {glowOnly});
        r.True("asked for no card known: baked on the processor, the processor's map", none.device.rfind("processor", 0) == 0 && none.rgb == cpu.rgb);
        if (std::string(marker) == "bake_partition") {
            // Nothing through the wall 4 cm thin, texel by texel on its dark face: a path that
            // picked up a hair inside the floor, at the seam of the wall and the floor, went on
            // under the wall and out to the sky round the room (0.0092 on a texel, sky-blue).
            size_t wallAt = level.boxes.size();
            for (size_t i = 0; i < level.boxes.size(); ++i) {
                const LevelBox& b = level.boxes[i];
                if (std::abs(b.half.x - 0.02f) < 1e-3f && std::abs(b.half.z - 2.0f) < 1e-3f && b.center.x > room.place.lo.x && b.center.x < room.place.hi.x && b.center.z > room.place.lo.z &&
                    b.center.z < room.place.hi.z)
                    wallAt = i;
            }
            r.True("the wall across the room found", wallAt < level.boxes.size() && wallAt * 6 + 1 < room.map.charts.size());
            if (wallAt < level.boxes.size() && wallAt * 6 + 1 < room.map.charts.size()) {
                const LevelBox&        wall = level.boxes[wallAt];
                const float            lit = Luma(LightAt(level, room.map, {wall.center.x - 1.0f, 0.0f, wall.center.z}, kUp));
                const float            dark = Luma(LightAt(level, room.map, {wall.center.x + 1.0f, 0.0f, wall.center.z}, kUp));
                const Lightmap::Chart& c = room.map.charts[wallAt * 6 + 1];
                float                  brightest = 0.0f;
                for (int j = 0; j < c.h; ++j) {
                    for (int i = 0; i < c.w; ++i) {
                        const size_t at = (static_cast<size_t>(c.y + j) * static_cast<size_t>(room.map.width) + static_cast<size_t>(c.x + i)) * 3;
                        brightest       = std::max(brightest, Luma({room.map.rgb[at], room.map.rgb[at + 1], room.map.rgb[at + 2]}));
                    }
                }
                r.Min("the lamp's side of the floor holds its bounced light", lit, 0.02f);
                r.Max("the dark side's floor, as a share of it", dark / std::max(lit, 1e-6f), 0.02f);
                r.Max("the wall's dark face, its brightest texel", brightest, 0.001f);
            }
            // Quicker: the room split 4 x 4 round its detail.
            SetLightmapDevice("cpu");
            const Lightmap slow = BakeLightmap(level, {room.place});
            r.Info("the processor's time (s)", slow.seconds, "s");
            r.Info("the card's time (s)", room.map.seconds, "s");
            // (512 paths a texel followed to the end, where the processor reads its probes.)
            r.Max("the card's time as a share of the processor's", room.map.seconds / std::max(slow.seconds, 1e-3f), 0.8f);
            // Ground from a height map is not on the card: the processor bakes it.
            Level            withGround = level;
            LevelHeightfield field;
            field.corner  = glm::vec2(room.place.lo.x - 50.0f, room.place.lo.z - 50.0f);
            field.columns = field.rows = 2;
            field.spacing = 100.0f;
            field.heights = std::make_shared<std::vector<float>>(4, -40.0f);
            withGround.fields.push_back(field);
            SetLightmapDevice("vulkan");
            const Lightmap ground = BakeLightmap(withGround, {glowOnly});
            r.True("a level with ground from a height map: baked on the processor", ground.device.rfind("processor", 0) == 0 && !ground.Empty());
        }
    }
    SetLightmapDevice("");
    r.prefix.clear();
}

// The table every reflection of the surroundings is weighed by (se::IBLProcessor::ComputeDfg): for
// each angle of view and roughness, how much of the light round it a surface whose mirror-share
// is f0 reflects: f0 * scale + bias.
void DfgTable(Simulation&, Report& r) {
    const int          size = 32;
    std::vector<float> t;
    se::IBLProcessor::ComputeDfg(size, t);
    r.True("the table is made", t.size() == static_cast<size_t>(size * size * 2));
    if (t.size() != static_cast<size_t>(size * size * 2)) return;
    auto at = [&](int view, int rough) { return glm::vec2(t[static_cast<size_t>(rough * size + view) * 2], t[static_cast<size_t>(rough * size + view) * 2 + 1]); };
    float low = 1e9f, high = -1e9f, over = 0.0f;
    for (int rough = 0; rough < size; ++rough) {
        for (int view = 0; view < size; ++view) {
            const glm::vec2 d = at(view, rough);
            low  = std::min(low, std::min(d.x, d.y));
            high = std::max(high, std::max(d.x, d.y));
            over = std::max(over, d.x + d.y);
        }
    }
    r.Min("no entry below zero (the least)", low, -1e-4f);
    r.Max("a surface that mirrors everything (f0 = 1) never reflects more than it receives (scale + bias, the most)", over, 1.02f);
    const glm::vec2 smooth = at(size - 1, 0), rough = at(size - 1, size - 1), grazing = at(1, size / 4);
    r.Min("smooth, seen straight on, f0 = 1: reflects nearly all (scale + bias)", smooth.x + smooth.y, 0.95f);
    r.Max("smooth, seen straight on: next to nothing that does not depend on f0 (bias)", smooth.y, 0.03f);
    // At full roughness the model's facets point every way alike (D = 1 / pi) and what hides them
    // is 0.5 / (NoL + NoV): seen straight on, a surface that mirrors everything sends back the
    // integral of mu / (mu + 1) from 0 to 1 = 1 - ln 2 = 0.307 in one bounce. The table's last row
    // is a little short of full roughness: a little over that.
    r.Min("rough, seen straight on, f0 = 1: what one bounce sends back, 1 - ln 2 = 0.307 by the formula (scale + bias)", rough.x + rough.y, 0.30f);
    r.Max("... and no more than a little over it", rough.x + rough.y, 0.36f);
    r.Min("at a grazing view the part that does not depend on f0 is large (bias)", grazing.y, 0.25f);
}

// Two drawn faces in one plane, facing the same way, one over the other: the picture draws one
// through the other in specks (and where one carries baked light and the other does not, a floor
// looks stained and nothing that stands on it meets it cleanly). None may be, anywhere. Boxes that
// stand square to the world only (the others are few and small).
void LevelFaces(Simulation& sim, Report& r) {
    const Level& level = sim.GetLevel();
    struct Face {
        size_t    box;
        int       axis;
        float     side, plane;
        glm::vec2 lo, hi;
    };
    std::vector<Face> faces;
    auto drawn = [](const LevelBox& b) { return b.visible && !b.walkway; };
    for (size_t i = 0; i < level.boxes.size(); ++i) {
        const LevelBox& b = level.boxes[i];
        if (!drawn(b) || b.shape != BoxShape::Box || std::abs(b.rot.w) < 0.99999f) continue;
        for (int axis = 0; axis < 3; ++axis) {
            const int u = (axis + 1) % 3, w = (axis + 2) % 3;
            for (float side : {-1.0f, 1.0f}) {
                faces.push_back({i, axis, side, b.center[axis] + side * b.half[axis], {b.center[u] - b.half[u], b.center[w] - b.half[w]}, {b.center[u] + b.half[u], b.center[w] + b.half[w]}});
            }
        }
    }
    std::sort(faces.begin(), faces.end(), [](const Face& a, const Face& b) {
        if (a.axis != b.axis) return a.axis < b.axis;
        if (a.side != b.side) return a.side < b.side;
        return a.plane < b.plane;
    });
    auto inside = [&](const glm::vec3& p, size_t skipA, size_t skipB) {
        for (size_t i = 0; i < level.boxes.size(); ++i) {
            const LevelBox& b = level.boxes[i];
            if (i == skipA || i == skipB || !drawn(b) || b.shape != BoxShape::Box) continue;
            const glm::vec3 l = glm::conjugate(b.rot) * (p - b.center);
            if (std::abs(l.x) < b.half.x && std::abs(l.y) < b.half.y && std::abs(l.z) < b.half.z) return true;
        }
        return false;
    };
    int built = 0;
    for (size_t i = 0; i < faces.size(); ++i) {
        for (size_t j = i + 1; j < faces.size(); ++j) {
            const Face& a = faces[i];
            const Face& b = faces[j];
            if (b.axis != a.axis || b.side != a.side || b.plane - a.plane > 3e-4f) break;
            const glm::vec2 lo = glm::max(a.lo, b.lo), hi = glm::min(a.hi, b.hi);
            if (hi.x - lo.x < 0.05f || hi.y - lo.y < 0.05f || (hi.x - lo.x) * (hi.y - lo.y) < 0.02f) continue;
            // Seen at all? (Under a third box the two are hidden and do no harm.)
            const int u = (a.axis + 1) % 3, w = (a.axis + 2) % 3;
            glm::vec3 p(0.0f);
            p[a.axis] = a.plane + a.side * 0.01f;
            p[u]      = 0.5f * (lo.x + hi.x);
            p[w]      = 0.5f * (lo.y + hi.y);
            if (inside(p, a.box, b.box)) continue;
            const LevelZone* zone = level.ZoneAt(p);
            if (built++ < 40) {
                const char      axes[3] = {'x', 'y', 'z'};
                const glm::vec3 o       = zone ? zone->min : glm::vec3(0.0f);
                std::printf("##   in %s: boxes %zu and %zu both have a face at %c = %.3f looking %s, %.2f x %.2f m over each other round (%.2f, %.2f, %.2f)\n", zone ? zone->name.c_str() : "the open level", a.box,
                            b.box, axes[a.axis], a.plane, a.side > 0.0f ? "up the axis" : "down it", hi.x - lo.x, hi.y - lo.y, p.x - o.x, p.y, p.z - o.z);
            }
        }
    }
    r.Max("pairs of drawn faces in one plane over each other, anywhere in the level", static_cast<float>(built), 0.0f);
}

}  // namespace

std::vector<kit::Scenario> LightScenarios() {
    return {
        {"light_bake", LightBake},
        {"light_rooms", LightRooms},
        {"light_dfg", DfgTable},
        {"light_faces", LevelFaces},
        {"light_world", LightWorld},
        {"light_finer", LightFiner},
        {"light_gpu", LightGpu},
    };
}