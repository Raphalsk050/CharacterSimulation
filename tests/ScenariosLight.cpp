// The baked light (world/LightBake.h), by numbers: the probes of the flat hold more light where
// more gets in (the balcony, then by the glass, then the middle of the room, then the hall), none
// leaks in through a wall, lamps light a room with no sky, and the bake is quick and the same
// every time.
#include <cmath>
#include <cstdio>

#include "TestKit.h"
#include "world/Level.h"
#include "world/LightBake.h"

using namespace kit;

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

}  // namespace

std::vector<kit::Scenario> LightScenarios() {
    return {
        {"light_bake", LightBake},
    };
}
