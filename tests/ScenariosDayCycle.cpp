// The day and the night (world/DayCycle.h): where the sun and the moon are at each hour, what
// light each sends down, the clock, the sky worked out from the sun, and the sun, sky and clock
// as the map and the editor give them (scene.json, POST /scene/sky).
//   unit  day_cycle_sun_path   Noon is where the level's angles put the sun; it rises at 6:00 a
//                              quarter turn left of noon's bearing and sets at 18:00 a quarter
//                              turn right; midnight is as low as noon is high; the angles and the
//                              way to the sun turn into each other and back.
//   unit  day_cycle_light      Noon's light is the level's own (tint 1); at sunset it is redder and
//                              weaker; night is none at noon, whole at midnight; the moon takes over
//                              with no jump; the light never comes from under the ground.
//   unit  day_cycle_clock      24 real minutes a day: a minute is an hour; it wraps past midnight;
//                              a zero or negative length is no trouble; an hour out of range wraps.
//   unit  day_cycle_sky        The sky made from the sun: blue overhead at noon, redder towards a
//                              setting sun, dark at midnight (and not black, the moon's), its light
//                              on level ground matched to the photographed one's; its cost.
//   unit  day_cycle_scene      scene.json keeps the sun's strength, the physical sky and the clock;
//                              POST /scene/sky changes the level's and calls the game's hook, a
//                              part of them leaves the rest, a broken body is refused.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>

#include "TestKit.h"
#include "app/DevServer.h"
#include "app/MapLiveEdit.h"
#include "world/DayCycle.h"
#include "world/LightBake.h"
#include "world/SceneFormat.h"

using namespace kit;
using namespace loco;

namespace {

const glm::vec2 kNoon{48.0f, -38.0f};  // the test level's sun

float Angle(const glm::vec3& a, const glm::vec3& b) { return Degrees(std::acos(std::clamp(glm::dot(glm::normalize(a), glm::normalize(b)), -1.0f, 1.0f))); }
float Luma(const glm::vec3& c) { return 0.2126f * c.r + 0.7152f * c.g + 0.0722f * c.b; }

// The bearing of a way, as the angles count it (degrees).
float Bearing(const glm::vec3& d) { return AnglesFromToSun(glm::vec3(d.x, 0.0f, d.z) + glm::vec3(0.0f, 1e-4f, 0.0f)).y; }
float BearingGap(float a, float b) {
    float g = std::fmod(a - b + 540.0f, 360.0f) - 180.0f;
    return g;
}

void SunPath(Report& r) {
    // The angles and the way to the sun, both ways (and as the engine turns its light).
    float worst = 0.0f;
    for (float h = -80.0f; h <= 85.0f; h += 15.0f) {
        for (float b = -170.0f; b <= 170.0f; b += 20.0f) {
            const glm::vec2 back = AnglesFromToSun(ToSunFromAngles({h, b}));
            worst                = std::max({worst, std::abs(back.x - h), std::abs(BearingGap(back.y, b))});
        }
    }
    r.Max("angles to the sun's way and back: worst", worst, 0.01f, "deg");
    const glm::vec3 engine = glm::rotate(glm::quat(glm::radians(glm::vec3(kNoon, 0.0f))), glm::vec3(0.0f, 0.0f, -1.0f));
    r.Max("... the same way the engine turns its light", Angle(engine, ToSunFromAngles(kNoon)), 0.01f, "deg");

    const DayLight noon = DayAt(12.0f, kNoon);
    r.Max("noon: the sun where the level's angles put it", Angle(noon.toSun, ToSunFromAngles(kNoon)), 0.05f, "deg");
    const DayLight rise = DayAt(6.0f, kNoon), set = DayAt(18.0f, kNoon), midnight = DayAt(0.0f, kNoon);
    r.Near("6:00: the sun on the horizon", rise.sunElevation, 0.0f, 0.05f, "deg");
    r.Near("18:00: the sun on the horizon", set.sunElevation, 0.0f, 0.05f, "deg");
    r.Near("midnight: as low as noon is high", midnight.sunElevation, -kNoon.x, 0.05f, "deg");
    r.Near("sunrise a quarter turn left of noon's bearing", BearingGap(Bearing(rise.toSun), kNoon.y), 90.0f, 0.1f, "deg");
    r.Near("sunset a quarter turn right of it", BearingGap(Bearing(set.toSun), kNoon.y), -90.0f, 0.1f, "deg");
    r.Max("the moon opposite the sun", Angle(noon.toMoon, -noon.toSun), 0.01f, "deg");
    // Up all morning, down all afternoon, a little at a time.
    bool  morning = true, afternoon = true;
    float biggest = 0.0f, last = DayAt(6.0f, kNoon).sunElevation;
    for (int k = 1; k <= 120; ++k) {  // (counted, not summed: 0.1 added 60 times is past noon)
        const float e = DayAt(6.0f + 0.1f * static_cast<float>(k), kNoon).sunElevation;
        if (k <= 60) morning = morning && e > last;
        else afternoon = afternoon && e < last;
        biggest = std::max(biggest, std::abs(e - last));
        last    = e;
    }
    r.True("the sun climbs all morning", morning);
    r.True("... and goes down all afternoon", afternoon);
    r.Max("... at most this much in six minutes of the day", biggest, 1.6f, "deg");
    // Off the path: a sun overhead at noon, one low at noon, both still rise and set on time.
    for (const glm::vec2 n : {glm::vec2(89.0f, 0.0f), glm::vec2(5.0f, 120.0f)}) {
        char key[96];
        std::snprintf(key, sizeof key, "noon at %.0f deg: risen at 6:00, set at 18:00, noon in place", n.x);
        const DayLight a = DayAt(6.0f, n), b = DayAt(18.0f, n), c = DayAt(12.0f, n);
        r.True(key, std::abs(a.sunElevation) < 0.1f && std::abs(b.sunElevation) < 0.1f && Angle(c.toSun, ToSunFromAngles(n)) < 0.1f &&
                        std::isfinite(a.toSun.x + b.toSun.x + c.toSun.x));
    }
}

void Light(Report& r) {
    const DayLight noon = DayAt(12.0f, kNoon), evening = DayAt(17.6f, kNoon), midnight = DayAt(0.0f, kNoon);
    r.Max("noon: the light is the level's own (tint 1)", glm::length(noon.sunTint - glm::vec3(1.0f)), 1e-4f);
    r.Near("noon: no night", noon.night, 0.0f, 1e-4f);
    r.True("noon: sunlight, not the moon's", !noon.moon && noon.sunUp > 0.999f);
    r.Info("17:36 sun height", evening.sunElevation, "deg");
    r.Min("17:36: the light redder (red over blue)", evening.sunTint.r / std::max(evening.sunTint.b, 1e-6f), 2.0f);
    r.Max("... and weaker (green, against noon)", evening.sunTint.g, 0.6f);
    r.Near("midnight: all night", midnight.night, 1.0f, 1e-4f);
    r.True("midnight: the moon lights it", midnight.moon && midnight.moonUp > 0.99f);
    r.Max("midnight: the sky's light as the night's", midnight.skyLight, 0.01f);
    // The light through the evening, a minute at a time: no jump where the moon takes over, never
    // from under the ground, and the shadows' way kept over the horizon.
    float jump = 0.0f, lowest = 1.0f, nightJump = 0.0f;
    float prevLight = Luma(DayAt(17.0f, kNoon).light), prevNight = DayAt(17.0f, kNoon).night;
    for (float h = 17.0f + 1.0f / 60.0f; h <= 20.0f; h += 1.0f / 60.0f) {
        const DayLight d = DayAt(h, kNoon);
        jump             = std::max(jump, std::abs(Luma(d.light) - prevLight));
        nightJump        = std::max(nightJump, std::abs(d.night - prevNight));
        lowest           = std::min(lowest, d.toLight.y);
        prevLight = Luma(d.light), prevNight = d.night;
    }
    r.Max("17:00 to 20:00, a minute at a time: the light's biggest step", jump, 0.05f);
    r.Max("... the night's biggest step", nightJump, 0.03f);
    r.Min("... the light's way never under the horizon", lowest, 0.009f);
    // The whole day: every number finite, the night between 0 and 1.
    bool fine = true;
    for (float h = 0.0f; h < 24.0f; h += 0.05f) {
        const DayLight d = DayAt(h, kNoon);
        fine = fine && std::isfinite(Luma(d.light) + d.night + d.skyLight + d.toLight.y) && d.night >= 0.0f && d.night <= 1.0f && d.skyLight >= 0.0f;
    }
    r.True("the whole day: every number finite, night in 0..1", fine);
    // A still day (no clock): the sun where it was put, no night at all.
    const DayLight still = StillDay({30.0f, 70.0f});
    r.True("no clock: the sun where it was put, no night", Angle(still.toLight, ToSunFromAngles({30.0f, 70.0f})) < 0.01f && still.night == 0.0f && !still.moon);
}

void Clock(Report& r) {
    r.Near("24 min a day: one real minute is an hour", AdvanceHour(12.0f, 60.0f, 24.0f), 13.0f, 1e-4f, "h");
    r.Near("past midnight it wraps", AdvanceHour(23.5f, 60.0f, 24.0f), 0.5f, 1e-4f, "h");
    r.Near("2 h a day: a real hour is half a day", AdvanceHour(6.0f, 3600.0f, 120.0f), 18.0f, 1e-3f, "h");
    const float zero = AdvanceHour(12.0f, 1.0f, 0.0f), negative = AdvanceHour(12.0f, 1.0f, -5.0f);
    r.True("a day of 0 or less minutes: no trouble (finite, in 0..24)", std::isfinite(zero) && zero >= 0.0f && zero < 24.0f && std::isfinite(negative));
    const float back = AdvanceHour(1.0f, -7200.0f, 24.0f);
    r.True("time run backwards wraps too", back >= 0.0f && back < 24.0f);
    const DayLight late = DayAt(36.0f, kNoon), noonAgain = DayAt(12.0f, kNoon);
    r.Max("an hour out of range (36): the same as 12", Angle(late.toSun, noonAgain.toSun), 0.01f, "deg");
}

void Sky(Report& r) {
    const int   threads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()) / 2, 1, 8);
    const float ground  = 1.0f;
    const auto  t0      = std::chrono::steady_clock::now();
    const float gain    = DaySkyGain(kNoon, ground, threads);
    r.Info("gain to a ground light of 1", gain);
    r.Info("... worked out in", std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count(), "ms");
    const glm::vec3 below(0.03f, 0.07f, 0.06f);
    const DaySkyPicture noon = MakeDaySky(DayAt(12.0f, kNoon), gain, 0.041f, below, 512, 256, threads);
    r.Info("a 512 x 256 sky made in", noon.seconds * 1000.0f, "ms");
    r.Max("... in time to follow the sun (made again every third of a degree)", noon.seconds * 1000.0f, 400.0f, "ms");
    r.Near("noon: its light on level ground as the photographed sky's", Luma(SkyIrradianceAt(noon.nine, {0.0f, 1.0f, 0.0f})), ground, 0.03f);
    auto at = [](const DaySkyPicture& p, const glm::vec3& dir) {
        // The panorama's pixel for a way (as PanoramaDirection lays them out).
        int bx = 0, by = 0;
        float best = -2.0f;
        for (int y = 0; y < p.height; y += 2)
            for (int x = 0; x < p.width; x += 2)
                if (const float d = glm::dot(PanoramaDirection(x, y, p.width, p.height), glm::normalize(dir)); d > best) best = d, bx = x, by = y;
        const float* c = &p.rgb[(static_cast<size_t>(by) * p.width + bx) * 3];
        return glm::vec3(c[0], c[1], c[2]);
    };
    const glm::vec3 zen = at(noon, {0.0f, 1.0f, 0.0f});
    r.Min("noon: blue overhead (blue over red)", zen.b / std::max(zen.r, 1e-6f), 1.5f);
    r.True("noon: every pixel finite and not negative", [&] {
        for (float v : noon.rgb)
            if (!std::isfinite(v) || v < 0.0f) return false;
        return true;
    }());
    const DayLight      dusk    = DayAt(17.8f, kNoon);
    const DaySkyPicture evening = MakeDaySky(dusk, gain, 0.041f, below, 256, 128, threads);
    const glm::vec3     toward  = at(evening, glm::vec3(dusk.toSun.x, 0.05f, dusk.toSun.z));
    const glm::vec3     away    = at(evening, glm::vec3(-dusk.toSun.x, 0.05f, -dusk.toSun.z));
    r.Min("sunset: the horizon under the sun redder than the one opposite", (toward.r / std::max(toward.b, 1e-6f)) / std::max(away.r / std::max(away.b, 1e-6f), 1e-6f), 1.3f);
    r.Min("... and brighter", Luma(toward) / std::max(Luma(away), 1e-9f), 1.5f);
    const DaySkyPicture night = MakeDaySky(DayAt(0.0f, kNoon), gain, 0.041f, below, 256, 128, threads);
    const float         ratio = night.zenith / std::max(noon.zenith, 1e-9f);
    // (The night zones' sky light against the day's, RenderSettings nightIbl / iblIntensity: the
    // moon's sky is made that much of the sun's, the moon at midnight as high as the sun at noon.)
    r.Near("midnight overhead against noon: as the night zones' sky light", ratio, 0.041f, 0.006f);
    r.Min("... and not black (the moon's sky)", night.zenith, 1e-7f);
    // The whole day, a quarter of an hour at a time: every texel finite, and none past what the
    // half floats the sky's maps are kept in can hold (65504: over it, infinite, and black where
    // anything reflects it).
    {
        float brightest = 0.0f, when = 0.0f;
        bool  finite    = true;
        for (int k = 0; k < 96; ++k) {
            const float         h = 0.25f * static_cast<float>(k);
            const DaySkyPicture p = MakeDaySky(DayAt(h, kNoon), gain * 1.6f, 0.041f, below, 256, 128, threads);
            for (float v : p.rgb) {
                finite = finite && std::isfinite(v) && v >= 0.0f;
                if (v > brightest) brightest = v, when = h;
            }
        }
        r.True("the whole day: every texel of the sky finite and not negative", finite);
        r.Info("... the brightest texel, at hour", when, "h");
        r.Max("... the brightest texel (at the game's own gain)", brightest, 30000.0f);
    }
    const DaySkyPicture deep = MakeDaySky(DayAt(0.0f, kNoon), gain, 0.0f, below, 64, 32, threads);
    r.Near("no moon's share: black overhead at midnight", deep.zenith, 0.0f, 1e-9f);
}

void Scene(Simulation& sim, Report& r) {
    // scene.json, written and read back.
    {
        Level a;
        a.sunAngles     = {33.0f, 71.0f};
        a.sunIntensity  = 5.5f;
        a.physicalSky   = true;
        a.day.on        = true;
        a.day.hour      = 19.25f;
        a.day.dayMinutes = 48.0f;
        const Json  j = SaveSceneToJson(a);
        Level       b;
        std::string err;
        const bool  ok = LoadSceneFromJson(j, ".", b, &err);
        r.True(("scene.json: written and read back " + err).c_str(), ok);
        r.True("... the sun's angles, strength, physical sky and clock as they were",
               b.sunAngles == a.sunAngles && b.sunIntensity == a.sunIntensity && b.physicalSky && b.day.on && b.day.hour == a.day.hour && b.day.dayMinutes == a.day.dayMinutes);
        Json        old = Json::Object();
        old.Set("formatVersion", Json(1.0));
        Level       c;
        const bool  okOld = LoadSceneFromJson(old, ".", c, &err);
        r.True("an older scene.json (no sky fields): the photographed sky, no clock, the renderer's sun", okOld && !c.physicalSky && !c.day.on && c.sunIntensity == 0.0f);
    }
    // POST /scene/sky, as the editor sends it.
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        r.True(("the test level loads: " + err).c_str(), false);
        return;
    }
    int                 applied = 0;
    LiveEditRenderHooks hooks;
    hooks.applySky = [&]() { ++applied; };
    DevServer   server;
    MapLiveEdit live(sim, std::move(hooks));
    live.Mount(server);
    r.True("dev server started", server.Start(0, "127.0.0.1", &err));
    const uint16_t port = server.Port();
    auto           call = [&](const std::string& body, int& status, std::string& resp) {
        std::atomic<bool> done{false};
        bool              ok = false;
        std::thread       t([&] {
            ok = HttpClientRequest("127.0.0.1", port, "POST", "/scene/sky", body, status, resp);
            done.store(true, std::memory_order_release);
        });
        while (!done.load(std::memory_order_acquire)) {
            server.DrainMainThread();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        t.join();
        return ok;
    };
    int         status = 0;
    std::string resp;
    const bool  sent = call(R"({"sunAngles":[20,100],"sunIntensity":2.5,"physicalSky":true,"dayCycle":{"on":true,"hour":7.5,"dayMinutes":12}})", status, resp);
    const Level& L   = sim.GetLevel();
    r.True("POST /scene/sky: 200", sent && status == 200);
    r.True("... the level has the editor's sun, sky and clock",
           L.sunAngles == glm::vec2(20.0f, 100.0f) && L.sunIntensity == 2.5f && L.physicalSky && L.day.on && L.day.hour == 7.5f && L.day.dayMinutes == 12.0f);
    r.Near("... and the game's hook was called once", static_cast<float>(applied), 1.0f, 0.0f);
    call(R"({"sunIntensity":4})", status, resp);
    r.True("a part of them (the strength only): the rest left as it was", status == 200 && L.sunIntensity == 4.0f && L.sunAngles == glm::vec2(20.0f, 100.0f) && L.day.hour == 7.5f && L.physicalSky);
    call(R"({"dayCycle":{"hour":99,"dayMinutes":-3}})", status, resp);
    r.True("an hour and a day length out of range: kept in range", status == 200 && L.day.hour <= 24.0f && L.day.dayMinutes > 0.0f && L.day.on);
    const int before = applied;
    call("{not json", status, resp);
    r.True("a broken body: refused (400), the hook not called", status == 400 && applied == before);
    server.Stop();
}

}  // namespace

std::vector<kit::Scenario> DayCycleScenarios() {
    return {
        {"day_cycle_sun_path", [](Simulation&, Report& r) { SunPath(r); }},
        {"day_cycle_light", [](Simulation&, Report& r) { Light(r); }},
        {"day_cycle_clock", [](Simulation&, Report& r) { Clock(r); }},
        {"day_cycle_sky", [](Simulation&, Report& r) { Sky(r); }},
        {"day_cycle_scene", Scene},
    };
}
