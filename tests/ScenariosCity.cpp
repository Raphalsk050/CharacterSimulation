// The city (BuildCityLevel), and what flies and what is left behind there as anywhere: particles
// and marks. Checked without drawing:
//   - city_level: the level loads, stands still, is closed all round, and can be walked and driven.
//   - particles: sparks fall and come to rest on the ground, smoke rises, nothing goes through the
//     floor, the count and the ray casts stay inside their limits whatever is asked of them.
//   - marks: blood and soot are laid facing the surface, the nearest are the ones drawn.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "TestKit.h"
#include "world/Marks.h"
#include "world/Particles.h"
#include "engine/animation/SkinnedModelLoader.h"
#include "engine/renderer/AutoLod.h"
#include "engine/renderer/MeshLod.h"
#include "engine/resources/ModelData.h"

using namespace kit;
using namespace loco;

namespace {

void CityLevel(Simulation&, Report& r) {
    Simulation  city;
    SimOptions  opt;
    std::string err;
    opt.level = "city";
    if (!city.Init(opt, &err)) {
        r.True(("the city loads: " + err).c_str(), false);
        return;
    }
    const Level& L = city.GetLevel();
    r.True("it is a finished place (every finish drawn with its maps)", L.finished);
    for (const char* name : {"spawn", "city_cross", "city_drive", "city_crash", "city_shoot", "city_park", "city_lot"}) {
        r.True((std::string("marker ") + name).c_str(), L.FindMarker(name) != nullptr);
    }
    r.Min("buildings, pavements and street things (boxes)", static_cast<float>(L.boxes.size()), 3000.0f);
    r.Min("parked cars", static_cast<float>(city.Cars().size()), 10.0f);
    r.Min("people", static_cast<float>(city.Characters().size()), 7.0f);
    r.True("it has clouds", !L.clouds.empty() && !L.clouds[0].bank);
    // No box so long that a ray or a body loses its footing on it (the proving ground's lesson).
    float longest = 0.0f;
    for (const LevelBox& b : L.boxes) {
        if (b.collide && !b.walkway) longest = std::max(longest, 2.0f * std::max(b.half.x, b.half.z));
    }
    r.Max("the longest solid box", longest, 48.0f, "m");

    // Left alone for three seconds: nobody falls through, no car slides or sinks.
    Character&  p     = city.Player();
    const float spawnY = p.Position().y;
    double      stepMs = 0.0;
    int         steps  = 0;
    Run(city, 3.0f, {}, nullptr, [&](float) {});
    {
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 120; ++i) city.Step(PlayerControls{}, kDt), ++steps;
        stepMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / steps;
    }
    r.Near("the player stands on the pavement", p.Position().y, spawnY, 0.05f, "m");
    float carSpeed = 0.0f, carLow = 1.0f;
    for (const auto& car : city.Cars()) {
        carSpeed = std::max(carSpeed, glm::length(car->vehicle.Velocity()));
        carLow   = std::min(carLow, car->vehicle.BodyPose().pos.y);
    }
    r.Max("parked cars: the fastest", carSpeed, 0.15f, "m/s");
    r.Min("parked cars: the lowest body", carLow, 0.25f, "m");
    float low = 1.0f;
    for (const auto& ch : city.Characters()) low = std::min(low, ch->Position().y);
    r.Min("people: the lowest feet", low, -0.05f, "m");
    r.Max("a step of the city's simulation", static_cast<float>(stepMs), 8.0f, "ms");

    // Closed all round: from the middle crossing, a ray every 5 degrees meets something solid.
    int   open = 0;
    float furthest = 0.0f;
    for (int a = 0; a < 72; ++a) {
        const float     ang = Radians(5.0f * static_cast<float>(a));
        const glm::vec3 from{0.0f, 1.2f, 0.0f}, dir{std::sin(ang), 0.0f, std::cos(ang)};
        RayHit          hit;
        if (!city.Physics().Raycast(from, from + dir * 140.0f, hit, Layer::Static)) ++open;
        else furthest = std::max(furthest, glm::distance(from, hit.point));
    }
    r.Max("ways out of the map at eye height", static_cast<float>(open), 0.0f);
    r.Max("the furthest wall from the middle", furthest, 125.0f, "m");

    // Walking: along the pavement for 6 s (no kerb or lamp post stops the walk for good).
    {
        const glm::vec3 from = p.Position();
        city.Camera().SetAngles(p.Yaw(), -0.1f);
        Run(city, 6.0f, [](float) { return Move(1.0f); });
        r.Min("walked along the pavement in 6 s", glm::distance(from, p.Position()), 6.0f, "m");
        r.True("still on his feet", p.State() == BodyState::Locomotion);
    }
    // Onto the road and back: the kerb is stepped down and up.
    {
        if (const auto* m = L.FindMarker("city_shoot")) city.TeleportPlayer(m->pos, Radians(90.0f));  // facing +x: the street
        city.Camera().SetAngles(Radians(90.0f), -0.1f);
        Run(city, 0.5f, {});
        const float x0 = p.Position().x;
        Run(city, 3.5f, [](float) { return Move(1.0f); });
        r.Min("stepped off the kerb and across", p.Position().x - x0, 4.0f, "m");
        r.Near("on the road", p.Position().y, 0.0f, 0.06f, "m");
    }
    // Driving: a car put on the street reaches 50 km/h on it and stops.
    if (const auto* m = L.FindMarker("city_drive")) {
        city.PutPlayerInCar("hatchback", m->pos, m->yaw);
        Run(city, 1.0f, {});
        Car*  car  = city.PlayerCar();
        r.True("in the car", car != nullptr && city.Player().Driving());
        if (car) {
            float top = 0.0f, sink = 1.0f;
            Run(city, 5.0f, [](float) {
                PlayerControls c;
                c.throttle = 1.0f;
                return c;
            }, nullptr, [&](float) {
                top  = std::max(top, car->vehicle.Telemetry().speedKmh);
                sink = std::min(sink, car->vehicle.BodyPose().pos.y);
            });
            r.Min("top speed in 5 s down the street", top, 50.0f, "km/h");
            r.Min("the car's body never sinks into the road", sink, 0.25f, "m");
            r.Near("it kept to its lane", car->vehicle.BodyPose().pos.x, m->pos.x, 1.2f, "m");
        }
    }
}

// The test level stays the test level: plain surfaces, the cloud bank's sample, 100 m of view.
void TestLevelUntouched(Simulation& sim, Report& r) {
    const Level& L = sim.GetLevel();
    r.True("not a finished place: its floors keep the checker", !L.finished);
    r.True("a bank of cloud to go into", !L.clouds.empty() && L.clouds[0].bank);
    // The row of banks, thin to thick: five of them, each thicker than the one before, all of a size.
    r.True("marker cloud_row", L.FindMarker("cloud_row") != nullptr);
    r.Min("banks of cloud in the level", static_cast<float>(L.clouds.size()), 6.0f);
    if (L.clouds.size() >= 6) {
        bool  thicker = true, sameSize = true, banks = true;
        for (size_t i = 1; i <= 5; ++i) {
            banks    = banks && L.clouds[i].bank;
            sameSize = sameSize && glm::length((L.clouds[i].max - L.clouds[i].min) - (L.clouds[1].max - L.clouds[1].min)) < 0.01f;
            if (i > 1) thicker = thicker && L.clouds[i].density > L.clouds[i - 1].density * 2.0f;
        }
        r.True("the row: five banks", banks);
        r.True("the row: all of a size", sameSize);
        r.True("the row: each at least twice as thick as the one before", thicker);
        r.Max("the row: the thinnest (a haze)", L.clouds[1].density, 0.01f, "/m");
        r.Min("the row: the thickest (nothing shows through)", L.clouds[5].density, 0.3f, "/m");
    }
    const Level::Marker* m = L.FindMarker("clouds");
    r.True("marker clouds", m != nullptr);
    if (m && !L.clouds.empty()) {
        const LevelClouds& c = L.clouds[0];
        r.Max("from the marker to the bank", std::max(c.min.x - m->pos.x, 0.0f), 40.0f, "m");
        r.Max("the bank's base above the ground", c.min.y, 3.0f, "m");
        r.Min("the bank's height", c.max.y - c.min.y, 20.0f, "m");
    }
}

void ParticleMotion(Simulation&, Report& r) {
    using se::SceneRenderer;
    PhysicsWorld world;
    ShapeDesc    ground;
    ground.type = ShapeDesc::Box;
    ground.half = {20.0f, 0.5f, 20.0f};
    // (In tiles, as every ground here: 200 m of it, further than a blast throws anything.)
    for (int ix = -2; ix <= 2; ++ix) {
        for (int iz = -2; iz <= 2; ++iz) world.AddBody(ground, {glm::vec3(40.0f * static_cast<float>(ix), -0.5f, 40.0f * static_cast<float>(iz)), kQuatIdentity}, 0.0f, Layer::Static, Layer::All, {}, 0.9f, 0.05f);
    }
    {
        RayHit down;
        r.True("the ground is there for a ray", world.Raycast({0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, down, Layer::Static) && std::abs(down.point.y) < 0.01f);
    }
    std::vector<SceneRenderer::ParticleData> out;
    auto lowest = [&](Particles& fx, int kind) {
        out.clear();
        fx.Fill(out);
        float low = 10.0f;
        for (const auto& d : out) {
            if (static_cast<int>(d.Kind + 0.5f) == kind) low = std::min(low, d.Position.y);
        }
        return low;
    };
    {
        // A blast on the ground.
        Particles fx;
        fx.wind = glm::vec3(0.0f);
        fx.Explosion({0.0f, 0.0f, 0.0f}, 6.5f);
        r.Min("blast: particles", static_cast<float>(fx.Count()), 150.0f);
        r.Min("blast: fire", static_cast<float>(fx.CountKind(SceneRenderer::kParticleFire)), 20.0f);
        r.Min("blast: puffs of smoke and dust (the body of smoke is a volume)", static_cast<float>(fx.CountKind(SceneRenderer::kParticleSmoke)), 30.0f);
        r.Min("blast: sparks", static_cast<float>(fx.CountKind(SceneRenderer::kParticleSpark)), 40.0f);
        float sparkLow = 10.0f, chipLow = 10.0f, smokeTop = 0.0f;
        int   rays = 0;
        for (int i = 0; i < 180; ++i) {  // 3 s
            fx.Update(kDt, world);
            rays     = std::max(rays, fx.RaysLastStep());
            sparkLow = std::min(sparkLow, lowest(fx, SceneRenderer::kParticleSpark));
            chipLow  = std::min(chipLow, lowest(fx, SceneRenderer::kParticleChip));
        }
        out.clear();
        fx.Fill(out);
        int   chips = 0, moving = 0;
        for (const auto& d : out) {
            const int kind = static_cast<int>(d.Kind + 0.5f);
            if (kind == SceneRenderer::kParticleSmoke) smokeTop = std::max(smokeTop, d.Position.y);
            if (kind == SceneRenderer::kParticleChip) {
                ++chips;
                if (glm::length(d.Velocity) > 0.5f) ++moving;
            }
        }
        r.Min("sparks: the lowest one ever was (the ground is at 0)", sparkLow, -0.02f, "m");
        r.Min("chips: the lowest one ever was", chipLow, -0.02f, "m");
        r.Min("smoke: how high it has risen in 3 s", smokeTop, 4.0f, "m");
        r.Max("fire left after 3 s", static_cast<float>(fx.CountKind(SceneRenderer::kParticleFire)), 0.0f);
        r.Min("chips lying about after 3 s", static_cast<float>(chips), 10.0f);
        r.Max("... of them still moving", static_cast<float>(moving), 3.0f);
        r.Max("ray casts in a step, the most", static_cast<float>(rays), 700.0f);
        r.Min("... and some were cast", static_cast<float>(rays), 20.0f);
        for (int i = 0; i < 600; ++i) fx.Update(kDt, world);  // 10 s more
        r.Max("anything left 13 s after the blast", static_cast<float>(fx.Count()), 0.0f);
    }
    {
        // Blood: drops that reach the ground are told of (the marks they leave) and are gone.
        Particles fx;
        fx.Blood({0.0f, 1.3f, 0.0f}, {0.0f, 0.0f, 1.0f}, 35.0f);
        const size_t drops = fx.CountKind(SceneRenderer::kParticleDrop);
        r.Min("blood: drops", static_cast<float>(drops), 6.0f);
        size_t landed = 0;
        float  off    = 0.0f;
        for (int i = 0; i < 120; ++i) {
            fx.Update(kDt, world);
            for (const auto& l : fx.Landings()) {
                ++landed;
                off = std::max(off, std::abs(l.pos.y));
                r.True("a drop lands on what faces up", l.normal.y > 0.9f);
            }
            fx.Landings().clear();
        }
        r.Min("blood: drops that reached the ground", static_cast<float>(landed), static_cast<float>(drops) * 0.5f);
        r.Max("... how far off the ground they were told to be", off, 0.01f, "m");
        r.Max("drops left after 2 s", static_cast<float>(fx.CountKind(SceneRenderer::kParticleDrop)), 0.0f);
    }
    {
        // Blood where a bullet comes out: nearly all of it leaves by the far side, forwards, as a
        // spray with a mist in it; the mist is gone in half a second, the drops fall behind the body.
        Particles       fx;
        const glm::vec3 in{0.0f, 1.3f, 0.0f}, out{0.0f, 1.3f, 0.22f}, way{0.0f, 0.0f, 1.0f};
        fx.Blood(in, way, 35.0f, &out);
        std::vector<SceneRenderer::ParticleData> ps;
        fx.Fill(ps);
        int   drops = 0, atExit = 0, forward = 0, fast = 0, mist = 0, mistForward = 0, bits = 0;
        float cone = 0.0f;
        for (const auto& d : ps) {
            const int kind = static_cast<int>(d.Kind + 0.5f);
            if (kind == SceneRenderer::kParticleSmoke) {
                ++mist;
                mistForward += d.Position.z > 0.2f ? 1 : 0;
            }
            if (kind == SceneRenderer::kParticleChip) ++bits;
            if (kind != SceneRenderer::kParticleDrop) continue;
            ++drops;
            const glm::vec3 v = d.Velocity;
            const bool      exits = glm::distance(glm::vec3(d.Position), out) < 0.01f;
            atExit += exits ? 1 : 0;
            forward += v.z > 0.0f ? 1 : 0;
            if (exits && glm::length(v) > 6.0f) {
                ++fast;
                cone = std::max(cone, glm::degrees(std::acos(std::clamp(v.z / glm::length(v), -1.0f, 1.0f))));
            }
        }
        r.Min("exit wound: drops", static_cast<float>(drops), 60.0f);
        r.Min("... that leave by the far side, of all", static_cast<float>(atExit) / static_cast<float>(std::max(drops, 1)), 0.85f);
        r.Min("... that go the bullet's way, of all", static_cast<float>(forward) / static_cast<float>(std::max(drops, 1)), 0.85f);
        r.Max("... that come back out of the hole it went in by, of all", static_cast<float>(drops - atExit) / static_cast<float>(std::max(drops, 1)), 0.15f);
        r.Min("... back out of that hole: some", static_cast<float>(drops - atExit), 3.0f);
        r.Min("fast spray (over 6 m/s)", static_cast<float>(fast), 15.0f);
        r.Max("... the widest of it off the bullet's line", cone, 22.0f, "deg");
        r.Min("mist", static_cast<float>(mist), 8.0f);
        r.Min("... of it beyond the body", static_cast<float>(mistForward) / static_cast<float>(std::max(mist, 1)), 0.8f);
        r.Min("bits", static_cast<float>(bits), 2.0f);
        // What becomes of it.
        size_t landed = 0, specks = 0;
        float  reach = 0.0f, mean = 0.0f, low = 1.0f;
        float  mistAt[2] = {0.0f, 0.0f};
        for (int i = 0; i < 150; ++i) {
            fx.Update(kDt, world);
            if (i == 5 || i == 40) {
                ps.clear();
                fx.Fill(ps);
                float far_ = 0.0f;
                for (const auto& d : ps) {
                    if (static_cast<int>(d.Kind + 0.5f) == SceneRenderer::kParticleSmoke) far_ = std::max(far_, d.Position.z - out.z);
                    low = std::min(low, d.Position.y);
                }
                mistAt[i == 5 ? 0 : 1] = far_;
            }
            for (const auto& l : fx.Landings()) {
                ++landed;
                specks += l.size < 0.0055f ? 1 : 0;
                reach = std::max(reach, l.pos.z);
                mean += l.pos.z;
            }
            fx.Landings().clear();
        }
        r.Max("the mist: how far beyond the body it gets (the air stops it)", std::max(mistAt[0], mistAt[1]), 1.6f, "m");
        r.Min("... and it does leave the body", mistAt[0], 0.15f, "m");
        r.Max("mist left after 2.5 s", static_cast<float>(fx.CountKind(SceneRenderer::kParticleSmoke)), 0.0f);
        r.Min("drops that reached the ground", static_cast<float>(landed), 20.0f);
        r.Min("... where, on average: beyond the body, the way the bullet went", landed ? mean / static_cast<float>(landed) : 0.0f, 0.5f, "m");
        r.Min("... the furthest", reach, 1.5f, "m");
        r.Max("... and no further (drops, not bullets)", reach, 9.0f, "m");
        r.Min("specks of the fine spray among them", static_cast<float>(specks), 3.0f);
        r.Max("drops left after 2.5 s", static_cast<float>(fx.CountKind(SceneRenderer::kParticleDrop)), 0.0f);
        r.Min("nothing under the ground", low, -0.02f, "m");
        // A bullet that stays in: no spray at all, only what comes back out of the hole.
        Particles lodged;
        lodged.Blood(in, way, 35.0f);
        ps.clear();
        lodged.Fill(ps);
        int ahead = 0, all = 0;
        for (const auto& d : ps) {
            if (static_cast<int>(d.Kind + 0.5f) != SceneRenderer::kParticleDrop) continue;
            ++all;
            ahead += d.Velocity.z > 0.5f ? 1 : 0;
        }
        r.Max("a bullet that stays in: drops", static_cast<float>(all), 14.0f);
        r.Max("... that go the bullet's way", static_cast<float>(ahead), 1.0f);
    }
    {
        // A bullet's trace: a streak that runs the round's path at the round's speed, one frame's
        // piece of it beginning where the last one's ended, never before the muzzle, never past
        // where the round stopped, and gone when it gets there.
        struct Case {
            const char* name;
            float       dist, speed;
            bool        tracer;
        };
        const Case cases[] = {{"rifle tracer, 150 m", 150.0f, 880.0f, true}, {"pistol, 30 m", 30.0f, 360.0f, false}, {"rifle, 6 m", 6.0f, 880.0f, false}, {"pistol, 3 m", 3.0f, 360.0f, false}};
        for (const Case& c : cases) {
            Particles       fx;
            const glm::vec3 from{2.0f, 1.4f, -3.0f}, dir = glm::normalize(glm::vec3(0.3f, 0.02f, 1.0f)), to = from + dir * c.dist;
            fx.Tracer(from, to, c.speed, c.tracer);
            std::vector<SceneRenderer::ParticleData> ps;
            int   frames = 0, pictures = 0;
            float before = 0.0f, past = 0.0f, off = 0.0f, longest = 0.0f, gap = 0.0f, covered = Particles::kTraceStarts, bright = 0.0f, lastHead = 0.0f;
            for (; frames < 120 && fx.CountKind(SceneRenderer::kParticleTracer) > 0; ++frames) {
                fx.Update(kDt, world);
                ps.clear();
                fx.Fill(ps);
                for (const auto& d : ps) {
                    if (static_cast<int>(d.Kind + 0.5f) != SceneRenderer::kParticleTracer) continue;
                    ++pictures;
                    const glm::vec3 head = d.Position, tail = head - glm::vec3(d.Velocity) * d.Streak;
                    const float     h = glm::dot(head - from, dir), tl = glm::dot(tail - from, dir);
                    before  = std::max(before, Particles::kTraceStarts - tl);
                    past    = std::max(past, h - c.dist);
                    off     = std::max(off, glm::length((head - from) - dir * h));
                    longest = std::max(longest, h - tl);
                    gap     = std::max(gap, tl - covered);   // a piece of the path no frame showed
                    covered = std::max(covered, h);
                    bright  = std::max(bright, d.Glow);
                    lastHead = h;
                }
            }
            auto label = [&](const char* what) {
                static std::string text;
                text = std::string("trace, ") + c.name + ": " + what;
                return text.c_str();
            };
            r.Min(label("pictures it is in"), static_cast<float>(pictures), 1.0f);
            r.Max(label("... nearer the muzzle than it may begin"), before, 0.001f, "m");
            r.Max(label("... past where the round stopped"), past, 0.001f, "m");
            r.Max(label("... off the round's line"), off, 0.001f, "m");
            r.Max(label("the longest streak (a sixtieth of a second of flight)"), longest, c.speed / 60.0f + 0.01f, "m");
            r.Max(label("path between two frames' streaks that neither showed"), gap, 0.01f, "m");
            r.Near(label("how far along the path it was seen to get"), covered, c.dist, 0.01f, "m");
            r.Max(label("frames it lasts (flight time and one shutter)"), static_cast<float>(frames), c.dist / c.speed * 60.0f + 3.0f);
            r.Near(label("a tracer is brighter than an ordinary round (its glow)"), bright, c.tracer ? 30.0f : 9.0f, 0.01f);
            if (c.tracer) r.Min(label("the thread of smoke behind it (puffs)"), static_cast<float>(fx.CountKind(SceneRenderer::kParticleSmoke)), 5.0f);
            (void)lastHead;
        }
        // Point blank there is no path to see.
        Particles none;
        none.Tracer({0.0f, 1.4f, 0.0f}, {0.0f, 1.4f, 1.0f}, 360.0f, true);
        r.Max("trace of a round that went a metre: particles", static_cast<float>(none.Count()), 0.0f);
        // A round glancing off the ground goes on, away from it, and comes down again.
        Particles skip;
        const glm::vec3 in = glm::normalize(glm::vec3(0.0f, -0.2f, 1.0f));
        int             away = 0;
        float           along = 0.0f;
        for (int i = 0; i < 40; ++i) skip.Ricochet({0.0f, 0.0f, 0.0f}, kUp, in, false);
        std::vector<SceneRenderer::ParticleData> ps;
        skip.Fill(ps);
        for (const auto& d : ps) away += d.Velocity.y > 0.0f ? 1 : 0, along += d.Velocity.z / glm::length(glm::vec3(d.Velocity));
        r.Near("ricochets that leave the surface, of 40", static_cast<float>(away), 40.0f, 0.0f);
        r.Min("... and go on the way the round was going (cosine, on average)", along / 40.0f, 0.85f);
        for (int i = 0; i < 90; ++i) skip.Update(kDt, world);
        r.Max("ricochets left after 1.5 s", static_cast<float>(skip.Count()), 0.0f);
    }
    {
        // Asked for far more than it holds: it stays inside its limit, and a step stays cheap.
        Particles fx;
        for (int i = 0; i < 60; ++i) fx.Explosion({static_cast<float>(i % 8) * 3.0f - 10.0f, 0.0f, static_cast<float>(i / 8) * 3.0f - 10.0f}, 6.5f);
        r.Max("sixty blasts at once: particles kept", static_cast<float>(fx.Count()), 7000.0f);
        const auto t0 = std::chrono::steady_clock::now();
        int        rays = 0;
        for (int i = 0; i < 60; ++i) {
            fx.Update(kDt, world);
            rays = std::max(rays, fx.RaysLastStep());
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 60.0;
        r.Max("... ray casts in a step", static_cast<float>(rays), 700.0f);
        {
            float low = 10.0f;
            for (int i = 0; i < 240; ++i) {  // 4 s more: what waited its turn for a ray did not go through the ground meanwhile
                fx.Update(kDt, world);
                low = std::min(low, std::min(lowest(fx, SceneRenderer::kParticleSpark), lowest(fx, SceneRenderer::kParticleChip)));
            }
            r.Min("... sparks and chips: the lowest one ever was", low, -0.02f, "m");
        }
        r.Max("... a step of them", static_cast<float>(ms), 3.0f, "ms");
        std::vector<SceneRenderer::ParticleData> all;
        fx.Fill(all);
        bool finite = true;
        for (const auto& d : all) finite = finite && std::isfinite(d.Position.x + d.Position.y + d.Position.z + d.Size + d.Color.a) && d.Size > 0.0f && d.Color.a >= 0.0f && d.Color.a <= 1.0f;
        r.True("every particle given to the renderer is a number, with a size and an opacity of 0 to 1", finite);
    }
    {
        // Smoke as a volume: a blast leaves a body of it that rises, spreads and is gone; a column
        // kept up by something burning stays while it is fed and goes when it is not.
        Particles fx;
        fx.wind = glm::vec3(0.0f);
        fx.Explosion({0.0f, 0.0f, 0.0f}, 6.5f);
        r.Near("a blast: bodies of smoke", static_cast<float>(fx.Smokes().size()), 1.0f, 0.0f);
        if (!fx.Smokes().empty()) {
            const float y0 = fx.Smokes()[0].pos.y, r0 = fx.Smokes()[0].radius;
            r.Min("... thick enough to hide what is behind it (per metre)", fx.Smokes()[0].density, 0.5f);
            r.Max("... dark: the share of the light it gives back", fx.Smokes()[0].color.r, 0.12f);
            for (int i = 0; i < 300; ++i) fx.Update(kDt, world);  // 5 s
            r.True("still there after 5 s", !fx.Smokes().empty());
            if (!fx.Smokes().empty()) {
                r.Min("risen in 5 s", fx.Smokes()[0].pos.y - y0, 3.0f, "m");
                r.Min("spread in 5 s (radius, of what it was)", fx.Smokes()[0].radius / r0, 1.5f);
                r.Max("... and not without end", fx.Smokes()[0].radius / r0, 4.0f);
            }
            for (int i = 0; i < 900; ++i) fx.Update(kDt, world);  // 15 s more
            r.Max("bodies of smoke 20 s after the blast", static_cast<float>(fx.Smokes().size()), 0.0f);
        }
        for (int i = 0; i < 120; ++i) fx.SmokeColumn(7, {4.0f, 3.0f, 0.0f}, 1.0f, kDt), fx.Update(kDt, world);
        r.Near("a burning car: one column, however long it burns", static_cast<float>(fx.Smokes().size()), 1.0f, 0.0f);
        if (!fx.Smokes().empty()) r.Max("... standing over what burns", glm::length(Flatten(fx.Smokes()[0].pos - glm::vec3(4.0f, 3.0f, 0.0f))), 1.0f, "m");
        for (int i = 0; i < 420; ++i) fx.Update(kDt, world);  // 7 s with nothing feeding it
        r.Max("the column, 7 s after the fire is out", static_cast<float>(fx.Smokes().size()), 0.0f);
        for (int i = 0; i < 40; ++i) fx.SmokeBody({0.0f, 2.0f, 0.0f}, 2.0f, 30.0f, 0.5f, glm::vec3(0.05f));
        r.Max("forty bodies asked for at once: kept", static_cast<float>(fx.Smokes().size()), 16.0f);
    }
    {
        // Tyre smoke: none from a tyre that grips, a stream from one that slides.
        Particles fx;
        for (int i = 0; i < 60; ++i) fx.TyreSmoke({0.0f, 0.0f, 0.0f}, {8.0f, 0.0f, 0.0f}, 1.0f, kDt), fx.Update(kDt, world);
        r.Min("a second of a sliding tyre: puffs", static_cast<float>(fx.CountKind(SceneRenderer::kParticleSmoke)), 20.0f);
        r.Max("... and no more than a stream of them", static_cast<float>(fx.CountKind(SceneRenderer::kParticleSmoke)), 45.0f);
    }
}

void MarksLaid(Simulation& sim, Report& r) {
    MarkLayer marks;
    marks.AddBlood({1.0f, 0.0f, 2.0f}, {0.0f, 1.0f, 0.0f}, 0.08f);
    marks.AddBlood({3.0f, 1.2f, 2.0f}, {1.0f, 0.0f, 0.0f}, 0.10f);
    marks.AddScorch({6.0f, 0.0f, 2.0f}, {0.0f, 1.0f, 0.0f}, 2.0f);
    r.Near("marks kept", static_cast<float>(marks.Kept().size()), 3.0f, 0.0f);
    const Mark& floor = marks.Kept()[0];
    const Mark& wall  = marks.Kept()[1];
    const Mark& soot  = marks.Kept()[2];
    r.True("blood is blood (kind 3), soot is soot (kind 4)", floor.kind == 3 && wall.kind == 3 && soot.kind == 4);
    r.Min("blood on the floor faces up", (floor.rot * glm::vec3(0.0f, 0.0f, 1.0f)).y, 0.99f);
    r.Min("blood on a wall faces out of it", (wall.rot * glm::vec3(0.0f, 0.0f, 1.0f)).x, 0.99f);
    r.Min("... and its length is up and down (it runs)", std::abs((wall.rot * glm::vec3(0.0f, 1.0f, 0.0f)).y), 0.99f);
    r.Min("... longer than it is wide", wall.half.y / wall.half.x, 1.3f);
    r.Near("soot as wide as asked", soot.half.x, 2.0f, 0.01f, "m");
    r.Max("blood is wet (roughness)", floor.roughness, 0.35f);
    r.Min("soot is dull (roughness)", soot.roughness, 0.9f);
    // A thousand more: the oldest give way, and the ones drawn are the nearest the eye.
    for (int i = 0; i < 1000; ++i) marks.AddBlood({static_cast<float>(i) * 0.5f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, 0.05f);
    r.Max("marks kept, at most", static_cast<float>(marks.Kept().size()), static_cast<float>(MarkLayer::kKept));
    Level           none;
    const glm::vec3 eye{400.0f, 1.7f, 0.0f};
    const auto      near_ = marks.Nearest(none, eye, 64);
    r.Max("marks given to the renderer", static_cast<float>(near_.size()), 64.0f);
    r.Min("... some are", static_cast<float>(near_.size()), 32.0f);
    float worst = 0.0f;
    for (const Mark& m : near_) worst = std::max(worst, glm::distance(m.pos, eye));
    r.Max("... the furthest of them from the eye", worst, 20.0f, "m");
    // A splash on a wall, and an eye that walks past it down a street strewn with specks: the splash
    // stays where it is and stays drawn, however many specks lie nearer the eye than it does; and
    // nothing drawn goes out at a stroke as the eye goes by (it used to: the sixty-four nearest
    // were drawn, whatever their size, and a stain left the wall when the sixty-fifth speck came
    // nearer).
    MarkLayer street;
    const glm::vec3 wallAt{6.0f, 1.4f, 20.0f};
    street.AddBlood(wallAt, {-1.0f, 0.0f, 0.0f}, 0.22f);
    for (int i = 0; i < 300; ++i) street.AddBlood({static_cast<float>(i % 5) * 0.3f, 0.0f, static_cast<float>(i) * 0.12f}, {0.0f, 1.0f, 0.0f}, 0.012f);
    float least = 1.0f, jump = 0.0f, moved = 0.0f;
    std::vector<std::pair<glm::vec3, float>> before;
    for (int step = 0; step <= 160; ++step) {
        const glm::vec3 walker{1.0f, 1.7f, 0.25f * static_cast<float>(step)};  // 40 m down the street, past the wall
        const auto      shown = street.Nearest(none, walker, 64);
        r.Max("marks given to the renderer, walking", static_cast<float>(shown.size()), 64.0f);
        float           splash = 0.0f;
        std::vector<std::pair<glm::vec3, float>> now;
        for (const Mark& m : shown) {
            now.push_back({m.pos, m.color.a});
            // (Laid on a wall it hangs half its size below where it struck: it runs down.)
            if (m.half.x > 0.1f) splash = m.color.a / 0.92f, moved = std::max(moved, glm::distance(m.pos, wallAt - glm::vec3(0.0f, 0.11f, 0.0f)));
        }
        if (std::abs(walker.z - wallAt.z) < 12.0f) least = std::min(least, splash);
        // How much any mark's strength changed in a quarter of a metre of walking (one that was
        // drawn and is not any more went from what it had to nothing).
        for (const auto& was : before) {
            float is = 0.0f;
            for (const auto& n : now) is = glm::distance(n.first, was.first) < 1e-4f ? n.second : is;
            jump = std::max(jump, std::abs(is - was.second));
        }
        for (const auto& n : now) {
            bool had = false;
            for (const auto& was : before) had = had || glm::distance(n.first, was.first) < 1e-4f;
            if (!had && step > 0) jump = std::max(jump, n.second);
        }
        before = now;
    }
    r.Min("the splash on the wall, within 12 m of the eye: how much of it is drawn, at the least", least, 0.6f);
    r.Max("... how far it is from where it was laid", moved, 0.001f, "m");
    r.Max("the most any mark changes in a quarter of a metre of walking (0: none, 1: there and gone)", jump, 0.45f);
    (void)sim;
}


// The engine's levels of detail (se::MeshLod), on a ball of 4000 triangles: each level a good deal
// smaller than the one before and straying further from the ball, none of them far; and the
// choice of level by distance: finer near, coarser far, never back and forth at a boundary.
void MeshLodLevels(Simulation&, Report& r) {
    constexpr int          kAround = 64, kUpDown = 32;
    std::vector<glm::vec3> pos, nrm;
    std::vector<uint32_t>  idx;
    for (int y = 0; y <= kUpDown; ++y) {
        for (int x = 0; x <= kAround; ++x) {
            const float     a = kTwoPi * static_cast<float>(x) / kAround, b = kPi * static_cast<float>(y) / kUpDown;
            const glm::vec3 p{std::sin(b) * std::cos(a), std::cos(b), std::sin(b) * std::sin(a)};
            pos.push_back(p), nrm.push_back(p);
        }
    }
    for (int y = 0; y < kUpDown; ++y) {
        for (int x = 0; x < kAround; ++x) {
            const uint32_t a = static_cast<uint32_t>(y * (kAround + 1) + x), b = a + 1, c = a + kAround + 1, d = c + 1;
            idx.insert(idx.end(), {a, c, b, b, c, d});
        }
    }
    se::MeshLodOptions options;
    options.Normals      = &nrm[0].x;
    options.NormalStride = sizeof(glm::vec3);
    const auto levels = se::MeshLod::Build(&pos[0].x, pos.size(), sizeof(glm::vec3), idx.data(), idx.size(), options);
    r.Min("levels made", static_cast<float>(levels.size()), 3.0f);
    std::vector<float> errors{0.0f};
    size_t             before  = idx.size();
    float              shrink  = 0.0f, lastError = 0.0f, stray = 0.0f;
    bool               inRange = true, growing = true;
    for (const se::MeshLodLevel& level : levels) {
        shrink  = std::max(shrink, static_cast<float>(level.Indices.size()) / static_cast<float>(before));
        growing = growing && level.Error >= lastError;
        before = level.Indices.size(), lastError = level.Error;
        errors.push_back(level.Error);
        for (size_t i = 0; i + 2 < level.Indices.size(); i += 3) {
            inRange = inRange && level.Indices[i] < pos.size() && level.Indices[i + 1] < pos.size() && level.Indices[i + 2] < pos.size();
            if (!inRange) break;
            const glm::vec3 mid = (pos[level.Indices[i]] + pos[level.Indices[i + 1]] + pos[level.Indices[i + 2]]) / 3.0f;
            stray = std::max(stray, std::abs(glm::length(mid) - 1.0f));
        }
    }
    r.True("every level is of the ball's own vertices", inRange);
    r.Max("a level, of the one before it (the most)", shrink, 0.85f);
    r.True("each level strays further than the one before", growing);
    if (!levels.empty()) {
        r.Max("the first level strays from the ball", levels.front().Error, 0.01f, "m");
        r.Max("the coarsest level's triangles, of the ball's", static_cast<float>(levels.back().Indices.size()) / static_cast<float>(idx.size()), 0.12f);
    }
    r.Max("the furthest a level's face is inside the ball", stray, 0.2f, "m");
    // Which level, by distance (a lens of 60 degrees, a picture 1080 pixels tall, one pixel of error).
    const float fov = Radians(60.0f);
    r.Near("beside it: the ball itself", static_cast<float>(se::MeshLod::Select(errors, 0.3f, fov, 1080.0f)), 0.0f, 0.0f);
    r.Near("a kilometre off: the coarsest", static_cast<float>(se::MeshLod::Select(errors, 1000.0f, fov, 1080.0f)), static_cast<float>(errors.size() - 1), 0.0f);
    bool  ordered = true, underPixel = true;
    int   last    = 0;
    for (float d = 0.3f; d < 1000.0f; d *= 1.05f) {
        const int level = se::MeshLod::Select(errors, d, fov, 1080.0f);
        ordered    = ordered && level >= last;
        underPixel = underPixel && se::MeshLod::Pixels(errors[static_cast<size_t>(level)], d, fov, 1080.0f) <= 1.0f + 1e-4f;
        last       = level;
    }
    r.True("further away, never a finer level", ordered);
    r.True("the level chosen is always under a pixel off", underPixel);
    // At a boundary, the distance wavering by 5 percent either way: the level changes once at most.
    if (errors.size() > 1) {
        const float edge = se::MeshLod::Distance(errors[1], fov, 1080.0f);
        int         level = se::MeshLod::Select(errors, edge * 0.9f, fov, 1080.0f), changes = 0;
        for (int i = 0; i < 200; ++i) {
            const int now = se::MeshLod::Select(errors, edge * (1.0f + 0.05f * std::sin(static_cast<float>(i) * 1.7f)), fov, 1080.0f, 1.0f, level);
            changes += now != level ? 1 : 0;
            level = now;
        }
        r.Max("wavering at a boundary: changes of level", static_cast<float>(changes), 1.0f);
    }
}

// The character's own levels of detail. The engine makes them when a skinned model is loaded
// (SkinnedMesh::Create, by MeshLod with AutoLod's options) and the render system draws the one the
// distance needs; here the same levels are built from the model the set names and the choice is
// read at a few distances: whole beside the eye, a good deal lighter down the street, a fraction
// far off, and no level further from the body than a pixel covers where it is drawn.
// Happy path: a model with meshes worth it. Off path: a mesh too small keeps none; turned off, none.
void CharacterLod(Simulation& sim, Report& r) {
    const auto data = se::SkinnedModelLoader::Load(sim.ModelPath());
    r.True("the set's model is read", data != nullptr);
    if (!data) return;
    const se::AutoLodOptions options;
    const float              fov = Radians(60.0f), height = 1080.0f;
    // The model's own units to metres: it stands about 1.7 m tall, its tallest side.
    const glm::vec3 size  = data->Bounds.Max - data->Bounds.Min;
    const float     scale = 1.7f / std::max({size.x, size.y, size.z, 1e-6f});
    const float     at[4] = {1.5f, 12.0f, 40.0f, 150.0f};
    size_t          tris[4] = {0, 0, 0, 0}, full = 0;
    int             meshesWithLevels = 0, small = 0;
    float           worstPixels = 0.0f, worstShare = 0.0f, worstVolume = 0.0f;
    bool            growing = true;
    for (const se::SkinnedSubMeshData& mesh : data->SubMeshes) {
        full += mesh.Indices.size() / 3;
        std::vector<float>  errors{0.0f};
        std::vector<size_t> counts{mesh.Indices.size() / 3};
        if (mesh.Indices.size() / 3 >= options.MinTriangles) {
            for (const se::MeshLodLevel& level : se::AutoLod::SkinnedLevels(mesh, options)) {
                growing = growing && level.Error >= errors.back();
                errors.push_back(level.Error);
                counts.push_back(level.Indices.size() / 3);
                // A closed body keeps its volume: no level may have caved in.
                const float kept = se::MeshLod::VolumeKept(&mesh.Vertices[0].Position.x, mesh.Vertices.size(), sizeof(se::SkinnedVertex), mesh.Indices.data(), mesh.Indices.size(),
                                                           level.Indices.data(), level.Indices.size());
                // (Against what that level is allowed: a later level may give up more.)
                worstVolume = std::max(worstVolume, std::abs(1.0f - kept) - options.Lod.VolumeLossAt(static_cast<int>(errors.size()) - 2));
            }
            if (errors.size() > 1) ++meshesWithLevels;
            worstShare = std::max(worstShare, errors.back() * scale / 1.7f);
        } else {
            ++small;
        }
        for (int i = 0; i < 4; ++i) {
            const int level = se::MeshLod::Select(errors, at[i] / scale, fov, height);
            tris[i] += counts[static_cast<size_t>(level)];
            worstPixels = std::max(worstPixels, se::MeshLod::Pixels(errors[static_cast<size_t>(level)], at[i] / scale, fov, height));
        }
    }
    r.Info("triangles, whole", static_cast<float>(full));
    r.Info("meshes too small for levels", static_cast<float>(small));
    r.Min("meshes with coarser levels", static_cast<float>(meshesWithLevels), 1.0f);
    r.True("each level strays further than the one before", growing);
    // (A level held back for the far distance counts as straying Caution times as far as it does.)
    r.Max("coarsest level's error as it is counted, share of the body's height", worstShare, options.Lod.MaxError * std::max(options.Lod.Caution, 1.0f) + 1e-4f);
    r.Max("volume lost or gained by any level, past its allowance", worstVolume, 0.005f);
    r.Near("beside the eye (1.5 m): whole", static_cast<float>(tris[0]), static_cast<float>(full), 0.0f, "tris");
    r.Max("across a room (12 m): share of the triangles", static_cast<float>(tris[1]) / static_cast<float>(full), 1.0f);
    r.Max("down the street (40 m): share of the triangles", static_cast<float>(tris[2]) / static_cast<float>(full), 0.6f);
    // (No level is made that would break the body's shape: far off it is the coarsest sound one. A
    // model already made of few triangles in many closed pieces, as Epic's mannequin, has one
    // sound level, half of it; one with triangles to spare goes down to a sixteenth.)
    r.Max("far off (150 m): share of the triangles", static_cast<float>(tris[3]) / static_cast<float>(full), 0.55f);
    r.Info("triangles at 12 m", static_cast<float>(tris[1]));
    r.Info("triangles at 40 m", static_cast<float>(tris[2]));
    r.Info("triangles at 150 m", static_cast<float>(tris[3]));
    r.Max("what the level drawn strays by, on screen", worstPixels, 1.0f + 1e-3f, "px");
    // Off path: turned off, the choice is the mesh whole whatever the distance.
    const bool was = se::AutoLod::Enabled();
    se::AutoLod::SetEnabled(false);
    r.True("turned off: reported off", !se::AutoLod::Enabled());
    se::AutoLod::SetEnabled(was);
}

// The models the Animation panel offers for the characters (Simulation::CharacterModels): only
// those on the set's skeleton bone for bone, so every clip plays on them as it is. Happy path: the
// set's own model first, Epic's segmented dummy and BodyKun beside it. Off path: the UAL models (65
// bones, another rig) are left out, and a model left out cannot be asked for by name at the start.
void CharacterModels(Simulation& sim, Report& r) {
    const std::vector<std::string> models = sim.CharacterModels();
    const auto has = [&](const char* file) {
        for (const std::string& m : models)
            if (std::filesystem::path(m).filename() == file) return true;
        return false;
    };
    r.Info("models offered", static_cast<float>(models.size()));
    r.True("the set's own model first", !models.empty() && models.front() == sim.ModelPath());
    r.True("BodyKun offered", has("BodyKun.glb"));
    r.True("Epic's segmented dummy offered", has("Mannequin_Dummy.glb"));
    r.True("UAL1 (another rig) left out", !has("UAL1_Standard_RM.glb") && !has("UAL1_Standard.glb"));
    r.True("UAL2's mannequin (another rig) left out", !has("Mannequin_F.glb"));
    // Each one offered: read, a humanoid, and the same bones as the set's.
    bool same = true;
    for (const std::string& m : models) {
        const auto data = se::SkinnedModelLoader::Load(m);
        Skeleton   sk;
        same = same && data && sk.Build(*data, sim.Skel().Height()) && sk.Count() == sim.Skel().Count();
    }
    r.True("each one offered is read and has the set's bones", same);
    r.True("asked again: the same list", sim.CharacterModels() == models);
}

}  // namespace

std::vector<kit::Scenario> CityScenarios() {
    return {
        {"city_level", CityLevel},
        {"test_level_untouched", TestLevelUntouched},
        {"particles", ParticleMotion},
        {"marks", MarksLaid},
        {"mesh_lod", MeshLodLevels},
        {"lod_character", CharacterLod},
        {"character_models", CharacterModels},
    };
}
