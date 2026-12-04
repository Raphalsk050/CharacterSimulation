// What there is to hear (world/Sound.h), checked without a loudspeaker: the list the director
// makes of a step of the simulation is read as it is. Steps where feet come down and of the kind
// the body is making, one bang a round whatever the load, the right tail for the distance, the
// reload's noises in their order, what a round hits, rounds that pass close, blasts near and far,
// engines by their revs; and what distance does to a sound.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <filesystem>
#include <string>

#include "TestKit.h"
#include "sim/Police.h"
#include "world/Sound.h"

using namespace kit;
using namespace loco;

namespace {

std::unique_ptr<Simulation> Flat(Report& r) {
    auto        sim = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.flatLevel = true, opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    if (!sim->Init(opt, &err)) r.True((std::string("the level loads: ") + err).c_str(), false), sim.reset();
    return sim;
}

// What was said in a stretch of the simulation.
struct Said {
    std::vector<Sound> all;
    std::vector<float> at;  // when each
    std::vector<glm::vec3> feet;  // ... and where the player's feet were then
    int Count(Cue cue) const {
        int n = 0;
        for (const Sound& s : all) n += s.cue == cue ? 1 : 0;
        return n;
    }
    float First(Cue cue) const {
        for (size_t i = 0; i < all.size(); ++i) {
            if (all[i].cue == cue) return at[i];
        }
        return -1.0f;
    }
};

Said Listen(Simulation& sim, SoundDirector& director, float seconds, const std::function<PlayerControls(float)>& script, const glm::vec3* ear = nullptr, std::vector<EngineSound>* engines = nullptr) {
    Said              heard;
    std::vector<Sound> now;
    for (int i = 0; i < static_cast<int>(seconds * 60.0f); ++i) {
        const float t = static_cast<float>(i) * kDt;
        sim.Step(script ? script(t) : PlayerControls{}, kDt);
        now.clear();
        if (engines) engines->clear();
        director.Step(sim, ear ? *ear : sim.Player().HeadWorld(), kDt, now, engines);
        for (const Sound& s : now) heard.all.push_back(s), heard.at.push_back(t), heard.feet.push_back(sim.Player().Position());
    }
    return heard;
}

void SoundHear(Simulation&, Report& r) {
    r.Near("inside its own distance a sound is at its full level", Hear(1.0f, 2.0f).gain, 1.0f, 0.0f);
    r.Near("at twice that distance, half", Hear(4.0f, 2.0f).gain, 0.5f, 0.01f);
    bool falling = true, bounded = true;
    for (float d = 0.5f; d < 400.0f; d += 0.5f) {
        const loco::Heard a = Hear(d, 10.0f), b = Hear(d + 0.5f, 10.0f);
        falling = falling && b.gain <= a.gain + 1e-6f && (b.cutoff <= a.cutoff + 1e-3f || a.cutoff == 0.0f);
        bounded = bounded && a.gain >= 0.0f && a.gain <= 1.0f && std::isfinite(a.cutoff) && a.delay >= 0.0f;
    }
    r.True("further off, never louder and never brighter", falling);
    r.True("always between nothing and its full level", bounded);
    r.Near("thirty times its distance off: gone", Hear(300.0f, 10.0f).gain, 0.0f, 0.0f);
    r.Near("it arrives at the speed of sound: a second for 343 m", Hear(343.0f, 100.0f).delay, 1.0f, 0.001f, "s");
    r.Near("near, the air takes nothing of it", Hear(3.0f, 2.0f).cutoff, 0.0f, 0.0f, "Hz");
    r.Max("two hundred metres off, nothing over", Hear(200.0f, 60.0f).cutoff, 3000.0f, "Hz");
    // How loud a thing each is.
    r.Near("a step, sixty metres off: not heard", Hear(60.0f, Info(Cue::StepWalk).ref).gain, 0.0f, 0.0f);
    r.Min("a rifle shot, three hundred metres off: heard", Hear(300.0f, Info(Cue::ShotRifle).ref).gain, 0.05f);
    r.Min("a blast, a kilometre off: heard", Hear(1000.0f, Info(Cue::BlastFar).ref).gain, 0.05f);
    r.True("a shot is a louder thing than a step, and a blast than a shot", Info(Cue::ShotRifle).ref > 8.0f * Info(Cue::StepRun).ref && Info(Cue::Boom).ref > Info(Cue::ShotRifle).ref);
    for (int c = 0; c < static_cast<int>(Cue::Count); ++c) {
        const CueInfo& info = Info(static_cast<Cue>(c));
        r.True((std::string("cue ") + std::to_string(c) + " (" + info.folder + "): a level, a distance and a pitch that make sense").c_str(),
               info.ref > 0.5f && info.ref < 400.0f && info.gain > 0.0f && info.gain <= 1.0f && info.jitter >= 0.0f && info.jitter < 0.2f);
    }
}

void SoundSteps(Simulation&, Report& r) {
    auto sim = Flat(r);
    if (!sim) return;
    SoundDirector director;
    Character&    p = sim->Player();
    Run(*sim, 0.5f, nullptr);
    // Standing: nothing.
    Said heard = Listen(*sim, director, 3.0f, nullptr);
    r.Near("standing still for three seconds: steps", static_cast<float>(director.steps), 0.0f, 0.0f);
    r.Near("... sounds of any kind", static_cast<float>(heard.all.size()), 0.0f, 0.0f);
    // Walking.
    Listen(*sim, director, 1.0f, [](float) { PlayerControls c = Move(1.0f); c.walk = true; return c; });
    heard = Listen(*sim, director, 6.0f, [](float) { PlayerControls c = Move(1.0f); c.walk = true; return c; });
    const int walked = heard.Count(Cue::StepWalk);
    r.Min("walking for six seconds: steps", static_cast<float>(walked), 8.0f);
    r.Max("... and no more than feet come down", static_cast<float>(walked), 15.0f);
    r.Near("... none of them a run's", static_cast<float>(heard.Count(Cue::StepRun)), 0.0f, 0.0f);
    float nearest = 1e9f, furthest = 0.0f, least = 1e9f, last = -1.0f;
    for (size_t i = 0; i < heard.all.size(); ++i) {
        if (heard.all[i].cue != Cue::StepWalk) continue;
        furthest = std::max(furthest, glm::length(Flatten(heard.all[i].pos - heard.feet[i])));
        nearest  = std::min(nearest, heard.all[i].gain);
        if (last >= 0.0f) least = std::min(least, heard.at[i] - last);
        last = heard.at[i];
    }
    r.Min("... the shortest time between two of them", least, 0.2f, "s");
    r.Max("... each where the feet are (at the most, from them)", furthest, 0.6f, "m");
    r.Min("... each with a level", nearest, 0.2f);
    // Running: more of them, a run's, louder.
    Listen(*sim, director, 1.5f, [](float) { PlayerControls c = Move(1.0f); c.sprint = true; return c; });
    heard = Listen(*sim, director, 5.0f, [](float) { PlayerControls c = Move(1.0f); c.sprint = true; return c; });
    const int ran = heard.Count(Cue::StepRun);
    r.Min("running for five seconds: a run's steps", static_cast<float>(ran), 10.0f);
    r.Max("... and no more than feet come down", static_cast<float>(ran), 24.0f);
    r.Min("... more to the second than walking", static_cast<float>(ran) / 5.0f - static_cast<float>(walked) / 6.0f, 0.4f);
    r.Max("... a walk's among them", static_cast<float>(heard.Count(Cue::StepWalk)), 2.0f);
    r.Min("... cloth moving with them", static_cast<float>(heard.Count(Cue::Cloth)), 6.0f);
    // A jump: the push, and the landing.
    Listen(*sim, director, 1.5f, nullptr);
    const int landings = director.landings;
    heard = Listen(*sim, director, 2.5f, [](float t) { PlayerControls c = Move(1.0f); c.jump = t > 0.5f && t < 0.52f; return c; });
    r.Near("a jump: pushes off", static_cast<float>(heard.Count(Cue::Jump)), 1.0f, 0.0f);
    r.Near("... landings", static_cast<float>(director.landings - landings), 1.0f, 0.0f);
    r.True("... the push before the landing", heard.First(Cue::Jump) >= 0.0f && heard.First(Cue::Land) > heard.First(Cue::Jump));
    // Crouched: quieter.
    Listen(*sim, director, 1.0f, [](float) { PlayerControls c = Move(1.0f); c.walk = true; c.crouch = true; return c; });
    heard = Listen(*sim, director, 4.0f, [](float) { PlayerControls c = Move(1.0f); c.walk = true; c.crouch = true; return c; });
    float crouched = 0.0f;
    int   n = 0;
    for (const Sound& s : heard.all) {
        if (s.cue == Cue::StepWalk || s.cue == Cue::StepStrafe) crouched += s.gain, ++n;
    }
    r.Min("crouched and walking: steps", static_cast<float>(n), 3.0f);
    r.Max("... their level", n ? crouched / static_cast<float>(n) : 9.0f, 0.42f);
}

void SoundWeapons(Simulation&, Report& r) {
    auto sim = Flat(r);
    if (!sim) return;
    SoundDirector director;
    Character&    p = sim->Player();
    auto round = [&](float up = 0.0f) {
        BulletShot shot;
        shot.shooter = 0;
        shot.from    = p.ChestWorld() + p.Forward() * 0.6f;
        shot.dir     = glm::normalize(p.Forward() + kUp * up);
        const int prop = p.WeaponProp(p.Equipped());
        shot.weapon  = sim->Props()[static_cast<size_t>(prop)].def.weapon;
        const int pellets = std::max(shot.weapon.pellets, 1);
        for (int k = 0; k < pellets; ++k) sim->Fire(shot);
    };
    std::vector<Sound> now;
    auto fire = [&](const glm::vec3& ear, float up = 0.3f) {
        sim->Step(PlayerControls{}, kDt);
        round(up);
        now.clear();
        director.Step(*sim, ear, kDt, now);
        Said heard;
        heard.all = now;
        return heard;
    };
    // A pistol, three rounds.
    sim->GiveWeapon(p, WeaponModel::Pistol, true);
    Run(*sim, 1.2f, nullptr);
    int shot = 0, tail = 0, mech = 0;
    for (int k = 0; k < 3; ++k) {
        const Said h = fire(p.HeadWorld());
        shot += h.Count(Cue::ShotPistol), tail += h.Count(Cue::TailPistol), mech += h.Count(Cue::MechPistol);
        Run(*sim, 0.3f, nullptr);
    }
    r.Near("three pistol rounds: bangs", static_cast<float>(shot), 3.0f, 0.0f);
    r.Near("... tails", static_cast<float>(tail), 3.0f, 0.0f);
    r.Near("... the action working", static_cast<float>(mech), 3.0f, 0.0f);
    // From far off: the rumble, not the near tail; and nothing of the action.
    {
        const glm::vec3 far_ = p.Position() + glm::vec3(0.0f, 1.6f, 120.0f);
        const Said     h    = fire(far_);
        r.Near("a pistol round heard from 120 m: bangs", static_cast<float>(h.Count(Cue::ShotPistol)), 1.0f, 0.0f);
        r.Near("... its far tail", static_cast<float>(h.Count(Cue::TailFar)), 1.0f, 0.0f);
        r.Near("... its near tail", static_cast<float>(h.Count(Cue::TailPistol)), 0.0f, 0.0f);
        r.Near("... the action (nobody hears that from there)", static_cast<float>(h.Count(Cue::MechPistol)), 0.0f, 0.0f);
        Run(*sim, 0.3f, nullptr);
    }
    // A shotgun: one bang for the whole load.
    sim->GiveWeapon(p, WeaponModel::Shotgun, true);
    Run(*sim, 1.5f, nullptr);
    {
        const int   prop    = p.WeaponProp(p.Equipped());
        const int   pellets = sim->Props()[static_cast<size_t>(prop)].def.weapon.pellets;
        const Said h       = fire(p.HeadWorld());
        r.Min("a shotgun's load: pellets", static_cast<float>(pellets), 2.0f);
        r.Near("... bangs", static_cast<float>(h.Count(Cue::ShotShotgun)), 1.0f, 0.0f);
        r.Near("... tails", static_cast<float>(h.Count(Cue::TailShotgun)), 1.0f, 0.0f);
        Run(*sim, 0.5f, nullptr);
    }
    // A rifle; and a submachine gun is the same recording, higher.
    sim->GiveWeapon(p, WeaponModel::Rifle, true);
    Run(*sim, 1.5f, nullptr);
    float rifle = 0.0f, smg = 0.0f;
    {
        const Said h = fire(p.HeadWorld());
        r.Near("a rifle round: bangs", static_cast<float>(h.Count(Cue::ShotRifle)), 1.0f, 0.0f);
        for (const Sound& s : h.all) rifle = s.cue == Cue::ShotRifle ? s.pitch : rifle;
        Run(*sim, 0.5f, nullptr);
    }
    sim->GiveWeapon(p, WeaponModel::Smg, true);
    Run(*sim, 1.5f, nullptr);
    {
        const Said h = fire(p.HeadWorld());
        for (const Sound& s : h.all) smg = s.cue == Cue::ShotRifle ? s.pitch : smg;
        r.Min("a submachine gun's bang is pitched this much above a rifle's", smg - rifle, 0.08f);
        Run(*sim, 0.5f, nullptr);
    }
    // Reloading: the magazine out, the new one in, the action let go, in that order.
    sim->GiveWeapon(p, WeaponModel::Pistol, true);
    Run(*sim, 1.5f, nullptr);
    {
        // (With rounds gone from it: a full weapon is not reloaded.)
        sim->Props()[static_cast<size_t>(p.WeaponProp(p.Equipped()))].ammo = 2;
        const int   handled = director.handling;
        const Said h = Listen(*sim, director, 4.0f, [](float t) { PlayerControls c; c.reload = t < 0.03f; return c; });
        r.Near("a reload: magazines out", static_cast<float>(h.Count(Cue::ClipOut)), 1.0f, 0.0f);
        r.Near("... magazines in", static_cast<float>(h.Count(Cue::ClipIn)), 1.0f, 0.0f);
        r.True("... out before in", h.First(Cue::ClipOut) >= 0.0f && h.First(Cue::ClipIn) > h.First(Cue::ClipOut));
        r.Min("... noises of handling in all", static_cast<float>(director.handling - handled), 2.0f);
    }
    // Drawing a weapon.
    {
        const Said h = Listen(*sim, director, 2.0f, [](float t) { PlayerControls c; c.equip = t < 0.03f ? 0 : -1; return c; });
        r.Near("putting the weapon away: the sound of it", static_cast<float>(h.Count(Cue::Draw)), 1.0f, 0.0f);
    }
}

void SoundImpacts(Simulation&, Report& r) {
    auto sim = Flat(r);
    if (!sim) return;
    SoundDirector director;
    Character&    p = sim->Player();
    sim->GiveWeapon(p, WeaponModel::Pistol, true);
    Run(*sim, 1.2f, nullptr);
    std::vector<Sound> now;
    auto listen = [&](const glm::vec3& ear) {
        now.clear();
        director.Step(*sim, ear, kDt, now);
        Said heard;
        heard.all = now;
        return heard;
    };
    BulletShot shot;
    shot.weapon = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
    // Into the ground.
    {
        sim->Step(PlayerControls{}, kDt);
        shot.shooter = 0;
        shot.from    = p.ChestWorld() + p.Forward() * 0.6f;
        shot.dir     = glm::normalize(p.Forward() - kUp * 0.4f);
        sim->Fire(shot);
        const Said h = listen(p.HeadWorld());
        r.Near("a round into the ground: what it hits is heard", static_cast<float>(h.Count(Cue::ImpactWall)), 1.0f, 0.0f);
        r.Near("... no round passes the one who fired it", static_cast<float>(h.Count(Cue::Whiz) + h.Count(Cue::WhizFar)), 0.0f, 0.0f);
        Run(*sim, 0.3f, nullptr);
    }
    // Somebody else's, past the listener's ear.
    {
        const glm::vec3 ear = p.HeadWorld();
        for (float miss : {0.8f, 6.0f, 20.0f}) {
            sim->Step(PlayerControls{}, kDt);
            shot.shooter = -1;
            shot.from    = ear + glm::vec3(miss, 0.2f, 40.0f);
            shot.dir     = glm::vec3(0.0f, 0.0f, -1.0f);
            sim->Fire(shot);
            const Said h = listen(ear);
            char        name[96];
            std::snprintf(name, sizeof(name), "somebody's round passing %.1f m from the ear: ", miss);
            r.Near((std::string(name) + "close passes").c_str(), static_cast<float>(h.Count(Cue::Whiz)), miss < 3.0f ? 1.0f : 0.0f, 0.0f);
            r.Near((std::string(name) + "passes further off").c_str(), static_cast<float>(h.Count(Cue::WhizFar)), miss >= 3.0f && miss < 9.0f ? 1.0f : 0.0f, 0.0f);
            Run(*sim, 0.2f, nullptr);
        }
    }
    // A blast: near, all of it; from a quarter of a kilometre, its rumble, and late.
    for (float off : {12.0f, 250.0f}) {
        sim->Step(PlayerControls{}, kDt);
        const glm::vec3 at = p.Position() + glm::vec3(0.0f, 0.3f, 40.0f);
        sim->Explode(at, 6.0f, 0.0f, 0.0f, -1);
        const glm::vec3 ear = at + glm::vec3(off, 1.4f, 0.0f);
        const Said     h   = listen(ear);
        if (off < 80.0f) {
            r.Near("a blast twelve metres off: the bang", static_cast<float>(h.Count(Cue::Boom)), 1.0f, 0.0f);
            r.Near("... its noise", static_cast<float>(h.Count(Cue::BlastNoise)), 1.0f, 0.0f);
            r.Near("... its body", static_cast<float>(h.Count(Cue::BlastBody)), 1.0f, 0.0f);
            r.Min("... bits of it after", static_cast<float>(h.Count(Cue::Shrapnel)), 1.0f);
            r.Near("... the far rumble", static_cast<float>(h.Count(Cue::BlastFar)), 0.0f, 0.0f);
        } else {
            r.Near("a blast 250 m off: the far rumble", static_cast<float>(h.Count(Cue::BlastFar)), 1.0f, 0.0f);
            r.Near("... the near bang", static_cast<float>(h.Count(Cue::Boom)), 0.0f, 0.0f);
            r.Min("... which arrives after", Hear(glm::distance(at, ear), Info(Cue::BlastFar).ref).delay, 0.7f, "s");
        }
        Run(*sim, 0.3f, nullptr);
    }
    r.Min("blasts counted", static_cast<float>(director.blasts), 2.0f);
}

void SoundEngines(Simulation&, Report& r) {
    auto sim = Flat(r);
    if (!sim) return;
    SoundDirector director;
    Car* car = sim->PutPlayerInCar("hatchback", {0.0f, 0.0f, 0.0f}, 0.0f);
    r.True("the player is at a wheel", car != nullptr);
    if (!car) return;
    std::vector<EngineSound> engines;
    Listen(*sim, director, 1.0f, nullptr, nullptr, &engines);
    r.Near("one car: engines said", static_cast<float>(engines.size()), 1.0f, 0.0f);
    if (engines.empty()) return;
    r.True("... running", engines[0].on);
    const float idle = engines[0].rpm;
    r.Min("... idling at", idle, 400.0f, "rpm");
    r.Max("... and no more than", idle, 1500.0f, "rpm");
    float most = 0.0f, pedal = 0.0f;
    Listen(*sim, director, 3.0f, [&](float) {
        PlayerControls c;
        c.throttle = 1.0f;
        if (!engines.empty()) most = std::max(most, engines[0].rpm), pedal = std::max(pedal, engines[0].throttle);
        return c;
    }, nullptr, &engines);
    r.Min("foot down for three seconds: the revs rise to", most, idle + 1500.0f, "rpm");
    r.Min("... the pedal is said", pedal, 0.8f);
    r.Min("... and it is going", engines[0].speed, 8.0f, "m/s");
    // The wheel hard over with the handbrake on: tyres slide.
    float skid = 0.0f;
    Listen(*sim, director, 2.0f, [&](float) {
        PlayerControls c;
        c.steer = 1.0f, c.handbrake = true;
        if (!engines.empty()) skid = std::max(skid, engines[0].skid);
        return c;
    }, nullptr, &engines);
    r.Min("the wheel hard over and the handbrake on: tyres sliding", skid, 0.3f);
    // Stopped and got out of: silent.
    Listen(*sim, director, 3.0f, [](float) { PlayerControls c; c.brake = 1.0f; c.handbrake = true; return c; }, nullptr, &engines);
    Listen(*sim, director, 4.0f, [](float t) { PlayerControls c; c.vehicle = t < 0.03f; return c; }, nullptr, &engines);
    r.True("got out of: the engine is off", !engines.empty() && !engines[0].on);
    r.Max("... and nothing slides", engines.empty() ? 1.0f : engines[0].skid, 0.02f);
}

// The recordings, where they have been put (scripts\sounds.ps1): every cue has some. (They are not
// in the repository: with none there, said and not judged.)
void SoundAssets(Simulation&, Report& r) {
    const std::filesystem::path root = std::filesystem::path(LOCO_ASSETS_DIR) / "sounds";
    std::error_code             ec;
    if (!std::filesystem::exists(root, ec)) {
        r.Info("recordings: none installed (scripts\\sounds.ps1)", 0.0f);
        return;
    }
    int total = 0;
    for (int c = 0; c < static_cast<int>(Cue::Count); ++c) {
        const CueInfo& info = Info(static_cast<Cue>(c));
        if (!*info.folder) continue;
        int n = 0;
        for (const auto& e : std::filesystem::directory_iterator(root / info.folder, ec)) n += e.path().extension() == ".wav" ? 1 : 0;
        r.Min((std::string("recordings of ") + info.folder).c_str(), static_cast<float>(n), 2.0f);
        total += n;
    }
    r.Min("recordings in all", static_cast<float>(total), 150.0f);
}

// What it costs, and that a fight does not ask for more sounds than can be played.
void SoundCost(Simulation&, Report& r) {
    auto        sim = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level = "police";
    if (!sim->Init(opt, &err)) {
        r.True((std::string("the level loads: ") + err).c_str(), false);
        return;
    }
    sim->Player().tuning.god = true;
    SoundDirector      director;
    std::vector<Sound> now;
    double             ms = 0.0;
    int                most = 0, total = 0, steps = 0;
    for (int i = 0; i < 30 * 60; ++i) {
        sim->Step(PlayerControls{}, kDt);
        now.clear();
        const auto t0 = std::chrono::steady_clock::now();
        director.Step(*sim, sim->Player().HeadWorld(), kDt, now);
        ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        most = std::max(most, static_cast<int>(now.size()));
        total += static_cast<int>(now.size());
        ++steps;
        for (const Sound& s : now) {
            if (!std::isfinite(s.gain) || !std::isfinite(s.pitch) || !std::isfinite(s.pos.x) || s.gain < 0.0f || s.pitch <= 0.0f) r.True("every sound is a number", false);
        }
    }
    r.Max("working out what is heard of a step with six officers fighting, on average", static_cast<float>(ms / steps), 0.15f, "ms");
    r.Max("the most sounds asked for in one step", static_cast<float>(most), 24.0f);
    r.Max("sounds a second in thirty seconds of fight, on average", static_cast<float>(total) / 30.0f, 60.0f);
    r.Min("the squad's shots are heard", static_cast<float>(director.shots), 5.0f);
    r.Min("... and their feet", static_cast<float>(director.steps), 20.0f);
}

}  // namespace

// The space a sound is in (SoundDirector::Space): a room rings short and close, the open does
// not ring at all; a shot's outdoor echo (its tail recording) is not heard in a room; a wall between
// a sound and the ear takes it down and dulls it.
void SoundRooms(Simulation& sim, Report& r) {
    sim.Reset();
    Character& p  = sim.Player();
    auto       at = [&](const char* marker) {
        sim.TeleportPlayerTo(marker);
        Run(sim, 0.4f, nullptr);
        return SoundDirector::Space(sim, p.HeadWorld());
    };
    const Acoustics room = at("apartment"), out = at("track");
    std::printf("##   apartment: closed %.2f roof %.2f open %.2f size %.1f m decay %.2f s wet %.2f early %.3f s\n", room.closed, room.roof, room.open, room.size, room.decay, room.wet, room.early);
    std::printf("##   track:     closed %.2f roof %.2f open %.2f size %.1f m decay %.2f s wet %.2f early %.3f s\n", out.closed, out.roof, out.open, out.size, out.decay, out.wet, out.early);
    r.prefix = "apartment";
    r.Min("closed in (share of ways that meet a wall)", room.closed, 0.9f);
    r.Near("a roof over it", room.roof, 1.0f, 0.01f);
    // (A furnished living room rings some 0.4 to 0.7 s; bare, a second.)
    r.Near("rings (RT60)", room.decay, 0.6f, 0.35f, "s");
    r.Min("... loud enough to hear the room", room.wet, 0.3f);
    r.Max("first reflection (a wall a few metres off)", room.early, 0.03f, "s");
    r.Max("a shot's outdoor echo in here", TailIn(room), 0.05f);
    r.prefix = "track (open air)";
    r.Min("open", out.open, 0.55f);
    r.Max("no ring", out.wet, 0.08f);
    r.Min("a shot's outdoor echo", TailIn(out), 0.9f);
    r.prefix.clear();
    // A shot in the room and one out on the track: the tail only outside.
    SoundDirector director;
    auto          shotAt = [&](const char* marker) {
        sim.Reset();
        // (The player afresh: a reset makes the people again, and the one from before is gone. Held
        // over the reset, this read freed memory and missed the bang when the suite ran before it.)
        Character& p = sim.Player();
        sim.TeleportPlayerTo(marker);
        sim.GiveWeapon(p, WeaponModel::Pistol, true);
        Run(sim, 1.2f, nullptr);
        director.Reset();
        std::vector<Sound> now;
        director.Step(sim, p.HeadWorld(), kDt, now);
        BulletShot shot;
        shot.shooter = 0;
        shot.from    = p.ChestWorld() + p.Forward() * 0.6f;
        shot.dir     = p.Forward();
        r.True((std::string("the pistol in the hand to fire, ") + marker).c_str(), p.WeaponProp(p.Equipped()) >= 0);
        if (p.WeaponProp(p.Equipped()) < 0) return std::pair<float, float>(0.0f, 0.0f);
        shot.weapon  = sim.Props()[static_cast<size_t>(p.WeaponProp(p.Equipped()))].def.weapon;
        sim.Step(PlayerControls{}, kDt);
        sim.Fire(shot);
        now.clear();
        director.Step(sim, p.HeadWorld(), kDt, now);
        float bang = 0.0f, tail = 0.0f;
        for (const Sound& s : now) {
            if (s.cue == Cue::ShotPistol) bang = s.gain;
            if (s.cue == Cue::TailPistol) tail = s.gain;
        }
        return std::pair<float, float>(bang, tail);
    };
    const auto inRoom = shotAt("apartment"), outside = shotAt("track");
    r.Near("a pistol fired in the apartment: the bang", inRoom.first, 1.0f, 0.0f);
    r.Max("... its outdoor tail", inRoom.second, 0.05f);
    r.Near("fired on the track: the bang", outside.first, 1.0f, 0.0f);
    r.Min("... its outdoor tail", outside.second, 0.9f);
    // A wall between: from inside the apartment to the track.
    sim.Reset();
    Character& q = sim.Player();
    sim.TeleportPlayerTo("apartment");
    Run(sim, 0.2f, nullptr);
    const glm::vec3 inside = q.Position();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.2f, nullptr);
    const glm::vec3 ear = q.HeadWorld();
    r.Min("from inside the apartment to the track: behind walls", SoundDirector::Occlusion(sim, inside, ear), 0.5f);
    r.Near("... and in the open, 10 m off: nothing between", SoundDirector::Occlusion(sim, q.Position() + q.Forward() * 10.0f, ear), 0.0f, 0.0f);
    r.Max("through a wall: quieter", OccludedGain(1.0f), 0.35f);
    r.True("... and duller (a cut-off, lower the more is in the way)", OccludedCutoff(1.0f) > 0.0f && OccludedCutoff(1.0f) < OccludedCutoff(0.35f));
    r.Near("nothing in the way: no cut-off", OccludedCutoff(0.0f), 0.0f, 0.0f);
}

// The water's sounds, in the water lab (the sea made still): steps going into the sea turn into
// wading and the shoe on the bottom goes quiet; treading water stirs it now and then; a head going
// under lets out bubbles; things going in splash by their weight, a round with a plip. On the
// test level, with no water, none of it.
void SoundWater(Simulation&, Report& r) {
    auto        sim = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level = "water";
    if (!sim->Init(opt, &err) || !sim->GetWater() || sim->GetWater()->Volumes().empty() || sim->GetLevel().fields.empty()) {
        r.True(("the water lab loads, with its water: " + err).c_str(), false);
        return;
    }
    {
        Water*      w = sim->GetWater();
        WaterVolume v = w->Volumes()[0];
        v.waves.clear(), v.current = glm::vec2(0.0f);
        w->Clear(), w->Add(v);
    }
    const auto&   f = sim->GetLevel().fields[0];
    SoundDirector director;
    auto walk = [&](float z, float seconds) {
        sim->TeleportPlayer({-4.0f, f.Height(-4.0f, z) + 0.05f, z}, 0.0f);
        Listen(*sim, director, 1.0f, nullptr);
        return Listen(*sim, director, seconds, [](float) { PlayerControls c = Move(1.0f); c.walk = true; return c; });
    };
    auto shoe = [](Cue c) { return c == Cue::StepWalk || c == Cue::StepRun || c == Cue::StepStrafe || c == Cue::StepBack || c == Cue::StepRunBack; };
    // ---- Dry sand ----
    Said  heard = walk(-44.0f, 4.0f);
    float dryLevel = 0.0f;
    int   dry = 0;
    for (const Sound& s : heard.all) {
        if (shoe(s.cue)) dryLevel += s.gain, ++dry;
    }
    dryLevel /= std::max(dry, 1);
    r.Min("dry sand: steps", static_cast<float>(dry), 4.0f);
    r.Near("... no wading", static_cast<float>(heard.Count(Cue::Wade)), 0.0f, 0.0f);
    // ---- Into the sea, deeper and deeper ----
    heard = walk(-25.0f, 9.0f);
    int   shallowSteps = 0, deepSteps = 0, shallowWades = 0, deepWades = 0;
    float shallowStep = 0.0f, shallowWade = 0.0f, deepWade = 0.0f;
    for (size_t i = 0; i < heard.all.size(); ++i) {
        const Sound& s   = heard.all[i];
        const float  wet = sim->WaterDepth(heard.feet[i]);
        if (shoe(s.cue)) {
            if (wet > 0.1f && wet < 0.35f) shallowStep += s.gain, ++shallowSteps;
            if (wet > 0.5f) ++deepSteps;
        }
        if (s.cue == Cue::Wade) {
            if (wet < 0.35f) shallowWade += s.gain, ++shallowWades;
            if (wet > 0.5f) deepWade += s.gain, ++deepWades;
        }
    }
    r.Info("into the sea: water at the feet at the end", sim->WaterDepth(sim->Player().Position()), "m");
    r.Min("into the sea: wading", static_cast<float>(heard.Count(Cue::Wade)), 6.0f);
    r.Min("... in shallow water and in deep", static_cast<float>(std::min(shallowWades, deepWades)), 1.0f);
    r.Min("... louder deeper", deepWades && shallowWades ? deepWade / deepWades - shallowWade / shallowWades : -1.0f, 0.05f);
    r.Max("... the shoe on the bottom quieter in shallow water", shallowSteps ? shallowStep / shallowSteps : 9.0f, 0.85f * dryLevel);
    r.Near("... and not heard at all over the knees", static_cast<float>(deepSteps), 0.0f, 0.0f);
    // ---- Out of one's depth: treading water ----
    sim->TeleportPlayer({0.0f, 0.3f, 12.0f}, 0.0f);
    Listen(*sim, director, 2.0f, nullptr);
    heard = Listen(*sim, director, 8.0f, nullptr);
    r.Min("treading water for 8 s: stirs the water", static_cast<float>(heard.Count(Cue::Wade)), 3.0f);
    r.Max("... now and then, not on and on", static_cast<float>(heard.Count(Cue::Wade)), 6.0f);
    r.Near("... no steps", static_cast<float>(heard.Count(Cue::StepWalk) + heard.Count(Cue::StepRun)), 0.0f, 0.0f);
    // ---- Off the tower into the pit: a big splash, bubbles under ----
    if (sim->TeleportPlayerTo("agua_torre")) {
        Listen(*sim, director, 1.0f, nullptr);
        heard = Listen(*sim, director, 7.0f, [](float t) { return t < 1.0f ? Move(1.0f) : PlayerControls{}; });
        r.Near("off the tower: a big splash", static_cast<float>(heard.Count(Cue::SplashBig)), 1.0f, 0.0f);
        r.Near("... not a small one too", static_cast<float>(heard.Count(Cue::SplashSmall)), 0.0f, 0.0f);
        r.Min("... bubbles once under", static_cast<float>(heard.Count(Cue::Bubbles)), 1.0f);
        r.Max("... not a stream of them", static_cast<float>(heard.Count(Cue::Bubbles)), 5.0f);
    } else {
        r.True("the tower's marker", false);
    }
    // ---- Things dropped in: by weight ----
    auto drop = [&](const PropDef& d, const glm::vec3& at) {
        sim->AddProp(d, {at, kQuatIdentity});
        return Listen(*sim, director, 3.0f, nullptr);
    };
    heard = drop(PropLibrary::Brick(), {6.0f, 3.0f, 0.0f});
    r.Near("a brick from 3 m: a small splash", static_cast<float>(heard.Count(Cue::SplashSmall)), 1.0f, 0.0f);
    r.Near("... not a big one", static_cast<float>(heard.Count(Cue::SplashBig)), 0.0f, 0.0f);
    PropDef steel;
    steel.name = "steel_block", steel.shape.type = ShapeDesc::Box, steel.shape.half = glm::vec3(0.12f), steel.mass = 108.0f;
    heard = drop(steel, {-6.0f, 3.0f, 0.0f});
    r.Near("108 kg of steel from 3 m: a big splash", static_cast<float>(heard.Count(Cue::SplashBig)), 1.0f, 0.0f);
    float steelPitch = 0.0f;
    for (const Sound& s : heard.all) {
        if (s.cue == Cue::SplashBig) steelPitch = s.pitch;
    }
    r.Max("... lower than the player's (75 kg)", steelPitch, 1.25f - 0.12f * std::log10(76.0f));
    // ---- A round into the water ----
    {
        // (from 2 m over open water, down into it)
        sim->TeleportPlayerTo("agua_pier");
        Listen(*sim, director, 1.0f, nullptr);
        BulletShot shot;
        shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
        shot.shooter = 0;
        shot.from    = {6.0f, 2.0f, -2.0f};
        shot.dir     = glm::normalize(glm::vec3(0.0f, -1.0f, 1.0f));
        sim->Fire(shot);
        // (what the shot did, read before the next step clears it)
        heard = Said{};
        director.Step(*sim, sim->Player().HeadWorld(), kDt, heard.all);
        r.Near("a round into the water: a plip", static_cast<float>(heard.Count(Cue::BulletPlip)), 1.0f, 0.0f);
        r.Near("... not a splash", static_cast<float>(heard.Count(Cue::SplashBig) + heard.Count(Cue::SplashSmall)), 0.0f, 0.0f);
    }
    // ---- The test level: no water, none of its sounds ----
    {
        auto flat = Flat(r);
        if (!flat) return;
        SoundDirector dry2;
        Listen(*flat, dry2, 1.0f, nullptr);
        Listen(*flat, dry2, 5.0f, [](float) { return Move(1.0f); });
        r.True("test level, walking: steps", dry2.steps > 4);
        r.Near("... no wading, splashes or bubbles", static_cast<float>(dry2.wades + dry2.splashes + dry2.bubbles), 0.0f, 0.0f);
    }
}

std::vector<kit::Scenario> SoundScenarios() {
    return {
        {"sound_hear", SoundHear}, {"sound_steps", SoundSteps}, {"sound_weapons", SoundWeapons}, {"sound_impacts", SoundImpacts},
        {"sound_engines", SoundEngines}, {"sound_assets", SoundAssets}, {"sound_cost", SoundCost}, {"sound_rooms", SoundRooms},
        {"sound_water", SoundWater},
    };
}
