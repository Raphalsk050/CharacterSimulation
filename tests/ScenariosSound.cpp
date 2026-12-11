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
#include "world/Nature.h"
#include "world/EngineSynth.h"
#include "world/Sound.h"
#include "world/TerrainPaint.h"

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
    // A jump: the push, and the landing. Back at the spawn first: the walk and the runs above end
    // near the floor's edge (60 m out), and a jump from there went over it (2026-12-11).
    sim->TeleportPlayer(glm::vec3(0.0f), 0.0f);
    Listen(*sim, director, 1.5f, nullptr);
    const int landings = director.landings;
    heard = Listen(*sim, director, 2.5f, [](float t) { PlayerControls c = Move(1.0f); c.jump = t > 0.5f && t < 0.52f; return c; });
    r.Near("a jump: pushes off", static_cast<float>(heard.Count(Cue::Jump)), 1.0f, 0.0f);
    r.Near("... landings", static_cast<float>(director.landings - landings), 1.0f, 0.0f);
    r.True("... the push before the landing", heard.First(Cue::Jump) >= 0.0f && heard.First(Cue::Land) > heard.First(Cue::Jump));
    r.True("... on its feet after it", sim->Player().State() != BodyState::Ragdoll && sim->Player().State() != BodyState::Dead);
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

// When a step is heard (2026-12-10, the user: the steps sounded late): as the heel strikes, not
// once the whole sole is down and still (the clip's contact flag). Measured 2026-12-11: walking,
// the heel comes within 1 cm of the floor 170 to 200 ms before the flag, so most walking steps are
// heard at the strike, ahead of it but less than half a step (0.25 s) ahead; running, the flag
// comes with the heel, so a run's steps are heard with it, never well ahead. Both: as many steps
// as the flag has feet coming down (none twice, none lost).
void SoundStepTiming(Simulation&, Report& r) {
    auto sim = Flat(r);
    if (!sim) return;
    Run(*sim, 0.5f, nullptr);
    for (const bool sprint : {false, true}) {
        const std::string gait = sprint ? "running: " : "walking: ";
        auto              script = [&] {
            PlayerControls c = Move(1.0f);
            c.walk = !sprint, c.sprint = sprint;
            return c;
        };
        SoundDirector      director;
        std::vector<Sound> now;
        for (int i = 0; i < 90; ++i) sim->Step(script(), kDt), now.clear(), director.Step(*sim, sim->Player().HeadWorld(), kDt, now);  // (up to speed)
        const int   steps0 = director.steps, strike0 = director.stepsAtStrike, leads0 = director.strikeLeads;
        const float lead0  = director.strikeLead;
        bool        down[2] = {true, true};
        int         edges   = 0;
        for (int i = 0; i < 6 * 60; ++i) {
            sim->Step(script(), kDt);
            now.clear();
            director.Step(*sim, sim->Player().HeadWorld(), kDt, now);
            const auto& db = sim->Player().Debug();
            for (int s = 0; s < 2; ++s) {
                const bool on = db.contact[s] > (down[s] ? 0.35f : 0.65f);
                edges += on && !down[s] ? 1 : 0, down[s] = on;
            }
        }
        const int   steps = director.steps - steps0, strikes = director.stepsAtStrike - strike0, leads = director.strikeLeads - leads0;
        const float lead  = leads > 0 ? (director.strikeLead - lead0) / static_cast<float>(leads) : 0.0f;
        std::printf("##   %s%d steps, %d at the heel's strike, the flag %d feet down; heard %.0f ms ahead of it on average\n", gait.c_str(), steps, strikes, edges, lead * 1000.0f);
        r.Min((gait + "steps in six seconds").c_str(), static_cast<float>(steps), sprint ? 10.0f : 8.0f);
        r.Max((gait + "as many as the flag has feet down (none twice, none lost)").c_str(), std::abs(static_cast<float>(steps - edges)), 2.0f);
        if (!sprint) {
            r.Min((gait + "most heard as the heel strikes").c_str(), steps > 0 ? static_cast<float>(strikes) / static_cast<float>(steps) : 0.0f, 0.7f);
            r.Min((gait + "... ahead of the flag").c_str(), lead, 0.02f, "s");
            r.Max("... but less than half a step ahead", lead, 0.25f, "s");
        } else {
            r.Max((gait + "heard with the flag, the heel down with it").c_str(), lead, 0.05f, "s");
        }
    }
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
    // The surface pack: each ground's steps and scrapes ("folder/name" lists, files name_NN.wav).
    auto count = [&](const std::string& list) {
        int    n    = 0;
        size_t from = 0;
        while (from < list.size()) {
            size_t end = list.find(';', from);
            if (end == std::string::npos) end = list.size();
            const std::string entry = list.substr(from, end - from);
            from                    = end + 1;
            const size_t slash      = entry.rfind('/');
            for (const auto& e : std::filesystem::directory_iterator(root / entry.substr(0, slash), ec)) {
                const std::string stem = e.path().stem().string();
                n += stem.rfind(entry.substr(slash + 1) + "_", 0) == 0 && e.path().extension() == ".wav" ? 1 : 0;
            }
        }
        return n;
    };
    for (int g = 1; g < kGrounds; ++g) {
        const GroundInfo& gi = Info(static_cast<Ground>(g));
        r.Min((std::string("steps on ") + gi.name).c_str(), static_cast<float>(count(gi.steps)), 4.0f);
        r.Min((std::string("... scrapes on ") + gi.name).c_str(), static_cast<float>(count(gi.scuffs)), 2.0f);
    }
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

// The engine loops (world/EngineSynth.h), by measurement: each joins on to itself, its strongest
// tone is the firing, its resonances stay put while the revs go up eight times, a V8 is not a four,
// and the two loops the loudspeaker plays at any revs are neighbours, bent only a little.
float ToneAt(const std::vector<float>& x, float hz) {
    double re = 0.0, im = 0.0;
    const double w = 6.283185307179586 * hz / kEngineRate;
    for (size_t i = 0; i < x.size(); ++i) re += x[i] * std::cos(w * i), im += x[i] * std::sin(w * i);
    return static_cast<float>(std::sqrt(re * re + im * im) / x.size());
}
float Centre(const std::vector<float>& x) {
    double up = 0.0, down = 0.0;
    for (float hz = 160.0f; hz <= 6000.0f; hz += 20.0f) {  // (over the firing itself at idle: the part the pipe and the body colour)
        const float a = ToneAt(x, hz);
        up += a * a * hz, down += a * a;
    }
    return static_cast<float>(up / std::max(down, 1e-12));
}
void SoundEngineLoops(Simulation&, Report& r) {
    const char* names[] = {"four", "six", "eight", "diesel"};
    float       half[4] = {};
    for (int kind = 0; kind < static_cast<int>(EngineKind::Count); ++kind) {
        r.prefix = names[kind];
        float worstSeam = 0.0f, worstTone = 1e9f, lowCentre = 0.0f, highCentre = 0.0f, quiet = 1e9f, loud = 0.0f;
        for (int k = 0; k < kEngineLoops; ++k) {
            const std::vector<float> x = MakeEngineLoop(static_cast<EngineKind>(kind), kEngineRpm[k], static_cast<uint32_t>(kind * 16 + k + 1));
            r.True("a second long", static_cast<int>(x.size()) == kEngineRate);
            float step = 0.0f, most = 0.0f;
            double sq = 0.0;
            for (size_t i = 1; i < x.size(); ++i) step = std::max(step, std::abs(x[i] - x[i - 1]));
            for (float v : x) most = std::max(most, std::abs(v)), sq += v * v;
            worstSeam = std::max(worstSeam, std::abs(x.front() - x.back()) / std::max(step, 1e-6f));
            r.Max("no clipping", most, 1.0f);
            const float rms = static_cast<float>(std::sqrt(sq / x.size()));
            quiet = std::min(quiet, rms), loud = std::max(loud, rms);
            // The firing and its first overtones against a tone that is none of the engine's.
            const float fire = EngineFiringHz(static_cast<EngineKind>(kind), kEngineRpm[k]);
            const float own  = ToneAt(x, fire) + ToneAt(x, 2.0f * fire) + ToneAt(x, 3.0f * fire);
            const float off  = ToneAt(x, 1.37f * fire) + ToneAt(x, 2.37f * fire) + ToneAt(x, 3.37f * fire);
            worstTone        = std::min(worstTone, own / std::max(off, 1e-9f));
            if (k == 0) lowCentre = Centre(x);
            if (k == kEngineLoops - 1) highCentre = Centre(x);
            if (k == 1) half[kind] = ToneAt(x, 0.5f * fire) / std::max(ToneAt(x, fire), 1e-9f);
        }
        r.Max("the join: the step across it against the largest step inside", worstSeam, 1.0f);
        r.Min("the firing and its overtones against tones between them, the least", worstTone, 6.0f);
        r.Min("level: the quietest loop against the loudest", quiet / loud, 0.5f);
        r.Info("middle of the sound at 840 revs", lowCentre, "Hz");
        r.Info("middle of the sound at 7080 revs", highCentre, "Hz");
        // The revs go up 8.4 times; a loop played faster would take its middle up as much.
        r.Max("the middle of the sound rises far less than the revs", highCentre / lowCentre, 4.5f);
        r.Min("... but it does rise", highCentre / lowCentre, 1.15f);
    }
    r.prefix.clear();
    r.Info("half the firing rate against the firing: four", half[0]);
    r.Info("half the firing rate against the firing: eight", half[2]);
    r.Min("a V8 burbles: half the firing rate, against a four's", half[2] / std::max(half[0], 1e-6f), 3.0f);
    {
        const std::vector<float> a = MakeEngineLoop(EngineKind::Four, 2280.0f, 1u), b = MakeEngineLoop(EngineKind::Diesel, 2280.0f, 1u);
        auto band = [](const std::vector<float>& x) {
            float in = 0.0f, all = 0.0f;
            for (float hz = 60.0f; hz <= 4000.0f; hz += 20.0f) {
                const float t = ToneAt(x, hz);
                all += t * t;
                if (hz >= 1800.0f && hz <= 3000.0f) in += t * t;
            }
            return in / std::max(all, 1e-12f);
        };
        r.Min("a diesel has more of its clatter than a four (2 to 3 kHz against the whole)", band(b) / std::max(band(a), 1e-9f), 1.5f);
    }
    {
        const std::vector<float> roll = MakeRollLoop(7u);
        float                    step = 0.0f;
        for (size_t i = 1; i < roll.size(); ++i) step = std::max(step, std::abs(roll[i] - roll[i - 1]));
        r.Max("rolling tyres: the join", std::abs(roll.front() - roll.back()) / std::max(step, 1e-6f), 1.0f);
    }
    // Which loops play: neighbours, each bent little while it is heard, never a jump in what is heard.
    float bent = 0.0f, power = 0.0f, jump = 0.0f;
    bool  neighbours = true;
    float lastA = -1.0f, lastB = -1.0f;
    int   lastLoopA = -1;
    for (float rpm = 600.0f; rpm <= 8200.0f; rpm += 5.0f) {
        const EngineBlend b = BlendEngine(rpm);
        neighbours          = neighbours && b.b == b.a + 1 && b.a >= 0 && b.b < kEngineLoops;
        const float wa = std::cos(b.mix * 1.5707963f), wb = std::sin(b.mix * 1.5707963f);
        if (wa > 0.3f) bent = std::max(bent, std::abs(std::log2(b.pitchA)));
        if (wb > 0.3f) bent = std::max(bent, std::abs(std::log2(b.pitchB)));
        power = std::max(power, std::abs(wa * wa + wb * wb - 1.0f));
        // Going over to the next pair, the loop both pairs share keeps its level.
        if (lastLoopA >= 0 && b.a != lastLoopA) jump = std::max(jump, std::abs(wa - lastB));
        else if (lastLoopA >= 0) jump = std::max(jump, std::max(std::abs(wa - lastA), std::abs(wb - lastB)));
        lastA = wa, lastB = wb, lastLoopA = b.a;
    }
    r.True("the two loops played are neighbours, at any revs", neighbours);
    r.Max("a loop that is heard is bent by, the most", bent, 0.75f, "octaves");
    r.Max("the two together: power off 1", power, 0.001f);
    r.Max("level of a loop from one step of the revs to the next, the most", jump, 0.05f);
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
    int onSand = 0;
    for (const Sound& s : heard.all) {
        if (shoe(s.cue)) dryLevel += s.gain, ++dry, onSand += s.ground == Ground::Sand ? 1 : 0;
    }
    dryLevel /= std::max(dry, 1);
    r.Min("dry sand: steps", static_cast<float>(dry), 4.0f);
    r.Near("... each on sand", static_cast<float>(onSand), static_cast<float>(dry), 0.0f);
    r.Near("... no wading", static_cast<float>(heard.Count(Cue::Wade)), 0.0f, 0.0f);
    // ---- Into the sea, deeper and deeper ----
    heard = walk(-25.0f, 9.0f);
    int   shallowSteps = 0, deepSteps = 0, shallowWades = 0, deepWades = 0, inPuddle = 0;
    float shallowStep = 0.0f, shallowWade = 0.0f, deepWade = 0.0f;
    for (size_t i = 0; i < heard.all.size(); ++i) {
        const Sound& s   = heard.all[i];
        const float  wet = sim->WaterDepth(heard.feet[i]);
        if (shoe(s.cue)) {
            if (wet > 0.1f && wet < 0.35f) shallowStep += s.gain, ++shallowSteps, inPuddle += s.ground == Ground::Puddle ? 1 : 0;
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
    r.Near("... the shoe in shallow water: in water (the puddle set)", static_cast<float>(inPuddle), static_cast<float>(shallowSteps), 0.0f);
    // ---- Out of one's depth: treading water ----
    sim->TeleportPlayer({0.0f, 0.3f, 12.0f}, 0.0f);
    Listen(*sim, director, 2.0f, nullptr);
    heard = Listen(*sim, director, 8.0f, nullptr);
    r.Min("treading water for 8 s: stirs the water", static_cast<float>(heard.Count(Cue::Wade)), 3.0f);
    r.Max("... now and then, not on and on", static_cast<float>(heard.Count(Cue::Wade)), 6.0f);
    r.Near("... no steps", static_cast<float>(heard.Count(Cue::StepWalk) + heard.Count(Cue::StepRun)), 0.0f, 0.0f);
    // ---- Off the tower into the pit: a big splash, bubbles under ----
    if (sim->TeleportPlayerTo("water_tower")) {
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
        sim->TeleportPlayerTo("water_pier");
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

// What a foot comes down on (SoundDirector::GroundUnder), and that each step says it: the names
// (a box's finish, a terrain layer's role), a terrain painted in layers (the Blender demo map), the
// test level's boxes, a crate, nothing under the foot at all. (The water lab's sand and shallows:
// sound_water.)
void SoundGround(Simulation& sim, Report& r) {
    // ---- The names ----
    const struct {
        Surface surface;
        Ground  ground;
    } kBoxes[] = {{Surface::Wood, Ground::Wood},       {Surface::Grain, Ground::Wood},     {Surface::Metal, Ground::Metal},       {Surface::Stone, Ground::Concrete},
                  {Surface::Slab, Ground::Concrete},      {Surface::Fabric, Ground::Carpet},  {Surface::Asphalt, Ground::Asphalt},   {Surface::Grass, Ground::Grass},
                  {Surface::Water, Ground::Puddle},    {Surface::Floor, Ground::Concrete}, {Surface::Concrete, Ground::Concrete}, {Surface::Brick, Ground::Concrete},
                  {Surface::Rubber, Ground::Concrete}, {Surface::Paint, Ground::Concrete}};
    for (const auto& k : kBoxes)
        r.True((std::string("a box's finish ") + std::to_string(static_cast<int>(k.surface)) + " is " + Info(k.ground).name).c_str(), GroundOf(k.surface) == k.ground);
    const struct {
        const char* role;
        Ground      ground;
    } kRoles[] = {{"mud", Ground::Mud},         {"mud_rocks", Ground::Mud},       {"mud_leaves", Ground::Mud},    {"trail_rocks", Ground::Gravel},     {"seabed_rocks", Ground::Gravel},
                  {"beach", Ground::Sand},      {"seabed", Ground::Sand},         {"rock", Ground::Concrete},     {"mossy_rock", Ground::Concrete},    {"trail", Ground::Dirt},
                  {"forest_soil", Ground::Dirt}, {"forest_floor", Ground::Leaves}, {"forest_litter", Ground::Leaves}, {"forest", Ground::Leaves},   {"leafy_grass", Ground::Grass},
                  {"dry_leaves", Ground::Leaves},
                  {"grass", Ground::Grass},     {"Ground.MUD", Ground::Mud},      {"road_asphalt", Ground::Asphalt}, {"something_else", Ground::Dirt}, {"", Ground::Dirt},
                  // The kits made from the user's texture pack (scripts/ground_kits.py).
                  {"ground.kit.grass", Ground::Grass}, {"ground.kit.forest_floor", Ground::Leaves}, {"ground.kit.moss", Ground::Grass}, {"ground.kit.mud", Ground::Mud},
                  {"ground.kit.dirt", Ground::Dirt}, {"ground.kit.dirt_road", Ground::Dirt}, {"ground.kit.soil_mixed", Ground::Dirt}, {"ground.kit.sand", Ground::Sand},
                  {"ground.kit.desert_sand", Ground::Sand}, {"ground.kit.beach_sand", Ground::Sand}, {"ground.kit.gravel", Ground::Gravel}, {"ground.kit.rubble", Ground::Gravel},
                  {"ground.kit.river_rock", Ground::Gravel}, {"ground.kit.snow", Ground::Snow}, {"ground.kit.rock", Ground::Concrete}, {"ground.kit.cliff_rock", Ground::Concrete},
                  {"ground.kit.boulder", Ground::Concrete}, {"ground.kit.asphalt_road", Ground::Asphalt}, {"ground.kit.sidewalk", Ground::Concrete}, {"ground.kit.puddle", Ground::Puddle}};
    for (const auto& k : kRoles) r.True((std::string("a layer called '") + k.role + "' is " + Info(k.ground).name).c_str(), GroundOfRole(k.role) == k.ground);
    r.True("a layer with no name at all: dirt", GroundOfRole(nullptr) == Ground::Dirt);
    bool listed = std::string(Info(Ground::Concrete).steps).empty();
    for (int g = 1; g < kGrounds; ++g) listed = listed && *Info(static_cast<Ground>(g)).steps && *Info(static_cast<Ground>(g)).scuffs && Info(static_cast<Ground>(g)).gain > 0.0f;
    r.True("concrete plays the cues' own set; every other ground lists its steps and scrapes", listed);
    bool feet = true;
    for (Cue c : {Cue::StepWalk, Cue::StepRun, Cue::StepStrafe, Cue::StepBack, Cue::StepRunBack, Cue::Scuff, Cue::Pivot, Cue::Jump, Cue::Land}) feet = feet && IsFootCue(c);
    for (Cue c : {Cue::HandPlant, Cue::BodyFall, Cue::Cloth, Cue::ShotRifle, Cue::Wade, Cue::ImpactWall}) feet = feet && !IsFootCue(c);
    r.True("the foot cues: steps, scuffs, turns, jumps, landings (not hands, cloth, wading)", feet);

    // ---- The test level's boxes: the finish of the one under the foot ----
    sim.Reset();
    const Level& L      = sim.GetLevel();
    int          tried  = 0, wrong = 0;
    bool         seen[kGrounds] = {};
    for (const LevelBox& b : L.boxes) {
        if (!b.collide || b.walkway || !b.visible || std::abs(b.rot.w) < 0.999f || b.half.x < 0.2f || b.half.z < 0.2f) continue;
        const glm::vec3 top = b.center + kUp * b.half.y;
        RayHit          hit;
        if (sim.WaterDepth(top) > 0.01f || !sim.Physics().Raycast(top + kUp * 0.4f, top - kUp * 0.6f, hit, Layer::Static | Layer::Walkway | Layer::Prop | Layer::Vehicle | Layer::Debris) ||
            hit.body != b.body)
            continue;
        ++tried;
        const Ground g = SoundDirector::GroundUnder(sim, top);
        wrong += g == GroundOf(b.surface) ? 0 : 1;
        seen[static_cast<int>(g)] = true;
    }
    int kinds = 0;
    for (bool k : seen) kinds += k ? 1 : 0;
    r.Min("test level: box tops stood on", static_cast<float>(tried), 20.0f);
    r.Near("... each the ground of its finish", static_cast<float>(wrong), 0.0f, 0.0f);
    r.Min("... grounds among them", static_cast<float>(kinds), 3.0f);
    // A crate, and nothing at all under the foot.
    {
        const glm::vec3 at = sim.Player().Position() + glm::vec3(3.0f, 0.0f, 0.0f);
        sim.AddProp(PropLibrary::Crate(), {at + kUp * 0.4f, kQuatIdentity});
        Run(sim, 1.0f, nullptr);
        RayHit hit;
        sim.Physics().Raycast(at + kUp * 2.0f, at - kUp * 0.5f, hit, Layer::Prop);
        r.True("a crate's top: wood", hit.hit && SoundDirector::GroundUnder(sim, hit.point) == Ground::Wood);
        r.True("nothing under the foot (high in the air): concrete, the cues' own set", SoundDirector::GroundUnder(sim, at + kUp * 40.0f) == Ground::Concrete);
    }

    // ---- The terrain demo: its painted layers ----
    auto        demo = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level     = "scene:maps/terrain_demo/scene.json";
    opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    if (!demo->Init(opt, &err) || demo->GetLevel().fields.size() != 1 || !demo->GetLevel().fields[0].weights) {
        r.True(("the terrain demo loads, painted: " + err).c_str(), false);
        return;
    }
    const Level&             D = demo->GetLevel();
    const LevelHeightfield&  f = D.fields[0];
    auto                     topLayer = [&](float x, float z, float* weight) {
        const auto w   = TerrainWeights(f, x, z);
        int        top = 0;
        for (int k = 1; k < static_cast<int>(f.layers.size()); ++k)
            if (w[static_cast<size_t>(k)] > w[static_cast<size_t>(top)]) top = k;
        if (weight) *weight = w[static_cast<size_t>(top)];
        return top;
    };
    auto clearOfPlants = [&](float x, float z) {
        for (const LevelBox& b : D.boxes)
            if (std::abs(b.center.x - x) < b.half.x + 0.6f && std::abs(b.center.z - z) < b.half.z + 0.6f) return false;
        return true;
    };
    // Where each layer is all there is: the ground there is the layer's.
    const float width = static_cast<float>(f.columns - 1) * f.spacing, depth = static_cast<float>(f.rows - 1) * f.spacing;
    int         found = 0, right = 0;
    for (int k = 0; k < static_cast<int>(f.layers.size()); ++k) {
        bool done = false;
        for (float z = f.corner.y + 2.0f; z < f.corner.y + depth - 2.0f && !done; z += 1.0f) {
            for (float x = f.corner.x + 2.0f; x < f.corner.x + width - 2.0f && !done; x += 1.0f) {
                float w = 0.0f;
                if (topLayer(x, z, &w) != k || w < 0.85f || !clearOfPlants(x, z)) continue;
                const Ground g    = SoundDirector::GroundUnder(*demo, {x, f.Height(x, z), z});
                const Ground want = GroundOfRole(f.layers[static_cast<size_t>(k)].role.c_str());
                ++found, right += g == want ? 1 : 0, done = true;
                if (g != want) r.Info((std::string("layer ") + f.layers[static_cast<size_t>(k)].role + " heard as " + Info(g).name).c_str(), 0.0f);
            }
        }
    }
    r.Min("terrain demo: layers found painted alone somewhere", static_cast<float>(found), 4.0f);
    r.Near("... the ground there is the layer's", static_cast<float>(right), static_cast<float>(found), 0.0f);
    // Walking the path: each step says the layer most of the ground under it is.
    SoundDirector director;
    Run(*demo, 0.5f, nullptr);
    const Said heard = Listen(*demo, director, 6.0f, [](float) {
        PlayerControls c;
        c.move = {0.0f, 1.0f};
        c.walk = true;
        return c;
    });
    int stepped = 0, matched = 0, counted = 0;
    for (const Sound& s : heard.all) {
        if (s.cue != Cue::StepWalk && s.cue != Cue::StepStrafe && s.cue != Cue::StepRun) continue;
        ++stepped;
        matched += s.ground == GroundOfRole(f.layers[static_cast<size_t>(topLayer(s.pos.x, s.pos.z, nullptr))].role.c_str()) ? 1 : 0;
    }
    for (int n : director.stepsOn) counted += n;
    r.Min("terrain demo, walking the path: steps", static_cast<float>(stepped), 6.0f);
    r.Min("... on the layer under the foot (share)", stepped ? static_cast<float>(matched) / static_cast<float>(stepped) : 0.0f, 0.9f);
    r.Near("... each counted by its ground", static_cast<float>(counted), static_cast<float>(director.steps), 0.0f);
    r.Near("... none on concrete", static_cast<float>(director.stepsOn[static_cast<int>(Ground::Concrete)]), 0.0f, 0.0f);
}

// The ground sounds level (tools/blender/make_ground_sounds.py): a patch for every ground.* role of
// nature.json, the kits from the user's pack among them (scripts/ground_kits.py). Every role has its
// patch; every kit has its four maps; each patch is heard as its role says, the concrete between
// them as concrete; the grounds a step can sound like on terrain are all there; walking the first
// row, each step on the patch under it.
void SoundGroundLevel(Simulation&, Report& r) {
    auto        lvl = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level     = "scene:maps/ground_sounds/scene.json";
    opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    if (!lvl->Init(opt, &err) || lvl->GetLevel().fields.empty()) {
        r.True(("the ground sounds level loads: " + err).c_str(), false);
        return;
    }
    const Level&                   L     = lvl->GetLevel();
    const std::vector<std::string> roles = Nature::Get().Roles("ground.");
    r.Near("a patch for every ground role of nature.json", static_cast<float>(L.fields.size()), static_cast<float>(roles.size()), 0.0f);
    int  kits = 0, whole = 0, right = 0, between = 0, betweenRight = 0;
    bool seen[kGrounds] = {};
    for (const LevelHeightfield& f : L.fields) {
        if (f.layers.size() != 1) {
            r.True(("one layer on each patch: " + std::to_string(f.layers.size())).c_str(), false);
            continue;
        }
        const std::string& role = f.layers[0].role;
        if (role.rfind("ground.kit.", 0) == 0) {
            const NatureTextures t = Nature::Get().Textures(role);
            ++kits, whole += !t.colour.empty() && !t.height.empty() && !t.normal.empty() && !t.arm.empty() ? 1 : 0;
            if (t.colour.empty() || t.height.empty() || t.normal.empty() || t.arm.empty())
                r.Info((role + ": a map missing (colour, height, normal, ARM)").c_str(), 0.0f);
        }
        const float  w = static_cast<float>(f.columns - 1) * f.spacing, d = static_cast<float>(f.rows - 1) * f.spacing;
        const float  x = f.corner.x + 0.5f * w, z = f.corner.y + 0.5f * d;
        const Ground g = SoundDirector::GroundUnder(*lvl, {x, f.Height(x, z), z});
        right += g == GroundOfRole(role.c_str()) ? 1 : 0;
        seen[static_cast<int>(g)] = true;
        if (g != GroundOfRole(role.c_str())) r.Info((role + " heard as " + Info(g).name).c_str(), 0.0f);
        // Half a metre past its edge, on the floor between the patches (or round them).
        const glm::vec3 off{f.corner.x - 0.5f, -0.03f, z};
        bool            onOther = false;
        for (const LevelHeightfield& o : L.fields) onOther = onOther || o.Covers(off.x, off.z);
        if (!onOther) ++between, betweenRight += SoundDirector::GroundUnder(*lvl, off) == Ground::Concrete ? 1 : 0;
    }
    r.Min("kits from the user's pack on the level", static_cast<float>(kits), 20.0f);
    r.Near("... each with its colour, height, normal and ARM", static_cast<float>(whole), static_cast<float>(kits), 0.0f);
    r.Near("each patch heard as its role says", static_cast<float>(right), static_cast<float>(L.fields.size()), 0.0f);
    r.Min("the floor between the patches: concrete (places)", static_cast<float>(between), 6.0f);
    r.Near("... concrete at each", static_cast<float>(betweenRight), static_cast<float>(between), 0.0f);
    std::string missing;
    for (Ground g : {Ground::Grass, Ground::Leaves, Ground::Dirt, Ground::Mud, Ground::Gravel, Ground::Sand, Ground::Concrete, Ground::Asphalt, Ground::Snow, Ground::Puddle})
        if (!seen[static_cast<int>(g)]) missing += std::string(missing.empty() ? "" : ", ") + Info(g).name;
    r.True(("every ground a terrain can sound like has a patch" + (missing.empty() ? std::string() : ": missing " + missing)).c_str(), missing.empty());

    // Walking the first row (it starts at the spawn, facing along it).
    SoundDirector director;
    Run(*lvl, 0.5f, nullptr);
    const Said heard = Listen(*lvl, director, 14.0f, [](float) {
        PlayerControls c;
        c.move = {0.0f, 1.0f};
        c.walk = true;
        return c;
    });
    int stepped = 0, matched = 0, onPatches = 0;
    bool grounds[kGrounds] = {};
    for (const Sound& s : heard.all) {
        if (s.cue != Cue::StepWalk && s.cue != Cue::StepStrafe && s.cue != Cue::StepRun) continue;
        ++stepped;
        const LevelHeightfield* under = nullptr;
        for (const LevelHeightfield& f : L.fields)
            if (f.Covers(s.pos.x, s.pos.z)) under = &f;
        const Ground want = under ? GroundOfRole(under->layers[0].role.c_str()) : Ground::Concrete;
        matched += s.ground == want ? 1 : 0, onPatches += under ? 1 : 0;
        grounds[static_cast<int>(s.ground)] = true;
    }
    int kinds = 0;
    for (bool b : grounds) kinds += b ? 1 : 0;
    r.Min("walking the first row: steps", static_cast<float>(stepped), 12.0f);
    r.Min("... most of them on the patches", stepped ? static_cast<float>(onPatches) / static_cast<float>(stepped) : 0.0f, 0.6f);
    r.Min("... each on the ground under the foot (share)", stepped ? static_cast<float>(matched) / static_cast<float>(stepped) : 0.0f, 0.9f);
    r.Min("... more than one ground heard (the floor between and the patches)", static_cast<float>(kinds), 2.0f);
}

std::vector<kit::Scenario> SoundScenarios() {
    return {
        {"sound_hear", SoundHear}, {"sound_steps", SoundSteps}, {"sound_step_timing", SoundStepTiming},{"sound_weapons", SoundWeapons}, {"sound_impacts", SoundImpacts},
        {"sound_engines", SoundEngines}, {"sound_engine_loops", SoundEngineLoops}, {"sound_assets", SoundAssets}, {"sound_cost", SoundCost}, {"sound_rooms", SoundRooms},
        {"sound_water", SoundWater}, {"sound_ground", SoundGround}, {"sound_ground_level", SoundGroundLevel},
    };
}
