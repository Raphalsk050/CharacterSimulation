// The police on foot (sim/Police.h, sim/Nav.h, sim/Cover.h), in the yard built for them
// (BuildPoliceLevel) and on bare ground. Nothing here draws.
//   smoke   police_nav            the floor's grid, ways across it, the places of cover
//   e2e     police_takes_cover    alerted, the squad gets behind things, apart, hidden
//           police_cover_poses    ... their backs to it, the player's cover clips, out round it or up over it
//           police_eliminates     a player standing in the open is shot dead, and no officer by another
//           police_hunts          a player who hides in the hut's back room is swept for, found and shot there
//           police_adapts         the player comes round behind them: they leave cover that no longer hides
//           police_open_ground    no cover anywhere: they fight on the move, and still win
//           police_alarm          facing away they know nothing; one shot and the squad is up
//           police_suppressed     a round past its head puts an officer down behind what it has
//           police_high_ground    the player on top of a container: cover is chosen for an eye up there
//           police_losses         half the squad dead: the rest go on, and nobody keeps a dead man's place
//           police_moving_target  a player who never stands still: the squad moves with them
//           police_soak           the player anywhere in the yard, again and again: nothing ever breaks
//           police_surrounds      together: an arc round the player, a side each, nobody across from a colleague
//           police_covers_moves   together: nobody crosses open ground in the player's sight without a weapon up
//           police_cuts_off       together: a player who runs is led, and some get ahead of them
//           police_walls          nobody fires into a wall or holds a weapon up at one
//           police_moves          they stand to shoot, and move as people do: no stop and start, no swerving
//   the squad's orders
//           police_falls_back      a third of it down at once, or a grenade launcher: it keeps well off
//           police_fall_back_edges ... the orders off; the player, or every officer, killed while it falls back
//           police_stand_off       no clear sight for ten seconds: a stand-off; then a third covers, the rest go in
//           police_stand_off_ends  ... ended by the squad's own flanking, by the player stepping out, by their death
//           police_no_stand_off    none in the open, after a search, after a runner, nor with the orders off
//           police_push_edges      the push timed out; a squad of two, of one; one, then two, falling in it
//           police_stand_off_fire  ... and in the stand-off, half the rate of fire
//   going round the player's line of fire
//           police_flanks_nav      the floor alone: round the line, and every way it must not go round
//           police_flanks          the squad: what it goes round, when; places hurt on the way; with and without
//   the player on the run, as someone with a pad in their hands runs from the police
//           chase_runs_and_turns        wherever keeps the squad furthest off, for a minute
//           chase_round_the_container   round and round one obstacle: they come from both sides
//           chase_through_the_hut       in by one door and out by the other, twice
//           chase_hides_behind_cover    a run, then down behind a container, out of sight
//           chase_zigzag                back and forth along one line: nobody is jerked about by it
//           chase_runs_and_shoots       running, and firing back at whoever is in sight
//           chase_dead_end              into the bare corner, and no further
//           police_cost           what the thinking costs
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "TestKit.h"
#include "sim/Cover.h"
#include "sim/Nav.h"
#include "sim/Police.h"

using namespace kit;
using namespace loco;

namespace {

std::unique_ptr<Simulation> Make(Report& r, const char* level, bool flat = false, int keep = 0) {
    auto        sim = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level      = level;
    opt.policeKeep = keep;
    opt.flatLevel  = flat;
    opt.playerBulletShock = 75.0f, opt.npcBulletShock = 45.0f;  // (as the game has them: GameLayer)
    opt.spawnNpcs  = !flat;
    opt.spawnCars  = !flat;
    opt.spawnProps = !flat;
    if (!sim->Init(opt, &err)) {
        r.True((std::string("the level loads: ") + err).c_str(), false);
        return nullptr;
    }
    return sim;
}

// What is read off the squad at every tick of a fight.
struct Watch {
    int   ticks = 0;
    int   hideTicks = 0, hideSeen = 0;     // hidden officers, and those of them the player sees all the same
    int   hideAll = 0;                     // officer ticks hidden, however briefly
    int   seenLow = 0, seenHigh = 0;       // ... of those seen: behind something low, something high
    int   peekLow = 0, peekInWall = 0, peekRisen = 0, peekOwn = 0;  // shown over something low: barrel in it, body risen (by the character's own rule)
    int   seeTicks = 0;                    // ticks with the player in some officer's sight
    float worstHead = 0.0f;                // the highest a head hidden behind something low was
    bool  finite = true;
    std::map<int, int> seenAt;             // ... by place of cover
    float seenHead = 0.0f, seenOff = 0.0f; // ... the highest head among them, the furthest from its place
    int   seenCrouched = 0, seenReloading = 0, seenEarly = 0, seenByHead = 0;
    int   seenPhase[5] = {};  // ... by the phase of the character's own cover (CoverPhase: none, enter, hold, move, peek)
    int   stateTicks[11] = {};              // officer ticks in each state
    int   shotsIn[11] = {};                 // shots fired from each state
    // The officers' shots (a shotgun's load of pellets is one): all of them; those that ended in something within 6 m of the muzzle
    // with the player well beyond it (their own cover, the wall they stand at); and those stopped
    // anywhere more than 2 m short of the player.
    int   rounds = 0, roundsIntoWall = 0, roundsShort = 0;
    // ... and those fired with something solid between the muzzle and both the player's chest and
    // their head: at a wall, not at them.
    int   roundsBlind = 0;
    // Ticks a weapon was held up, and those with no sight of the player and a wall within 3 m of
    // the muzzle on its line.
    int   aimTicks = 0, aimAtWall = 0;
    // How the officers move and when they fire. Shots fired at more than a walk with the player
    // further off than a few steps (nobody shoots on the run who does not have to); how often one
    // sets off from standing, and turns sharply at speed (a body that stops and starts and swerves
    // is not walking, it is being jerked about); and how fast their poses change, measured as the
    // player's own animation is.
    int   shotsRunning = 0, starts = 0, sharpTurns = 0, movingTicks = 0, gaitChanges = 0;
    Stat  copAccel;
    std::vector<std::vector<glm::vec3>> velWas;  // each officer's velocity, the last quarter of a second
    std::vector<int>         gaitWas;
    std::vector<float>       blindAt;      // when each last fired without looking
    std::vector<float>       gaitAt;       // when each last changed its gait
    // A pursuit: how near the nearest officer is (summed, for the mean), the longest the squad had
    // lost the player for, the slowest decision, and the health officers have lost.
    double nearestSum = 0.0;
    int    lostNow = 0, lostLongest = 0;
    float  slowestThink = 0.0f, healthLost = 0.0f;
    std::vector<float>       health;       // each officer's, a tick ago
    std::vector<std::string> hurts;        // every time one lost some: when, who, how
    int   offFloor = 0;                    // an officer standing where nobody can stand
    int   coverTicks = 0, aliveTicks = 0;  // officers in or on the way to cover, of officers alive
    float nearestPair = 1e9f;              // the nearest two officers ever were
    std::string pairNote;                  // ... who, where and doing what
    float nearestToPlayer = 1e9f;
    int   lastShots = 0;
    float firstShot = -1.0f, firstSight = -1.0f, time = 0.0f;
    std::vector<glm::vec3> start;
    std::vector<float>     moved;
    std::vector<int>       shotsOf;
    std::vector<float>     hurtBy;

    void Step(Simulation& sim) {
        PoliceSquad* squad = sim.Police();
        if (!squad) return;
        const auto&      cops   = squad->Cops();
        const Character& player = sim.Player();
        // (Officers who came in later are measured from where they came in.)
        while (start.size() < cops.size()) start.push_back(sim.GetCharacter(cops[start.size()].character)->Position());
        moved.resize(cops.size(), 0.0f);
        ++ticks;
        time += kDt;
        std::vector<int> fired;  // who has fired this tick (a shotgun's load is one shot, not eight)
        for (const SimEvent& e : sim.Events()) {
            if (e.type != SimEvent::Shot || e.character <= 0) continue;
            if (std::find(fired.begin(), fired.end(), e.character) != fired.end()) continue;
            fired.push_back(e.character);
            const glm::vec3 d = e.b - e.a;
            const float     len = glm::length(d);
            if (len < 1e-3f) continue;
            const float to = glm::dot(player.ChestWorld() - e.a, d / len);
            ++rounds;
            if (len < 6.0f && to > len + 3.0f) {
                ++roundsIntoWall;
                if (std::getenv("LOCO_POLICE_TRACE") && squad) {
                    for (const Cop& cop : squad->Cops()) {
                        if (cop.character != e.character) continue;
                        const Character* c = sim.GetCharacter(cop.character);
                        const bool chestClear = CoverMap::Clear(e.a, player.ChestWorld(), sim.Physics()), headClear = CoverMap::Clear(e.a, player.HeadWorld(), sim.Physics());
                        std::printf("## near t %.2f %s for %.2f s, cover %d %s stand %d out %.2f sees %d/%d/%d, clear chest %d head %d, len %.2f to %.1f, at %.1f %.1f, muzzle y %.2f, off line %.2f deg, player v %.1f%c", time,
                                    PoliceSquad::Name(cop.state), cop.stateTime, cop.cover, cop.cover >= 0 && squad->Covers().Points()[static_cast<size_t>(cop.cover)].low ? "low" : "high", cop.stand ? 1 : 0, cop.out,
                                    cop.sees ? 1 : 0, cop.seesChest ? 1 : 0, cop.seesHead ? 1 : 0, chestClear ? 1 : 0, headClear ? 1 : 0, len, to, c->Position().x, c->Position().z, e.a.y - c->Position().y,
                                    glm::degrees(std::acos(std::clamp(glm::dot(d / len, SafeNormalize(player.ChestWorld() - e.a, d)), -1.0f, 1.0f))), glm::length(player.Velocity()), 10);
                    }
                }
            }
            if (len < to - 2.0f) ++roundsShort;
            if (!CoverMap::Clear(e.a, player.ChestWorld(), sim.Physics()) && !CoverMap::Clear(e.a, player.HeadWorld(), sim.Physics())) {
                ++roundsBlind;
                if (std::getenv("LOCO_POLICE_TRACE") && squad) {
                    for (const Cop& cop : squad->Cops()) {
                        if (cop.character != e.character) continue;
                        const Character* c = sim.GetCharacter(cop.character);
                        std::printf("## blind t %.2f %s for %.2f s, cover %d %s stand %d sees %d chest %d head %d, muzzle off %.2f m, len %.1f to %.1f, from y %.2f, crouched %d%c", time, PoliceSquad::Name(cop.state),
                                    cop.stateTime, cop.cover, cop.cover >= 0 && squad->Covers().Points()[static_cast<size_t>(cop.cover)].low ? "low" : "high", cop.stand ? 1 : 0, cop.sees ? 1 : 0, cop.seesChest ? 1 : 0,
                                    cop.seesHead ? 1 : 0, glm::distance(e.a, c->Debug().muzzleWorld), len, to, e.a.y - c->Position().y, c->Crouched() ? 1 : 0, 10);
                    }
                }
            }
        }
        int  shots = 0;
        bool anySees = false;
        for (size_t i = 0; i < cops.size(); ++i) {
            const Cop&       cop = cops[i];
            const Character* c   = sim.GetCharacter(cop.character);
            shots += cop.shots;
            if (c) {
                if (health.size() <= i) health.resize(i + 1, c->Health());
                if (c->Health() < health[i] - 1e-3f) healthLost += health[i] - c->Health();
                if (c->Health() < health[i] - 1e-3f && hurts.size() < 6) {
                    char line[200];
                    std::snprintf(line, sizeof(line), "at %.2f s officer %zu (%s, body state %d, at %.1f %.1f, going %.1f m/s) lost health", time, i, PoliceSquad::Name(cop.state), static_cast<int>(c->State()),
                                  c->Position().x, c->Position().z, glm::length(c->Velocity()));
                    hurts.push_back(line);
                    hurtBy.push_back(health[i] - c->Health());
                }
                health[i] = c->Health();
            }
            if (!c || !c->Alive()) continue;
            ++aliveTicks;
            anySees = anySees || cop.sees;
            {
                if (velWas.size() <= i) velWas.resize(i + 1), gaitWas.resize(i + 1, 0);
                const glm::vec3 v     = Flatten(c->Velocity());
                const float     speed = glm::length(v);
                auto&           was   = velWas[i];
                if (c->State() == BodyState::Locomotion) {
                    copAccel.Add(c->Metrics().poseAccel);
                    if (speed > 0.5f) ++movingTicks;
                    if (!was.empty() && glm::length(was.back()) <= 0.6f && speed > 0.6f) ++starts;
                    if (was.size() >= 15 && speed > 1.2f && glm::length(was.front()) > 1.2f && glm::dot(glm::normalize(v), glm::normalize(was.front())) < 0.64f) {
                        ++sharpTurns;
                        was.clear();  // (one turn, counted once)
                    }
                    // Walk, jog, run: which of the three it is told to go at. A change is nothing (one
                    // runs, then slows to arrive); a change a second after the last one is a flutter.
                    if (gaitAt.size() <= i) gaitAt.resize(i + 1, -10.0f);
                    if (cop.gait != gaitWas[i] && speed > 0.5f) {
                        if (time - gaitAt[i] < 1.5f) ++gaitChanges;
                        gaitAt[i] = time;
                    }
                    gaitWas[i] = cop.gait;
                    if (static const float over = std::getenv("LOCO_COP_ACCEL") ? static_cast<float>(std::atof(std::getenv("LOCO_COP_ACCEL"))) : 0.0f; over > 0.0f && c->Metrics().poseAccel > over) {
                        const auto& d = c->Debug();
                        std::printf("## cop accel t %6.2f officer %zu %6.0f rad/s2 %-12s %s for %.2f s, speed %.1f, crouched %d aiming %d rise %d reloading %d drawing %d%c", time, i, c->Metrics().poseAccel,
                                    d.accelBone >= 0 ? c->Skel()[d.accelBone].name.c_str() : "-", PoliceSquad::Name(cop.state), cop.stateTime, speed, c->Crouched() ? 1 : 0, c->Aiming() ? 1 : 0,
                                    c->Metrics().coverRise ? 1 : 0, c->Reloading() ? 1 : 0, c->Drawing() ? 1 : 0, 10);
                    }
                    if (shotsOf.size() > i && cop.shots > shotsOf[i] && speed > 1.3f && glm::length(Flatten(c->Position() - player.Position())) > 8.0f) shotsRunning += cop.shots - shotsOf[i];
                }
                was.push_back(v);
                if (was.size() > 15) was.erase(was.begin());
            }
            // (Not the moment it comes up behind its own cover: the weapon is at the top of it then, on purpose.)
            if (blindAt.size() <= i) blindAt.resize(i + 1, -10.0f);
            if (cop.blind) blindAt[i] = time;
            // (Nor one fired blind over its cover, or still coming down from that: judged apart.)
            if (c->Aiming() && c->State() == BodyState::Locomotion && time - blindAt[i] > 0.6f && !(cop.state == Cop::State::Peek && cop.stateTime < 1.0f)) {
                ++aimTicks;
                const glm::vec3 muzzle = c->Debug().muzzleWorld;
                if (!cop.sees && !CoverMap::Clear(muzzle, muzzle + SafeNormalize(c->Debug().muzzleDirWorld, c->Forward()) * 3.0f, sim.Physics())) {
                    ++aimAtWall;
                    if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace && aimAtWall % 10 == 1) {
                        std::printf("## at wall t %.2f officer %zu %s for %.2f s, cover %d, unseen %.2f, speed %.1f, crouched %d%c", time, i, PoliceSquad::Name(cop.state), cop.stateTime, cop.cover, cop.unseenFor, glm::length(Flatten(c->Velocity())),
                                    c->Crouched() ? 1 : 0, 10);
                    }
                }
            }
            ++stateTicks[static_cast<int>(cop.state)];
            if (shotsOf.size() <= i) shotsOf.resize(i + 1, 0);
            shotsIn[static_cast<int>(cop.state)] += cop.shots - shotsOf[i];
            shotsOf[i] = cop.shots;
            const glm::vec3 at = c->Position();
            finite = finite && std::isfinite(at.x) && std::isfinite(at.y) && std::isfinite(at.z) && std::abs(at.y) < 50.0f;
            if (cop.state == Cop::State::Hide) ++hideAll;
            if (cop.state == Cop::State::Peek && cop.cover >= 0 && cop.stateTime > 0.9f && squad->Covers().Points()[static_cast<size_t>(cop.cover)].low) {
                ++peekLow;
                peekInWall += c->Metrics().muzzleInWall > 0.02f ? 1 : 0;
                peekRisen += c->Metrics().coverRise || !c->Crouched() ? 1 : 0;
                peekOwn += c->Metrics().coverRise || c->Cover().phase == CoverPhase::Peek ? 1 : 0;  // (its cover's peek: its own rule too)
            }
            moved[i] = std::max(moved[i], glm::length(Flatten(c->Position() - start[i])));
            if (cop.sees && firstSight < 0.0f) firstSight = time;
            nearestToPlayer = std::min(nearestToPlayer, glm::length(Flatten(c->Position() - player.Position())));
            if (cop.state == Cop::State::Hide || cop.state == Cop::State::Peek || cop.state == Cop::State::ToCover) ++coverTicks;
            if (cop.state == Cop::State::Hide && cop.stateTime > 0.8f) {
                ++hideTicks;
                const bool low = cop.cover >= 0 && squad->Covers().Points()[static_cast<size_t>(cop.cover)].low;
                if (low) worstHead = std::max(worstHead, c->HeadWorld().y - c->Position().y);
                if (CoverMap::Clear(player.HeadWorld(), c->HeadWorld(), sim.Physics()) || CoverMap::Clear(player.HeadWorld(), c->ChestWorld(), sim.Physics())) {
                    ++hideSeen;
                    (low ? seenLow : seenHigh)++;
                    ++seenAt[cop.cover];
                    seenHead = std::max(seenHead, c->HeadWorld().y - c->Position().y);
                    seenCrouched += c->Crouched() ? 1 : 0;
                    seenReloading += c->Reloading() ? 1 : 0;
                    seenEarly += cop.stateTime < 1.4f ? 1 : 0;
                    ++seenPhase[static_cast<int>(c->Cover().phase)];
                    seenByHead += CoverMap::Clear(player.HeadWorld(), c->HeadWorld(), sim.Physics()) ? 1 : 0;
                    seenOff = std::max(seenOff, cop.cover >= 0 ? glm::length(Flatten(c->Position() - squad->Covers().Points()[static_cast<size_t>(cop.cover)].pos)) : 0.0f);
                }
            }
            // On its feet it is somewhere a body fits (half a cell's grace for the edge of one).
            if (c->State() == BodyState::Locomotion) {
                glm::vec3 open;
                if (!squad->Nav().Nearest(c->Position(), open, 0.75f)) ++offFloor;
            }
            for (size_t j = i + 1; j < cops.size(); ++j) {
                const Character* o = sim.GetCharacter(cops[j].character);
                if (o && o->Alive() && c->State() == BodyState::Locomotion && o->State() == BodyState::Locomotion) {
                    const float apart = glm::length(Flatten(c->Position() - o->Position()));
                    if (apart < nearestPair && apart < 0.6f) {
                        char note[220];
                        std::snprintf(note, sizeof(note), "t %.1f: officer %zu (%s for %.1f s, cover %d, %.1f m/s) and %zu (%s for %.1f s, cover %d, %.1f m/s) at %.1f %.1f", time, i, PoliceSquad::Name(cop.state),
                                      cop.stateTime, cop.cover, glm::length(c->Velocity()), j, PoliceSquad::Name(cops[j].state), cops[j].stateTime, cops[j].cover, glm::length(o->Velocity()), c->Position().x, c->Position().z);
                        pairNote = note;
                    }
                    nearestPair = std::min(nearestPair, apart);
                }
            }
        }
        seeTicks += anySees ? 1 : 0;
        {
            float near_ = 1e9f;
            for (const Cop& cop : cops) {
                const Character* c = sim.GetCharacter(cop.character);
                if (c && c->Alive()) near_ = std::min(near_, glm::length(Flatten(c->Position() - player.Position())));
            }
            if (near_ < 1e8f) nearestSum += near_;
            lostNow      = squad->Searching() ? lostNow + 1 : 0;
            lostLongest  = std::max(lostLongest, lostNow);
            slowestThink = std::max(slowestThink, squad->LastThinkMs());
        }
        if (shots > 0 && firstShot < 0.0f) firstShot = time;
        lastShots = shots;
    }
};

void RunWatched(Simulation& sim, Watch& w, float seconds, const Script& script = {}) {
    Run(sim, seconds, script, nullptr, [&](float) { w.Step(sim); });
}

int Alive(Simulation& sim) {
    int n = 0;
    for (const Cop& cop : sim.Police()->Cops()) n += sim.GetCharacter(cop.character)->Alive() ? 1 : 0;
    return n;
}

// What each officer is doing, for the reader of a failed run.
void Say(Simulation& sim, Report& r, const char* when) {
    const PoliceSquad& squad = *sim.Police();
    for (size_t i = 0; i < squad.Cops().size(); ++i) {
        const Cop&       cop = squad.Cops()[i];
        const Character* c   = sim.GetCharacter(cop.character);
        char             line[160];
        std::snprintf(line, sizeof(line), "%s: officer %zu %s, cover %d, at %.1f %.1f, m from the player", when, i, PoliceSquad::Name(cop.state), cop.cover, c->Position().x, c->Position().z);
        r.Info(line, glm::length(Flatten(c->Position() - sim.Player().Position())));
    }
}

// Nobody fires into a wall, nobody stands with a weapon up at one.
void CheckWalls(Report& r, const Watch& w, const char* when) {
    const std::string at = std::string(when) + ": ";
    r.Min((at + "rounds the officers fired").c_str(), static_cast<float>(w.rounds), 5.0f);
    r.Max((at + "... into something within 6 m of the muzzle, the player well beyond it, of all").c_str(), static_cast<float>(w.roundsIntoWall) / static_cast<float>(std::max(w.rounds, 1)), 0.02f);
    r.Max((at + "... fired with something solid between the muzzle and the player (chest and head both), of all").c_str(), static_cast<float>(w.roundsBlind) / static_cast<float>(std::max(w.rounds, 1)), 0.03f);
    // (A round that misses may end in what stands near the player: said, not judged.)
    r.Info((at + "... stopped by anything more than 2 m short of the player, of all").c_str(), static_cast<float>(w.roundsShort) / static_cast<float>(std::max(w.rounds, 1)));
    r.Max((at + "time a weapon was up at a wall within 3 m with no sight of the player, of the time weapons were up").c_str(),
          static_cast<float>(w.aimAtWall) / static_cast<float>(std::max(w.aimTicks, 1)), 0.05f);
}

// How the officers' time and their shots were shared among what they were doing.
void SayStates(Report& r, const Watch& w) {
    for (int k = 0; k < 11; ++k) {
        if (w.stateTicks[k] == 0) continue;
        char line[120];
        std::snprintf(line, sizeof(line), "officer time %s, s (shots from it: %d)", PoliceSquad::Name(static_cast<Cop::State>(k)), w.shotsIn[k]);
        r.Info(line, static_cast<float>(w.stateTicks[k]) * kDt);
    }
}

// The places of cover that hid their officer worst, for the reader of a failed run.
void SaySeen(Simulation& sim, Report& r, const Watch& w) {
    std::vector<std::pair<int, int>> worst(w.seenAt.begin(), w.seenAt.end());
    std::sort(worst.begin(), worst.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    r.Info("seen while hidden: the highest head", w.seenHead, "m");
    r.Info("... the furthest from its place", w.seenOff, "m");
    r.Info("... crouched (ticks)", static_cast<float>(w.seenCrouched));
    r.Info("... reloading (ticks)", static_cast<float>(w.seenReloading));
    r.Info("... in the first 1.4 s hidden (ticks)", static_cast<float>(w.seenEarly));
    for (int k = 0; k < 5; ++k) {
        if (w.seenPhase[k] > 0) r.Info((std::string("... in its own cover's phase ") + ToString(static_cast<CoverPhase>(k)) + " (ticks)").c_str(), static_cast<float>(w.seenPhase[k]));
    }
    r.Info("... by the head (ticks)", static_cast<float>(w.seenByHead));
    for (size_t i = 0; i < worst.size() && i < 4; ++i) {
        if (worst[i].first < 0) continue;
        const CoverPoint& p = sim.Police()->Covers().Points()[static_cast<size_t>(worst[i].first)];
        char              line[160];
        std::snprintf(line, sizeof(line), "seen at cover %d (%.1f %.1f, %.2f m high, wall %.2f %.2f): ticks", worst[i].first, p.pos.x, p.pos.z, p.height, p.wall.x, p.wall.z);
        r.Info(line, static_cast<float>(worst[i].second));
    }
}

// A round from the player, as the player's weapon fires it.
void PlayerFires(Simulation& sim, const glm::vec3& at) {
    BulletShot shot;
    shot.shooter = 0;
    shot.from    = sim.Player().ChestWorld() + SafeNormalize(Flatten(at - sim.Player().ChestWorld()), kFwd) * 0.6f;
    shot.dir     = glm::normalize(at - shot.from);
    shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
    sim.Fire(shot);
}

// ---- smoke -----------------------------------------------------------------------------------
void Nav(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    const Level& L = sim->GetLevel();
    PoliceSquad* squad = sim->Police();
    r.True("the yard has a squad", squad != nullptr);
    if (!squad) return;
    r.Near("officers", static_cast<float>(squad->Cops().size()), 6.0f, 0.0f);
    const NavGrid& nav = squad->Nav();
    r.True("the floor's grid is made", !nav.Empty());
    r.Min("open floor, of the grid", nav.OpenShare(), 0.55f);
    r.Max("... and not all of it (things stand on it)", nav.OpenShare(), 0.97f);
    // Ways between the yard's places: there is one, it is over open floor, and it is not a detour.
    const char* names[] = {"police_field", "police_open", "police_north", "police_house", "police_mid", "police_backroom"};
    float       worst = 0.0f, slowest = 0.0f;
    int         none = 0, shut = 0, bent = 0, ways = 0;
    for (const char* a : names) {
        for (const char* b : names) {
            if (a == b) continue;
            const auto *ma = L.FindMarker(a), *mb = L.FindMarker(b);
            r.True((std::string("marker ") + a).c_str(), ma != nullptr);
            if (!ma || !mb) continue;
            std::vector<glm::vec3> path;
            const auto             t0 = std::chrono::steady_clock::now();
            const bool             ok = nav.FindPath(ma->pos, mb->pos, path);
            slowest = std::max(slowest, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count());
            ++ways;
            if (!ok || path.empty()) {
                ++none;
                continue;
            }
            glm::vec3 at = ma->pos;
            nav.Nearest(ma->pos, at, 3.0f);
            for (const glm::vec3& p : path) {
                if (!nav.Walkable(p)) ++shut;
                if (!nav.LineClear(at, p)) ++bent;
                at = p;
            }
            // (Across the yard; between two rooms of the hut the way round the wall is the way.)
            if (glm::length(Flatten(mb->pos - ma->pos)) > 15.0f) worst = std::max(worst, NavGrid::Length(path, ma->pos) / glm::length(Flatten(mb->pos - ma->pos)));
            r.Max((std::string("way ") + a + " to " + b + ": ends at the goal").c_str(), glm::length(Flatten(path.back() - mb->pos)), 1.5f, "m");
        }
    }
    r.Max("places with no way between them", static_cast<float>(none), 0.0f);
    r.Max("corners of a way that are in a wall", static_cast<float>(shut), 0.0f);
    r.Max("legs of a way that go through a wall", static_cast<float>(bent), 0.0f);
    r.Max("the longest way, of the straight line", worst, 1.8f);
    r.Max("the slowest way to find", slowest, 6.0f, "ms");
    r.Min("ways asked for", static_cast<float>(ways), 30.0f);
    // The sweep's spots: all over the floor, the hut's rooms among them.
    {
        const auto& spots = squad->Spots();
        int         off = 0, inHut = 0, inBack = 0;
        for (const auto& sp : spots) {
            off += nav.Walkable(sp.pos) ? 0 : 1;
            if (sp.pos.x > -38.0f && sp.pos.x < -28.0f && sp.pos.z > -6.0f && sp.pos.z < 3.0f) ++inHut;
            if (sp.pos.x > -38.0f && sp.pos.x < -34.4f && sp.pos.z > -6.0f && sp.pos.z < 0.6f) ++inBack;
        }
        r.Min("spots of the sweep", static_cast<float>(spots.size()), 300.0f);
        r.Max("spots that are not on open floor", static_cast<float>(off), 0.0f);
        r.Min("spots inside the hut", static_cast<float>(inHut), 3.0f);
        r.Min("... in its back room", static_cast<float>(inBack), 1.0f);
    }
    {
        // Inside something solid there is nowhere to stand; a step away from it there is.
        r.True("inside the hut's wall: not floor", !nav.Walkable({-38.0f, 0.0f, -2.0f}));
        r.True("inside a container: not floor", !nav.Walkable({-26.0f, 0.0f, -22.0f}));
        r.True("the middle of the yard's south end: floor", nav.Walkable({0.0f, 0.0f, -38.0f}));
        glm::vec3 out;
        r.True("from inside a container: the nearest floor is found", nav.Nearest({-26.0f, 0.0f, -22.0f}, out, 4.0f) && nav.Walkable(out));
    }
    // The places of cover.
    const auto& points = squad->Covers().Points();
    int         low = 0, high = 0, off = 0, notUnit = 0, tooLow = 0;
    for (const CoverPoint& p : points) {
        (p.low ? low : high)++;
        if (!nav.Walkable(p.pos)) ++off;
        if (std::abs(glm::length(p.wall) - 1.0f) > 1e-3f) ++notUnit;
        if (p.height < CoverMap::kLeast) ++tooLow;
        if (!p.low && !nav.Walkable(CoverMap::FiringSpot(p))) ++off;
    }
    r.Min("places of cover", static_cast<float>(points.size()), 80.0f);
    r.Min("... to crouch behind", static_cast<float>(low), 30.0f);
    r.Min("... to stand behind and step out from", static_cast<float>(high), 20.0f);
    r.Max("places of cover that are not on open floor", static_cast<float>(off), 0.0f);
    r.Max("places behind something too low to hide anyone (the 0.9 m barriers, the kerbs)", static_cast<float>(tooLow), 0.0f);
    r.Max("places that do not say which way their wall is", static_cast<float>(notUnit), 0.0f);
    // A place hides one from beyond its wall, and not from this side of it.
    int hides = 0, hidesBehind = 0, asked = 0, shoots = 0;
    for (size_t i = 0; i < points.size(); i += 3) {
        const CoverPoint& p = points[i];
        ++asked;
        const glm::vec3 beyond = p.pos + p.wall * 18.0f + kUp * 1.6f, behind = p.pos - p.wall * 2.5f + kUp * 1.6f;
        hides += CoverMap::Hides(p, beyond, sim->Physics()) ? 1 : 0;
        hidesBehind += CoverMap::Hides(p, behind, sim->Physics()) ? 1 : 0;
        shoots += CoverMap::SeesFrom(p, p.pos + p.wall * 18.0f + kUp * 1.2f, sim->Physics()) || !p.low ? 1 : 0;
    }
    r.Min("places that hide one from beyond their wall, of those asked", static_cast<float>(hides) / static_cast<float>(std::max(asked, 1)), 0.95f);
    r.Max("places that hide one from an eye on their own side", static_cast<float>(hidesBehind) / static_cast<float>(std::max(asked, 1)), 0.12f);
    r.Min("low places one can shoot over from, of those asked", static_cast<float>(shoots) / static_cast<float>(std::max(asked, 1)), 0.85f);
    // Bare ground: all floor, the straight line is the way, and nothing to hide behind.
    auto flat = Make(r, "", true);
    if (flat) {
        NavGrid bare;
        bare.Build(flat->GetLevel(), 0.0f);
        std::vector<glm::vec3> path;
        r.Min("bare ground: open floor", bare.OpenShare(), 0.85f);
        r.True("bare ground: the way is the straight line", bare.FindPath({-20.0f, 0.0f, -20.0f}, {25.0f, 0.0f, 10.0f}, path) && path.size() == 1);
        CoverMap none_;
        none_.Build(flat->GetLevel(), bare, 0.0f);
        r.Max("bare ground: places of cover", static_cast<float>(none_.Points().size()), 0.0f);
    }
    // A room with no door, on bare ground: no way in, and that is known without looking at the
    // whole floor outside it first. (The yard's soak had officers give 3 ms to one search for a
    // place off their piece of floor: A* gave up only after every cell of it.)
    if (flat) {
        Level room = flat->GetLevel();
        for (int k = 0; k < 4; ++k) {
            LevelBox wall;
            const float a = 1.5707963f * static_cast<float>(k);
            wall.center   = glm::vec3(10.0f + 4.0f * std::cos(a), 1.5f, 10.0f + 4.0f * std::sin(a));
            wall.half     = k % 2 ? glm::vec3(4.5f, 1.5f, 0.15f) : glm::vec3(0.15f, 1.5f, 4.5f);
            room.boxes.push_back(wall);
        }
        NavGrid walled;
        walled.Build(room, 0.0f);
        std::vector<glm::vec3> path;
        int                    looked = -1;
        const glm::vec3        outside{-20.0f, 0.0f, -20.0f}, inside{10.0f, 0.0f, 10.0f};
        r.True("a room with no door: inside it is floor", walled.Walkable(inside));
        r.True("... a piece of floor of its own", walled.Region(inside) != 0 && walled.Region(inside) != walled.Region(outside));
        r.True("... no way in", !walled.FindPath(outside, inside, path, &looked));
        r.Max("... cells looked at to know it", static_cast<float>(looked), 0.0f);
        r.True("... and outside it, ways as before", walled.FindPath(outside, {25.0f, 0.0f, 10.0f}, path));
    }
}

// ---- e2e -------------------------------------------------------------------------------------
void TakesCover(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    squad.tuning.holdFire = true;
    sim->Player().tuning.god = true;
    Watch w;
    RunWatched(*sim, w, 20.0f);
    r.True("the squad is alerted (it saw the player across the yard)", squad.Alerted());
    r.Max("first sight of the player", w.firstSight < 0.0f ? 99.0f : w.firstSight, 1.5f, "s");
    // After twenty seconds: where is everyone?
    int  inCover = 0, hidden = 0, hiding = 0;
    bool apart   = true;
    std::vector<int> taken;
    for (const Cop& cop : squad.Cops()) {
        const Character* c = sim->GetCharacter(cop.character);
        if (cop.state == Cop::State::Hide || cop.state == Cop::State::Peek) ++inCover;
        if (cop.cover >= 0) {
            apart = apart && std::find(taken.begin(), taken.end(), cop.cover) == taken.end();
            taken.push_back(cop.cover);
        }
        if (cop.state == Cop::State::Hide) {
            ++hiding;
            if (!CoverMap::Clear(sim->Player().HeadWorld(), c->HeadWorld(), sim->Physics())) ++hidden;
        }
    }
    Say(*sim, r, "after 20 s");
    r.Min("officers behind cover after 20 s, of 6", static_cast<float>(inCover), 5.0f);
    r.True("no two officers in the same place", apart);
    r.Min("the nearest two officers ever were", w.nearestPair, 0.7f, "m");
    r.Max("hidden officers the player could see, of the time hidden", static_cast<float>(w.hideSeen) / static_cast<float>(std::max(w.hideTicks, 1)), 0.15f);
    r.Min("time spent hidden at all (officer seconds)", static_cast<float>(w.hideAll) * kDt, 12.0f, "s");
    r.Info("hidden behind something low: the highest a head was", w.worstHead, "m");
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    r.Max("shots with the order to hold fire", static_cast<float>(w.lastShots), 0.0f);
    // Shown over something low, the character's own way of shooting over cover is what is used:
    // the body rises, and the barrel is over the top, not in it.
    r.Min("time shown over something low (officer seconds)", static_cast<float>(w.peekLow) * kDt, 2.0f, "s");
    r.Min("... risen to shoot over it, of that time", static_cast<float>(w.peekRisen) / static_cast<float>(std::max(w.peekLow, 1)), 0.9f);
    r.Max("... the barrel in the cover, of that time", static_cast<float>(w.peekInWall) / static_cast<float>(std::max(w.peekLow, 1)), 0.05f);
    r.Min("... risen by the character's own rule (its weapon would point into the cover), of that time", static_cast<float>(w.peekOwn) / static_cast<float>(std::max(w.peekLow, 1)), 0.3f);
    int stuck = 0;
    for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
    r.Max("times an officer got nowhere for over a second", static_cast<float>(stuck), 4.0f);
    r.Info("officers hiding at the end", static_cast<float>(hiding));
    (void)hidden;
}

// Officers in cover take it as the player does (Character::TakeCover: the same clips and phases):
// the back to it, along it to its end and out round it, up over something low. Off (coverPoses),
// nobody is in it: they stand or crouch behind it facing it, as before.
void CoverPoses(Simulation&, Report& r) {
    for (int on = 1; on >= 0; --on) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad       = *sim->Police();
        squad.tuning.coverPoses  = on != 0;
        sim->Player().tuning.god = true;
        r.prefix                 = on ? "cover poses" : "cover poses off";
        int   hideTicks = 0, hideIn = 0, posed = 0, clips = 0, peekTicks = 0, peekOut = 0, inCover = 0;
        float gapMin = 1.0f, gapMax = -1.0f;
        Stat  accel, gaps;
        Run(*sim, 25.0f, nullptr, nullptr, [&](float) {
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (!c || !c->Alive()) continue;
                inCover += c->InCover() ? 1 : 0;
                if (cop.state == Cop::State::Hide && cop.stateTime > 1.5f) ++hideTicks, hideIn += c->InCover() ? 1 : 0;
                const CoverStatus& cv = c->Cover();
                if (c->InCover() && (cv.phase == CoverPhase::Hold || cv.phase == CoverPhase::Move)) {
                    ++posed;
                    clips += c->Debug().clipName.rfind("cover_", 0) == 0 ? 1 : 0;
                    gapMin = std::min(gapMin, cv.gap), gapMax = std::max(gapMax, cv.gap);
                    gaps.Add(cv.gap);
                    accel.Add(c->Metrics().poseAccel);
                }
                if (cop.state == Cop::State::Peek && cop.stateTime > 1.0f) ++peekTicks, peekOut += cv.phase == CoverPhase::Peek ? 1 : 0;
            }
        });
        Say(*sim, r, "after 25 s");
        std::printf("##   %s: hiding %.1f officer-s, in the character's cover %.0f%% of it; posed %.1f s, cover clips %.0f%%, back %.3f..%.3f m off the face; looking out %.1f s, through the character's peek %.0f%%; pose accel p99 %.0f max %.0f\n",
                    r.prefix.c_str(), hideTicks * kDt, 100.0f * hideIn / std::max(hideTicks, 1), posed * kDt, 100.0f * clips / std::max(posed, 1), gapMin, gapMax, peekTicks * kDt,
                    100.0f * peekOut / std::max(peekTicks, 1), accel.Pct(0.99f), accel.Max());
        if (on) {
            r.Min("hiding, in the character's cover, of the time", static_cast<float>(hideIn) / static_cast<float>(std::max(hideTicks, 1)), 0.7f);
            r.Min("... on its clips, of the time posed", static_cast<float>(clips) / static_cast<float>(std::max(posed, 1)), 0.99f);
            r.Min("... back off the face, least", gapMin, -0.01f, "m");
            r.Max("... back off the face, p95", gaps.Pct(0.95f), 0.12f, "m");  // (eased back to it after a limb swung to it)
            r.Info("... back off the face, most", gapMax, "m");
            r.Min("looking out through the character's own peek, of the time", static_cast<float>(peekOut) / static_cast<float>(std::max(peekTicks, 1)), 0.5f);
            r.Max("pose accel p99 in cover", accel.Pct(0.99f), 1900.0f, "rad/s2");
        } else {
            r.Max("officer ticks in the character's cover", static_cast<float>(inCover), 0.0f);
        }
    }
    r.prefix.clear();
}

void Eliminates(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    Character&   player = sim->Player();
    std::vector<float> health;
    for (const Cop& cop : squad.Cops()) health.push_back(sim->GetCharacter(cop.character)->Health());
    Watch w;
    float died = -1.0f;
    for (int i = 0; i < 75 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        w.Step(*sim);
        if (!player.Alive()) died = w.time;
    }
    r.Max("the first shot", w.firstShot < 0.0f ? 99.0f : w.firstShot, 12.0f, "s");
    r.Max("the player, standing in the open, is dead after", died < 0.0f ? 999.0f : died, 75.0f, "s");
    r.Min("... and not at once (nobody is a sniper at 70 m with a pistol)", died < 0.0f ? 0.0f : died, 2.0f, "s");
    r.Min("shots fired", static_cast<float>(w.lastShots), 6.0f);
    r.Min("the squad closed in: the nearest an officer got", 78.0f - w.nearestToPlayer, 20.0f, "m nearer");
    r.Min("officer time in or on the way to cover, of all of it", static_cast<float>(w.coverTicks) / static_cast<float>(std::max(w.aliveTicks, 1)), 0.6f);
    SayStates(r, w);
    r.Max("hidden officers the player could see, of the time hidden", static_cast<float>(w.hideSeen) / static_cast<float>(std::max(w.hideTicks, 1)), 0.2f);
    r.Info("... seen behind something low (ticks)", static_cast<float>(w.seenLow));
    r.Info("... seen behind something high (ticks)", static_cast<float>(w.seenHigh));
    r.Info("... of ticks hidden", static_cast<float>(w.hideTicks));
    SaySeen(*sim, r, w);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    r.Max("firing over something low: the barrel in the cover, of that time", static_cast<float>(w.peekInWall) / static_cast<float>(std::max(w.peekLow, 1)), 0.05f);
    // Nobody shot a colleague: the player never fired.
    float lost = 0.0f;
    for (size_t i = 0; i < squad.Cops().size(); ++i) lost = std::max(lost, health[i] - sim->GetCharacter(squad.Cops()[i].character)->Health());
    r.Max("health an officer lost to another's fire", lost, 0.0f);
    CheckWalls(r, w, "player in the open");
    for (size_t i = 0; i < w.hurts.size(); ++i) r.Info(w.hurts[i].c_str(), w.hurtBy[i]);
    // With the player dead they stop.
    const int shots = w.lastShots;
    RunWatched(*sim, w, 5.0f);
    r.Max("shots after the player is dead", static_cast<float>(w.lastShots - shots), 2.0f);
    r.True("the squad stands down", !squad.Alerted());
}

void Hunts(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god   = true;
    Watch w;
    RunWatched(*sim, w, 2.0f);  // seen across the yard ...
    r.True("seen at the start", squad.Alerted());
    // ... and then gone: into the hut's back room, which neither door gives a sight of.
    const auto* room = sim->GetLevel().FindMarker("police_backroom");
    r.True("the back room is marked", room != nullptr);
    if (!room) return;
    sim->TeleportPlayer(room->pos, 0.0f);
    Watch after;
    float found = -1.0f, swept = 0.0f;
    bool  lost = false, searched = false;
    int   most = 0;
    for (int i = 0; i < 90 * 60 && found < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        after.Step(*sim);
        bool any = false;
        for (const Cop& cop : squad.Cops()) any = any || cop.sees;
        if (!any && squad.SinceSeen() > 1.0f) lost = true;
        if (squad.Searching()) {
            searched = true;
            int looked = 0;
            for (const auto& sp : squad.Spots()) looked += sp.looked ? 1 : 0;
            most = std::max(most, looked);
        }
        if (lost && any) found = after.time;
    }
    swept = static_cast<float>(most) / static_cast<float>(std::max<size_t>(squad.Spots().size(), 1));
    r.True("the player, in the back room, was out of everyone's sight", lost);
    r.True("the squad swept for them", searched);
    r.Min("... the sweep took this long at least (nobody knew where they were)", found < 0.0f ? 0.0f : found, 6.0f, "s");
    r.Max("found again after", found < 0.0f ? 999.0f : found, 80.0f, "s");
    r.Max("... by an officer who came this near (the room is seen from nowhere else)", after.nearestToPlayer, 12.0f, "m");
    r.Info("spots looked at when they were found, of all", swept);
    int moved = 0, stuck = 0;
    for (size_t i = 0; i < after.moved.size(); ++i) moved += after.moved[i] > 8.0f ? 1 : 0;
    for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
    r.Min("officers who went looking (moved 8 m or more), of 6", static_cast<float>(moved), 5.0f);
    r.Max("times an officer got nowhere for over a second", static_cast<float>(stuck), 8.0f);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(after.offFloor), 0.0f);
    r.Min("the nearest two officers ever were", after.nearestPair, 0.45f, "m");
    if (found < 0.0f) Say(*sim, r, "not found");
    // Found: where their rounds go, the player still unharmed for 8 s (taken as it came, the fight
    // could be over in two rounds, found at 2 m, and nothing to judge them by) ...
    Watch fight;
    float unseen = 0.0f;
    for (int i = 0; i < 8 * 60; ++i) {
        sim->Step(PlayerControls{}, kDt);
        fight.Step(*sim);
        bool any = false;
        for (const Cop& cop : squad.Cops()) any = any || cop.sees;
        unseen += any ? 0.0f : kDt;
        if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace && i % 30 == 0) {
            for (size_t k = 0; k < squad.Cops().size(); ++k) {
                const Cop&       cop = squad.Cops()[k];
                const Character* c   = sim->GetCharacter(cop.character);
                std::printf("## fight t %.1f officer %zu %s for %.1f s, sees %d chest %d, file %d rank %d, %.1f m, at %.1f %.1f, rounds %d%c", static_cast<float>(i) * kDt, k, PoliceSquad::Name(cop.state), cop.stateTime,
                            cop.sees ? 1 : 0, cop.seesChest ? 1 : 0, cop.file, cop.rank, glm::length(Flatten(c->Position() - player.Position())), c->Position().x, c->Position().z, fight.rounds, 10);
            }
        }
    }
    CheckWalls(r, fight, "player in the back room");
    // Found at a few metres, in a room seen from nowhere outside: the ones who found them keep
    // them in sight. (They went back out behind the hut's walls: nobody saw them for 5.5 s of 8,
    // and nobody came back. A frightened one, surprised a few steps off, backs away for 3 s by
    // its nature, and all three in the hut can be frightened ones: 3.5 s is that and a moment to
    // come back to the doorway.)
    r.Max("player in the back room: time nobody had a sight of them, of 8 s", unseen, 3.5f, "s");
    int holds = 0;
    for (const Cop& cop : squad.Cops()) holds += cop.closeHolds;
    r.Info("player in the back room: times an officer kept its sight of them a few steps off, not taking cover", static_cast<float>(holds));
    // ... and then no longer safe from harm: the room is no shelter.
    player.tuning.god = false;
    Watch end;
    float died = -1.0f;
    for (int i = 0; i < 60 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        end.Step(*sim);
        if (!player.Alive()) died = end.time;
    }
    r.Max("cornered in the back room, the player is dead after", died < 0.0f ? 999.0f : died, 60.0f, "s");
    fight.offFloor += end.offFloor;
    if (died < 0.0f) Say(*sim, r, "not dead");
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(fight.offFloor), 0.0f);
}

void Adapts(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    squad.tuning.holdFire = true;
    sim->Player().tuning.god = true;
    Watch w;
    RunWatched(*sim, w, 14.0f);  // they settle against a player at the south end
    std::vector<int> had;
    for (const Cop& cop : squad.Cops()) had.push_back(cop.cover);
    // The player is now behind them, at the north end: what hid them does not any more.
    if (const auto* m = sim->GetLevel().FindMarker("police_north")) sim->TeleportPlayer(m->pos, m->yaw);
    Watch after;
    float reacted = -1.0f;
    for (int i = 0; i < 10 * 60; ++i) {
        sim->Step(PlayerControls{}, kDt);
        after.Step(*sim);
        int changed = 0;
        for (size_t k = 0; k < squad.Cops().size(); ++k) changed += squad.Cops()[k].cover != had[k] || squad.Cops()[k].state == Cop::State::Open ? 1 : 0;
        if (reacted < 0.0f && changed >= 4) reacted = after.time;
    }
    r.Max("four officers of six have left the cover that no longer hides them after", reacted < 0.0f ? 99.0f : reacted, 5.0f, "s");
    Watch settled;
    RunWatched(*sim, settled, 10.0f);
    r.Max("hidden officers the player could see, once they have settled again", static_cast<float>(settled.hideSeen) / static_cast<float>(std::max(settled.hideTicks, 1)), 0.2f);
    r.Min("... time spent hidden against the new side (officer seconds)", static_cast<float>(settled.hideAll) * kDt, 8.0f, "s");
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(after.offFloor + settled.offFloor), 0.0f);
}

void OpenGround(Simulation&, Report& r) {
    auto sim = Make(r, "", true);
    if (!sim) return;
    const WeaponModel arms[4] = {WeaponModel::Pistol, WeaponModel::Rifle, WeaponModel::Pistol, WeaponModel::Smg};
    for (int i = 0; i < 4; ++i) sim->AddPolice({-9.0f + 6.0f * static_cast<float>(i), 0.0f, 28.0f}, Radians(180.0f), arms[i]);
    PoliceSquad* squad = sim->Police();
    r.True("a squad on bare ground", squad != nullptr && squad->Cops().size() == 4);
    if (!squad) return;
    r.Max("places of cover on bare ground", static_cast<float>(squad->Covers().Points().size()), 0.0f);
    // (Someone who lasts longer than the first volley: it is how they fight out there that is looked at.)
    sim->Player().tuning.maxHealth = 600.0f;
    sim->Player().SetHealth(600.0f);
    Watch w;
    float died = -1.0f;
    int   open = 0, ticks = 0;
    for (int i = 0; i < 60 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        w.Step(*sim);
        if (w.time > 0.6f) {  // (once they have seen who is there)
            for (const Cop& cop : squad->Cops()) open += cop.state == Cop::State::Open ? 1 : 0, ++ticks;
        }
        if (!sim->Player().Alive()) died = w.time;
    }
    r.Max("no cover: the player is dead after", died < 0.0f ? 999.0f : died, 60.0f, "s");
    r.Min("officers fighting in the open, of their time", static_cast<float>(open) / static_cast<float>(std::max(ticks, 1)), 0.8f);
    SayStates(r, w);
    int moved = 0;
    for (float m : w.moved) moved += m > 2.0f ? 1 : 0;
    r.Min("officers who kept moving (2 m or more from where they began), of 4", static_cast<float>(moved), 3.0f);
    r.Min("the nearest an officer came to the player", w.nearestToPlayer, 3.0f, "m");
    r.Min("the nearest two officers ever were", w.nearestPair, 0.6f, "m");
}

void Alarm(Simulation&, Report& r) {
    auto sim = Make(r, "", true);
    if (!sim) return;
    // Three officers thirty metres off with their backs to the player.
    for (int i = 0; i < 3; ++i) sim->AddPolice({-6.0f + 6.0f * static_cast<float>(i), 0.0f, 30.0f}, 0.0f, WeaponModel::Pistol);
    PoliceSquad& squad = *sim->Police();
    sim->Player().tuning.god = true;
    Watch w;
    RunWatched(*sim, w, 3.0f);
    r.True("with their backs turned they know nothing", !squad.Alerted());
    r.Max("shots before the alarm", static_cast<float>(w.lastShots), 0.0f);
    // One shot from the player, into the middle officer.
    Character*       cop = sim->GetCharacter(squad.Cops()[1].character);
    const glm::vec3  from = sim->Player().ChestWorld() + glm::vec3(0.0f, 0.0f, 0.6f);
    BulletShot       shot;
    shot.shooter = 0;
    shot.from    = from;
    shot.dir     = glm::normalize(cop->ChestWorld() - from);
    shot.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
    const float before = cop->Health();
    sim->Fire(shot);
    sim->Step(PlayerControls{}, kDt);
    r.True("the shot hit the officer", cop->Health() < before);
    r.True("one shot: the squad is alerted", squad.Alerted());
    Watch after;
    RunWatched(*sim, after, 4.0f);
    int facing = 0, busy = 0;
    for (const Cop& c : squad.Cops()) {
        const Character* ch = sim->GetCharacter(c.character);
        if (!ch->Alive()) continue;
        const glm::vec3 to = SafeNormalize(Flatten(sim->Player().Position() - ch->Position()), kFwd);
        facing += glm::dot(to, ch->Forward()) > 0.3f ? 1 : 0;
        busy += c.state != Cop::State::Idle ? 1 : 0;
    }
    r.Min("four seconds on: officers turned to the player, of those alive", static_cast<float>(facing), static_cast<float>(std::max(Alive(*sim) - 1, 1)));
    r.Min("... and doing something about it", static_cast<float>(busy), static_cast<float>(std::max(Alive(*sim) - 1, 1)));
    r.Min("shots fired back in four seconds", static_cast<float>(after.lastShots), 1.0f);
}

void Suppressed(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    sim->Player().tuning.god = true;
    // Until an officer has been showing itself for a moment ...
    int who = -1;
    for (int i = 0; i < 40 * 60 && who < 0; ++i) {
        sim->Step(PlayerControls{}, kDt);
        for (size_t k = 0; k < squad.Cops().size(); ++k) {
            const Cop& cop = squad.Cops()[k];
            if (cop.state == Cop::State::Peek && cop.stateTime > 0.35f && cop.stateTime < 0.6f) who = static_cast<int>(k);
        }
    }
    r.True("an officer shows itself to shoot", who >= 0);
    if (who < 0) return;
    const Cop&       cop    = squad.Cops()[static_cast<size_t>(who)];
    const Character* c      = sim->GetCharacter(cop.character);
    const float      health = c->Health();
    const int        ducks  = cop.ducks;
    // ... and a round goes by a hand's width over its head.
    PlayerFires(*sim, c->HeadWorld() + kUp * 0.45f);
    r.True("the round missed it", c->Health() == health);
    r.True("a round past its head: it is down behind its cover at once", cop.state == Cop::State::Hide);
    r.Near("... and counts one duck", static_cast<float>(cop.ducks - ducks), 1.0f, 0.0f);
    float down = 0.0f;
    for (int i = 0; i < 6 * 60 && cop.state == Cop::State::Hide; ++i) sim->Step(PlayerControls{}, kDt), down += kDt;
    r.Min("it stays down", down, squad.tuning.hideMin, "s");
    r.Max("... and not for ever", down, 5.0f, "s");
    // A round nowhere near anyone moves nobody.
    int before = 0, after = 0;
    for (const Cop& o : squad.Cops()) before += o.ducks;
    PlayerFires(*sim, sim->Player().ChestWorld() + glm::vec3(0.0f, 30.0f, -5.0f));
    for (const Cop& o : squad.Cops()) after += o.ducks;
    r.Near("a round into the sky: ducks", static_cast<float>(after - before), 0.0f, 0.0f);
}

void HighGround(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    // On top of the container in the south-west: eyes over four metres up.
    // (Fire held while the hiding is judged: a hit would knock them off it.)
    sim->TeleportPlayer({-26.0f, 2.62f, -22.0f}, 0.0f);
    player.tuning.god     = true;
    squad.tuning.holdFire = true;
    Watch w;
    RunWatched(*sim, w, 20.0f);
    r.Min("the player stands on the container", player.Position().y, 2.3f, "m");
    r.True("the squad is alerted", squad.Alerted());
    r.Max("hidden officers an eye up there could see, of the time hidden", static_cast<float>(w.hideSeen) / static_cast<float>(std::max(w.hideTicks, 1)), 0.25f);
    r.Info("... seen behind something low (ticks)", static_cast<float>(w.seenLow));
    r.Info("... seen behind something high (ticks)", static_cast<float>(w.seenHigh));
    r.Info("... of ticks hidden", static_cast<float>(w.hideTicks));
    SaySeen(*sim, r, w);
    r.Min("time hidden from up there (officer seconds)", static_cast<float>(w.hideAll) * kDt, 8.0f, "s");
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    player.tuning.god     = false;
    squad.tuning.holdFire = false;
    Watch fight;
    float died = -1.0f;
    for (int i = 0; i < 60 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        fight.Step(*sim);
        if (!player.Alive()) died = fight.time;
    }
    r.Max("the player, up there, is dead after", died < 0.0f ? 999.0f : died, 60.0f, "s");
    r.Min("shots fired up at them", static_cast<float>(fight.lastShots), 3.0f);
    if (died < 0.0f) Say(*sim, r, "not dead");
}

void Losses(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god   = true;
    Watch w;
    RunWatched(*sim, w, 8.0f);
    // Three of the six fall.
    for (int k : {0, 2, 4}) sim->GetCharacter(squad.Cops()[static_cast<size_t>(k)].character)->SetHealth(0.0f);
    RunWatched(*sim, w, 1.0f);
    r.Near("officers alive", static_cast<float>(Alive(*sim)), 3.0f, 0.0f);
    int kept = 0;
    for (int k : {0, 2, 4}) {
        const Cop& cop = squad.Cops()[static_cast<size_t>(k)];
        kept += cop.state != Cop::State::Down || cop.cover >= 0 || cop.spot >= 0 ? 1 : 0;
    }
    r.Max("dead officers still holding a place", static_cast<float>(kept), 0.0f);
    const int shots = w.lastShots;
    player.tuning.god = false;
    Watch fight;
    float died = -1.0f;
    for (int i = 0; i < 80 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        fight.Step(*sim);
        if (!player.Alive()) died = fight.time;
    }
    r.Max("three officers left: the player is dead after", died < 0.0f ? 999.0f : died, 80.0f, "s");
    r.Min("... shots by those three", static_cast<float>(fight.lastShots - shots), 4.0f);
    int deadShots = 0;
    for (int k : {0, 2, 4}) deadShots += squad.Cops()[static_cast<size_t>(k)].state == Cop::State::Down ? 0 : 1;
    r.Max("the dead who got up again", static_cast<float>(deadShots), 0.0f);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(fight.offFloor), 0.0f);
    // All of them dead: nothing left to do, and nothing breaks.
    player.tuning.god = true;
    for (const Cop& cop : squad.Cops()) sim->GetCharacter(cop.character)->SetHealth(0.0f);
    Watch none;
    RunWatched(*sim, none, 3.0f);
    r.Near("officers alive at the end", static_cast<float>(Alive(*sim)), 0.0f, 0.0f);
    r.Max("shots by the dead", static_cast<float>(none.lastShots - fight.lastShots), 0.0f);
}

// The yard is never empty for long (SimOptions::policeKeep): officers who fall are made up for, by
// ways in the player cannot see, and the bodies of the fallen are used again once out of sight,
// so the yard does not fill up with them, nor the step with their cost.
void Reinforce(Simulation&, Report& r) {
    auto sim = Make(r, "police", false, 6);
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god   = true;
    Watch w;
    RunWatched(*sim, w, 6.0f);
    const size_t start = sim->Characters().size();
    int          kills = 0, came = 0, inSight = 0, tooNear = 0, unarmed = 0, roundsLate = 0;
    float        slowestCame = 0.0f, slowestOther = 0.0f, waiting = 0.0f, longestWait = 0.0f, lastKill = 0.0f;
    int          seen = sim->Reinforced();
    // For a minute and a half the player shoots down the officer nearest them every five seconds
    // (faster than anyone comes in), then stops for half a minute.
    for (int i = 0; i < 120 * 60; ++i) {
        if (i % (5 * 60) == 0 && i < 90 * 60) {
            Character* nearest = nullptr;
            for (const Cop& cop : squad.Cops()) {
                Character* c = sim->GetCharacter(cop.character);
                if (c && c->Alive() && (!nearest || glm::distance(c->Position(), player.Position()) < glm::distance(nearest->Position(), player.Position()))) nearest = c;
            }
            if (nearest) nearest->SetHealth(0.0f), ++kills, lastKill = static_cast<float>(i) * kDt;
        }
        const auto t0 = std::chrono::steady_clock::now();
        sim->Step(PlayerControls{}, kDt);
        const float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
        w.Step(*sim);
        for (const SimEvent& e : sim->Events()) {
            if (e.type != SimEvent::Shot || e.character <= 0) continue;
            roundsLate += i > 60 * 60 ? 1 : 0;
        }
        // How long the squad has been short since the last one came in (or since it fell short).
        waiting     = Alive(*sim) < 6 ? waiting + kDt : 0.0f;
        if (sim->Reinforced() != seen) {
            seen = sim->Reinforced();
            ++came;
            waiting = 0.0f;
            slowestCame = std::max(slowestCame, ms);
            const Character* c = sim->GetCharacter(sim->LastReinforcement());
            RayHit           hit;
            if (!sim->Physics().Raycast(player.HeadWorld(), c->HeadWorld(), hit, Layer::Static | Layer::Vehicle)) {
                ++inSight;
                std::printf("## came in in sight at %.1f s: character %d at %.1f %.1f\n", static_cast<float>(i) * kDt, sim->LastReinforcement(), c->Position().x, c->Position().z);
            }
            tooNear += glm::length(Flatten(c->Position() - player.Position())) < 25.0f ? 1 : 0;
            unarmed += c->WeaponProp(WeaponKind::Pistol) < 0 && c->WeaponProp(WeaponKind::Rifle) < 0 ? 1 : 0;
        } else {
            slowestOther = std::max(slowestOther, ms);
        }
        longestWait = std::max(longestWait, waiting);
    }
    std::printf("## %d officers shot down, %d came in (%d in a fallen one's body), %zu people at the start, %zu at the end\n", kills, came, sim->ReusedBodies(), start, sim->Characters().size());
    r.Min("officers who came in, of those shot down", static_cast<float>(came) / static_cast<float>(std::max(kills, 1)), 0.95f);
    // (Six seconds before the first, three and a half to five and a half between, and a second
    // more now and then while no way in is out of sight.)
    r.Max("the longest the squad waited, short, for the next one", longestWait, 8.0f, "s");
    r.Near("officers on their feet half a minute after the last fell", static_cast<float>(Alive(*sim)), 6.0f, 0.0f);
    r.Info("... the last fell at", lastKill, "s");
    r.Max("... in the player's sight as they came in", static_cast<float>(inSight), 0.0f);
    r.Max("... nearer the player than 25 m", static_cast<float>(tooNear), 0.0f);
    r.Max("... without a weapon", static_cast<float>(unarmed), 0.0f);
    r.Max("people more at the end than at the start (bodies are used again)", static_cast<float>(sim->Characters().size() - start), 6.0f);
    r.Min("bodies used again", static_cast<float>(sim->ReusedBodies()), 8.0f);
    // A body made anew: its physics, its blend spaces (what is read off the clips for the body is
    // taken from someone already made: Character::Init's `like`). It was 92 ms, a hitch to see.
    r.Max("the step in which one came in", slowestCame, 20.0f, "ms");
    r.Info("the slowest other step", slowestOther, "ms");
    r.Min("rounds the squad fired in the second minute (the ones who came in fight)", static_cast<float>(roundsLate), 20.0f);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    r.True("every officer where a body can be (nothing infinite)", w.finite);
}

void MovingTarget(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god   = true;
    // Running all the time, turning as it goes: a wide loop round the yard's south half.
    const Script run = [](float t) {
        PlayerControls c;
        c.move    = {0.0f, 1.0f};
        c.sprint  = std::fmod(t, 9.0f) < 6.0f;
        c.lookYaw = (std::fmod(t, 14.0f) < 9.0f ? 0.45f : -0.6f) * kDt;
        return c;
    };
    const glm::vec3 from = player.Position();
    float           far_ = 0.0f;
    Watch           w;
    Run(*sim, 45.0f, run, nullptr, [&](float) {
        w.Step(*sim);
        far_ = std::max(far_, glm::length(Flatten(player.Position() - from)));
    });
    r.Min("the player ran about (furthest from the start)", far_, 8.0f, "m");
    int covers = 0, stuck = 0, movedCops = 0;
    for (const Cop& cop : squad.Cops()) covers += cop.coversTaken, stuck += cop.timesStuck;
    for (float m : w.moved) movedCops += m > 10.0f ? 1 : 0;
    r.Min("places of cover taken in 45 s, by the six", static_cast<float>(covers), 9.0f);
    r.Min("officers who moved with them (10 m or more), of 6", static_cast<float>(movedCops), 5.0f);
    r.Min("shots at a running target", static_cast<float>(w.lastShots), 15.0f);
    r.Min("time the player was in some officer's sight, of all", static_cast<float>(w.seeTicks) / static_cast<float>(std::max(w.ticks, 1)), 0.5f);
    r.Max("times an officer got nowhere for over a second", static_cast<float>(stuck), 8.0f);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    r.Min("the nearest two officers ever were", w.nearestPair, 0.45f, "m");
    // It stops, and can be hurt: that is the end of it.
    player.tuning.god = false;
    float died = -1.0f;
    Watch fight;
    for (int i = 0; i < 60 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        fight.Step(*sim);
        if (!player.Alive()) died = fight.time;
    }
    r.Max("once it stops, the player is dead after", died < 0.0f ? 999.0f : died, 60.0f, "s");
}

void Soak(Simulation&, Report& r) {
    // The player put down anywhere on the yard's floor every few seconds, three times over with
    // different places: whatever comes of it, nothing may break.
    for (uint32_t seed : {7u, 1234u, 99991u}) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad&   squad  = *sim->Police();
        Character&     player = sim->Player();
        const NavGrid& nav    = squad.Nav();
        player.tuning.god     = true;
        uint32_t state = seed;
        auto     rnd   = [&] {
            state = state * 1664525u + 1013904223u;
            return static_cast<float>((state >> 8) & 0xffffffu) / 16777216.0f;
        };
        Watch                  w;
        float                  slowest = 0.0f;
        PoliceSquad::ThinkCost cost;
        int                    jumps = 0, answered = 0;
        for (int round = 0; round < 9; ++round) {
            glm::vec3 at;
            if (!nav.Nearest({rnd() * 96.0f - 48.0f, 0.0f, rnd() * 96.0f - 48.0f}, at, 6.0f)) continue;
            sim->TeleportPlayer(at, rnd() * kTwoPi);
            ++jumps;
            std::vector<int>        covers;
            std::vector<Cop::State> states;
            for (const Cop& cop : squad.Cops()) covers.push_back(cop.cover), states.push_back(cop.state);
            bool changed = false;
            Run(*sim, 5.0f, {}, nullptr, [&](float) {
                w.Step(*sim);
                if (squad.LastThinkMs() > slowest) slowest = squad.LastThinkMs(), cost = squad.SlowestThink();
                for (size_t k = 0; k < squad.Cops().size(); ++k) changed = changed || squad.Cops()[k].cover != covers[k] || squad.Cops()[k].state != states[k];
            });
            answered += changed ? 1 : 0;
        }
        char name[96];
        auto label = [&](const char* what) {
            std::snprintf(name, sizeof(name), "places %u: %s", seed, what);
            return name;
        };
        r.Min(label("times the player was moved"), static_cast<float>(jumps), 8.0f);
        r.Near(label("... times the squad did something about it"), static_cast<float>(answered), static_cast<float>(jumps), 0.0f);
        r.True(label("every officer is somewhere (no place that is not a number, none under the floor)"), w.finite);
        r.Max(label("an officer standing in a wall (ticks)"), static_cast<float>(w.offFloor), 0.0f);
        r.Min(label("the nearest two officers ever were"), w.nearestPair, 0.45f, "m");
        if (w.nearestPair < 0.45f) r.Info(w.pairNote.c_str(), w.nearestPair);
        // (1.5 ms: 0.2 to 0.35 here once a way off one's piece of floor is known to be none at once;
        // the search that looked at the whole yard first made it 3 ms, and that is not to come back.)
        r.Max(label("an officer's slowest decision"), slowest, 1.5f, "ms");
        r.Info(label("... of it finding ways"), cost.pathMs, "ms");
        r.Info(label("... ways found in it"), static_cast<float>(cost.paths));
        r.Info(label("... most cells one search looked at"), static_cast<float>(cost.expanded));
        r.Info(label("... of it choosing cover"), cost.coverMs, "ms");
        r.Info(label("... of it choosing a line of fire"), cost.vantageMs, "ms");
        int stuck = 0;
        for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
        r.Max(label("times an officer got nowhere for over a second"), static_cast<float>(stuck), 12.0f);
        r.Min(label("shots fired in all that"), static_cast<float>(w.lastShots), 20.0f);
        CheckWalls(r, w, label("anywhere"));
        // And wherever it ends up, once it can be hurt it does not last.
        player.tuning.god = false;
        float died = -1.0f;
        Watch fight;
        for (int i = 0; i < 90 * 60 && died < 0.0f; ++i) {
            sim->Step(PlayerControls{}, kDt);
            fight.Step(*sim);
            if (!player.Alive()) died = fight.time;
        }
        r.Max(label("where it was left, the player is dead after"), died < 0.0f ? 999.0f : died, 90.0f, "s");
        if (died < 0.0f) Say(*sim, r, "not dead");
        r.Max(label("an officer standing in a wall, in that last fight (ticks)"), static_cast<float>(fight.offFloor), 0.0f);
    }
}

// The player run by the same rule the tour runs them by: away from the squad, wherever
// PoliceSquad::FleeFrom says, turning no faster than a hand turns a camera.
struct Runner {
    float     yaw = 0.0f, in = 0.0f;
    glm::vec3 to{0.0f};
    bool      begun = false;
    std::vector<glm::vec3> path;
    size_t    leg = 0;
    float     pathIn = 0.0f;
    glm::vec3 pathTo{1e9f};
    PlayerControls Step(Simulation& sim) {
        PlayerControls c;
        Character&     p = sim.Player();
        if (!begun) {
            begun = true;
            to    = p.Position();
            yaw   = std::atan2(sim.Camera().FlatForward().x, sim.Camera().FlatForward().z);
        }
        in -= kDt;
        if (p.State() != BodyState::Locomotion) return c;
        if (in <= 0.0f || glm::length(Flatten(to - p.Position())) < 2.5f) {
            in = 0.5f;
            to = sim.Police()->FleeFrom(p.Position(), glm::length(Flatten(p.Velocity())) > 1.0f ? p.Velocity() : sim.Camera().FlatForward());
        }
        if (glm::length(Flatten(to - p.Position())) < 0.5f) return c;
        // Round what stands between, as a player goes.
        pathIn -= kDt;
        if (pathIn <= 0.0f || glm::distance(pathTo, to) > 0.5f) {
            pathIn = 0.6f, pathTo = to, leg = 0;
            path.clear();
            const NavGrid& nav = sim.Police()->Nav();
            glm::vec3      a, b;
            if (!nav.Nearest(p.Position(), a, 2.0f) || !nav.Nearest(to, b, 2.0f) || !nav.FindPath(a, b, path)) path.clear();
        }
        while (leg < path.size() && (glm::length(Flatten(path[leg] - p.Position())) < 0.8f || (leg + 1 < path.size() && sim.Police()->Nav().LineClear(p.Position(), path[leg + 1])))) ++leg;
        const glm::vec3 d = Flatten((leg + 1 < path.size() ? path[leg] : to) - p.Position());
        yaw += std::clamp(WrapAngle(std::atan2(d.x, d.z) - yaw), -3.2f * kDt, 3.2f * kDt);
        sim.Camera().SetAngles(yaw, 0.05f);
        c.move   = {0.0f, 1.0f};
        const float off = std::abs(WrapAngle(std::atan2(d.x, d.z) - yaw));
        c.sprint = off < 0.5f;
        c.walk   = off > 1.2f;
        return c;
    }
};

// The officers on their feet as the player has them round: the ways to each (radians, sorted).
std::vector<float> Bearings(Simulation& sim, float within) {
    std::vector<float> out;
    const glm::vec3    at = sim.Player().Position();
    for (const Cop& cop : sim.Police()->Cops()) {
        const Character* c = sim.GetCharacter(cop.character);
        if (!c || !c->Alive()) continue;
        const glm::vec3 to = Flatten(c->Position() - at);
        if (glm::length(to) > within || glm::length(to) < 0.5f) continue;
        out.push_back(std::atan2(to.x, to.z));
    }
    std::sort(out.begin(), out.end());
    return out;
}

void Surrounds(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god   = true;
    if (const auto* m = sim->GetLevel().FindMarker("police_mid")) sim->TeleportPlayer(m->pos, 0.0f);
    std::vector<float> health;
    for (const Cop& cop : squad.Cops()) health.push_back(sim->GetCharacter(cop.character)->Health());
    Watch w;
    RunWatched(*sim, w, 22.0f);
    // The last twelve seconds, twice a second: how they stand round the player.
    float span = 0.0f, widest = 0.0f, closest = 0.0f, near_ = 0.0f, across = 0.0f;
    int   samples = 0;
    for (int i = 0; i < 12 * 60; ++i) {
        sim->Step(PlayerControls{}, kDt);
        w.Step(*sim);
        if (i % 30) continue;
        const std::vector<float> b = Bearings(*sim, 45.0f);
        near_ += static_cast<float>(b.size());
        if (b.size() < 3) continue;
        ++samples;
        // The arc they hold: all the way round, less the largest gap between two neighbours.
        float gap = b.front() + kTwoPi - b.back(), least = gap, most = 0.0f;
        for (size_t k = 1; k < b.size(); ++k) gap = std::max(gap, b[k] - b[k - 1]), least = std::min(least, b[k] - b[k - 1]);
        for (size_t x = 0; x < b.size(); ++x) {
            for (size_t y = x + 1; y < b.size(); ++y) most = std::max(most, std::abs(WrapAngle(b[y] - b[x])));
        }
        span    += glm::degrees(kTwoPi - gap);
        widest  += glm::degrees(most);
        closest += glm::degrees(least);
        across  += most > Radians(165.0f) ? 1.0f : 0.0f;
    }
    const float n = static_cast<float>(std::max(samples, 1));
    r.Min("officers within 45 m of the player, on average", near_ / 24.0f, 4.0f);
    r.Min("the arc they hold round the player, on average", span / n, 100.0f, "deg");
    r.Max("... and no ring: a way out is left, and nobody shoots towards a colleague", span / n, 215.0f, "deg");
    r.Max("the two furthest apart, as the player has them, on average", widest / n, 160.0f, "deg");
    r.Max("times two officers stood across the player from each other, of the samples", across / n, 0.15f);
    r.Min("the two nearest together, on average (a side each, not a queue)", closest / n, 4.0f, "deg");
    // Each has a part and a side of its own.
    int   flank = 0, base = 0, cut = 0, alive = 0;
    float alike = -1.0f;
    for (size_t i = 0; i < squad.Cops().size(); ++i) {
        const Cop& cop = squad.Cops()[i];
        if (cop.state == Cop::State::Down) continue;
        ++alive;
        (cop.role == Cop::Role::Flank ? flank : cop.role == Cop::Role::Cut ? cut : base)++;
        for (size_t k = i + 1; k < squad.Cops().size(); ++k) {
            if (squad.Cops()[k].state != Cop::State::Down) alike = std::max(alike, glm::dot(cop.sector, squad.Cops()[k].sector));
        }
    }
    r.Near("officers on the arc's two ends (the flanks)", static_cast<float>(flank), 2.0f, 0.0f);
    r.Near("... in its middle (the base of fire)", static_cast<float>(base), static_cast<float>(alive - 2), 0.0f);
    r.Max("... sent ahead to cut off someone who is not running", static_cast<float>(cut), 0.0f);
    r.Max("two officers given the same side (the cosine between the two most alike)", alike, 0.985f);
    r.True("a player standing still is not being chased", !squad.Chasing());
    float lost = 0.0f;
    for (size_t i = 0; i < squad.Cops().size(); ++i) lost = std::max(lost, health[i] - sim->GetCharacter(squad.Cops()[i].character)->Health());
    r.Max("health an officer lost to another's fire, standing round the player", lost, 0.0f);
    r.Min("shots fired from round them", static_cast<float>(w.lastShots), 20.0f);
    CheckWalls(r, w, "player in the middle of the yard");
    Say(*sim, r, "at the end");
}

void CoversMoves(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god   = true;
    Watch w;
    int   exposed = 0, covered = 0, quiet = 0, fighting = 0;
    Run(*sim, 45.0f, {}, nullptr, [&](float) {
        w.Step(*sim);
        // Someone crossing open ground where the player can see them, within reach of a weapon ...
        bool mover = false, gun = false;
        int  up = 0;
        for (const Cop& cop : squad.Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            if (!c || !c->Alive() || c->State() != BodyState::Locomotion) continue;
            const bool going = cop.state == Cop::State::ToCover || cop.state == Cop::State::Advance;
            if (going && glm::length(Flatten(c->Position() - player.Position())) < 40.0f && CoverMap::Clear(player.HeadWorld(), c->ChestWorld(), sim->Physics())) mover = true;
            // ... and someone else with a weapon up and a sight of them.
            if (!going && cop.sees && (cop.state == Cop::State::Peek || cop.state == Cop::State::Open)) gun = true, ++up;
        }
        if (mover) ++exposed, covered += gun ? 1 : 0;
        if (w.firstShot >= 0.0f) ++fighting, quiet += up == 0 ? 1 : 0;
    });
    int calls = 0, holds = 0;
    for (const Cop& cop : squad.Cops()) calls += cop.coverCalls, holds += cop.coverHolds;
    r.Min("time an officer crossed open ground in the player's sight", static_cast<float>(exposed) * kDt, 3.0f, "s");
    r.Min("... with a colleague's weapon up and on the player, of that time", static_cast<float>(covered) / static_cast<float>(std::max(exposed, 1)), 0.6f);
    // (Called only when fewer than two weapons are up already: with officers gone up into the open
    // and shooting from there, that is seldom. What it is for is judged above: someone has a weapon
    // on the player while a colleague crosses.)
    r.Min("times one who set off called the hidden ones up to fire", static_cast<float>(calls), 1.0f);
    r.Info("times one stayed up firing because a colleague was in the open", static_cast<float>(holds));
    r.Max("once the firing began: time with no weapon up at all, of the rest", static_cast<float>(quiet) / static_cast<float>(std::max(fighting, 1)), 0.45f);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    r.Min("the nearest two officers ever were", w.nearestPair, 0.45f, "m");
    SayStates(r, w);
}

void CutsOff(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    player.tuning.god     = true;
    squad.tuning.holdFire = true;  // (a hit knocks them down: this is about the running)
    Watch w;
    RunWatched(*sim, w, 2.5f);
    Runner run;
    int    running = 0, chased = 0, cutting = 0, headed = 0, seen = 0, lostTicks = 0, longestLost = 0, nowLost = 0;
    float  nearest = 0.0f, ran = 0.0f, worstNearest = 0.0f;
    glm::vec3 last = player.Position(), faced{0.0f};
    int       facedAt = -1, turnedAt = -100000, turned = 0;
    for (int i = 0; i < 50 * 60; ++i) {
        sim->Step(run.Step(*sim), kDt);
        w.Step(*sim);
        if (i % 180 == 0 && std::getenv("LOCO_POLICE_TRACE")) {
            std::string line;
            char        part[64];
            std::snprintf(part, sizeof part, "t %2d P %5.1f %5.1f v%3.1f |", i / 60, player.Position().x, player.Position().z, glm::length(Flatten(player.Velocity())));
            line += part;
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                std::snprintf(part, sizeof part, " %c%c %5.1f %5.1f |", "BFC"[static_cast<int>(cop.role)], "itHPOACSFVD"[static_cast<int>(cop.state)], c->Position().x, c->Position().z);
                line += part;
            }
            std::printf("## %s%c", line.c_str(), 10);
        }
        const glm::vec3 vel = Flatten(player.Velocity());
        ran += glm::length(Flatten(player.Position() - last));
        last = player.Position();
        if (glm::length(vel) < 3.0f) continue;
        ++running;
        const glm::vec3 way = glm::normalize(vel);
        bool  ahead = false, cut = false, any = false;
        float near_ = 1e9f;
        for (const Cop& cop : squad.Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            if (!c || !c->Alive()) continue;
            const glm::vec3 to = Flatten(c->Position() - player.Position());
            near_ = std::min(near_, glm::length(to));
            any   = any || cop.sees;
            cut   = cut || cop.role == Cop::Role::Cut;
            // In front of them: within 35 m, and more ahead than to the side.
            if (glm::length(to) < 35.0f && glm::dot(to, way) > 0.5f * glm::length(to) && glm::dot(to, way) > 3.0f) ahead = true;
        }
        chased  += squad.Chasing() ? 1 : 0;
        cutting += cut ? 1 : 0;
        headed  += ahead ? 1 : 0;
        // Turned back: an officer in front of them, and two seconds on they are going the other way.
        // (From the moment one is first in front, with the way they were going then: taken at the
        // last moment one was, the runner was already half way round and had only half as far to turn.)
        if (facedAt < 0 && ahead && i > turnedAt + 240) facedAt = i, faced = way;
        if (facedAt >= 0) {
            if (glm::dot(way, faced) < -0.2f) ++turned, turnedAt = i, facedAt = -1;
            else if (i > facedAt + 180) facedAt = -1, turnedAt = i - 180;  // (went on past them: looked at again in a second)
        }
        seen    += any ? 1 : 0;
        nearest += near_;
        if (i > 12 * 60) worstNearest = std::max(worstNearest, near_);  // (they begin a yard's length away)
        nowLost      = squad.Searching() ? nowLost + 1 : 0;
        longestLost  = std::max(longestLost, nowLost);
        lostTicks   += squad.Searching() ? 1 : 0;
    }
    const float n = static_cast<float>(std::max(running, 1));
    r.Min("the player ran", ran, 150.0f, "m");
    r.Min("... time at a run", static_cast<float>(running) * kDt, 25.0f, "s");
    r.Min("the squad takes them for running, of that time", static_cast<float>(chased) / n, 0.55f);
    r.Min("someone is sent ahead to cut them off, of that time", static_cast<float>(cutting) / n, 0.5f);
    // (Officers who only follow are in front of a runner three hundredths of the time.)
    r.Min("an officer is in front of them, of that time", static_cast<float>(headed) / n, 0.18f);
    r.Min("times the runner, an officer in front of them, turned back", static_cast<float>(turned), 1.0f);
    r.Min("some officer has them in sight, of that time", static_cast<float>(seen) / n, 0.5f);
    r.Max("the nearest officer, on average", nearest / n, 32.0f, "m");
    r.Max("... at the worst, once they have come up", worstNearest, 50.0f, "m");
    r.Max("the longest they were lost for", static_cast<float>(longestLost) * kDt, 15.0f, "s");
    int covers = 0, stuck = 0, moved = 0;
    for (const Cop& cop : squad.Cops()) covers += cop.coversTaken, stuck += cop.timesStuck;
    for (float m : w.moved) moved += m > 15.0f ? 1 : 0;
    r.Min("officers who went after them (15 m or more), of 6", static_cast<float>(moved), 5.0f);
    r.Min("places of cover taken on the way", static_cast<float>(covers), 10.0f);
    r.Max("times an officer got nowhere for over a second", static_cast<float>(stuck), 10.0f);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    r.Min("the nearest two officers ever were", w.nearestPair, 0.45f, "m");
    r.Max("shots with the order to hold fire", static_cast<float>(w.lastShots), 0.0f);
    // They stop running, fire is allowed again and they can be hurt: it ends.
    squad.tuning.holdFire = false;
    player.tuning.god     = false;
    float died = -1.0f;
    Watch fight;
    for (int i = 0; i < 60 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        fight.Step(*sim);
        if (!player.Alive()) died = fight.time;
    }
    r.Max("run down: the player is dead after", died < 0.0f ? 999.0f : died, 60.0f, "s");
}

void Walls(Simulation&, Report& r) {
    // What minding walls is worth: the same fights with it and without. The player stands behind
    // the low wall at the south end (their head over it, their chest behind it), then in the hut.
    float into[2] = {0.0f, 0.0f}, shortOf[2] = {0.0f, 0.0f}, atWall[2] = {0.0f, 0.0f};
    int   rounds[2] = {0, 0}, held[2] = {0, 0};
    for (int mind = 1; mind >= 0; --mind) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.mindWalls = mind == 1;
        sim->Player().tuning.god = true;
        Watch w;
        sim->TeleportPlayer({-6.0f, 0.0f, -30.9f}, 0.0f);  // behind the 1.1 m wall, 5 m long, at z -30
        Run(*sim, 30.0f, [](float) {
            PlayerControls c;
            c.crouch = false;
            return c;
        }, nullptr, [&](float) { w.Step(*sim); });
        if (const auto* m = sim->GetLevel().FindMarker("police_house")) sim->TeleportPlayer(m->pos, 0.0f);
        RunWatched(*sim, w, 30.0f);
        rounds[mind]  = w.rounds;
        into[mind]    = static_cast<float>(w.roundsIntoWall) / static_cast<float>(std::max(w.rounds, 1));
        shortOf[mind] = static_cast<float>(w.roundsBlind) / static_cast<float>(std::max(w.rounds, 1));
        atWall[mind]  = static_cast<float>(w.aimAtWall) / static_cast<float>(std::max(w.aimTicks, 1));
        for (const Cop& cop : squad.Cops()) held[mind] += cop.heldShots;
        if (mind == 1) {
            CheckWalls(r, w, "behind a low wall, then in the hut");
            r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
            int stuck = 0;
            for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
            r.Max("times an officer got nowhere for over a second", static_cast<float>(stuck), 10.0f);
        }
    }
    r.Min("shots held because a wall stood in the way of the weapon", static_cast<float>(held[1]), 1.0f);
    r.Info("without minding walls: rounds", static_cast<float>(rounds[0]));
    r.Info("... into something within 6 m of the muzzle, of all", into[0]);
    r.Info("... fired with something solid between the muzzle and the player, of all", shortOf[0]);
    r.Info("... time a weapon was up at a wall with no sight, of the time weapons were up", atWall[0]);
    r.Info("minding them: rounds", static_cast<float>(rounds[1]));
    r.Info("... fired with something solid between the muzzle and the player, of all", shortOf[1]);
}

void Moves(Simulation&, Report& r) {
    // The way they move and when they fire, over two fights: the player standing in the yard, and
    // the player running from them.
    for (int running = 0; running < 2; ++running) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        player.tuning.god   = true;
        if (const auto* m = sim->GetLevel().FindMarker("police_mid")) sim->TeleportPlayer(m->pos, 0.0f);
        Watch  w;
        Runner run;
        Stat   own;
        for (int i = 0; i < 40 * 60; ++i) {
            sim->Step(running && i > 150 ? run.Step(*sim) : PlayerControls{}, kDt);
            w.Step(*sim);
            if (player.State() == BodyState::Locomotion) own.Add(player.Metrics().poseAccel);
        }
        const std::string at      = running ? "player running: " : "player standing: ";
        const float       minutes = static_cast<float>(w.aliveTicks) * kDt / 60.0f;
        r.Min((at + "shots fired").c_str(), static_cast<float>(w.lastShots), 10.0f);
        r.Max((at + "... fired at more than a walk with the player over 8 m off, of all").c_str(), static_cast<float>(w.shotsRunning) / static_cast<float>(std::max(w.lastShots, 1)), 0.03f);
        // (Most of these, the player standing, are officers stepping out from cover to fire and back:
        // two starts a look. Sliding along the cover's wall since, where they caught on it, they look
        // out a little more often: 16.0 to 17.0 over five widths of the mover's skin, against 15.0 to
        // 15.5 before. 17.5, still well under the 18 of a pursuit.)
        r.Max((at + "times an officer sets off from standing, a minute").c_str(), static_cast<float>(w.starts) / std::max(minutes, 1e-3f), 17.5f);
        r.Max((at + "sharp turns at speed, a minute of each officer").c_str(), static_cast<float>(w.sharpTurns) / std::max(minutes, 1e-3f), 10.0f);  // (as in every pursuit: Conduct)
        r.Max((at + "gait changed twice within a second and a half, a minute of each officer").c_str(), static_cast<float>(w.gaitChanges) / std::max(minutes, 1e-3f), 5.0f);
        r.Max((at + "the officers' poses: how fast they change at the worst hundredth (as the player's own are judged)").c_str(), w.copAccel.Pct(0.99f), 1900.0f, "rad/s2");
        r.Info((at + "... the player's own, in the same fight").c_str(), own.Pct(0.99f), "rad/s2");
        r.Info((at + "... the officers' median").c_str(), w.copAccel.Pct(0.5f), "rad/s2");
        r.Info((at + "officer time on the move, of all").c_str(), static_cast<float>(w.movingTicks) / static_cast<float>(std::max(w.aliveTicks, 1)));
        SayStates(r, w);
    }
}

// ---- the player on the run ---------------------------------------------------------------------
// The player sent along a way: point to point at a run, turning no faster than a hand turns a
// camera (the same steering the Runner uses).
struct Route {
    std::vector<glm::vec3> points;
    bool                   loop = true;
    size_t                 at   = 0;
    float                  yaw  = 0.0f;
    bool                   begun = false;
    // The way to the point it is making for, round whatever stands between (a player does not
    // run into a crate and stay there).
    std::vector<glm::vec3> path;
    size_t                 leg = 0, pathFor = static_cast<size_t>(-1);
    float                  pathIn = 0.0f;
    // How long it was on its way to each point, for the reader of a run that got nowhere.
    float                  onPoint = 0.0f, longest = 0.0f;
    size_t                 longestAt = 0;
    bool Done() const { return !loop && at >= points.size(); }
    PlayerControls Step(Simulation& sim, bool sprint = true) {
        PlayerControls c;
        Character&     p = sim.Player();
        if (!begun) begun = true, yaw = std::atan2(sim.Camera().FlatForward().x, sim.Camera().FlatForward().z);
        if (points.empty() || Done() || p.State() != BodyState::Locomotion) return c;
        if (glm::length(Flatten(points[at % points.size()] - p.Position())) < 1.1f) {
            ++at;
            if (Done()) return c;
        }
        const glm::vec3 mark = points[at % points.size()];
        onPoint = pathFor == at ? onPoint + kDt : 0.0f;
        if (onPoint > longest) longest = onPoint, longestAt = at;
        pathIn -= kDt;
        if (pathFor != at || pathIn <= 0.0f) {
            pathFor = at, pathIn = 1.0f, leg = 0;
            path.clear();
            const NavGrid& nav = sim.Police()->Nav();
            glm::vec3      a, b;
            if (!nav.Nearest(p.Position(), a, 2.0f) || !nav.Nearest(mark, b, 2.0f) || !nav.FindPath(a, b, path)) path.clear();
        }
        while (leg < path.size() && (glm::length(Flatten(path[leg] - p.Position())) < 0.8f || (leg + 1 < path.size() && sim.Police()->Nav().LineClear(p.Position(), path[leg + 1])))) ++leg;
        const glm::vec3 next = leg < path.size() && leg + 1 < path.size() ? path[leg] : mark;
        const glm::vec3 d    = Flatten(next - p.Position());
        yaw += std::clamp(WrapAngle(std::atan2(d.x, d.z) - yaw), -3.6f * kDt, 3.6f * kDt);
        sim.Camera().SetAngles(yaw, 0.05f);
        c.move   = {0.0f, 1.0f};
        // (Not flat out round a corner: at a run a body goes round an arc wider than a doorway.)
        const float off = std::abs(WrapAngle(std::atan2(d.x, d.z) - yaw));
        c.sprint = sprint && off < 0.9f;
        c.walk   = off > 1.7f;
        return c;
    }
};

void SayRoute(Report& r, const Route& way) {
    r.Info("points of the way the player got to", static_cast<float>(way.at));
    char line[120];
    std::snprintf(line, sizeof(line), "... the longest on the way to one (point %zu of each round), s", way.points.empty() ? 0 : way.longestAt % way.points.size());
    r.Info(line, way.longest);
}

// The one who runs, for these: nothing hurts them and nothing knocks them down. (A player who is
// shot falls, and the run is over: here the run is what is looked at, to its end, and how it would
// have ended is asked afterwards, with the player made of flesh again.)
void Unstoppable(Character& p) {
    p.tuning.god            = true;
    p.tuning.ragdollImpulse = 1e9f;
    p.tuning.staggerImpulse = 1e9f;
    p.tuning.bulletShock    = 1e9f;  // (nor does a round take it off its animation)
}

// How the squad conducts itself, whatever the player does: the same rules in every pursuit.
//   - nobody fires on the run who does not have to, into a wall, or with a colleague in the way
//   - nobody is ever in a wall, on top of a colleague, or somewhere that is not a number
//   - they move as people do: no stop and start, no swerving, no flutter of gaits, and poses that
//     change no faster than the player's own do in a fight
//   - and it costs little
struct Conduct {
    bool  playerFires = false;  // the player shoots back: officers may be hurt
    float seen        = 0.5f;   // the least share of the time some officer has the player in sight
    float nearest     = 30.0f;  // m: the mean distance of the nearest officer, at most
    float lost        = 10.0f;  // s: the longest they may lose the player for
    int   stuck       = 8;
    float turns       = 10.0f;  // sharp turns at speed, a minute of each officer (a doorway is one)
    float poses       = 1900.0f;  // rad/s2 at the worst hundredth: what the player's own pose is held to while it shoots
};
void CheckConduct(Report& r, Simulation& sim, const Watch& w, const std::string& at, const Conduct& want) {
    const PoliceSquad& squad   = *sim.Police();
    const float        minutes = std::max(static_cast<float>(w.aliveTicks) * kDt / 60.0f, 1e-3f);
    const float        ticks   = static_cast<float>(std::max(w.ticks, 1));
    // Fire.
    r.Max((at + "shots fired at more than a walk with the player over 8 m off, of all").c_str(), static_cast<float>(w.shotsRunning) / static_cast<float>(std::max(w.lastShots, 1)), 0.03f);
    if (w.rounds >= 5) {
        r.Max((at + "shots into something within 6 m of the muzzle, the player well beyond it, of all").c_str(), static_cast<float>(w.roundsIntoWall) / static_cast<float>(w.rounds), 0.03f);
        r.Max((at + "shots with something solid between the muzzle and the player, of all").c_str(), static_cast<float>(w.roundsBlind) / static_cast<float>(w.rounds), 0.03f);
    }
    r.Max((at + "time a weapon was up at a wall within 3 m with no sight of the player, of the time weapons were up").c_str(), static_cast<float>(w.aimAtWall) / static_cast<float>(std::max(w.aimTicks, 1)), 0.06f);
    if (!want.playerFires) {
        r.Max((at + "health officers lost (the player never fired: to each other's fire)").c_str(), w.healthLost, 0.0f);
        for (size_t i = 0; i < w.hurts.size(); ++i) r.Info((at + w.hurts[i]).c_str(), w.hurtBy[i]);
    }
    // Bodies.
    r.Max((at + "an officer standing in a wall (ticks)").c_str(), static_cast<float>(w.offFloor), 0.0f);
    r.Min((at + "the nearest two officers ever were").c_str(), w.nearestPair, 0.45f, "m");
    if (w.nearestPair < 0.45f) r.Info((at + w.pairNote).c_str(), w.nearestPair);
    r.True((at + "every officer is somewhere").c_str(), w.finite);
    int stuck = 0;
    for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
    r.Max((at + "times an officer got nowhere for over a second").c_str(), static_cast<float>(stuck), static_cast<float>(want.stuck));
    // The way they move.
    r.Max((at + "times an officer sets off from standing, a minute").c_str(), static_cast<float>(w.starts) / minutes, 18.0f);
    r.Max((at + "sharp turns at speed, a minute of each officer").c_str(), static_cast<float>(w.sharpTurns) / minutes, want.turns);
    r.Max((at + "gait changed twice within a second and a half, a minute of each officer").c_str(), static_cast<float>(w.gaitChanges) / minutes, 5.0f);
    // (1900: what the player's own pose is held to while it shoots. An officer's worst moments are
    // the same ones: the weapon's kick, a reload, a draw.)
    r.Max((at + "the officers' poses: how fast they change at the worst hundredth").c_str(), w.copAccel.Pct(0.99f), want.poses, "rad/s2");
    // The pursuit.
    r.Min((at + "some officer has the player in sight, of the time").c_str(), static_cast<float>(w.seeTicks) / ticks, want.seen);
    r.Max((at + "the nearest officer, on average").c_str(), static_cast<float>(w.nearestSum / ticks), want.nearest, "m");
    r.Max((at + "the longest the squad had lost them").c_str(), static_cast<float>(w.lostLongest) * kDt, want.lost, "s");
    // The cost.
    r.Max((at + "an officer's slowest decision").c_str(), w.slowestThink, 4.0f, "ms");
}

// It ends: the player stops where they are and can be hurt.
void CheckEnd(Report& r, Simulation& sim, const std::string& at, float within) {
    PoliceSquad& squad  = *sim.Police();
    Character&   player = sim.Player();
    player.tuning.god     = false;
    squad.tuning.holdFire = false;
    Watch fight;
    // (Not counting the time the squad is ordered back: a third of it down in half a minute, and it
    // keeps off for as long as that holds, doc 09. It must end, all the same.)
    float died = -1.0f, back = 0.0f;
    for (int i = 0; i < static_cast<int>((within + squad.tuning.lostWithin + 5.0f) * 60.0f) && died < 0.0f && fight.time - back < within + 1.0f; ++i) {
        sim.Step(PlayerControls{}, kDt);
        fight.Step(sim);
        back += squad.Order() == SquadOrder::FallBack ? kDt : 0.0f;
        if (!player.Alive()) died = fight.time;
    }
    r.Max((at + "run down, the player is dead after (not counting time the squad was ordered back)").c_str(), died < 0.0f ? 999.0f : died - back, within, "s");
    if (back > 0.0f) r.Max((at + "... the squad ordered back in it, for").c_str(), back, squad.tuning.lostWithin + 5.0f, "s");
    if (died < 0.0f) Say(sim, r, "not dead");
    r.Max((at + "shots at more than a walk in that last fight, of all").c_str(), static_cast<float>(fight.shotsRunning) / static_cast<float>(std::max(fight.lastShots, 1)), 0.03f);
    r.Max((at + "an officer standing in a wall in that last fight (ticks)").c_str(), static_cast<float>(fight.offFloor), 0.0f);
}

// 1. Wherever keeps the squad furthest off, for a minute: what a player does with no plan but to get away.
void ChaseRuns(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    Unstoppable(sim->Player());
    Watch  w;
    Runner run;
    RunWatched(*sim, w, 2.0f);
    float ran = 0.0f;
    glm::vec3 last = sim->Player().Position();
    for (int i = 0; i < 55 * 60; ++i) {
        sim->Step(run.Step(*sim), kDt);
        w.Step(*sim);
        ran += glm::length(Flatten(sim->Player().Position() - last));
        last = sim->Player().Position();
    }
    r.Min("the player ran", ran, 200.0f, "m");
    Conduct want;
    want.seen = 0.7f, want.nearest = 30.0f;
    CheckConduct(r, *sim, w, "", want);
    int covers = 0;
    for (const Cop& cop : sim->Police()->Cops()) covers += cop.coversTaken + cop.vantages;
    r.Min("places the six went to on the way (cover, lines of fire)", static_cast<float>(covers), 12.0f);
    CheckEnd(r, *sim, "", 45.0f);
}

// 2. Round and round the blue container: the oldest trick there is. Six officers who all run round
// after the player never catch them; some have to come the other way.
void ChaseRound(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    Character& player = sim->Player();
    Unstoppable(player);
    Route way;
    way.points = {{-29.6f, 0.0f, -27.4f}, {-22.4f, 0.0f, -27.4f}, {-22.4f, 0.0f, -16.6f}, {-29.6f, 0.0f, -16.6f}};
    for (const glm::vec3& p : way.points) r.True("the way round the container is open floor", sim->Police()->Nav().Walkable(p));
    Watch w;
    int   both = 0, late = 0;
    for (int i = 0; i < 50 * 60; ++i) {
        sim->Step(way.Step(*sim), kDt);
        w.Step(*sim);
        if (i < 15 * 60) continue;
        ++late;
        // Officers on both sides of the player at once: two of those within 25 m more than a
        // right angle apart, as the player has them.
        const std::vector<float> b = Bearings(*sim, 25.0f);
        float                    widest = 0.0f;
        for (size_t x = 0; x < b.size(); ++x) {
            for (size_t y = x + 1; y < b.size(); ++y) widest = std::max(widest, std::abs(WrapAngle(b[y] - b[x])));
        }
        both += widest > Radians(100.0f) ? 1 : 0;
    }
    r.Min("laps of the container", static_cast<float>(way.at) / 4.0f, 3.0f);
    r.Min("officers on two sides of the player at once, of the time (after they have come up)", static_cast<float>(both) / static_cast<float>(std::max(late, 1)), 0.3f);
    SayRoute(r, way);
    Conduct want;
    want.seen = 0.45f, want.nearest = 26.0f, want.lost = 12.0f;
    CheckConduct(r, *sim, w, "", want);
    CheckEnd(r, *sim, "", 40.0f);
}

// 3. Through the hut: in by the east door, out by the north one, round, and back through the other way.
void ChaseHut(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    Character& player = sim->Player();
    Unstoppable(player);
    Route way;
    way.points = {{-14.0f, 0.0f, -20.0f}, {-25.6f, 0.0f, -2.2f}, {-31.0f, 0.0f, -2.0f}, {-31.2f, 0.0f, 1.2f}, {-31.2f, 0.0f, 6.5f}, {-41.0f, 0.0f, 9.0f},
                  {-43.0f, 0.0f, -8.0f}, {-31.2f, 0.0f, 6.5f}, {-31.2f, 0.0f, 1.2f}, {-31.0f, 0.0f, -2.0f}, {-25.6f, 0.0f, -2.2f}, {-18.0f, 0.0f, -10.0f}};
    Watch w;
    int   most = 0, inside = 0, passes = 0;
    bool  wasIn = false;
    auto  inHut = [](const glm::vec3& p) { return p.x > -38.0f && p.x < -28.0f && p.z > -6.0f && p.z < 3.0f; };
    for (int i = 0; i < 85 * 60; ++i) {
        sim->Step(way.Step(*sim), kDt);
        w.Step(*sim);
        int n = 0;
        for (const Cop& cop : sim->Police()->Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            n += c && c->Alive() && inHut(c->Position()) ? 1 : 0;
        }
        most = std::max(most, n);
        inside += n > 0 ? 1 : 0;
        const bool in = inHut(player.Position());
        passes += in && !wasIn ? 1 : 0;
        wasIn = in;
    }
    r.Min("times the player went through the hut", static_cast<float>(passes), 3.0f);
    r.Info("points of the way the player got to", static_cast<float>(way.at));
    r.Info("... and ended at x", player.Position().x);
    r.Info("... z", player.Position().z);
    r.Min("officers who followed them in, at some time (seconds with one inside)", static_cast<float>(inside) * kDt, 2.0f, "s");
    r.Max("officers inside the hut at once, the most (two rooms and two doors: no crowd)", static_cast<float>(most), 4.0f);
    SayRoute(r, way);
    Conduct want;
    want.seen = 0.35f, want.nearest = 26.0f, want.lost = 14.0f, want.stuck = 10;
    want.turns = 15.0f;  // (in by one door and out by another: each is a turn)
    CheckConduct(r, *sim, w, "", want);
    CheckEnd(r, *sim, "", 50.0f);
}

// 4. A run, then down behind the container's south end, out of everyone's sight: no shooting at the
// container, no standing and waiting. They come round it.
void ChaseHides(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    Unstoppable(player);
    Route way;
    way.loop   = false;
    way.points = {{-14.0f, 0.0f, -30.0f}, {-26.0f, 0.0f, -27.0f}};  // behind the blue container, seen from the north
    Watch w;
    for (int i = 0; i < 20 * 60 && !way.Done(); ++i) {
        sim->Step(way.Step(*sim), kDt);
        w.Step(*sim);
    }
    r.True("the player got behind the container", way.Done());
    // Crouched there. When is it last out of everyone's sight, and for how long?
    float hidden = 0.0f, longest = 0.0f, found = -1.0f;
    Watch after;
    for (int i = 0; i < 30 * 60; ++i) {
        PlayerControls c;
        c.crouch = true;
        sim->Step(c, kDt);
        after.Step(*sim);
        bool any = false;
        for (const Cop& cop : squad.Cops()) any = any || cop.sees;
        hidden  = any ? 0.0f : hidden + kDt;
        longest = std::max(longest, hidden);
        if (any && found < 0.0f && after.time > 1.0f) found = after.time;
    }
    r.Max("the longest the player, behind the container, was out of all their sight", longest, 14.0f, "s");
    r.Max("an officer came this near (they come round it, they do not wait)", after.nearestToPlayer, 22.0f, "m");
    SayRoute(r, way);
    Conduct want;
    want.seen = 0.3f, want.nearest = 34.0f, want.lost = 14.0f;
    CheckConduct(r, *sim, after, "", want);
    CheckEnd(r, *sim, "", 40.0f);
}

// 5. Back and forth along one line at the south end, turning about every four seconds: what throws
// off anything that follows where the player is instead of where they are going.
void ChaseZigzag(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    Unstoppable(sim->Player());
    Route way;
    way.points = {{-13.0f, 0.0f, -41.0f}, {13.0f, 0.0f, -41.0f}};
    Watch w;
    for (int i = 0; i < 45 * 60; ++i) {
        sim->Step(way.Step(*sim), kDt);
        w.Step(*sim);
    }
    r.Min("turns about", static_cast<float>(way.at), 6.0f);
    SayRoute(r, way);
    Conduct want;
    want.seen = 0.7f, want.nearest = 30.0f;
    CheckConduct(r, *sim, w, "", want);
    r.Min("shots at a player who never runs the same way for long", static_cast<float>(w.lastShots), 10.0f);
    CheckEnd(r, *sim, "", 35.0f);
}

// 6. Running, and firing back at whoever is in sight, twice a second. An officer who stands in the
// open against that is dead in three seconds: what keeps the squad alive is what it gets behind.
void ChaseShoots(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad  = *sim->Police();
    Character&   player = sim->Player();
    Unstoppable(player);
    Watch  w;
    Runner run;
    RunWatched(*sim, w, 2.0f);
    int      fired = 0, exposed = 0, alive = 0, standing = 0;
    uint32_t aimSeed = 4242u;
    if (const char* v = std::getenv("LOCO_AIM_SEED")) aimSeed = static_cast<uint32_t>(std::strtoul(v, nullptr, 10));  // (a sweep of scatters)
    for (int i = 0; i < 35 * 60; ++i) {
        sim->Step(run.Step(*sim), kDt);
        w.Step(*sim);
        if (i % 30 == 0) {
            // At the nearest officer there is a clear line to.
            const Character* mark = nullptr;
            float            best = 40.0f;
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (!c || !c->Alive()) continue;
                const float d = glm::distance(c->ChestWorld(), player.ChestWorld());
                if (d < best && CoverMap::Clear(player.ChestWorld(), c->ChestWorld(), sim->Physics())) best = d, mark = c;
            }
            // (From a hand on the run: a couple of degrees off, either way, every time.)
            if (mark) {
                auto rnd = [&] {
                    aimSeed = aimSeed * 1664525u + 1013904223u;
                    return static_cast<float>((aimSeed >> 8) & 0xffffffu) / 16777216.0f - 0.5f;
                };
                const float off = best * 0.07f;  // two degrees, one standard deviation, at that range
                PlayerFires(*sim, mark->ChestWorld() + glm::vec3(rnd() + rnd(), rnd() + rnd(), rnd() + rnd()) * off);
                ++fired;
            }
        }
        for (const Cop& cop : squad.Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            if (!c || !c->Alive()) continue;
            ++alive;
            // In the player's sight and not behind anything: on the way somewhere, or in the open.
            if ((cop.state == Cop::State::Open || cop.state == Cop::State::Advance || cop.state == Cop::State::ToCover) && CoverMap::Clear(player.HeadWorld(), c->ChestWorld(), sim->Physics())) {
                ++exposed;
                // ... and of that, standing there: not on its way anywhere at more than a walk.
                standing += glm::length(Flatten(c->Velocity())) < 1.5f ? 1 : 0;
            }
        }
    }
    int ducks = 0;
    for (const Cop& cop : squad.Cops()) ducks += cop.ducks;
    r.Min("rounds the player fired at them", static_cast<float>(fired), 20.0f);
    r.Min("officers alive after 35 s of that, of 6", static_cast<float>(Alive(*sim)), 3.0f);
    r.Min("times a round passing close put an officer down behind something", static_cast<float>(ducks), 3.0f);
    // After someone who runs across a yard and shoots back, officers cross open ground in their
    // sight: that is the chase (by bounds, at a run, to whatever hides them: Think). What they must
    // not do is stand out there. So: said, how much of their time they were in sight in the open at
    // all; judged, how much of it they were standing there.
    r.Info("officer time in the player's sight with nothing to hide behind, of all", static_cast<float>(exposed) / static_cast<float>(std::max(alive, 1)));
    r.Max("... standing there (not on the way somewhere at more than a walk), of all", static_cast<float>(standing) / static_cast<float>(std::max(alive, 1)), 0.2f);
    SayStates(r, w);
    Conduct want;
    // (Shot at, they go to cover and come on again, and how far off that leaves them depends on
    // where each round goes: over eight scatters of the player's aim, the nearest was 31.5 to
    // 34.5 m off on average, 32.6 over all eight; 32 held one scatter that happened to come in
    // under it. 35: what the spread is, and well short of a squad that gave up the chase.)
    want.playerFires = true, want.seen = 0.55f, want.nearest = 35.0f;
    want.poses = 2500.0f;  // (officers who are hit: the body's own reaction to a round)
    CheckConduct(r, *sim, w, "", want);
    if (Alive(*sim) > 0) CheckEnd(r, *sim, "", 45.0f);
}

// 7. Into the bare corner, and no further: nothing to get behind for anyone. They do not run in on
// top of the player; they stand off, spread as far as a corner lets them, and shoot standing.
void ChaseDeadEnd(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    Character& player = sim->Player();
    Unstoppable(player);
    Route way;
    way.loop   = false;
    way.points = {{30.0f, 0.0f, -34.0f}, {45.5f, 0.0f, -45.5f}};
    Watch w;
    float span = 0.0f, least = 1e9f;
    int   samples = 0, standing = 0, firing = 0;
    // How long an officer has stood in the open far off the cornered player (three stood fifty
    // metres off for half a minute, one with a shotgun, with no straight way in).
    std::vector<float> openFar(sim->Police()->Cops().size(), 0.0f);
    float              openFarMost = 0.0f;
    for (int i = 0; i < 40 * 60; ++i) {
        sim->Step(way.Step(*sim), kDt);
        w.Step(*sim);
        for (size_t k = 0; k < openFar.size() && k < sim->Police()->Cops().size(); ++k) {
            const Cop&       cop = sim->Police()->Cops()[k];
            const Character* c   = sim->GetCharacter(cop.character);
            const bool off = way.Done() && c && c->Alive() && cop.state == Cop::State::Open && glm::length(Flatten(c->Position() - player.Position())) > 35.0f;
            openFar[k]     = off ? openFar[k] + kDt : 0.0f;
            openFarMost    = std::max(openFarMost, openFar[k]);
        }
        // (The nearest officer every five seconds: how the squad comes up.)
        if (i % 300 == 299) {
            float now = 1e9f;
            for (const Cop& cop : sim->Police()->Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (c && c->Alive()) now = std::min(now, glm::length(Flatten(c->Position() - player.Position())));
            }
            r.Info(("the nearest officer at " + std::to_string((i + 1) / 60) + " s").c_str(), now, "m");
        }
        if (i < 25 * 60) continue;
        for (const Cop& cop : sim->Police()->Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            if (!c || !c->Alive()) continue;
            least = std::min(least, glm::length(Flatten(c->Position() - player.Position())));
        }
        if (i % 30) continue;
        const std::vector<float> b = Bearings(*sim, 40.0f);
        if (b.size() >= 3) {
            float gap = b.front() + kTwoPi - b.back();
            for (size_t k = 1; k < b.size(); ++k) gap = std::max(gap, b[k] - b[k - 1]);
            span += glm::degrees(kTwoPi - gap);
            ++samples;
        }
    }
    (void)standing, (void)firing;
    r.True("the player is in the corner", way.Done());
    r.Min("the arc they stand off in, on average (a corner leaves a quarter of a circle)", span / static_cast<float>(std::max(samples, 1)), 25.0f, "deg");
    r.Max("... and no ring", span / static_cast<float>(std::max(samples, 1)), 120.0f, "deg");
    r.Min("the nearest an officer comes to a cornered player (they stand off)", least, 3.5f, "m");
    // (A plant lasts up to 8 s once it has gone up to a fair range; half a minute is what it was.)
    r.Max("the longest an officer stood in the open over 35 m off them", openFarMost, 10.0f, "s");
    r.Min("shots at them", static_cast<float>(w.lastShots), 20.0f);
    SayRoute(r, way);
    Conduct want;
    want.seen = 0.75f, want.nearest = 36.0f;  // (they begin sixty metres off, and come up on foot)
    CheckConduct(r, *sim, w, "", want);
    CheckEnd(r, *sim, "", 20.0f);
}

// ---- fear, the hand, grenades -------------------------------------------------------------------
// A round fired by an officer this tick, and how far it passed from the middle of the player.
struct Round {
    int   who = 0;       // index of the officer
    float miss = 0.0f;   // m: from the player's chest to its line
    float range = 0.0f, speed = 0.0f, wide = 0.0f, len = 0.0f;
    bool  blind = false, hit = false;
};
void Rounds(Simulation& sim, std::vector<Round>& out) {
    const PoliceSquad& squad = *sim.Police();
    std::vector<int>   fired;
    int                hits = 0;
    for (const SimEvent& e : sim.Events()) hits += e.type == SimEvent::Hit && e.character == 0 && e.value > 0.0f ? 1 : 0;
    for (const SimEvent& e : sim.Events()) {
        if (e.type != SimEvent::Shot || e.character <= 0 || std::find(fired.begin(), fired.end(), e.character) != fired.end()) continue;
        fired.push_back(e.character);
        for (size_t i = 0; i < squad.Cops().size(); ++i) {
            const Cop& cop = squad.Cops()[i];
            if (cop.character != e.character) continue;
            const Character* c   = sim.GetCharacter(cop.character);
            const glm::vec3  dir = SafeNormalize(e.b - e.a, kFwd), to = sim.Player().ChestWorld() - e.a;
            Round            round;
            round.who   = static_cast<int>(i);
            round.range = glm::length(to);
            round.miss  = glm::length(to - dir * glm::dot(to, dir));
            round.speed = glm::length(Flatten(c->Velocity()));
            round.wide  = cop.sigma * round.range;
            round.len   = glm::distance(e.a, e.b);
            round.blind = cop.blind;
            round.hit   = hits > 0;
            out.push_back(round);
        }
    }
}
float Mean(const std::vector<Round>& rounds, bool blind, float Round::* what) {
    double sum = 0.0;
    int    n   = 0;
    for (const Round& x : rounds) {
        if (x.blind == blind) sum += x.*what, ++n;
    }
    return n ? static_cast<float>(sum / n) : 0.0f;
}

// Fear: each officer's own, what raises it, that it ebbs, and what it does to them.
void Fear(Simulation&, Report& r) {
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        float nerve[2] = {1.0f, 0.0f}, skill[2] = {1.0f, 0.0f};
        for (const Cop& cop : squad.Cops()) {
            nerve[0] = std::min(nerve[0], cop.nerve), nerve[1] = std::max(nerve[1], cop.nerve);
            skill[0] = std::min(skill[0], cop.skill), skill[1] = std::max(skill[1], cop.skill);
        }
        r.Min("no two alike: from the most timid to the boldest of six", nerve[1] - nerve[0], 0.15f);
        r.Min("... from the poorest shot to the best", skill[1] - skill[0], 0.15f);
        // Until one shows itself, and a round goes by its head.
        int who = -1;
        for (int i = 0; i < 40 * 60 && who < 0; ++i) {
            sim->Step(PlayerControls{}, kDt);
            for (size_t k = 0; k < squad.Cops().size(); ++k) {
                const Cop& cop = squad.Cops()[k];
                if (cop.state == Cop::State::Peek && cop.stateTime > 0.35f && cop.stateTime < 0.6f) who = static_cast<int>(k);
            }
        }
        r.True("an officer shows itself", who >= 0);
        if (who < 0) return;
        const Cop&       cop = squad.Cops()[static_cast<size_t>(who)];
        const Character* c   = sim->GetCharacter(cop.character);
        float            was = cop.fear;
        r.Max("before anything has happened to it, its fear", was, 0.3f);
        PlayerFires(*sim, c->HeadWorld() + kUp * 0.45f);
        r.Min("a round past its head: fear rises by", cop.fear - was, 0.03f);
        // The same round frightens the timid more than the bold.
        {
            Cop bold = cop, timid = cop;
            bold.nerve = 0.9f, timid.nerve = 0.2f, bold.fear = timid.fear = 0.2f;
            // (As Frighten does it: by what it is worth, less the nerve.)
            const float b = 0.16f * (1.25f - bold.nerve), t2 = 0.16f * (1.25f - timid.nerve);
            r.Min("the same round: the timid one's fear rises this many times the bold one's", t2 / b, 2.0f);
        }
        // Hit.
        // (Each of what follows from the same fear, so that none is hidden by the last.)
        auto calm = [&] {
            for (Cop& o : squad.Edit()) o.fear = 0.2f;
            return 0.2f;
        };
        Run(*sim, 0.5f, nullptr);
        was = calm();
        sim->GetCharacter(cop.character)->SetHealth(c->Health() - 20.0f);
        Run(*sim, 0.05f, nullptr);
        r.Min("a fifth of its health gone: fear rises by", cop.fear - was, 0.08f);
        r.Max("... and by no more than", cop.fear - was, 0.5f);
        // A colleague falls beside it.
        int near_ = -1;
        for (size_t k = 0; k < squad.Cops().size(); ++k) {
            const Character* o = sim->GetCharacter(squad.Cops()[k].character);
            if (static_cast<int>(k) != who && o->Alive() && glm::distance(o->Position(), c->Position()) < 28.0f) near_ = static_cast<int>(k);
        }
        r.True("a colleague within thirty metres of it", near_ >= 0);
        if (near_ >= 0 && c->Alive()) {
            was = calm();
            sim->GetCharacter(squad.Cops()[static_cast<size_t>(near_)].character)->SetHealth(0.0f);
            Run(*sim, 0.2f, nullptr);
            r.Min("a colleague falls near it: fear rises by", cop.fear - was, 0.05f);
        }
        // A blast near it.
        if (c->Alive()) {
            was = calm();
            squad.Blast(c->Position() + glm::vec3(9.0f, 0.0f, 0.0f), 6.5f);
            r.Min("a blast nine metres off: fear rises by", cop.fear - was, 0.05f);
        }
        // And it ebbs.
        for (Cop& o : squad.Edit()) o.fear = 0.8f;
        squad.tuning.holdFire = true;
        Run(*sim, 40.0f, nullptr);
        float after = 0.0f;
        for (const Cop& o : squad.Cops()) {
            if (sim->GetCharacter(o.character)->Alive()) after = std::max(after, o.fear);
        }
        r.Max("forty seconds with nothing happening to them: the most frightened", after, 0.42f);
        for (const Cop& o : squad.Cops()) r.True("fear is a number between nought and one", o.fear >= 0.0f && o.fear <= 1.0f);
    }
    // What it does: a squad kept terrified, and one that feels nothing, in the same fight.
    float hidden[2] = {}, far_[2] = {}, shown[2] = {};
    int   closing[2] = {};
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        squad.tuning.feelFear    = k == 0;
        Watch  w;
        double dist = 0.0;
        int    n    = 0;
        for (int i = 0; i < 45 * 60; ++i) {
            if (k == 0) {
                for (Cop& cop : squad.Edit()) cop.fear = 0.9f;
            }
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            if (i < 15 * 60) continue;
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (c->Alive()) dist += glm::length(Flatten(c->Position() - sim->Player().Position())), ++n;
            }
        }
        const float all = static_cast<float>(std::max(w.aliveTicks, 1));
        hidden[k] = static_cast<float>(w.stateTicks[static_cast<int>(Cop::State::Hide)]) / all;
        shown[k]  = static_cast<float>(w.stateTicks[static_cast<int>(Cop::State::Peek)] + w.stateTicks[static_cast<int>(Cop::State::Open)]) / all;
        far_[k]   = static_cast<float>(dist / std::max(n, 1));
        for (const Cop& cop : squad.Cops()) closing[k] += cop.pushes + cop.storms;
        if (k == 1) {
            float most = 0.0f;
            for (const Cop& cop : squad.Cops()) most = std::max(most, cop.fear);
            r.Near("with the switch off, nobody is ever afraid", most, 0.0f, 0.0f);
        }
    }
    r.Info("terrified: share of their time down behind cover", hidden[0]);
    r.Info("unafraid: the same", hidden[1]);
    r.Min("terrified, they are down behind cover this much more of the time than unafraid", hidden[0] - hidden[1], 0.08f);
    r.Max("... and show themselves this many times as much, at most", shown[0] / std::max(shown[1], 1e-3f), 0.85f);
    r.Min("... and keep this much further off, on average", far_[0] - far_[1], 1.5f, "m");
    r.True("... and go in on the player no more often", closing[0] <= closing[1]);
}

// The hand: nobody shoots like a machine.
void Aim(Simulation&, Report& r) {
    // 1. What makes a hand worse, each thing by itself.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        Run(*sim, 0.5f, nullptr);
        const Character& c = *sim->GetCharacter(squad.Cops()[0].character);
        Cop              base = squad.Cops()[0];
        base.skill = 0.5f, base.fear = 0.0f, base.heat = 0.0f, base.care = 0.0f, base.reach = 50.0f;
        const float usual = squad.Sigma(base, c, 15.0f, 2.0f, false);
        r.Min("a steady officer of middling skill, at a still mark fifteen metres off: one standard deviation", usual * 15.0f, 0.12f, "m");
        r.Max("... and no more than", usual * 15.0f, 0.45f, "m");
        Cop x = base;
        x.skill = 0.9f;
        r.Max("a marksman, of that", squad.Sigma(x, c, 15.0f, 2.0f, false) / usual, 0.8f);
        x.skill = 0.3f;
        r.Min("a poor shot, of that", squad.Sigma(x, c, 15.0f, 2.0f, false) / usual, 1.15f);
        x = base, x.fear = 0.8f;
        r.Min("afraid", squad.Sigma(x, c, 15.0f, 2.0f, false) / usual, 1.7f);
        x = base, x.heat = 5.0f;
        r.Min("the fifth shot of a string", squad.Sigma(x, c, 15.0f, 2.0f, false) / usual, 1.4f);
        x = base, x.care = 1.0f;
        r.Max("taking its time (it has been missing)", squad.Sigma(x, c, 15.0f, 2.0f, false) / usual, 0.75f);
        r.Min("the weapon only just up", squad.Sigma(base, c, 15.0f, 0.1f, false) / usual, 1.8f);
        r.Min("at the end of its weapon's reach", squad.Sigma(base, c, 48.0f, 2.0f, false) / usual, 1.4f);
        r.Near("without looking, over its cover", squad.Sigma(base, c, 15.0f, 2.0f, true) / usual, squad.tuning.blindWorse, 0.01f);
        // A mark that moves: going across at a run it is harder than standing, and harder near than far
        // (the weapon has to be swung faster to stay on it); coming straight on, hardly at all.
        const glm::vec3 from = c.Position(), ahead = c.Forward(), side = glm::cross(kUp, ahead);
        squad.Know(from + ahead * 15.0f, side * 6.0f);
        const float across = squad.Sigma(base, c, 15.0f, 2.0f, false) / usual;
        squad.Know(from + ahead * 15.0f, ahead * -6.0f);
        const float towards = squad.Sigma(base, c, 15.0f, 2.0f, false) / usual;
        squad.Know(from + ahead * 40.0f, side * 6.0f);
        const float acrossFar = squad.Sigma(base, c, 15.0f, 2.0f, false) / usual;
        squad.Know(from + ahead * 15.0f, glm::vec3(0.0f));
        r.Min("at a mark running across, fifteen metres off", across, 1.8f);
        r.Max("... coming straight at it", towards, 1.45f);
        r.Max("... which is this much of what it is going across", towards / across, 0.75f);
        r.Max("... across, but forty metres off: of what it is at fifteen", acrossFar / across, 0.8f);
    }
    // 2. In a fight: the player stands in the open and is shot at; then runs to and fro.
    float rate[2] = {}, off[2] = {};
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        Unstoppable(sim->Player());
        const glm::vec3 from = sim->Player().Position();
        const glm::vec3 side = glm::normalize(glm::cross(kUp, SafeNormalize(Flatten(sim->GetCharacter(squad.Cops()[0].character)->Position() - from), kFwd)));
        Route way;
        way.points = {from + side * 7.0f, from - side * 7.0f};
        std::vector<Round> rounds;
        std::vector<Stat>  wide(squad.Cops().size());
        int                hits = 0;  // rounds that hit (a shotgun's load is one round, however many of its pellets do)
        for (int i = 0; i < 50 * 60; ++i) {
            sim->Step(k == 1 ? way.Step(*sim) : PlayerControls{}, kDt);
            const size_t was = rounds.size();
            Rounds(*sim, rounds);
            for (size_t j = was; j < rounds.size(); ++j) wide[static_cast<size_t>(rounds[j].who)].Add(squad.Cops()[static_cast<size_t>(rounds[j].who)].sigma);
            for (size_t j = was; j < rounds.size(); ++j) hits += rounds[j].hit ? 1 : 0;
        }
        const std::string at = k == 0 ? "standing in the open: " : "running to and fro: ";
        r.Min((at + "rounds fired at the player").c_str(), static_cast<float>(rounds.size()), 30.0f);
        rate[k] = static_cast<float>(hits) / static_cast<float>(std::max<size_t>(rounds.size(), 1));
        r.Info((at + "hits, of rounds").c_str(), rate[k]);
        r.Info((at + "a round passes this far from the player's chest, on average").c_str(), Mean(rounds, false, &Round::miss), "m");
        r.Info((at + "fired from this far off, on average").c_str(), Mean(rounds, false, &Round::range), "m");
        {
            double sum = 0.0;
            for (const Round& x : rounds) sum += x.miss / std::max(x.range, 1.0f);
            off[k] = static_cast<float>(sum / static_cast<double>(std::max<size_t>(rounds.size(), 1)));
            r.Info((at + "... which is this far off the mark").c_str(), glm::degrees(off[k]), "deg");
        }
        if (k == 0) {
            // (From behind cover at thirty metres, with pistols mostly: one in ten at the least, and not four in five.)
            r.Min("standing: hits, of rounds (not blind)", rate[0], 0.1f);
            r.Max("standing: hits, of rounds (not a machine)", rate[0], 0.8f);
            // No two rounds in the same place.
            Stat miss;
            for (const Round& x : rounds) miss.Add(x.miss);
            r.Min("standing: the rounds are spread; from the nearest tenth of them to the widest tenth", miss.Pct(0.9f) - miss.Pct(0.1f), 0.12f, "m");
            r.Min("standing: the best of them still passes off the middle by", miss.Pct(0.05f), 0.005f, "m");
            // Each officer its own hand.
            float least = 1e9f, most = 0.0f;
            for (const Stat& s : wide) {
                if (s.v.size() >= 5) least = std::min(least, s.Mean()), most = std::max(most, s.Mean());
            }
            r.Min("standing: the widest-shooting officer, of the tightest", most / std::max(least, 1e-5f), 1.15f);
        }
    }
    r.Info("running, the player is hit this many times as often as standing", rate[1] / std::max(rate[0], 1e-3f));
    // (Said, not judged: the two fights are not the same fight. The officers are at other ranges,
    // more or less afraid, their weapons more or less settled. What a moving mark does to a hand
    // is judged above, with everything else held still.)
    r.Info("at a running player the rounds are this many times as far off the mark as at a standing one", off[1] / std::max(off[0], 1e-5f));
}

// Wide at a run, they stop to shoot; they do not spray on the move.
void Steadies(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    Unstoppable(sim->Player());
    // Through the middle of them and round again: always someone a few steps off and moving.
    Route way;
    for (const Cop& cop : squad.Cops()) way.points.push_back(sim->GetCharacter(cop.character)->Position() + glm::vec3(1.5f, 0.0f, 1.5f));
    std::vector<Round> rounds;
    Watch              w;
    for (int i = 0; i < 50 * 60; ++i) {
        sim->Step(way.Step(*sim, false), kDt);
        w.Step(*sim);
        Rounds(*sim, rounds);
    }
    int moving = 0, movingWide = 0, steadies = 0;
    for (const Round& x : rounds) {
        moving += x.speed > 1.3f ? 1 : 0;
        movingWide += x.speed > 1.3f && x.wide > 0.4f ? 1 : 0;
    }
    for (const Cop& cop : squad.Cops()) steadies += cop.steadies;
    r.Min("rounds fired with the player running among them", static_cast<float>(rounds.size()), 20.0f);
    r.Info("... at more than a walk", static_cast<float>(moving));
    r.Max("... at more than a walk and wider than the player is (0.4 m at their range)", static_cast<float>(movingWide), 0.0f);
    r.Min("times an officer stopped to shoot straight", static_cast<float>(steadies), 1.0f);
    r.Max("... and not at every step: a minute of each officer", static_cast<float>(steadies) / std::max(static_cast<float>(w.aliveTicks) * kDt / 60.0f, 1e-3f), 14.0f);
    r.Max("times an officer sets off from standing, a minute", static_cast<float>(w.starts) / std::max(static_cast<float>(w.aliveTicks) * kDt / 60.0f, 1e-3f), 22.0f);
    // Missing from a stand, it takes longer over each shot.
    float care = 0.0f;
    for (const Cop& cop : squad.Cops()) care = std::max(care, cop.care);
    r.Info("the most care any of them is taking by the end (0..1)", care);
}

// Too frightened to look, they fire over the top of what they are behind: and hit little.
void BlindFire(Simulation&, Report& r) {
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        Unstoppable(sim->Player());
        squad.tuning.blindFire = k == 0;
        std::vector<Round> rounds;
        Watch              w;
        int                blindTicks = 0, blindSeen = 0, blindStanding = 0, blindShots = 0;
        float              highest = 0.0f;
        for (int i = 0; i < 60 * 60; ++i) {
            for (Cop& cop : squad.Edit()) cop.fear = 0.85f;
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            Rounds(*sim, rounds);
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (!cop.blind || !c->Alive() || cop.state != Cop::State::Hide) continue;
                ++blindTicks;
                blindSeen += CoverMap::Clear(sim->Player().HeadWorld(), c->HeadWorld(), sim->Physics()) ? 1 : 0;
                blindStanding += c->Crouched() ? 0 : 1;
                highest = std::max(highest, c->HeadWorld().y - c->Position().y);
            }
        }
        for (const Cop& cop : squad.Cops()) blindShots += cop.blindShots;
        if (k == 1) {
            r.Near("with the switch off: rounds fired without looking", static_cast<float>(blindShots), 0.0f, 0.0f);
            continue;
        }
        int blind = 0, aimed = 0, short_ = 0;
        for (const Round& x : rounds) {
            (x.blind ? blind : aimed)++;
            short_ += x.blind && x.len < 3.0f ? 1 : 0;
        }
        r.Min("a frightened squad: rounds fired over cover without looking", static_cast<float>(blind), 4.0f);
        r.Min("... and rounds aimed, all the same", static_cast<float>(aimed), 4.0f);
        r.Min("time spent firing blind", static_cast<float>(blindTicks) * kDt, 2.0f, "s");
        r.Max("... with the head where the player sees it, of that", static_cast<float>(blindSeen) / static_cast<float>(std::max(blindTicks, 1)), 0.1f);
        r.Max("... on its feet, of that", static_cast<float>(blindStanding) / static_cast<float>(std::max(blindTicks, 1)), 0.05f);
        r.Max("... the highest a head was", highest, 1.3f, "m");
        r.Max("blind rounds into its own cover, of them", static_cast<float>(short_) / static_cast<float>(std::max(blind, 1)), 0.15f);
        const float wideBlind = Mean(rounds, true, &Round::miss), wideAimed = Mean(rounds, false, &Round::miss);
        r.Info("an aimed round passes this far from the player, on average", wideAimed, "m");
        r.Info("a blind one", wideBlind, "m");
        // (Less than the hand's own six times: neither kind leaves the muzzle exactly where the hand
        // meant it, a weapon held up at arm's length least of all, and rounds that would go into
        // its own cover or the ground at its feet are not fired.)
        r.Min("a blind round passes this many times as far from the player as an aimed one", wideBlind / std::max(wideAimed, 1e-3f), 1.5f);
        CheckWalls(r, w, "frightened");
    }
}

// A grenade among them: they run from it.
void GrenadeFlight(Simulation&, Report& r) {
    const WeaponDef launcher = PropLibrary::Weapon(WeaponModel::GrenadeLauncher).weapon;
    // 1. One that lies at an officer's heels, its fuse burning (it met the ground before it was armed).
    float lost[2] = {};
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god   = true;
        squad.tuning.fleeGrenades = k == 0;
        Watch w;
        RunWatched(*sim, w, 9.0f);
        // Behind the one nearest the middle of them, on the side away from the player.
        glm::vec3 middle(0.0f);
        for (const Cop& cop : squad.Cops()) middle += sim->GetCharacter(cop.character)->Position() / static_cast<float>(squad.Cops().size());
        const Character* target = nullptr;
        for (const Cop& cop : squad.Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            if (!target || glm::distance(c->Position(), middle) < glm::distance(target->Position(), middle)) target = c;
        }
        const glm::vec3 at = target->Position() + SafeNormalize(Flatten(target->Position() - sim->Player().Position()), kFwd) * 1.0f;
        BulletShot      shot;
        shot.shooter = 0;
        shot.from    = at + kUp * 0.9f;
        shot.dir     = -kUp;
        shot.weapon  = launcher;
        sim->Launch(shot);
        std::vector<size_t> near_;
        std::vector<float>  health;
        for (size_t i = 0; i < squad.Cops().size(); ++i) {
            const Character* c = sim->GetCharacter(squad.Cops()[i].character);
            health.push_back(c->Health());
            if (c->Alive() && glm::length(Flatten(c->Position() - at)) < launcher.blastRadius + 2.0f) near_.push_back(i);
        }
        glm::vec3 burst(0.0f);
        float     took = -1.0f;
        int       inReach = 0, fleeing = 0;
        // (Each one near it: the way it set out on, how far it went, and when it set off.)
        std::vector<float>     wayAt(squad.Cops().size(), 0.0f), ran(squad.Cops().size(), 0.0f), off(squad.Cops().size(), -1.0f);
        std::vector<glm::vec3> was(squad.Cops().size());
        for (size_t n : near_) was[n] = sim->GetCharacter(squad.Cops()[n].character)->Position();
        for (int i = 0; i < 4 * 60 && took < 0.0f; ++i) {
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            for (size_t n : near_) {
                const Cop&       cop = squad.Cops()[n];
                const Character* c   = sim->GetCharacter(cop.character);
                if (cop.state == Cop::State::Flee && off[n] < 0.0f) off[n] = static_cast<float>(i) * kDt, wayAt[n] = NavGrid::Length(cop.path, c->Position());
                if (c->State() != BodyState::Ragdoll) ran[n] += glm::length(Flatten(c->Position() - was[n]));
                was[n] = c->Position();
            }
            if (i == 45) {
                for (size_t n : near_) fleeing += squad.Cops()[n].state == Cop::State::Flee ? 1 : 0;
            }
            for (const SimEvent& e : sim->Events()) {
                if (e.type == SimEvent::Explosion) took = static_cast<float>(i) * kDt, burst = e.a;
            }
        }
        const std::string name = k == 0 ? "" : "switch off: ";
        r.True((name + "it bursts").c_str(), took >= 0.0f);
        if (took < 0.0f) continue;
        for (size_t n : near_) {
            const Character* c = sim->GetCharacter(squad.Cops()[n].character);
            // In its reach: nearer than its radius, with no wall between.
            const bool open = glm::distance(c->ChestWorld(), burst) < launcher.blastRadius && CoverMap::Clear(burst + kUp * 0.05f, c->ChestWorld(), sim->Physics());
            inReach += open ? 1 : 0;
            lost[k] += health[n] - c->Health();
            if (open && k == 0) {
                const Cop& cop = squad.Cops()[n];
                char       line[200];
                std::snprintf(line, sizeof(line), "in its reach: officer %zu %s for %.1f s, cover %d, fled %d times, body state %d, going %.1f m/s, m from the burst", n, PoliceSquad::Name(cop.state), cop.stateTime, cop.cover,
                              cop.fled, static_cast<int>(c->State()), glm::length(c->Velocity()));
                r.Info(line, glm::distance(c->Position(), burst));
                r.Info("... the burst was this far from where the grenade was put down", glm::distance(burst, at), "m");
                r.Info("... where it was running to, this far from it still", glm::length(Flatten(cop.goal - c->Position())), "m");
                r.Info("... and that far from the burst", glm::length(Flatten(cop.goal - burst)), "m");
                r.Info("... the way there, corners", static_cast<float>(cop.path.size()));
                r.Info("... set off after", off[n], "s");
                r.Info("... on a way this long", wayAt[n], "m");
                r.Info("... and went this far of it", ran[n], "m");
            }
        }
        if (k == 1) {
            r.Min("with the switch off (the test has teeth): officers it reached", static_cast<float>(inReach), 1.0f);
            r.Min("... and the health it took from them", lost[1], 10.0f);
            continue;
        }
        r.Info("its fuse ran for", took, "s");
        r.Min("officers within its reach when it landed", static_cast<float>(near_.size()), 1.0f);
        r.Near("... of them running from it three quarters of a second later", static_cast<float>(fleeing), static_cast<float>(near_.size()), 0.0f);
        r.Max("... of them still in its reach when it burst", static_cast<float>(inReach), 0.0f);
        r.Max("... and the health it took from them", lost[0], 0.0f);
        // And back to the fight after.
        const int shots = w.lastShots;
        RunWatched(*sim, w, 12.0f);
        int still = 0;
        for (const Cop& cop : squad.Cops()) still += cop.state == Cop::State::Flee ? 1 : 0;
        r.Near("twelve seconds on: officers still running from it", static_cast<float>(still), 0.0f, 0.0f);
        r.Min("... and rounds fired at the player since", static_cast<float>(w.lastShots - shots), 3.0f);
        r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
        r.Min("the nearest two officers ever were", w.nearestPair, 0.4f, "m");
    }
    // 2. One fired at them from where the player stands: a second in the air, no more.
    float gained[2] = {};
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god   = true;
        squad.tuning.fleeGrenades = k == 0;
        Run(*sim, 9.0f, nullptr);
        // At the feet of the nearest officer the player can see: the first time after nine seconds
        // there is one standing still (where the squad is at nine seconds depends on the ways it took).
        const Character* target = nullptr;
        const glm::vec3  from   = sim->Player().ChestWorld() + kUp * 0.3f;
        for (int i = 0; i < 10 * 60 && !target; ++i) {
            if (i) sim->Step(PlayerControls{}, kDt);
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                // (One that is standing where it is: one already running somewhere says nothing of why.)
                if (!c->Alive() || glm::distance(c->Position(), from) < 14.0f || glm::length(c->Velocity()) > 0.3f || cop.state == Cop::State::ToCover || cop.state == Cop::State::Advance) continue;
                if (!target || glm::distance(c->Position(), from) < glm::distance(target->Position(), from)) target = c;
            }
        }
        r.True("an officer to fire at", target != nullptr);
        if (!target) return;
        const glm::vec3 mark = target->Position() + kUp * 0.1f;
        const glm::vec3 flat = Flatten(mark - from);
        const float     d = glm::length(flat), v = launcher.launchSpeed, drop = from.y - mark.y;
        // (The low arc that comes down on the mark: tan of it from the range and the drop.)
        const float     g = 9.81f, root = v * v * v * v - g * (g * d * d - 2.0f * drop * v * v);
        const float     angle = std::atan2(v * v - std::sqrt(std::max(root, 0.0f)), g * d);
        BulletShot      shot;
        shot.shooter = 0;
        shot.from    = from;
        shot.dir     = glm::normalize(glm::normalize(flat) * std::cos(angle) + kUp * std::sin(angle));
        shot.weapon  = launcher;
        sim->Launch(shot);
        std::vector<glm::vec3> stood;
        for (const Cop& cop : squad.Cops()) stood.push_back(sim->GetCharacter(cop.character)->Position());
        glm::vec3 burst(0.0f);
        float     took = -1.0f;
        std::vector<glm::vec3> before = stood;
        for (int i = 0; i < 4 * 60 && took < 0.0f; ++i) {
            for (size_t n = 0; n < squad.Cops().size(); ++n) before[n] = sim->GetCharacter(squad.Cops()[n].character)->Position();
            sim->Step(PlayerControls{}, kDt);
            for (const SimEvent& e : sim->Events()) {
                if (e.type == SimEvent::Explosion) took = static_cast<float>(i) * kDt, burst = e.a;
            }
        }
        r.True("it bursts", took >= 0.0f);
        if (took < 0.0f) continue;
        int n = 0, fled = 0;
        for (size_t i = 0; i < squad.Cops().size(); ++i) {
            const Character* c = sim->GetCharacter(squad.Cops()[i].character);
            if (glm::length(Flatten(stood[i] - burst)) > launcher.blastRadius + 1.5f) continue;
            // (Where its own legs had taken it, the moment before: after, it is where the blast threw it.)
            (void)c;
            gained[k] += glm::length(Flatten(before[i] - burst)) - glm::length(Flatten(stood[i] - burst));
            ++n;
            fled += squad.Cops()[i].fled;
        }
        if (k == 0) {
            r.Info("in flight for", took, "s");
            r.Max("... landing this far from the officer's feet", glm::length(Flatten(burst - mark)), 3.0f, "m");
            r.Min("officers where it came down", static_cast<float>(n), 1.0f);
            r.Min("... of them that ran from it while it was in the air", static_cast<float>(fled), 1.0f);
        }
        gained[k] /= static_cast<float>(std::max(n, 1));
    }
    r.Info("in the air a second: they were this much further from it when it burst than when it was fired", gained[0], "m");
    r.Info("... with the switch off", gained[1], "m");
    r.Min("... the difference the running made", gained[0] - gained[1], 1.0f, "m");
}

// ---- cars ---------------------------------------------------------------------------------------
// What is read off the officers' cars at every tick.
struct CarWatch {
    float fastest = 0.0f, hardest = 0.0f;  // m/s; m/s taken out of a car by a knock
    int   knocks = 0, onRoof = 0, inWall = 0, ticks = 0;
    // Officers on foot who lost health with a moving car beside them: an officer's, the player's.
    int   runDownByPolice = 0, runDownByPlayer = 0;
    std::vector<float> health;
    void Step(Simulation& sim) {
        ++ticks;
        {
            const auto& cops = sim.Police()->Cops();
            if (health.size() != cops.size()) {
                health.clear();
                for (const Cop& cop : cops) health.push_back(sim.GetCharacter(cop.character)->Health());
            }
            for (size_t i = 0; i < cops.size(); ++i) {
                const Character* c = sim.GetCharacter(cops[i].character);
                if (c->Health() < health[i] - 0.01f && !c->InVehicle()) {
                    for (int k = 0; k < sim.CarCount(); ++k) {
                        const Car* car = sim.GetCar(k);
                        if (glm::distance(car->vehicle.Origin().pos, c->Position()) > 4.5f || glm::length(car->vehicle.Velocity()) < 1.0f) continue;
                        const int driver = car->occupant[0];
                        if (driver == 0) ++runDownByPlayer;
                        else if (driver > 0) ++runDownByPolice;
                    }
                }
                health[i] = c->Health();
            }
        }
        for (const SimEvent& e : sim.Events()) {
            if (e.type != SimEvent::Crash) continue;
            bool police = false;
            for (const Cop& cop : sim.Police()->Cops()) police = police || (cop.car == e.character && sim.GetCharacter(cop.character)->Driving());
            if (!police) continue;
            hardest = std::max(hardest, e.value);
            knocks += e.value > 3.0f ? 1 : 0;
        }
        for (const Cop& cop : sim.Police()->Cops()) {
            const Character* c = sim.GetCharacter(cop.character);
            if (cop.car < 0 || !c->Driving()) continue;
            const Car* car = sim.GetCar(cop.car);
            fastest = std::max(fastest, glm::length(car->vehicle.Velocity()));
            onRoof += car->vehicle.Telemetry().upsideDown ? 1 : 0;
        }
    }
};

void Drives(Simulation&, Report& r) {
    // 1. One officer, told to take a car, with the player standing a long way off.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        player.tuning.god     = true;
        squad.tuning.holdFire = true;
        r.Min("the yard, as a car has it: open, of the whole", squad.CarNav().OpenShare(), 0.3f);
        r.Min("cars standing in the yard", static_cast<float>(sim->CarCount()), 2.0f);
        Run(*sim, 0.3f, nullptr);
        // The officer nearest a car, and that car.
        int   who = -1, which = -1;
        float best = 1e9f;
        for (size_t k = 0; k < squad.Cops().size(); ++k) {
            for (int i = 0; i < sim->CarCount(); ++i) {
                const float d = glm::distance(sim->GetCharacter(squad.Cops()[k].character)->Position(), sim->GetCar(i)->vehicle.Origin().pos);
                if (d < best) best = d, who = static_cast<int>(k), which = i;
            }
        }
        const Cop&       cop = squad.Cops()[static_cast<size_t>(who)];
        const Character* c   = sim->GetCharacter(cop.character);
        const Car*       car = sim->GetCar(which);
        const glm::vec3  parked = car->vehicle.Origin().pos;
        r.Info("the officer is this far from the car", best, "m");
        r.True("it is told to take it, and can", squad.TakeCar(who, which));
        r.True("... and nobody else may have the same car", !squad.TakeCar((who + 1) % static_cast<int>(squad.Cops().size()), which));
        Watch    w;
        CarWatch cars;
        float    seated = -1.0f, moving = -1.0f, out = -1.0f, t = 0.0f;
        for (int i = 0; i < 70 * 60 && out < 0.0f; ++i) {
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            cars.Step(*sim);
            t += kDt;
            if (seated < 0.0f && c->Driving()) seated = t;
            if (seated >= 0.0f && moving < 0.0f && glm::distance(car->vehicle.Origin().pos, parked) > 3.0f) moving = t;
            if (seated >= 0.0f && c->VehiclePhase() == CarPhase::None && c->State() == BodyState::Locomotion) out = t;
            if (cop.state != Cop::State::Drive && seated < 0.0f) break;
        }
        RunWatched(*sim, w, 0.5f);
        r.True("it gets to the wheel", seated >= 0.0f);
        if (seated < 0.0f) {
            Say(*sim, r, "never at the wheel");
            return;
        }
        r.Max("... within, of being told", seated, 6.0f + best / 2.5f, "s");
        r.True("it drives off", moving >= 0.0f);
        r.True("it gets out again", out >= 0.0f);
        r.Info("... after, of being told", out, "s");
        r.Min("the car went", glm::distance(car->vehicle.Origin().pos, parked), 8.0f, "m");
        r.Max("it gets out this far from the player", glm::length(Flatten(c->Position() - player.Position())), 22.0f, "m");
        r.Min("... and not on top of them", glm::length(Flatten(car->vehicle.Origin().pos - player.Position())), 4.0f, "m");
        r.True("on its feet, and no longer with the car", c->State() == BodyState::Locomotion && cop.state != Cop::State::Drive && cop.car < 0);
        r.Max("the car left standing: its speed", glm::length(car->vehicle.Velocity()), 0.5f, "m/s");
        r.Info("the fastest it drove", cars.fastest, "m/s");
        r.Max("... no faster than a yard allows", cars.fastest, 16.0f, "m/s");
        r.Max("knocks of over 3 m/s on the way", static_cast<float>(cars.knocks), 1.0f);
        r.Info("... the hardest", cars.hardest, "m/s");
        r.Max("ticks on its roof", static_cast<float>(cars.onRoof), 0.0f);
        r.Max("health officers lost (nobody is run down)", w.healthLost, 0.0f);
        r.Max("officers hurt by a car a colleague drove", static_cast<float>(cars.runDownByPolice), 0.0f);
        r.Near("the player is unhurt (nor run down)", player.Health(), player.tuning.maxHealth, 0.01f);
        r.True("every officer is somewhere", w.finite);
        // And then it fights.
        squad.tuning.holdFire = false;
        const int shots = cop.shots;
        RunWatched(*sim, w, 15.0f);
        r.Min("on its feet again it fires at the player: rounds in fifteen seconds", static_cast<float>(cop.shots - shots), 1.0f);
    }
    // 2. The player takes a car and drives round the yard: some of them take cars and go after.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        player.tuning.god = true;
        Run(*sim, 3.0f, nullptr);
        glm::vec3 start;
        r.True("somewhere for the player's car", squad.CarNav().Nearest(player.Position(), start, 12.0f));
        Car* mine = sim->PutPlayerInCar("sports", start, 0.0f);
        r.True("the player is at a wheel", mine != nullptr && player.Driving());
        if (!mine) return;
        // Round the four corners of the yard, as far as a car gets to each.
        std::vector<glm::vec3> corners;
        for (const glm::vec2 k : {glm::vec2(1, 1), glm::vec2(-1, 1), glm::vec2(-1, -1), glm::vec2(1, -1)}) {
            glm::vec3 at;
            if (squad.CarNav().Nearest({k.x * 34.0f, start.y, k.y * 34.0f}, at, 14.0f)) corners.push_back(at);
        }
        r.Min("corners of the yard a car gets to", static_cast<float>(corners.size()), 3.0f);
        if (corners.size() < 2) return;
        Watch    w;
        CarWatch cars;
        size_t   corner = 0, leg = 0;
        std::vector<glm::vec3> path;
        float    replan = 0.0f, first = -1.0f, wheel = -1.0f, t = 0.0f, went = 0.0f;
        double   near_ = 0.0;
        int      nearTicks = 0, mostDriving = 0;
        auto drive = [&](bool stop) {
            PlayerControls c;
            const glm::vec3 pos = mine->vehicle.Origin().pos;
            if (glm::length(Flatten(corners[corner] - pos)) < 7.0f) corner = (corner + 1) % corners.size(), replan = 0.0f;
            replan -= kDt;
            if (replan <= 0.0f) {
                replan = 0.4f, leg = 0;
                path.clear();
                glm::vec3 a, b;
                if (squad.CarNav().Nearest(pos, a, 5.0f) && squad.CarNav().Nearest(corners[corner], b, 5.0f)) squad.CarNav().FindPath(a, b, path);
            }
            const glm::vec3  aim = path.empty() ? corners[corner] : PoliceSquad::Along(path, leg, pos, 7.0f);
            const DriveInput d   = PoliceSquad::SteerAt(*mine, aim, stop ? 0.0f : 10.0f);
            c.throttle = d.forward, c.brake = d.backward, c.steer = d.steer, c.handbrake = d.handbrake > 0.5f;
            return c;
        };
        for (int i = 0; i < 60 * 60; ++i) {
            const glm::vec3 was = mine->vehicle.Origin().pos;
            sim->Step(drive(false), kDt);
            w.Step(*sim);
            cars.Step(*sim);
            t += kDt;
            went += glm::distance(mine->vehicle.Origin().pos, was);
            int   driving = 0;
            float nearest = 1e9f;
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (cop.state == Cop::State::Drive && first < 0.0f) first = t;
                if (!c->Driving()) continue;
                ++driving;
                if (wheel < 0.0f) wheel = t;
                nearest = std::min(nearest, glm::distance(sim->GetCar(cop.car)->vehicle.Origin().pos, mine->vehicle.Origin().pos));
            }
            mostDriving = std::max(mostDriving, driving);
            if (t > 30.0f && nearest < 1e8f) near_ += nearest, ++nearTicks;
        }
        r.Min("the player drove", went, 250.0f, "m");
        r.True("an officer goes for a car", first >= 0.0f);
        r.Max("... within, of the player driving off", first < 0.0f ? 99.0f : first, 6.0f, "s");
        r.True("an officer is at a wheel", wheel >= 0.0f);
        r.Max("... within", wheel < 0.0f ? 99.0f : wheel, 22.0f, "s");
        r.Min("officers at a wheel at once, at the most", static_cast<float>(mostDriving), 1.0f);
        r.Max("... and not all of them (some hold the yard)", static_cast<float>(mostDriving), 3.0f);
        float driven = 0.0f;
        for (const Cop& cop : squad.Cops()) driven += cop.driven;
        r.Min("the officers drove, between them", driven, 120.0f, "m");
        r.Max("the nearest police car to the player's, on average, in the second half minute", nearTicks ? static_cast<float>(near_ / nearTicks) : 99.0f, 32.0f, "m");
        r.Max("police cars on their roofs (ticks)", static_cast<float>(cars.onRoof), 0.0f);
        r.Max("a police car's fastest", cars.fastest, 16.0f, "m/s");
        r.Info("knocks of over 3 m/s taken by police cars", static_cast<float>(cars.knocks));
        r.Max("... a minute", static_cast<float>(cars.knocks), 6.0f);
        r.Max("officers hurt by a car a colleague drove", static_cast<float>(cars.runDownByPolice), 0.0f);
        r.Info("... by the car the player drove (it brakes for nobody)", static_cast<float>(cars.runDownByPlayer));
        r.Info("officers alive", static_cast<float>(Alive(*sim)));
        r.True("every officer is somewhere", w.finite);
        r.Max("an officer's slowest decision", w.slowestThink, 4.0f, "ms");
        // The player stops and gets out: so do they.
        for (int i = 0; i < 4 * 60; ++i) sim->Step(drive(true), kDt), w.Step(*sim), cars.Step(*sim);
        r.Max("the player's car, stopped", glm::length(mine->vehicle.Velocity()), 1.0f, "m/s");
        {
            PlayerControls c;
            c.vehicle = true;
            sim->Step(c, kDt);
        }
        float allOut = -1.0f;
        const int shots = w.lastShots;
        for (int i = 0; i < 30 * 60; ++i) {
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            cars.Step(*sim);
            int in = 0;
            for (const Cop& cop : squad.Cops()) in += cop.state == Cop::State::Drive ? 1 : 0;
            if (allOut < 0.0f && in == 0) allOut = static_cast<float>(i) * kDt;
        }
        r.True("the player is on foot", !player.InVehicle());
        r.True("every officer is out of its car and on its feet", allOut >= 0.0f);
        r.Max("... within, of the player getting out", allOut < 0.0f ? 99.0f : allOut, 22.0f, "s");
        r.Min("rounds fired at the player since", static_cast<float>(w.lastShots - shots), 3.0f);
        r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
        if (allOut < 0.0f) Say(*sim, r, "still with a car");
    }
}

// ---- the player, shot at ------------------------------------------------------------------------
// As the game has the player (SimOptions::playerBulletShock): a round is flinched at and run on
// from; a burst, or rounds in the legs, takes their feet from under them; so does the last one.
void PlayerUnderFire(Simulation&, Report& r) {
    auto make = [&](float shock) {
        auto        sim = std::make_unique<Simulation>();
        SimOptions  opt;
        std::string err;
        opt.flatLevel = true, opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
        opt.playerBulletShock = shock;
        if (!sim->Init(opt, &err)) r.True((std::string("the level loads: ") + err).c_str(), false), sim.reset();
        return sim;
    };
    // A round into the player from in front: at the chest, or at a thigh.
    auto shoot = [](Simulation& sim, WeaponModel model, bool leg) {
        Character&      p  = sim.Player();
        const glm::vec3 at = leg ? p.Position() + kUp * 0.55f + glm::cross(kUp, p.Forward()) * 0.1f : p.ChestWorld();
        BulletShot      shot;
        shot.shooter = -1;
        shot.from    = at + p.Forward() * 6.0f;
        shot.dir     = glm::normalize(at - shot.from);
        shot.weapon  = PropLibrary::Weapon(model).weapon;
        sim.Fire(shot);
    };
    auto run = [](Simulation& sim, float seconds, bool& down, bool moving) {
        for (int i = 0; i < static_cast<int>(seconds * 60.0f); ++i) {
            PlayerControls c;
            if (moving) c.move = {0.0f, 1.0f};
            sim.Step(c, kDt);
            down = down || sim.Player().State() == BodyState::Ragdoll || sim.Player().State() == BodyState::GetUp;
        }
    };
    const float pistol = PropLibrary::Weapon(WeaponModel::Pistol).weapon.impulse;
    r.Info("a pistol round carries", pistol, "N s");
    // 1. As anyone: the first round takes the body off its animation.
    {
        auto sim = make(0.0f);
        if (!sim) return;
        bool down = false;
        run(*sim, 1.0f, down, true);
        shoot(*sim, WeaponModel::Pistol, false);
        run(*sim, 1.0f, down, true);
        r.True("as the others are (0): one pistol round in the chest takes the body off its animation", down);
    }
    // 2. As the game has the player.
    {
        auto sim = make(75.0f);
        if (!sim) return;
        Character& p = sim->Player();
        bool       down = false;
        run(*sim, 1.0f, down, true);
        const glm::vec3 from = p.Position();
        const float     health = p.Health();
        float           most = 0.0f;
        for (int k = 0; k < 4; ++k) {
            shoot(*sim, WeaponModel::Pistol, false);
            most = std::max(most, p.Shock());
            run(*sim, 0.7f, down, true);
        }
        r.True("four pistol rounds in the chest, a little apart, running: never off its feet", !down);
        r.Min("... and hurt by each of them", health - p.Health(), 4.0f * PropLibrary::Weapon(WeaponModel::Pistol).weapon.damage * 0.5f);
        r.Min("... and still running: it went", glm::length(Flatten(p.Position() - from)), 6.0f, "m");
        r.Max("... the most the rounds added up to", most, 75.0f, "N s");
        run(*sim, 4.0f, down, false);
        r.Max("four seconds on, what is left of that", p.Shock(), 2.0f, "N s");
    }
    {
        auto sim = make(75.0f);
        if (!sim) return;
        sim->Player().tuning.maxHealth = 1000.0f;  // (it is the string of rounds that is looked at, not the dying)
        sim->Player().SetHealth(1000.0f);
        bool down = false;
        run(*sim, 1.0f, down, true);
        int rounds = 0;
        for (; rounds < 12 && !down; ++rounds) {
            shoot(*sim, WeaponModel::Rifle, false);
            run(*sim, 0.1f, down, true);
        }
        r.True("a rifle's burst in the chest takes it off its feet", down);
        r.Min("... not at the first rounds", static_cast<float>(rounds), 3.0f);
        r.Max("... nor after the whole magazine", static_cast<float>(rounds), 6.0f);
    }
    {
        auto sim = make(75.0f);
        if (!sim) return;
        sim->Player().tuning.maxHealth = 1000.0f;
        sim->Player().SetHealth(1000.0f);
        bool down = false;
        run(*sim, 1.0f, down, true);
        int rounds = 0;
        for (; rounds < 8 && !down; ++rounds) {
            shoot(*sim, WeaponModel::Pistol, true);
            run(*sim, 0.15f, down, true);
        }
        r.True("pistol rounds in a leg, one after another, take it off its feet", down);
        r.Max("... sooner than in the chest: rounds", static_cast<float>(rounds), 4.0f);
    }
    {
        auto sim = make(75.0f);
        if (!sim) return;
        Character& p = sim->Player();
        bool       down = false;
        run(*sim, 1.0f, down, false);
        p.SetHealth(5.0f);
        shoot(*sim, WeaponModel::Pistol, false);
        run(*sim, 1.5f, down, false);
        r.True("the round that kills puts it down", !p.Alive() && p.State() == BodyState::Dead);
    }
}

// ---- the dead hold nothing ----------------------------------------------------------------------
void DeadDropItems(Simulation&, Report& r) {
    auto make = [&] {
        auto        sim = std::make_unique<Simulation>();
        SimOptions  opt;
        std::string err;
        opt.flatLevel = true, opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
        opt.playerBulletShock = 75.0f;
        if (!sim->Init(opt, &err)) r.True((std::string("the level loads: ") + err).c_str(), false), sim.reset();
        return sim;
    };
    // Both weapons on them: the pistol in the hand, the rifle across the back.
    auto arm = [](Simulation& sim, int& pistol, int& rifle) {
        rifle  = sim.GiveWeapon(sim.Player(), WeaponModel::Rifle, false);
        pistol = sim.GiveWeapon(sim.Player(), WeaponModel::Pistol, true);
        Run(sim, 1.5f, nullptr);
    };
    auto check = [&](Simulation& sim, const char* how, int pistol, int rifle) {
        const std::string at = std::string(how) + ": ";
        Character&        p  = sim.Player();
        r.True((at + "dead").c_str(), !p.Alive() && p.State() == BodyState::Dead);
        for (int prop : {pistol, rifle}) {
            const Prop&       it   = sim.Props()[static_cast<size_t>(prop)];
            const std::string name = at + (prop == pistol ? "the pistol that was in the hand" : "the rifle that was on the back");
            r.True((name + " is nobody's").c_str(), it.heldBy < 0);
            const glm::vec3 where = sim.Physics().GetPose(it.body).pos;
            r.Max((name + " lies this high").c_str(), where.y, 0.35f, "m");
            r.True((name + " is somewhere").c_str(), std::isfinite(where.x) && std::isfinite(where.y) && std::isfinite(where.z) && where.y > -0.5f);
        }
        r.True((at + "the body has no weapon of its own left").c_str(), p.WeaponProp(WeaponKind::Pistol) < 0 && p.WeaponProp(WeaponKind::Rifle) < 0);
    };
    BulletShot round;
    round.shooter = -1;
    round.weapon  = PropLibrary::Weapon(WeaponModel::Pistol).weapon;
    round.weapon.damage = 500.0f;
    // 1. Killed on their feet.
    {
        auto sim = make();
        if (!sim) return;
        int pistol = -1, rifle = -1;
        arm(*sim, pistol, rifle);
        Character& p = sim->Player();
        r.True("armed: the pistol is in the hand, the rifle with them", sim->Props()[static_cast<size_t>(pistol)].heldBy == p.Id() && sim->Props()[static_cast<size_t>(rifle)].heldBy == p.Id());
        round.from = p.ChestWorld() + p.Forward() * 5.0f;
        round.dir  = glm::normalize(p.ChestWorld() - round.from);
        sim->Fire(round);
        Run(*sim, 2.5f, nullptr);
        check(*sim, "killed on their feet", pistol, rifle);
    }
    // 2. Knocked down alive, and finished on the ground.
    {
        auto sim = make();
        if (!sim) return;
        int pistol = -1, rifle = -1;
        arm(*sim, pistol, rifle);
        Character& p = sim->Player();
        p.ForceRagdoll(p.Forward() * -90.0f);
        Run(*sim, 0.8f, nullptr);
        r.True("knocked down, alive: it has its weapons still", p.Alive() && p.State() == BodyState::Ragdoll && sim->Props()[static_cast<size_t>(pistol)].heldBy == p.Id());
        const glm::vec3 at = p.GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos;
        round.from = at + kUp * 3.0f;
        round.dir  = -kUp;
        sim->Fire(round);
        Run(*sim, 2.5f, nullptr);
        check(*sim, "finished on the ground", pistol, rifle);
    }
    // 3. Killed by a fall.
    {
        auto sim = make();
        if (!sim) return;
        int pistol = -1, rifle = -1;
        arm(*sim, pistol, rifle);
        sim->TeleportPlayer(sim->Player().Position() + kUp * 40.0f, 0.0f);
        Run(*sim, 6.0f, nullptr);
        check(*sim, "killed by a fall", pistol, rifle);
    }
    // 4. An officer.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        Run(*sim, 6.0f, nullptr);
        const Cop&  cop = sim->Police()->Cops()[0];
        Character*  c   = sim->GetCharacter(cop.character);
        int         had = -1;
        for (size_t i = 0; i < sim->Props().size(); ++i) {
            if (sim->Props()[i].heldBy == c->Id() && sim->Props()[i].def.carry == CarryKind::Weapon) had = static_cast<int>(i);
        }
        r.True("an officer has a weapon", had >= 0);
        c->SetHealth(0.0f);
        Run(*sim, 2.5f, nullptr);
        r.True("an officer killed: dead", !c->Alive());
        if (had >= 0) {
            r.True("an officer killed: its weapon is nobody's", sim->Props()[static_cast<size_t>(had)].heldBy < 0);
            r.Max("... and lies this high", sim->Physics().GetPose(sim->Props()[static_cast<size_t>(had)].body).pos.y, 0.6f, "m");
        }
    }
}

// ---- who they are, and what they notice ---------------------------------------------------------
// The person (sim/Mind.h): the same thing is not the same thing to two people.
void MindPersona(Simulation&, Report& r) {
    Persona timid, bold, hot, cool, drilled, raw;
    timid.nerve = 0.2f, bold.nerve = 0.9f;
    hot.temper = 0.9f, cool.temper = 0.15f;
    drilled.discipline = 0.9f, raw.discipline = 0.2f;
    auto felt = [](const Persona& who, Stimulus what, float strength = 1.0f) {
        Mood how;
        Feel(who, how, what, strength);
        return how;
    };
    r.Min("a round past the head: the timid one's fear, of the bold one's", felt(timid, Stimulus::NearMiss).fear / felt(bold, Stimulus::NearMiss).fear, 2.5f);
    r.Min("... the hot-tempered one's anger, of the cool one's", felt(hot, Stimulus::NearMiss).anger / felt(cool, Stimulus::NearMiss).anger, 2.0f);
    r.Min("found: the start it gives the raw one, of the drilled one's", felt(raw, Stimulus::Discovered).startle / felt(drilled, Stimulus::Discovered).startle, 1.5f);
    r.Min("... and how much longer the raw one takes to do anything about it", Reaction(raw, Mood{}) - Reaction(drilled, Mood{}), 0.25f, "s");
    r.Max("the drilled one's reaction", Reaction(drilled, Mood{}), 0.25f, "s");
    // Every stimulus is felt by somebody, and none takes a mood out of its bounds.
    for (int k = 1; k < static_cast<int>(Stimulus::Count); ++k) {
        Mood how;
        for (int n = 0; n < 40; ++n) Feel(timid, how, static_cast<Stimulus>(k), 1.0f);
        const std::string name = std::string("forty times over, ") + Name(static_cast<Stimulus>(k)) + ": ";
        r.True((name + "the mood is felt, and within its bounds").c_str(), how.fear >= 0.0f && how.fear <= 1.0f && how.anger >= 0.0f && how.anger <= 1.0f && how.startle >= 0.0f && how.startle <= 1.0f &&
                                                                                  how.fear + how.anger + how.startle > 0.05f);
    }
    // A weapon held on it: fear for the timid, anger for the hot-tempered (two seconds of it).
    {
        Persona rookie, hothead;
        rookie.nerve = 0.2f, rookie.temper = 0.2f;
        hothead.nerve = 0.8f, hothead.temper = 0.9f;
        Mood a, b;
        for (int i = 0; i < 120; ++i) Feel(rookie, a, Stimulus::AimedAt, kDt), Feel(hothead, b, Stimulus::AimedAt, kDt);
        r.Min("two seconds with a weapon on it: a timid rookie's fear", a.fear, 0.4f);
        r.True("... is more than its anger", a.fear > a.anger);
        r.True("a bold hothead: more angry than afraid", b.anger > b.fear);
        r.Max("... which pushes the rookie away", Drive(rookie, a), -0.2f);
        r.Min("... and the hothead at them", Drive(hothead, b), 0.1f);
    }
    // What each mood is called.
    auto named = [](float fear, float anger, float startle) {
        Mood how;
        how.fear = fear, how.anger = anger, how.startle = startle;
        return how.Read();
    };
    r.True("moods have their names", named(0.0f, 0.0f, 0.0f) == Mood::Kind::Calm && named(0.3f, 0.0f, 0.0f) == Mood::Kind::Wary && named(0.5f, 0.1f, 0.0f) == Mood::Kind::Afraid &&
                                         named(0.8f, 0.2f, 0.0f) == Mood::Kind::Panicked && named(0.1f, 0.3f, 0.0f) == Mood::Kind::Irritated && named(0.2f, 0.5f, 0.0f) == Mood::Kind::Angry &&
                                         named(0.1f, 0.8f, 0.0f) == Mood::Kind::Furious && named(0.2f, 0.2f, 0.8f) == Mood::Kind::Startled);
    // Time: fear goes, anger goes slower, the hot-tempered keep some, a start is gone in a second.
    {
        Mood a, b;
        a.fear = a.anger = b.fear = b.anger = 0.8f;
        a.startle = 1.0f;
        for (int i = 0; i < 10 * 60; ++i) Settle(hot, a, 0.0f, false, kDt), Settle(cool, b, 0.0f, false, kDt);
        r.True("ten seconds on: more is left of the anger than of the fear", a.anger > a.fear + 0.05f);
        r.Max("... and nothing of the start", a.startle, 0.01f);
        for (int i = 0; i < 180 * 60; ++i) Settle(hot, a, 0.0f, false, kDt), Settle(cool, b, 0.0f, false, kDt);
        r.Max("three minutes on: fear", a.fear, 0.01f);
        r.Min("... the hot-tempered one's anger, still", a.anger, 0.03f);
        r.Max("... the cool one's", b.anger, 0.02f);
    }
    // No two officers alike, in any of the four.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        float lo[2] = {1.0f, 1.0f}, hi[2] = {0.0f, 0.0f};
        int   kinds[5] = {};
        for (const Cop& cop : sim->Police()->Cops()) {
            lo[0] = std::min(lo[0], cop.temper), hi[0] = std::max(hi[0], cop.temper);
            lo[1] = std::min(lo[1], cop.discipline), hi[1] = std::max(hi[1], cop.discipline);
            ++kinds[static_cast<int>(sim->Police()->Who(cop).Read())];
        }
        r.Min("the six: from the coolest to the hottest", hi[0] - lo[0], 0.2f);
        r.Min("... from the least drilled to the most", hi[1] - lo[1], 0.2f);
        int different = 0;
        for (int k : kinds) different += k > 0 ? 1 : 0;
        r.Min("... kinds of person among them", static_cast<float>(different), 2.0f);
    }
}

// The camera, and with it the player's weapon, on a point.
void LookAtPoint(Simulation& sim, const glm::vec3& at) {
    const glm::vec3 d = at - sim.Camera().Position();
    sim.Camera().SetAngles(std::atan2(d.x, d.z), std::atan2(d.y, glm::length(Flatten(d))));
}

// A weapon held on an officer that is showing itself: the ones it frightens get down; the bold and
// the angry stand. Looked at with no weapon up, nobody minds.
void AimedAt(Simulation&, Report& r) {
    struct Case {
        const char* name;
        float       nerve, temper, anger;
        bool        aim;
    };
    for (const Case& k : {Case{"a timid one", 0.15f, 0.15f, 0.0f, true}, Case{"a bold, angry one", 0.9f, 0.9f, 0.7f, true}, Case{"looked at, no weapon up", 0.15f, 0.15f, 0.0f, false}}) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        Unstoppable(player);
        sim->GiveWeapon(player, WeaponModel::Pistol, true);
        int who = -1;
        for (int i = 0; i < 40 * 60 && who < 0; ++i) {
            sim->Step(PlayerControls{}, kDt);
            for (size_t n = 0; n < squad.Cops().size(); ++n) {
                const Cop& cop = squad.Cops()[n];
                if (cop.state == Cop::State::Peek && cop.sees && cop.stateTime > 0.25f && cop.stateTime < 0.45f) who = static_cast<int>(n);
            }
        }
        const std::string at = std::string(k.name) + ": ";
        r.True((at + "an officer shows itself").c_str(), who >= 0);
        if (who < 0) continue;
        Cop&             cop = squad.Edit()[static_cast<size_t>(who)];
        const Character* c   = sim->GetCharacter(cop.character);
        cop.nerve = k.nerve, cop.temper = k.temper, cop.anger = k.anger, cop.fear = 0.1f, cop.discipline = 0.6f;
        cop.timer = 3.0f;  // (it would stay up for three seconds, left alone)
        const float fear = cop.fear, anger = cop.anger;
        const int   shots = cop.shots;
        float       downAt = -1.0f, held = 0.0f;
        for (int i = 0; i < 90; ++i) {
            PlayerControls ctl;
            ctl.aim = k.aim;
            LookAtPoint(*sim, c->ChestWorld());
            sim->Step(ctl, kDt);
            held = std::max(held, cop.aimedFor);
            if (downAt < 0.0f && cop.state == Cop::State::Hide) downAt = static_cast<float>(i) * kDt;
        }
        if (!k.aim) {
            r.Max((at + "time it took a weapon to be on it").c_str(), held, 0.0f, "s");
            r.Max((at + "times it got down for it").c_str(), static_cast<float>(cop.aimedDucks), 0.0f);
            continue;
        }
        r.Min((at + "it knows the weapon is on it, for").c_str(), held, 0.5f, "s");
        if (k.nerve < 0.5f) {
            r.Min((at + "fear rises by").c_str(), cop.fear - fear, 0.1f);
            r.Min((at + "times it got down for it").c_str(), static_cast<float>(cop.aimedDucks), 1.0f);
            r.True((at + "it is down behind its cover").c_str(), downAt >= 0.0f);
            r.Max((at + "... within").c_str(), downAt < 0.0f ? 9.0f : downAt, 1.2f, "s");
        } else {
            r.Min((at + "anger rises by").c_str(), cop.anger - anger, 0.05f);
            r.Max((at + "times it got down for it").c_str(), static_cast<float>(cop.aimedDucks), 0.0f);
            r.Min((at + "times it stood its ground").c_str(), static_cast<float>(cop.stoodGround), 1.0f);
            r.Min((at + "rounds it fired meanwhile").c_str(), static_cast<float>(cop.shots - shots), 1.0f);
        }
    }
}

// Someone running straight at an officer on bare ground: it fires as they come; the ones it
// frightens give ground, the rest stand.
void Charged(Simulation&, Report& r) {
    struct Case {
        const char* name;
        float       nerve, temper;
    };
    for (const Case& k : {Case{"a timid one", 0.1f, 0.1f}, Case{"a bold hothead", 0.9f, 0.9f}}) {
        auto sim = Make(r, "", true);
        if (!sim) return;
        sim->AddPolice({0.0f, 0.0f, 26.0f}, Radians(180.0f), WeaponModel::Pistol);
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        Unstoppable(player);
        Run(*sim, 2.5f, nullptr);
        Cop&             cop = squad.Edit()[0];
        const Character* c   = sim->GetCharacter(cop.character);
        cop.nerve = k.nerve, cop.temper = k.temper, cop.discipline = 0.6f, cop.fear = 0.1f, cop.anger = 0.0f;
        const glm::vec3 stood = c->Position(), away = SafeNormalize(Flatten(stood - player.Position()), kFwd);
        glm::vec3       from  = stood;
        const int       shots = cop.shots;
        float           noticed = -1.0f, gave = 0.0f, nearest = 1e9f, sawAt = 0.0f, ran = 0.0f;
        int             firedGoing = 0, was = cop.shots, backing = 0;
        glm::vec3       playerWas = player.Position();
        for (int i = 0; i < 8 * 60; ++i) {
            PlayerControls ctl;
            const float    d = glm::length(Flatten(c->Position() - player.Position()));
            nearest          = std::min(nearest, d);
            if (d > 2.5f) {
                LookAtPoint(*sim, c->ChestWorld());
                ctl.move = {0.0f, 1.0f}, ctl.sprint = true;
            }
            sim->Step(ctl, kDt);
            if (noticed < 0.0f && cop.chargedFor > 0.25f) noticed = static_cast<float>(i) * kDt, from = c->Position(), sawAt = d;
            backing += cop.backing ? 1 : 0;
            ran += glm::length(Flatten(player.Position() - playerWas));
            playerWas = player.Position();
            // (From where it was when it saw them coming: it may have come forward before that.)
            if (noticed >= 0.0f) gave = std::max(gave, glm::dot(Flatten(c->Position() - from), away));
            if (cop.shots > was && cop.chargedFor > 0.0f) ++firedGoing;
            was = cop.shots;
            if (d < 2.5f) break;
        }
        const std::string at = std::string(k.name) + ": ";
        r.True((at + "it sees them coming").c_str(), noticed >= 0.0f);
        // (A timid one turns and runs once they are all but on top of it: as quick on its feet as
        // the player, it is caught up with only while it turns round and gets going, to about 4 m.)
        r.Max((at + "the player got this near").c_str(), nearest, k.nerve < 0.5f ? 4.5f : 3.0f, "m");
        r.Min((at + "rounds it fired at them as they came").c_str(), static_cast<float>(firedGoing), 1.0f);
        r.Info((at + "rounds in all").c_str(), static_cast<float>(cop.shots - shots));
        r.Info((at + "the player was this far off when it saw them coming").c_str(), sawAt, "m");
        r.Info((at + "the player ran").c_str(), ran, "m");
        r.Info((at + "time it was giving ground").c_str(), static_cast<float>(backing) * kDt, "s");
        if (k.nerve < 0.5f) {
            r.Min((at + "ground it gave").c_str(), gave, 1.5f, "m");
            r.Min((at + "times it gave ground").c_str(), static_cast<float>(cop.backedOff), 1.0f);
            r.Min((at + "its fear by the end").c_str(), cop.fear, 0.25f);
        } else {
            r.Max((at + "ground it gave").c_str(), gave, 1.0f, "m");
            r.Max((at + "times it gave ground").c_str(), static_cast<float>(cop.backedOff), 0.0f);
            r.Min((at + "its anger by the end").c_str(), cop.anger, 0.2f);
        }
    }
}

// A car driven straight at an officer standing on bare ground: it gets out of the way.
void DodgesCar(Simulation&, Report& r) {
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "", true);
        if (!sim) return;
        sim->AddPolice({0.0f, 0.0f, 34.0f}, Radians(180.0f), WeaponModel::Pistol);
        PoliceSquad& squad = *sim->Police();
        squad.tuning.holdFire  = true;
        squad.tuning.dodgeCars = k == 0;
        Character& player = sim->Player();
        player.tuning.god = true;
        Car* car = sim->PutPlayerInCar("hatchback", {0.0f, 0.0f, -12.0f}, 0.0f);
        const std::string at = k == 0 ? "" : "switch off: ";
        r.True((at + "the player is at a wheel").c_str(), car != nullptr && player.Driving());
        if (!car) return;
        const Cop&       cop = squad.Cops()[0];
        const Character* c   = sim->GetCharacter(cop.character);
        Run(*sim, 0.5f, nullptr);
        const glm::vec3 mark = c->Position() + glm::vec3(0.0f, 0.0f, 30.0f);  // (on through where it stands)
        const float     health = c->Health();
        bool            down = false, passed = false;
        float           clear = 1e9f, fastest = 0.0f;
        for (int i = 0; i < 9 * 60 && !passed; ++i) {
            const DriveInput d = PoliceSquad::SteerAt(*car, mark, 11.0f);
            PlayerControls   ctl;
            ctl.throttle = d.forward, ctl.brake = d.backward, ctl.steer = d.steer;
            sim->Step(ctl, kDt);
            fastest = std::max(fastest, glm::length(car->vehicle.Velocity()));
            down    = down || c->State() == BodyState::Ragdoll || c->State() == BodyState::Dead;
            const glm::vec3 rel = car->vehicle.ToCar(c->Position());
            if (std::abs(rel.z) < 2.5f) clear = std::min(clear, std::abs(rel.x));
            passed = rel.z < -4.0f;
        }
        r.True((at + "the car went by where it stood").c_str(), passed);
        r.Min((at + "... at").c_str(), fastest, 7.0f, "m/s");
        const float half = 0.5f * (car->model->boundsMax.x - car->model->boundsMin.x);
        if (k == 1) {
            r.True("with the switch off (the test has teeth): it is run down", down || c->Health() < health);
            continue;
        }
        r.Min("times it got out of a car's way", static_cast<float>(cop.dodges), 1.0f);
        r.True("it is not run down", !down);
        r.Near("... nor hurt", c->Health(), health, 0.01f);
        r.Min("the car passed it this far off its side", clear - half, 0.25f, "m");
        r.Min("its mood: a car coming is felt", cop.fear + cop.anger, 0.1f);
    }
}

// Found: an officer down behind its cover, and the player suddenly beside it. A moment of nothing;
// then at them where it stands, or away, by who it is.
void Found(Simulation&, Report& r) {
    struct Case {
        const char* name;
        float       nerve, temper, anger, fear, discipline;
    };
    for (const Case& k : {Case{"a bold, angry, drilled one", 0.9f, 0.9f, 0.6f, 0.0f, 0.9f}, Case{"a timid, raw one", 0.1f, 0.1f, 0.0f, 0.4f, 0.2f}}) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        Unstoppable(player);
        // Until one is down behind its cover, and there is somewhere beside it to stand and see it from.
        int       who = -1;
        glm::vec3 beside(0.0f);
        for (int i = 0; i < 40 * 60 && who < 0; ++i) {
            sim->Step(PlayerControls{}, kDt);
            for (size_t n = 0; n < squad.Cops().size() && who < 0; ++n) {
                const Cop&       cop = squad.Cops()[n];
                const Character* c   = sim->GetCharacter(cop.character);
                if (cop.state != Cop::State::Hide || cop.stateTime < 1.3f || cop.stateTime > 1.6f) continue;
                for (float turn = 0.0f; turn < kTwoPi && who < 0; turn += 0.5f) {
                    glm::vec3 at;
                    if (!squad.Nav().Nearest(c->Position() + glm::vec3(std::sin(turn), 0.0f, std::cos(turn)) * 5.0f, at, 0.6f)) continue;
                    if (!CoverMap::Clear(at + kUp * 1.6f, c->ChestWorld(), sim->Physics()) || !CoverMap::Clear(at + kUp * 1.6f, c->HeadWorld(), sim->Physics())) continue;
                    who = static_cast<int>(n), beside = at;
                }
            }
        }
        const std::string at = std::string(k.name) + ": ";
        r.True((at + "an officer hidden, and a place beside it").c_str(), who >= 0);
        if (who < 0) continue;
        Cop&             cop = squad.Edit()[static_cast<size_t>(who)];
        const Character* c   = sim->GetCharacter(cop.character);
        cop.nerve = k.nerve, cop.temper = k.temper, cop.anger = k.anger, cop.fear = k.fear, cop.discipline = k.discipline;
        cop.foundIn = 0.0f;
        const int       cover = cop.cover, shots = cop.shots;
        const glm::vec3 stood = c->Position();
        sim->TeleportPlayer(beside, std::atan2(stood.x - beside.x, stood.z - beside.z));
        float startled = 0.0f, reacted = -1.0f, firstShot = -1.0f, moved = 0.0f;
        bool  firedEarly = false;
        for (int i = 0; i < 4 * 60; ++i) {
            LookAtPoint(*sim, c->ChestWorld());
            sim->Step(PlayerControls{}, kDt);
            const float now = static_cast<float>(i + 1) * kDt;
            startled = std::max(startled, cop.startle);
            if (cop.founds > 0 && reacted < 0.0f && cop.reactIn <= 0.0f) reacted = now;
            if (cop.shots > shots && firstShot < 0.0f) firstShot = now, firedEarly = cop.reactIn > 0.0f;
            moved = std::max(moved, glm::length(Flatten(c->Position() - stood)));
        }
        r.Near((at + "times it was found").c_str(), static_cast<float>(cop.founds), 1.0f, 0.0f);
        r.Min((at + "the start it gave it").c_str(), startled, 0.3f);
        r.True((at + "it does something about it").c_str(), reacted >= 0.0f);
        r.Info((at + "... after").c_str(), reacted, "s");
        r.True((at + "nothing fired while it stood there startled").c_str(), !firedEarly);
        if (k.nerve > 0.5f) {
            r.Max((at + "its moment of nothing").c_str(), reacted < 0.0f ? 9.0f : reacted, 0.45f, "s");
            r.Min((at + "times it stood its ground").c_str(), static_cast<float>(cop.stoodGround), 1.0f);
            r.True((at + "it fires at them").c_str(), firstShot >= 0.0f);
            r.Max((at + "... within").c_str(), firstShot < 0.0f ? 9.0f : firstShot, 2.5f, "s");
        } else {
            r.Min((at + "its moment of nothing").c_str(), reacted < 0.0f ? 0.0f : reacted, 0.45f, "s");
            r.Min((at + "times it made off").c_str(), static_cast<float>(cop.backedOff), 1.0f);
            r.Min((at + "it went this far from where it was found").c_str(), moved, 2.5f, "m");
            r.True((at + "... and not back to the same place").c_str(), cop.cover != cover);
        }
    }
}

// What anger does to how a squad fights: the other way about from fear.
void MoodTactics(Simulation&, Report& r) {
    float hidden[2] = {}, far_[2] = {};
    int   shots[2] = {};
    for (int k = 0; k < 2; ++k) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        Watch  w;
        double dist = 0.0;
        int    n    = 0;
        for (int i = 0; i < 45 * 60; ++i) {
            for (Cop& cop : squad.Edit()) cop.anger = k == 0 ? 0.9f : 0.0f, cop.fear = 0.0f;
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            if (i < 15 * 60) continue;
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (c->Alive()) dist += glm::length(Flatten(c->Position() - sim->Player().Position())), ++n;
            }
        }
        hidden[k] = static_cast<float>(w.stateTicks[static_cast<int>(Cop::State::Hide)]) / static_cast<float>(std::max(w.aliveTicks, 1));
        far_[k]   = static_cast<float>(dist / std::max(n, 1));
        shots[k]  = w.lastShots;
    }
    r.Info("furious: share of their time down behind cover", hidden[0]);
    r.Info("cool: the same", hidden[1]);
    r.Max("furious, they are down behind cover this much of what they are cool", hidden[0] / std::max(hidden[1], 1e-3f), 0.9f);
    r.Min("... and this much nearer, on average", far_[1] - far_[0], 0.5f, "m");
    r.Min("... and fire this many times as many rounds", static_cast<float>(shots[0]) / static_cast<float>(std::max(shots[1], 1)), 1.1f);
}

// The people in the street: a weapon on them, a shot near them, a car coming at them.
void NpcReacts(Simulation&, Report& r) {
    auto make = [&] {
        auto        sim = std::make_unique<Simulation>();
        SimOptions  opt;
        std::string err;
        opt.flatLevel = true, opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
        opt.npcsReact = true;
        if (!sim->Init(opt, &err)) r.True((std::string("the level loads: ") + err).c_str(), false), sim.reset();
        return sim;
    };
    auto person = [](Simulation& sim, const glm::vec3& at) {
        NpcSpawn who;
        who.pos = at, who.yaw = Radians(180.0f);
        return sim.SpawnNpc(who);
    };
    // 1. A weapon held on someone: most run; and get down once they are far off.
    {
        auto sim = make();
        if (!sim) return;
        std::vector<int> ids;
        for (int i = 0; i < 6; ++i) ids.push_back(person(*sim, {-10.0f + 4.0f * static_cast<float>(i), 0.0f, 9.0f}));
        Character& player = sim->Player();
        sim->GiveWeapon(player, WeaponModel::Pistol, true);
        Run(*sim, 1.5f, nullptr);
        int   fled = 0, stood = 0, cowered = 0;
        for (int id : ids) {
            const Character* c     = sim->GetCharacter(id);
            const glm::vec3  began = c->Position();
            const float      was   = glm::length(Flatten(began - player.Position()));
            for (int i = 0; i < 5 * 60; ++i) {
                PlayerControls ctl;
                ctl.aim = true;
                LookAtPoint(*sim, c->ChestWorld());
                sim->Step(ctl, kDt);
            }
            const NpcBrain& b = sim->Brains()[static_cast<size_t>(id - 1)];
            const float     now = glm::length(Flatten(c->Position() - player.Position()));
            if (b.fled > 0) {
                ++fled;
                r.Min("someone with a weapon held on them who ran: got this much further off", now - was, 6.0f, "m");
            } else {
                ++stood;
                r.Max("someone who stood their ground: moved", glm::length(Flatten(c->Position() - began)), 1.5f, "m");
                r.True("... being bold or hot-tempered", b.who.nerve > 0.45f || b.who.temper > 0.5f);
            }
            cowered += b.cowered;
        }
        r.Min("of six people with a weapon held on them in turn: ran", static_cast<float>(fled), 3.0f);
        r.Info("... stood their ground", static_cast<float>(stood));
        r.Info("... times one got down, far off", static_cast<float>(cowered));
    }
    // 2. Looked at with no weapon up: nobody minds.
    {
        auto sim = make();
        if (!sim) return;
        const int        id = person(*sim, {0.0f, 0.0f, 9.0f});
        const Character* c  = sim->GetCharacter(id);
        Run(*sim, 1.0f, nullptr);
        const glm::vec3 began = c->Position();
        for (int i = 0; i < 4 * 60; ++i) LookAtPoint(*sim, c->ChestWorld()), sim->Step(PlayerControls{}, kDt);
        r.Max("looked at, no weapon up: moved", glm::length(Flatten(c->Position() - began)), 0.6f, "m");
        r.Near("... times they ran", static_cast<float>(sim->Brains()[static_cast<size_t>(id - 1)].fled), 0.0f, 0.0f);
    }
    // 3. A car driven at someone.
    {
        auto sim = make();
        if (!sim) return;
        const int        id = person(*sim, {0.0f, 0.0f, 34.0f});
        const Character* c  = sim->GetCharacter(id);
        sim->Player().tuning.god = true;
        Car* car = sim->PutPlayerInCar("hatchback", {0.0f, 0.0f, -12.0f}, 0.0f);
        r.True("the player is at a wheel", car != nullptr);
        if (!car) return;
        Run(*sim, 0.5f, nullptr);
        const glm::vec3 mark = c->Position() + glm::vec3(0.0f, 0.0f, 30.0f);
        const float     health = c->Health();
        bool            down = false, passed = false;
        for (int i = 0; i < 9 * 60 && !passed; ++i) {
            const DriveInput d = PoliceSquad::SteerAt(*car, mark, 11.0f);
            PlayerControls   ctl;
            ctl.throttle = d.forward, ctl.brake = d.backward, ctl.steer = d.steer;
            sim->Step(ctl, kDt);
            down   = down || c->State() == BodyState::Ragdoll || c->State() == BodyState::Dead;
            passed = car->vehicle.ToCar(c->Position()).z < -4.0f;
        }
        r.True("a car driven at someone: it went by where they stood", passed);
        r.Min("... times they got out of its way", static_cast<float>(sim->Brains()[static_cast<size_t>(id - 1)].dodges), 1.0f);
        r.True("... and they are not run down", !down && c->Health() >= health - 0.01f);
    }
}

// The squad's orders (Police.h): a third of it down at once, and it falls back; the player with a
// grenade launcher in their hands, and it falls back; one officer down, and it does not.
void FallsBack(Simulation&, Report& r) {
    // The same fight twice, two officers killed at 8 s: once with the squad's orders, once without.
    float far_[2] = {0.0f, 0.0f};
    for (int on = 1; on >= 0; --on) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.director = on == 1;
        sim->Player().tuning.god = true;
        Watch w;
        RunWatched(*sim, w, 6.0f);
        // One down: a sixth of the squad is not a reason to give ground.
        sim->GetCharacter(squad.Cops()[1].character)->SetHealth(0.0f);
        bool early = false;
        for (int i = 0; i < 2 * 60; ++i) {
            sim->Step(PlayerControls{}, kDt), w.Step(*sim);
            early = early || squad.Order() == SquadOrder::FallBack;
        }
        if (on) r.True("one officer down of six: the squad does not fall back", !early);
        // ... and another, with the first not half a minute gone: a third.
        sim->GetCharacter(squad.Cops()[4].character)->SetHealth(0.0f);
        float  began = -1.0f, ended = -1.0f;
        double dist  = 0.0;
        int    n = 0, goneUp = 0, was = 0;
        for (int i = 0; i < 40 * 60; ++i) {
            sim->Step(PlayerControls{}, kDt), w.Step(*sim);
            const float t = static_cast<float>(i) * kDt;
            // (Officers who went up out of cover or in after the player while the squad fell back.)
            int now = 0;
            for (const Cop& cop : squad.Cops()) now += cop.pushes + cop.storms;
            if (squad.Order() == SquadOrder::FallBack && i > 0) goneUp += now - was;
            was = now;
            if (squad.Order() == SquadOrder::FallBack && began < 0.0f) began = t;
            if (began >= 0.0f && ended < 0.0f && squad.Order() != SquadOrder::FallBack) ended = t;
            if (t < 8.0f || t > 22.0f) continue;
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim->GetCharacter(cop.character);
                if (c->Alive()) dist += glm::length(Flatten(c->Position() - sim->Player().Position())), ++n;
            }
        }
        far_[on] = static_cast<float>(dist / std::max(n, 1));
        if (!on) continue;
        r.Max("two down of six: the squad falls back after", began < 0.0f ? 99.0f : began, 1.1f, "s");
        r.Min("... and keeps to it for", (ended < 0.0f ? 40.0f : ended) - began, squad.tuning.fallBackMin, "s");
        // (The first went down 2 s before the second: half a minute after it, one in five is left in
        // the count, and the order is looked at once a second.)
        r.Min("... and is done with it once the first loss is half a minute old: after", ended < 0.0f ? 99.0f : ended, 27.5f, "s");
        r.Max("... (and no later)", ended < 0.0f ? 99.0f : ended, 29.5f, "s");
        r.Max("... nobody went up out of cover or in after the player meanwhile", static_cast<float>(goneUp), 0.0f);
        r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    }
    r.Info("the four left, from 8 to 22 s after the second fell: mean distance to the player, falling back", far_[1], "m");
    r.Info("... the same fight without the squad's orders", far_[0], "m");
    r.Min("falling back, they keep this much further off", far_[1] - far_[0], 6.0f, "m");
    // A grenade launcher in the player's hands: they fall back; a pistol again, and they stop.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        Character&   player = sim->Player();
        player.tuning.god = true;
        Run(*sim, 6.0f, nullptr);
        r.True("before the launcher: the squad's order is not to fall back", squad.Order() != SquadOrder::FallBack);
        sim->GiveWeapon(player, WeaponModel::GrenadeLauncher, true);
        float began = -1.0f;
        for (int i = 0; i < 4 * 60 && began < 0.0f; ++i) {
            sim->Step(PlayerControls{}, kDt);
            if (squad.Order() == SquadOrder::FallBack) began = static_cast<float>(i) * kDt;
        }
        r.Max("the launcher in the player's hands: they fall back after", began < 0.0f ? 99.0f : began, 2.5f, "s");
        sim->GiveWeapon(player, WeaponModel::Pistol, true);
        float ended = -1.0f;
        for (int i = 0; i < 12 * 60 && ended < 0.0f; ++i) {
            sim->Step(PlayerControls{}, kDt);
            if (squad.Order() != SquadOrder::FallBack) ended = static_cast<float>(i) * kDt;
        }
        r.True("... a pistol again: they stop falling back", ended >= 0.0f);
        // (The pistol came as they began: the order is looked at once a second.)
        r.Min("... but not before the least it lasts", ended < 0.0f ? 0.0f : ended, squad.tuning.fallBackMin - 1.0f, "s");
    }
}

// Where the player stands for a stand-off: behind the 1.4 m wall in the middle of the yard (5 m
// long, turned 25 degrees), on the side away from the squad: their head over it, their chest behind.
const glm::vec3 kStandOff{-18.25f, 0.0f, -16.55f};

// The yard with the player there, unhurt by whatever is fired at them.
std::unique_ptr<Simulation> StandOffSim(Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return nullptr;
    sim->Player().tuning.god = true;
    sim->TeleportPlayer(kStandOff, 0.0f);
    return sim;
}

// Steps until `until` holds or `seconds` pass: the time it took, -1 if it never held.
float RunUntil(Simulation& sim, float seconds, const std::function<bool()>& until, Watch* w = nullptr, const Script& script = {}) {
    const int n = static_cast<int>(seconds / kDt);
    for (int i = 0; i < n; ++i) {
        sim.Step(script ? script(static_cast<float>(i) * kDt) : PlayerControls{}, kDt);
        if (w) w->Step(sim);
        if (until()) return static_cast<float>(i + 1) * kDt;
    }
    return -1.0f;
}

// Who of the squad is on its feet.
int Standing(Simulation& sim) {
    int n = 0;
    for (const Cop& cop : sim.Police()->Cops()) n += cop.state != Cop::State::Down ? 1 : 0;
    return n;
}

// A stand-off: the player behind that wall, and nobody can get a clear sight of them. Ten seconds of
// it and the squad fires at half the rate; then a third of it stays up to keep their head down while
// the rest go in round the sides, until someone has a clear sight of them.
// (Here the push comes after six seconds of stand-off, not fifteen: given fifteen, the squad's own
// flanking gets someone a clear sight of the player first, in this yard. That is the next scenario.)
void StandOff(Simulation&, Report& r) {
    auto sim = StandOffSim(r);
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    squad.tuning.lullFor = 6.0f;
    Watch w;
    float lull = -1.0f, push = -1.0f, over = -1.0f;
    int   stayed = 0, went = 0;
    float nearAtPush = 0.0f, nearest = 1e9f, upTicks = 0.0f, movingTicks = 0.0f;
    bool  sentSaw = false;
    auto  meanGoers = [&] {
        double d = 0.0;
        int    n = 0;
        for (const Cop& cop : squad.Cops()) {
            const Character* c = sim->GetCharacter(cop.character);
            if (c->Alive() && !cop.suppress) d += glm::length(Flatten(c->Position() - sim->Player().Position())), ++n;
        }
        return n ? static_cast<float>(d / n) : 0.0f;
    };
    for (int i = 0; i < 70 * 60 && over < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt), w.Step(*sim);
        const float      t = static_cast<float>(i) * kDt;
        const SquadOrder o = squad.Order();
        if (static const bool trace = std::getenv("LOCO_POLICE_TRACE") != nullptr; trace && i % 120 == 0) {
            int chest = 0, head = 0;
            for (const Cop& cop : squad.Cops()) chest += cop.seesChest ? 1 : 0, head += cop.seesHead ? 1 : 0;
            std::printf("## stand-off t %4.1f: %s, clear sight %.1f s ago, seen %.1f s ago, searching %d, chest seen by %d, head by %d%c", t, PoliceSquad::Name(o), squad.ClearAgo(), squad.SinceSeen(),
                        squad.Searching() ? 1 : 0, chest, head, 10);
        }
        if (o == SquadOrder::Lull && lull < 0.0f) lull = t;
        if (o == SquadOrder::Escalate && push < 0.0f) {
            push = t, nearAtPush = meanGoers();
            for (const Cop& cop : squad.Cops()) (cop.suppress ? stayed : went) += sim->GetCharacter(cop.character)->Alive() ? 1 : 0;
        }
        if (push < 0.0f) continue;
        if (o != SquadOrder::Escalate) {
            over = t - push;
            break;
        }
        // (Who got the player's chest in view in it: one of those sent in, or one who stayed.)
        for (const Cop& cop : squad.Cops()) sentSaw = sentSaw || (!cop.suppress && cop.state != Cop::State::Down && cop.chestFor >= squad.tuning.clearSight - 0.05f);
        nearest = std::min(nearest, meanGoers());
        // While the ones sent in are on the move, is a weapon up among those who stayed?
        bool moving = false, up = false;
        for (const Cop& cop : squad.Cops()) {
            moving = moving || (!cop.suppress && (cop.state == Cop::State::ToCover || cop.state == Cop::State::Advance));
            up     = up || (cop.suppress && (cop.state == Cop::State::Peek || cop.state == Cop::State::Open) && cop.sees);
        }
        movingTicks += moving ? 1.0f : 0.0f;
        upTicks += moving && up ? 1.0f : 0.0f;
    }
    r.Info("the stand-off began at", lull, "s");
    // (Nobody had a clear sight from the start: ten seconds of that, and the order is looked at once a second.)
    r.Near("... after ten seconds with nobody's clear sight of the player", lull, squad.tuning.lullAfter + 0.5f, 0.6f, "s");
    r.Near("the squad went in after", push < 0.0f ? 0.0f : push - lull, squad.tuning.lullFor + 0.5f, 0.6f, "s of stand-off");
    r.Near("going in: officers who stayed up to cover", static_cast<float>(stayed), 2.0f, 0.0f);
    r.Near("... who went", static_cast<float>(went), 4.0f, 0.0f);
    r.Info("... the ones who went: their mean distance to the player then", nearAtPush, "m");
    r.Info("... and the nearest they got on average, this much nearer", nearAtPush - nearest, "m");
    r.True("... and one of them got the clear sight of the player", sentSaw);
    r.Min("... while they moved, a weapon up among those covering, of that time", upTicks / std::max(movingTicks, 1.0f), 0.5f);
    r.True("the push is over", over >= 0.0f);
    r.True("... because someone got a clear sight of the player (not because its time ran out)", over >= 0.0f && over < squad.tuning.escalateFor - 0.5f && squad.ClearAgo() < 1.5f);
    r.True("... and the order is normal again", squad.Order() == SquadOrder::Normal);
    for (const Cop& cop : squad.Cops()) r.True("... nobody is still told to stay up and cover", !cop.suppress);
    r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    CheckWalls(r, w, "a stand-off and the push");
}

// A stand-off that ends before the push: as the times are, the squad's own flanking gets someone a
// clear sight of them in this yard; and the player stepping out from behind the wall ends it too.
void StandOffEnds(Simulation&, Report& r) {
    // 1. As the times are: whoever ends it, it is over the moment there is a clear sight.
    {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        const float  began = RunUntil(*sim, 30.0f, [&] { return squad.Order() == SquadOrder::Lull; });
        r.Min("as the times are: a stand-off begins, after", began, squad.tuning.lullAfter, "s");
        float clearAt = -1.0f, normalAt = -1.0f;
        RunUntil(*sim, squad.tuning.lullFor + 2.0f, [&] {
            if (clearAt < 0.0f && squad.ClearAgo() <= 0.0f) clearAt = 0.0f;
            else if (clearAt >= 0.0f) clearAt += kDt;
            if (squad.Order() != SquadOrder::Lull) {
                normalAt = clearAt;
                return true;
            }
            return false;
        });
        if (squad.Orders(SquadOrder::Escalate) == 0) {
            r.True("... it ended without a push: someone got a clear sight", clearAt >= 0.0f);
            r.Max("... and the order was normal again within", normalAt < 0.0f ? 99.0f : normalAt, 1.05f, "s of it");
        } else {
            r.Info("... it lasted its fifteen seconds and the squad went in (nobody flanked them in time)", 1.0f);
        }
    }
    // 2. The player steps out into the open in the middle of the stand-off: over at once, and no push.
    {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.lullFor = 60.0f;  // (nothing but the player can end it here)
        r.Min("a stand-off begins", RunUntil(*sim, 30.0f, [&] { return squad.Order() == SquadOrder::Lull; }), 0.0f, "s");
        Run(*sim, 3.0f, nullptr);
        sim->TeleportPlayer(kStandOff + glm::vec3(6.0f, 0.0f, 3.0f), 0.0f);  // past the wall's end, in the open on the squad's side
        const float back = RunUntil(*sim, 6.0f, [&] { return squad.Order() == SquadOrder::Normal; });
        r.Min("the player out in the open: the stand-off is over", back, 0.0f, "s");
        // (A clear sight takes 0.6 s of the chest in view, and the order is looked at once a second.)
        r.Max("... after", back < 0.0f ? 99.0f : back, 2.0f, "s");
        r.Near("... and nobody was sent in", static_cast<float>(squad.Orders(SquadOrder::Escalate)), 0.0f, 0.0f);
    }
    // 3. The player killed in the stand-off: the order is normal, and the squad stands down.
    {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.lullFor = 60.0f;
        RunUntil(*sim, 30.0f, [&] { return squad.Order() == SquadOrder::Lull; });
        sim->Player().tuning.god = false;
        sim->Player().SetHealth(0.0f);
        const float back = RunUntil(*sim, 3.0f, [&] { return squad.Order() == SquadOrder::Normal; });
        r.Min("the player dead in a stand-off: the order is normal again", back, 0.0f, "s");
        r.Max("... after", back < 0.0f ? 99.0f : back, 1.05f, "s");
        Run(*sim, 4.0f, nullptr);
        r.True("... and the squad stands down", !squad.Alerted());
    }
}

// No stand-off where there is none: the player in the open, hidden out of all sight (the squad
// sweeps for them, and finds them), running; and none with the squad's orders off.
void NoStandOff(Simulation&, Report& r) {
    // 1. In the open, where they start: there is a clear sight of them all along.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        Run(*sim, 30.0f, nullptr);
        r.Near("the player in the open for 30 s: stand-offs", static_cast<float>(squad.Orders(SquadOrder::Lull)), 0.0f, 0.0f);
    }
    // 2. In the hut's back room, out of all sight: the squad sweeps for them, finds them; a squad
    //    that has looked for someone is not in a stand-off with them the moment it finds them.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        // Seen at the hut's north door, then gone inside: a teleport from across the yard is not
        // seen (a look every 0.1 s), so the squad would sweep the whole yard from where they were.
        sim->TeleportPlayer({-31.2f, 0.0f, 6.0f}, 0.0f);
        Run(*sim, 2.0f, nullptr);
        if (const auto* room = sim->GetLevel().FindMarker("police_backroom")) sim->TeleportPlayer(room->pos, 0.0f);
        bool searched = false;
        float found = RunUntil(*sim, 60.0f, [&] {
            searched = searched || squad.Searching();
            return searched && !squad.Searching();
        });
        r.True("hidden in the back room: the squad searched", searched);
        r.Min("... and found them", found, 0.0f, "s");
        Run(*sim, 3.0f, nullptr);
        r.Near("... stand-offs, through the search and the finding", static_cast<float>(squad.Orders(SquadOrder::Lull)), 0.0f, 0.0f);
    }
    // 3. Running about the yard: a squad after a runner is not in a stand-off.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        glm::vec3 to{0.0f};
        float     again = 0.0f;
        Run(*sim, 35.0f, [&](float t) {
            PlayerControls c;
            const Character& p = sim->Player();
            again -= kDt;
            if (again <= 0.0f || glm::length(Flatten(to - p.Position())) < 2.5f) again = 0.5f, to = squad.FleeFrom(p.Position(), glm::length(Flatten(p.Velocity())) > 1.0f ? p.Velocity() : kFwd);
            LookAtPoint(*sim, to + kUp * 1.5f);
            c.move   = {0.0f, t > 1.0f ? 1.0f : 0.0f};
            c.sprint = true;
            return c;
        });
        r.Near("the player running for 35 s: stand-offs", static_cast<float>(squad.Orders(SquadOrder::Lull)), 0.0f, 0.0f);
    }
    // 4. Behind the wall, the squad's orders off: nothing but normal, however long it lasts.
    {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.director = false;
        bool other = false;
        RunUntil(*sim, 40.0f, [&] { return other = other || squad.Order() != SquadOrder::Normal, false; });
        r.True("orders off, 40 s behind the wall: never anything but normal", !other);
    }
}

// The push, off the happy path: it runs out of time; a squad of one or two goes in; one of those
// who cover falls (the push goes on), two fall (it falls back).
void PushEdges(Simulation&, Report& r) {
    // 1. It runs out of time: normal again, and the stand-off is counted again from nothing.
    {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.lullFor = 6.0f, squad.tuning.escalateFor = 2.0f;
        const float push = RunUntil(*sim, 40.0f, [&] { return squad.Order() == SquadOrder::Escalate; });
        r.Min("a push with two seconds to it", push, 0.0f, "s");
        float clear = -1.0f;
        const float ended = RunUntil(*sim, 6.0f, [&] {
            if (squad.ClearAgo() <= 0.0f && clear < 0.0f) clear = 1.0f;
            return squad.Order() != SquadOrder::Escalate;
        });
        if (clear > 0.0f) {
            r.Info("... ended by a clear sight before its time (the time-out is not what was tried)", ended);
        } else {
            r.Near("... is over after its two seconds", ended, 2.5f, 0.6f, "s");
            r.True("... the order is normal", squad.Order() == SquadOrder::Normal);
            r.Max("... and the stand-off is counted again from now", squad.ClearAgo(), 0.1f, "s");
        }
    }
    // 2. A squad of two (four killed before it ever saw the player), then of one: two make a stand-off
    //    and a push of one who covers and one who goes; one alone goes.
    // (Short fuses: what is tried here is who covers and who goes, not when; on its own an officer
    // soon finds a way round to a clear sight of the player.)
    for (int left : {2, 1}) {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.lullAfter = 3.0f, squad.tuning.lullFor = 2.0f;
        for (size_t k = static_cast<size_t>(left); k < squad.Cops().size(); ++k) sim->GetCharacter(squad.Cops()[k].character)->SetHealth(0.0f);
        // (One alone, left where it starts, has the yard to itself and never ends up seeing no more
        // than a head: it is put twenty metres off, square in front of the wall, and calm, five
        // colleagues down or not. Fear is not what is tried here.)
        if (left == 1) {
            squad.tuning.feelFear = false;
            const glm::vec3 front = glm::vec3(std::sin(Radians(25.0f)), 0.0f, std::cos(Radians(25.0f)));
            glm::vec3       at;
            if (squad.Nav().Nearest(kStandOff + front * 20.0f, at, 3.0f)) sim->GetCharacter(squad.Cops()[0].character)->Teleport(at, std::atan2(-front.x, -front.z));
        }
        const float push = RunUntil(*sim, 50.0f, [&] { return squad.Order() == SquadOrder::Escalate; });
        const std::string who = left == 2 ? "two officers" : "one officer";
        r.True((who + ": losses before the fight are no reason to fall back").c_str(), squad.Orders(SquadOrder::FallBack) == 0);
        r.Min((who + ": a stand-off and a push").c_str(), push, 0.0f, "s");
        int cover = 0, go = 0;
        for (const Cop& cop : squad.Cops()) {
            if (cop.state != Cop::State::Down) (cop.suppress ? cover : go)++;
        }
        r.Near((who + ": ... covering").c_str(), static_cast<float>(cover), left == 2 ? 1.0f : 0.0f, 0.0f);
        r.Near((who + ": ... going in").c_str(), static_cast<float>(go), 1.0f, 0.0f);
    }
    // 3. One who covers falls in the push: one of six is no reason to fall back; the push goes on.
    //    Then a second falls: a third of the squad within half a minute, and it falls back.
    {
        auto sim = StandOffSim(r);
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.lullFor = 6.0f;
        r.Min("a push", RunUntil(*sim, 40.0f, [&] { return squad.Order() == SquadOrder::Escalate; }), 0.0f, "s");
        auto fell = [&](bool covering) {
            for (const Cop& cop : squad.Cops()) {
                if (cop.state != Cop::State::Down && cop.suppress == covering) {
                    sim->GetCharacter(cop.character)->SetHealth(0.0f);
                    return true;
                }
            }
            return false;
        };
        r.True("... one who covers falls", fell(true));
        const float fellBack = RunUntil(*sim, 2.5f, [&] { return squad.Order() == SquadOrder::FallBack; });
        r.True("... the squad does not fall back for it", fellBack < 0.0f);
        r.True("... and the push goes on (or is over by a clear sight)", squad.Order() == SquadOrder::Escalate || squad.ClearAgo() < 2.5f);
        if (squad.Order() == SquadOrder::Escalate) {
            r.True("... one who goes falls too", fell(false));
            const float back = RunUntil(*sim, 2.0f, [&] { return squad.Order() == SquadOrder::FallBack; });
            r.Min("... two of six down: the push turns into falling back", back, 0.0f, "s");
            r.Max("... after", back < 0.0f ? 99.0f : back, 1.05f, "s");
            int covering = 0;
            for (const Cop& cop : squad.Cops()) covering += cop.suppress ? 1 : 0;
            r.Near("... and nobody is told to cover the push any more", static_cast<float>(covering), 0.0f, 0.0f);
            r.Near("... four left", static_cast<float>(Standing(*sim)), 4.0f, 0.0f);
        }
    }
}

// Falling back, off the happy path: the orders off; the player killed, and every officer killed,
// while the squad falls back.
void FallBackEdges(Simulation&, Report& r) {
    // 1. The orders off: two down at once and nothing changes.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.director = false;
        sim->Player().tuning.god = true;
        Run(*sim, 6.0f, nullptr);
        for (int k : {0, 3}) sim->GetCharacter(squad.Cops()[static_cast<size_t>(k)].character)->SetHealth(0.0f);
        Run(*sim, 6.0f, nullptr);
        r.Near("orders off, two of six down: times it fell back", static_cast<float>(squad.Orders(SquadOrder::FallBack)), 0.0f, 0.0f);
    }
    // 2. The player killed while it falls back: normal, and the squad stands down.
    // 3. Every officer killed while it falls back: normal, and nothing breaks.
    for (int c = 2; c <= 3; ++c) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        Run(*sim, 6.0f, nullptr);
        for (int k : {1, 4}) sim->GetCharacter(squad.Cops()[static_cast<size_t>(k)].character)->SetHealth(0.0f);
        r.Min(c == 2 ? "two down: it falls back (before the player is killed)" : "two down: it falls back (before the rest are killed)",
              RunUntil(*sim, 2.0f, [&] { return squad.Order() == SquadOrder::FallBack; }), 0.0f, "s");
        Run(*sim, 2.0f, nullptr);
        if (c == 2) {
            sim->Player().tuning.god = false;
            sim->Player().SetHealth(0.0f);
        } else {
            for (const Cop& cop : squad.Cops()) sim->GetCharacter(cop.character)->SetHealth(0.0f);
        }
        const float back = RunUntil(*sim, 3.0f, [&] { return squad.Order() == SquadOrder::Normal; });
        r.Min(c == 2 ? "... the player killed: the order is normal" : "... every officer killed: the order is normal", back, 0.0f, "s");
        r.Max("... after", back < 0.0f ? 99.0f : back, 1.05f, "s");
        Run(*sim, 4.0f, nullptr);
        if (c == 2) r.True("... and the squad stands down", !squad.Alerted());
        else r.Near("... nobody left standing", static_cast<float>(Standing(*sim)), 0.0f, 0.0f);
    }
}

// The same stand-off with the rate of fire measured: in it, the squad fires at about half the
// rate it did at the same head before.
void StandOffFire(Simulation&, Report& r) {
    float rate[2] = {0.0f, 0.0f};
    for (int on = 1; on >= 0; --on) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.director = true;
        squad.tuning.lullFire = on ? 0.5f : 1.0f;
        sim->Player().tuning.god = true;
        sim->TeleportPlayer(kStandOff, 0.0f);
        float lullTime = 0.0f;
        int   shots = 0, was = 0;
        for (int i = 0; i < 40 * 60; ++i) {
            sim->Step(PlayerControls{}, kDt);
            int now = 0;
            for (const Cop& cop : squad.Cops()) now += cop.shots;
            if (squad.Order() == SquadOrder::Lull) shots += now - was, lullTime += kDt;
            was = now;
        }
        rate[on] = static_cast<float>(shots) / std::max(lullTime, 1.0f);
        r.Info(on ? "in the stand-off, rounds a second (half the rate)" : "... the same stand-off at the full rate", rate[on]);
    }
    r.Max("in a stand-off the squad fires this much of what it would", rate[1] / std::max(rate[0], 1e-3f), 0.7f);
}

// ---- going round the line of fire (Police.h, Nav.h: PathCost) --------------------------------
// How far p is from the segment a-b, on the floor.
float FromSegment(const glm::vec2& p, const glm::vec2& a, const glm::vec2& b) {
    const glm::vec2 ab = b - a;
    const float     l2 = glm::dot(ab, ab);
    const float     t  = l2 > 1e-6f ? std::clamp(glm::dot(p - a, ab) / l2, 0.0f, 1.0f) : 0.0f;
    return glm::length(p - (a + ab * t));
}

// The metres of a way that lie within `within` of the segment a-b (sampled a quarter metre apart).
float Exposed(const std::vector<glm::vec3>& path, const glm::vec3& from, const glm::vec2& a, const glm::vec2& b, float within) {
    float     m  = 0.0f;
    glm::vec3 at = from;
    for (const glm::vec3& p : path) {
        const glm::vec3 d   = Flatten(p - at);
        const float     len = glm::length(d);
        const int       n   = std::max(1, static_cast<int>(std::ceil(len / 0.25f)));
        for (int i = 0; i < n; ++i) {
            const glm::vec3 q = at + d * ((static_cast<float>(i) + 0.5f) / static_cast<float>(n));
            if (FromSegment({q.x, q.z}, a, b) < within) m += len / static_cast<float>(n);
        }
        at = p;
    }
    return m;
}

// The nearest a way comes to a point.
float Nearest(const std::vector<glm::vec3>& path, const glm::vec3& from, const glm::vec2& p) {
    float     best = 1e9f;
    glm::vec3 at   = from;
    for (const glm::vec3& q : path) {
        best = std::min(best, FromSegment(p, {at.x, at.z}, {q.x, q.z}));
        at   = q;
    }
    return best;
}

bool SamePath(const std::vector<glm::vec3>& x, const std::vector<glm::vec3>& y) {
    if (x.size() != y.size()) return false;
    for (size_t i = 0; i < x.size(); ++i) {
        if (glm::length(Flatten(x[i] - y[i])) > 1e-3f) return false;
    }
    return true;
}

// The floor alone: an officer 40 m from a gunman, along the gunman's line of fire, going to a
// place of cover beside the gunman. Going round, then every way it should not go round.
void FlanksNav(Simulation&, Report& r) {
    auto flat = Make(r, "", true);
    if (!flat) return;
    NavGrid nav;
    nav.Build(flat->GetLevel(), 0.0f);
    const glm::vec3 gun{-20.0f, 0.0f, 0.0f}, cop{20.0f, 0.0f, 0.0f}, cover{-6.0f, 0.0f, 8.0f};
    PathCost        line;
    line.a = {gun.x, gun.z}, line.b = {cop.x, cop.z}, line.radius = 20.0f, line.weight = 5.0f;  // (as the squad has them)
    std::vector<glm::vec3> shortest, round;
    r.True("the shortest way to the cover", nav.FindPath(cop, cover, shortest));
    r.True("... and the way round the line of fire", nav.FindPath(cop, cover, round, nullptr, &line));
    const float lenShort = NavGrid::Length(shortest, cop), lenRound = NavGrid::Length(round, cop);
    const float exShort = Exposed(shortest, cop, line.a, line.b, 5.0f), exRound = Exposed(round, cop, line.a, line.b, 5.0f);
    r.Info("the shortest way: metres of it within 5 m of the line of fire", exShort, "m");
    r.Info("the way round: metres of it within 5 m of the line of fire", exRound, "m");
    // (An officer setting out from the line itself has five metres of it to cross whatever it does:
    // most of the rest is what going round is for.)
    r.Max("going round: of the shortest way's metres near the line of fire, this much", exRound / std::max(exShort, 1e-3f), 0.6f);
    r.Max("... for this much more walking than the shortest way", lenRound / std::max(lenShort, 1e-3f), 1.5f);
    r.Max("... and it ends at the cover", glm::length(Flatten(round.back() - cover)), 0.5f, "m");
    r.Info("... corners", static_cast<float>(round.size()));
    // A cost of nothing is no cost: the same corners as the shortest way.
    PathCost none = line;
    none.weight   = 0.0f;
    std::vector<glm::vec3> path;
    r.True("a line of fire that weighs nothing: the shortest way, corner for corner", nav.FindPath(cop, cover, path, nullptr, &none) && SamePath(path, shortest));
    none        = line;
    none.radius = 0.0f;
    r.True("... or that reaches nowhere: the same", nav.FindPath(cop, cover, path, nullptr, &none) && SamePath(path, shortest));
    // Where it goes is on the line: round as far as it can, and there all the same.
    const glm::vec3 onLine{-8.0f, 0.0f, 0.0f};
    std::vector<glm::vec3> straight;
    nav.FindPath(cop, onLine, straight);
    r.True("a place on the line of fire itself: a way there", nav.FindPath(cop, onLine, path, nullptr, &line));
    r.Max("... ending at it", path.empty() ? 99.0f : glm::length(Flatten(path.back() - onLine)), 0.5f, "m");
    r.Max("... and off the line most of the way", Exposed(path, cop, line.a, line.b, 5.0f) / std::max(Exposed(straight, cop, line.a, line.b, 5.0f), 1e-3f), 0.75f);
    // Beyond the gunman, and from the gunman's own place: found, and ending there.
    r.True("a place beyond the gunman: a way there", nav.FindPath(cop, {-32.0f, 0.0f, 0.0f}, path, nullptr, &line) && glm::length(Flatten(path.back() - glm::vec3(-32.0f, 0.0f, 0.0f))) < 0.5f);
    r.True("a way from where the gunman stands", nav.FindPath(gun, cover, path, nullptr, &line) && glm::length(Flatten(path.back() - cover)) < 0.5f);
    // The only way runs along the line (a corridor shut at both ends): it is taken.
    {
        Level hall = flat->GetLevel();
        auto  wall = [&](glm::vec3 c, glm::vec3 h) {
            LevelBox b;
            b.center = c, b.half = h;
            hall.boxes.push_back(b);
        };
        wall({3.0f, 1.5f, 1.6f}, {12.0f, 1.5f, 0.15f});
        wall({3.0f, 1.5f, -1.6f}, {12.0f, 1.5f, 0.15f});
        wall({-9.0f, 1.5f, 0.0f}, {0.15f, 1.5f, 1.75f});
        wall({15.0f, 1.5f, 0.0f}, {0.15f, 1.5f, 1.75f});
        NavGrid shut;
        shut.Build(hall, 0.0f);
        const glm::vec3 in{12.0f, 0.0f, 0.0f}, end{-6.0f, 0.0f, 0.0f};
        PathCost        along = line;
        along.b               = {in.x, in.z};
        r.True("a corridor along the line of fire, shut at both ends: a way down it", shut.FindPath(in, end, path, nullptr, &along));
        r.Max("... the straight one (of the length between)", path.empty() ? 99.0f : NavGrid::Length(path, in) / 18.0f, 1.05f);
    }
    // A place a way went wrong at before, across the straight line between two others.
    const glm::vec3 west{-20.0f, 0.0f, 10.0f}, east{20.0f, 0.0f, 10.0f};
    const glm::vec2 bad{0.0f, 10.0f};
    PathCost        once;
    once.spots.push_back({bad.x, bad.y, 5.0f, 2.0f});  // (one officer hurt there: Police.h badWeight)
    r.True("a place that went wrong: a way past it", nav.FindPath(west, east, path, nullptr, &once));
    const float onceOff = Nearest(path, west, bad);
    r.Min("... the nearest it comes to the place", onceOff, 2.5f, "m");
    r.Max("... for this much more walking than the straight line", NavGrid::Length(path, west) / 40.0f, 1.25f);
    PathCost thrice = once;
    thrice.spots[0].w = 6.0f;  // (three times there)
    nav.FindPath(west, east, path, nullptr, &thrice);
    r.Min("... gone wrong there three times: kept further off", Nearest(path, west, bad), onceOff - 0.01f, "m");
    PathCost faded = once;
    faded.spots[0].w = 0.04f;  // (a fiftieth of it left: nearly forgotten)
    r.True("... nearly forgotten: the straight line again", nav.FindPath(west, east, path, nullptr, &faded) && path.size() == 1);
    // ... and nothing shut by any of it: two hundred ways about the floor, each found with a line of
    // fire from somewhere about it.
    uint32_t seed = 7u;
    auto     rnd  = [&] {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>((seed >> 8) & 0xffffffu) / 16777216.0f;
    };
    int found = 0, foundRound = 0;
    for (int i = 0; i < 200; ++i) {
        const glm::vec3 a{rnd() * 50.0f - 25.0f, 0.0f, rnd() * 50.0f - 25.0f}, b{rnd() * 50.0f - 25.0f, 0.0f, rnd() * 50.0f - 25.0f};
        PathCost        c = line;
        c.a = {rnd() * 50.0f - 25.0f, rnd() * 50.0f - 25.0f}, c.b = {a.x, a.z};
        found += nav.FindPath(a, b, path) ? 1 : 0;
        foundRound += nav.FindPath(a, b, path, nullptr, &c) ? 1 : 0;
    }
    r.Near("ways found round a line of fire, of those found without one", static_cast<float>(foundRound), static_cast<float>(found), 0.0f);
}

// The squad: what it asks the floor for, when, and what goes wrong for it on the way.
void Flanks(Simulation&, Report& r) {
    // What it would go round: nothing before the fight, the line of fire in it, nothing switched off.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad&    squad = *sim->Police();
        const glm::vec3 from  = sim->GetCharacter(squad.Cops()[0].character)->Position();
        r.True("before the fight: the squad is not alerted", !squad.Alerted());
        const PathCost calm = squad.FlankCost(from);
        r.True("... and has no line of fire to go round", calm.radius == 0.0f && calm.weight == 0.0f && !calm.Any());
        sim->Player().tuning.god = true;
        Run(*sim, 3.0f, nullptr);
        r.True("in the fight", squad.Alerted());
        const PathCost hot = squad.FlankCost(from);
        r.True("... the line of fire runs from where the player was last known to where one sets out", glm::length(hot.a - glm::vec2(squad.LastKnown().x, squad.LastKnown().z)) < 1e-3f && glm::length(hot.b - glm::vec2(from.x, from.z)) < 1e-3f);
        r.Near("... as wide as", hot.radius, squad.tuning.flankRadius, 0.0f, "m");
        // Places that went wrong: one place twice is one place, worse; six metres on, another.
        const glm::vec3 p{30.0f, 0.0f, 30.0f};
        const size_t    had = squad.BadRoutes().size();
        squad.BadRoute(p), squad.BadRoute(p + glm::vec3(1.0f, 0.0f, 0.0f)), squad.BadRoute(p + glm::vec3(6.0f, 0.0f, 0.0f));
        auto at = [&](const glm::vec3& q) {
            for (const glm::vec4& b : squad.BadRoutes()) {
                if (glm::length(glm::vec2(b.x - q.x, b.y - q.z)) < 0.5f) return b.z;
            }
            return 0.0f;
        };
        r.Near("a way that went wrong twice within a metre: one place", static_cast<float>(squad.BadRoutes().size() - had), 2.0f, 0.0f);
        r.Near("... counted twice", at(p), 2.0f, 0.001f);
        r.Near("... and one six metres off: a place of its own, once", at(p + glm::vec3(6.0f, 0.0f, 0.0f)), 1.0f, 0.001f);
        bool inCost = false;
        for (const glm::vec4& s : squad.FlankCost(from).spots) inCost = inCost || (glm::length(glm::vec2(s.x, s.y) - glm::vec2(p.x, p.z)) < 0.5f && std::abs(s.w - 2.0f * squad.tuning.badWeight) < 0.01f);
        r.True("... and the way round it weighs as much as both", inCost);
        squad.tuning.flank = false;
        r.True("going round switched off: nothing to go round, places that went wrong or not", !squad.FlankCost(from).Any());
        squad.tuning.flank = true;
        // Forgotten as time goes: a fiftieth of a time a second.
        Run(*sim, 30.0f, nullptr);
        r.Near("thirty seconds on: what is left of twice", at(p), 2.0f - 30.0f * squad.tuning.badFade, 0.02f);
        Run(*sim, 25.0f, nullptr);
        r.True("... fifty-five: once is forgotten", at(p + glm::vec3(6.0f, 0.0f, 0.0f)) == 0.0f);
        r.True("... twice is not yet", at(p) > 0.0f && squad.Alerted());
        // Hurt on the way: the place it was hurt; hurt in cover: no place. (The player somewhere new,
        // for the squad to be on its way somewhere again.)
        if (const auto* m = sim->GetLevel().FindMarker("police_mid")) sim->TeleportPlayer(m->pos, 0.0f);
        int movingHurt = 0, movingMarked = 0, still = 0, stillMarked = 0;
        for (int i = 0; i < 20 * 60 && (movingHurt < 1 || still < 1); ++i) {
            sim->Step(PlayerControls{}, kDt);
            for (const Cop& cop : squad.Cops()) {
                Character*      c   = sim->GetCharacter(cop.character);
                const bool      way = cop.state == Cop::State::ToCover || cop.state == Cop::State::Advance || cop.state == Cop::State::Chase;
                const bool      sat = cop.state == Cop::State::Hide;
                if (!c || c->Health() < 40.0f || (!way && !sat) || (way && movingHurt) || (sat && still)) continue;
                const glm::vec3 pos = c->Position();
                const size_t    n   = squad.BadRoutes().size();
                c->SetHealth(c->Health() - 5.0f);
                sim->Step(PlayerControls{}, kDt);
                bool marked = false;
                for (const glm::vec4& b : squad.BadRoutes()) marked = marked || glm::length(glm::vec2(b.x - pos.x, b.y - pos.z)) < 1.0f;
                (way ? movingHurt : still)++;
                if (way) movingMarked += marked ? 1 : 0;
                else stillMarked += squad.BadRoutes().size() > n ? 1 : 0;
                break;
            }
        }
        r.Near("an officer hurt on its way somewhere", static_cast<float>(movingHurt), 1.0f, 0.0f);
        r.Near("... the place is marked", static_cast<float>(movingMarked), 1.0f, 0.0f);
        r.Near("an officer hurt behind its cover", static_cast<float>(still), 1.0f, 0.0f);
        r.Near("... no place marked", static_cast<float>(stillMarked), 0.0f, 0.0f);
        // The fight over: the squad stands down, and forgets.
        sim->Player().tuning.god = false;
        sim->Player().SetHealth(0.0f);
        Run(*sim, 5.0f, nullptr);
        r.True("the player killed: the squad stands down", !squad.Alerted());
        r.Near("... and no place that went wrong is kept", static_cast<float>(squad.BadRoutes().size()), 0.0f, 0.0f);
    }
    // The same fight with and without going round: how much of their moving the officers did
    // headed straight at the player, and near the line from the player to where they set out.
    // (A third time furious: going round, but less of the way round.)
    float headOn[3] = {0, 0, 0}, nearLine[3] = {0, 0, 0};
    for (int on : {1, 0, 2}) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.flank = on != 0;
        sim->Player().tuning.god = true;
        const size_t n = squad.Cops().size();
        std::vector<int>       paths(n, 0);
        std::vector<glm::vec3> setOut(n, glm::vec3(0.0f));
        int moving = 0, straightAt = 0, close = 0, ways = 0, round = 0, roundPinned = 0, tooLong = 0;
        Watch w;
        for (int i = 0; i < 25 * 60; ++i) {
            if (on == 2) {
                for (Cop& cop : squad.Edit()) cop.anger = 0.9f, cop.fear = 0.0f;
            }
            sim->Step(PlayerControls{}, kDt);
            w.Step(*sim);
            const glm::vec3 player = sim->Player().Position();
            for (size_t k = 0; k < n; ++k) {
                const Cop&       cop = squad.Cops()[k];
                const Character* c   = sim->GetCharacter(cop.character);
                if (!c || cop.state == Cop::State::Down) continue;
                if (cop.repaths != paths[k]) {
                    paths[k] = cop.repaths, setOut[k] = c->Position(), ++ways;
                    round += cop.flanked ? 1 : 0;
                    roundPinned += cop.flanked && cop.pinned > 0.0f ? 1 : 0;
                    std::vector<glm::vec3> shortest;
                    if (cop.flanked && !cop.path.empty() && squad.Nav().FindPath(c->Position(), cop.path.back(), shortest))
                        tooLong += NavGrid::Length(cop.path, c->Position()) > squad.tuning.flankLonger * NavGrid::Length(shortest, c->Position()) + 2.05f ? 1 : 0;
                }
                const glm::vec3 v = Flatten(c->Velocity());
                if (glm::length(v) < 1.0f || (cop.state != Cop::State::ToCover && cop.state != Cop::State::Advance && cop.state != Cop::State::Chase)) continue;
                const glm::vec3 to = Flatten(player - c->Position());
                if (glm::length(to) < 6.0f) continue;  // (at the end of the way: there is nowhere else to go)
                ++moving;
                straightAt += glm::dot(glm::normalize(v), glm::normalize(to)) > std::cos(Radians(25.0f)) ? 1 : 0;
                close += FromSegment({c->Position().x, c->Position().z}, {player.x, player.z}, {setOut[k].x, setOut[k].z}) < 3.0f ? 1 : 0;
            }
        }
        headOn[on]   = static_cast<float>(straightAt) / static_cast<float>(std::max(moving, 1));
        nearLine[on] = static_cast<float>(close) / static_cast<float>(std::max(moving, 1));
        const char* tag = on == 1 ? "going round" : on == 2 ? "furious, going round" : "the shortest way";
        r.Info((std::string(tag) + ": officer ticks moving").c_str(), static_cast<float>(moving));
        r.Info((std::string(tag) + ": ... headed straight at the player (within 25 deg), of them").c_str(), headOn[on]);
        r.Info((std::string(tag) + ": ... within 3 m of the line from the player to where they set out, of them").c_str(), nearLine[on]);
        r.Info((std::string(tag) + ": ways found").c_str(), static_cast<float>(ways));
        if (on == 1) {
            r.Min("going round: ways found round the line of fire, of all", static_cast<float>(round) / static_cast<float>(std::max(ways, 1)), 0.5f);
            r.Near("... of them, by an officer running for anything that hides it", static_cast<float>(roundPinned), 0.0f, 0.0f);
            r.Near("... of them, more than half as long again as the shortest way", static_cast<float>(tooLong), 0.0f, 0.0f);
        } else if (on == 0) {
            r.Near("switched off: ways found round the line of fire", static_cast<float>(round), 0.0f, 0.0f);
        }
        CheckWalls(r, w, tag);
    }
    r.Min("furious: moving headed straight at the player, more than cool and going round", headOn[2] - headOn[1], 0.03f);
    // The player in the bare corner of the yard: no way round kept that is more than half as long
    // again as the shortest. Then the same with no more than the shortest allowed (and two metres):
    // ways round are found too long, and the shortest is taken.
    for (const float longer : {1.6f, 1.0f}) {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad       = *sim->Police();
        squad.tuning.flankLonger = longer;
        sim->Player().tuning.god = true;
        sim->TeleportPlayer({45.5f, 0.0f, -45.5f}, 0.0f);
        std::vector<int> paths(squad.Cops().size(), 0);
        int              kept = 0, tooLong = 0;
        for (int i = 0; i < 25 * 60; ++i) {
            sim->Step(PlayerControls{}, kDt);
            for (size_t k = 0; k < squad.Cops().size(); ++k) {
                const Cop&       cop = squad.Cops()[k];
                const Character* c   = sim->GetCharacter(cop.character);
                if (!c || cop.repaths == paths[k]) continue;
                paths[k] = cop.repaths;
                std::vector<glm::vec3> shortest;
                if (!cop.flanked || cop.path.empty() || !squad.Nav().FindPath(c->Position(), cop.path.back(), shortest)) continue;
                ++kept;
                tooLong += NavGrid::Length(cop.path, c->Position()) > squad.tuning.flankLonger * NavGrid::Length(shortest, c->Position()) + 2.05f ? 1 : 0;
            }
        }
        int refused = 0;
        for (const Cop& cop : squad.Cops()) refused += cop.flankRefused;
        const std::string at = longer > 1.5f ? "the player in the corner: " : "... no longer than the shortest allowed: ";
        r.Info((at + "ways round kept").c_str(), static_cast<float>(kept));
        r.Info((at + "ways round found too long, and the shortest taken").c_str(), static_cast<float>(refused));
        if (longer < 1.5f) r.Min("... some ways round found too long, and the shortest taken", static_cast<float>(refused), 1.0f);
        r.Near((at + "ways round kept that are too long").c_str(), static_cast<float>(tooLong), 0.0f, 0.0f);
    }
    // A runner: nobody goes round a line of fire after one (the ways found at the alarm, before it
    // was seen running, are found again straight); stopped in the corner, they go round again.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad  = *sim->Police();
        Character&   player = sim->Player();
        Unstoppable(player);
        Route way;
        way.loop   = false;
        way.points = {{30.0f, 0.0f, -34.0f}, {45.5f, 0.0f, -45.5f}};
        int chased = 0, roundInChase = 0, roundAfter = 0, roundSoon = 0;
        bool was = false;
        std::vector<int> paths(squad.Cops().size(), 0);
        for (int i = 0; i < 20 * 60; ++i) {
            sim->Step(way.Step(*sim), kDt);
            int round = 0;
            for (size_t k = 0; k < squad.Cops().size(); ++k) {
                const Cop& cop = squad.Cops()[k];
                round += cop.flanked && (cop.state == Cop::State::ToCover || cop.state == Cop::State::Advance || cop.state == Cop::State::Chase) ? 1 : 0;
                // (A way round found within a few seconds of the chase: the runner may run on.)
                if (cop.repaths != paths[k]) roundSoon += cop.flanked && squad.SinceChased() < squad.tuning.flankAfterChase - 0.05f ? 1 : 0, paths[k] = cop.repaths;
            }
            // (From the tick after the chase began.)
            if (squad.Chasing() && was) ++chased, roundInChase += round;
            if (way.Done() && !squad.Chasing()) roundAfter = std::max(roundAfter, round);
            was = squad.Chasing();
        }
        r.Min("a runner: ticks the squad chased them", static_cast<float>(chased), 60.0f);
        r.Near("... officer ticks on a way round the line of fire, in the chase", static_cast<float>(roundInChase), 0.0f, 0.0f);
        r.Near("... ways round found within three seconds of the chase", static_cast<float>(roundSoon), 0.0f, 0.0f);
        r.Min("... stopped in the corner: officers going round it again", static_cast<float>(roundAfter), 1.0f);
    }
    r.Max("going round: moving headed straight at the player, of what it is by the shortest way", headOn[1] / std::max(headOn[0], 1e-3f), 0.75f);
    r.Max("... near the line from the player to where they set out, of what it is by the shortest way", nearLine[1] / std::max(nearLine[0], 1e-3f), 0.75f);
}

void Cost(Simulation&, Report& r) {
    auto sim = Make(r, "police");
    if (!sim) return;
    PoliceSquad& squad = *sim->Police();
    sim->Player().tuning.god = true;
    float  slowestThought = 0.0f;
    double steps = 0.0;
    int    n     = 0;
    for (int i = 0; i < 20 * 60; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        sim->Step(PlayerControls{}, kDt);
        steps += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ++n;
        slowestThought = std::max(slowestThought, squad.LastThinkMs());
    }
    r.Max("an officer's slowest decision in twenty seconds of fight", slowestThought, 4.0f, "ms");
    r.Max("a step of the simulation with six officers fighting, on average", static_cast<float>(steps / n), 14.0f, "ms");
    // Two hundred ways across the yard.
    const NavGrid& nav = squad.Nav();
    uint32_t       seed = 99u;
    auto           rnd  = [&] {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>((seed >> 8) & 0xffffffu) / 16777216.0f;
    };
    double ms = 0.0;
    int    found = 0;
    for (int i = 0; i < 200; ++i) {
        glm::vec3 a, b;
        if (!nav.Nearest({rnd() * 90.0f - 45.0f, 0.0f, rnd() * 90.0f - 45.0f}, a, 6.0f) || !nav.Nearest({rnd() * 90.0f - 45.0f, 0.0f, rnd() * 90.0f - 45.0f}, b, 6.0f)) continue;
        std::vector<glm::vec3> path;
        const auto             t0 = std::chrono::steady_clock::now();
        found += nav.FindPath(a, b, path) ? 1 : 0;
        ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }
    r.Min("ways found between two hundred pairs of places in the yard", static_cast<float>(found), 195.0f);
    r.Max("a way across the yard, on average", static_cast<float>(ms / 200.0), 1.5f, "ms");
    // The same, round a line of fire from somewhere in the yard to where each sets out (as the squad
    // asks: Police.h flankRadius, flankWeight): A* looks at more of the floor before it is sure.
    double msRound = 0.0, worstRound = 0.0;
    int    foundRound = 0;
    seed = 99u;
    for (int i = 0; i < 200; ++i) {
        glm::vec3 a, b;
        if (!nav.Nearest({rnd() * 90.0f - 45.0f, 0.0f, rnd() * 90.0f - 45.0f}, a, 6.0f) || !nav.Nearest({rnd() * 90.0f - 45.0f, 0.0f, rnd() * 90.0f - 45.0f}, b, 6.0f)) continue;
        PathCost cost;
        cost.a = {rnd() * 90.0f - 45.0f, rnd() * 90.0f - 45.0f}, cost.b = {a.x, a.z}, cost.radius = squad.tuning.flankRadius, cost.weight = squad.tuning.flankWeight;
        std::vector<glm::vec3> path;
        const auto             t0 = std::chrono::steady_clock::now();
        foundRound += nav.FindPath(a, b, path, nullptr, &cost) ? 1 : 0;
        const double one = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        msRound += one, worstRound = std::max(worstRound, one);
    }
    r.Near("... round a line of fire: as many found", static_cast<float>(foundRound), static_cast<float>(found), 0.0f);
    r.Max("... a way round a line of fire, on average", static_cast<float>(msRound / 200.0), 3.0f, "ms");
    // (An officer's slowest decision may take 4 ms, above: one way round may not take most of it.)
    r.Max("... the slowest", static_cast<float>(worstRound), 2.5f, "ms");
}

// ---- searching in file -----------------------------------------------------------------------
// Seen across the yard, the player hides in the hut's back room. Searchers near each other go in
// line behind a leader, each stepping where it stepped; the leader stops at the turn into the back
// room (it cannot see past it), crouches and sweeps round it with its weapon, the one behind it
// covering past its shoulder; found, everyone knows at once, and the files are gone.

// What the files did, tick by tick.
struct FileWatch {
    int    biggest = 0, leaders = 0;  // the most in one file; the most leaders one has had
    int    turns = 0;                 // the most times one turned about
    int    lineTicks = 0;             // officer ticks in line behind a leader, on its footsteps ...
    double offSum = 0.0;              // ... how far from the nearest of them (summed)
    float  offMost = 0.0f;            // ... the furthest, with nobody else at its elbow (a colleague in the way is stepped round)
    float  nearestAhead = 1e9f;       // ... the nearest one came to the one in front of it, along the footsteps
    float  nearestStraight = 1e9f;    // ... and in a straight line (round a hairpin of the way two places in line are near)
    std::vector<float> sweptWhen;     // when each last stopped to sweep (s, by its own clock here)
    float  clock = 0.0f;
    int    sweepLate = 0, sweepLateWall = 0;  // sweeping ticks past the first half second (the weapon up); its muzzle at a wall within 1.5 m
    std::vector<glm::vec3> sweptAt;   // where leaders stopped to sweep round a blind corner
    std::vector<int>       swept;     // each officer's sweeps, a tick ago
    int    sweepTicks = 0, sweepCrouched = 0, sweepAimed = 0;
    float  sweepMoving = 0.0f;        // the fastest a sweeping leader went, past the first 0.4 s of it
    float  sweepArc = 0.0f;           // the widest a sweep went round (rad)
    int    coverTicks = 0, coverAimed = 0;  // ticks the first behind a sweeping leader had been still a moment; with its weapon up
    float  waited = 0.0f;             // the longest a leader stood for the one behind it
    int    sweeps = 0, seenPast = 0;

    void Step(Simulation& sim) {
        const PoliceSquad& squad = *sim.Police();
        const auto&        cops  = squad.Cops();
        auto               flat  = [](const glm::vec3& a, const glm::vec3& b) { return glm::length(Flatten(a - b)); };
        for (const PoliceSquad::File& f : squad.Files()) {
            biggest = std::max(biggest, static_cast<int>(f.who.size()));
            leaders = std::max(leaders, f.leaders);
            turns   = std::max(turns, f.turns);
            for (size_t k = 1; k < f.who.size(); ++k) {
                const Cop& o = cops[static_cast<size_t>(f.who[k])];
                if (!o.onTrail || o.trailAt < f.gone) continue;
                const Cop&       front = cops[static_cast<size_t>(f.who[k - 1])];
                const Character* oc    = sim.GetCharacter(o.character);
                const Character* ahead = sim.GetCharacter(front.character);
                float            off   = 1e9f;
                for (const glm::vec3& p : f.trail) off = std::min(off, flat(oc->Position(), p));
                bool crowded = false;
                for (const Cop& x : cops) {
                    const Character* xc = sim.GetCharacter(x.character);
                    crowded = crowded || (&x != &o && xc->Alive() && flat(xc->Position(), oc->Position()) < 2.5f);  // (at a run, a step aside begins this far off)
                }
                ++lineTicks;
                offSum += off;
                if (!crowded) offMost = std::max(offMost, off);
                if (static const bool trace = std::getenv("LOCO_FILE_TRACE") != nullptr; trace && !crowded && off > 1.0f) {
                    std::printf("## off %.2f: rank %d at %.2f %.2f trailAt %zu gone %zu size %zu point %.2f %.2f leader %.2f %.2f state %s%c", off, o.rank, oc->Position().x, oc->Position().z, o.trailAt, f.gone, f.trail.size(),
                                f.trail[std::min(o.trailAt - f.gone, f.trail.size() - 1)].x, f.trail[std::min(o.trailAt - f.gone, f.trail.size() - 1)].z, sim.GetCharacter(cops[static_cast<size_t>(f.who[0])].character)->Position().x,
                                sim.GetCharacter(cops[static_cast<size_t>(f.who[0])].character)->Position().z, PoliceSquad::Name(o.state), 10);
                }
                nearestStraight = std::min(nearestStraight, flat(oc->Position(), ahead->Position()));
                // (Along the footsteps: from the one it is making for to the one in front's, or to the leader.)
                const size_t to = k == 1 ? f.gone + f.trail.size() - 1 : front.onTrail ? std::max(front.trailAt, f.gone) : SIZE_MAX;
                if (to != SIZE_MAX && to >= o.trailAt) {
                    float arc = flat(oc->Position(), f.trail[o.trailAt - f.gone]);
                    for (size_t j = o.trailAt; j < to; ++j) arc += flat(f.trail[j - f.gone], f.trail[j + 1 - f.gone]);
                    if (k == 1) arc += flat(ahead->Position(), f.trail.back());
                    else arc -= flat(ahead->Position(), f.trail[to - f.gone]);
                    nearestAhead = std::min(nearestAhead, arc);
                }
            }
        }
        if (swept.size() < cops.size()) swept.resize(cops.size(), 0);
        if (sweptWhen.size() < cops.size()) sweptWhen.resize(cops.size(), -1e9f);
        clock += kDt;
        sweeps = 0, seenPast = 0;
        for (size_t i = 0; i < cops.size(); ++i) {
            const Cop&       cop = cops[i];
            const Character* c   = sim.GetCharacter(cop.character);
            sweeps += cop.cornersSwept, seenPast += cop.cornersSeen;
            waited = std::max(waited, cop.waited);
            if (cop.cornersSwept > swept[i]) sweptAt.push_back(c->Position()), sweptWhen[i] = clock;
            swept[i] = cop.cornersSwept;
            if (cop.sweepFor > 0.0f && c->Alive()) {
                ++sweepTicks;
                sweepCrouched += c->Crouched() ? 1 : 0;
                sweepAimed += c->Aiming() ? 1 : 0;
                if (cop.sweepLen - cop.sweepFor > 0.4f) sweepMoving = std::max(sweepMoving, glm::length(Flatten(c->Velocity())));
                if (cop.sweepLen - cop.sweepFor > 0.5f && c->Aiming()) {
                    const glm::vec3 muzzle = c->Debug().muzzleWorld;
                    ++sweepLate;
                    const bool wall = !CoverMap::Clear(muzzle, muzzle + SafeNormalize(c->Debug().muzzleDirWorld, c->Forward()) * 1.5f, sim.Physics());
                    sweepLateWall += wall ? 1 : 0;
                    if (static const bool trace = std::getenv("LOCO_FILE_TRACE") != nullptr; trace) {
                        const glm::vec3 p  = squad.SweepPoint(cop, *c);
                        const glm::vec3 md = c->Debug().muzzleDirWorld;
                        std::printf("## sweep %zu u %.2f at %.2f %.2f from %.0f to %.0f aim %.0f muzzle %.0f (down %.2f) eye-clear %d wall %d crouched %d muzzle %.2f %.2f %.2f%c", i,
                                    1.0f - cop.sweepFor / cop.sweepLen, c->Position().x, c->Position().z, glm::degrees(cop.sweepFrom), glm::degrees(cop.sweepTo),
                                    glm::degrees(std::atan2(p.x - c->HeadWorld().x, p.z - c->HeadWorld().z)), glm::degrees(std::atan2(md.x, md.z)), md.y,
                                    CoverMap::Clear(c->HeadWorld(), c->HeadWorld() + SafeNormalize(Flatten(p - c->HeadWorld()), kFwd) * 3.0f, sim.Physics()) ? 1 : 0, wall ? 1 : 0, c->Crouched() ? 1 : 0,
                                    muzzle.x, muzzle.y, muzzle.z, 10);
                    }
                }
                sweepArc = std::max(sweepArc, std::abs(cop.sweepTo - cop.sweepFrom));
            }
            // (The first behind a leader sweeping for most of a second: its weapon over the leader's shoulder.)
            if (cop.file >= 0 && cop.rank == 1 && c->Alive()) {
                const Cop& lead = cops[static_cast<size_t>(squad.Files()[static_cast<size_t>(cop.file)].who.front())];
                if (lead.sweepFor > 0.0f && lead.sweepLen - lead.sweepFor > 0.8f) ++coverTicks, coverAimed += c->Aiming() ? 1 : 0;
            }
        }
    }
};

struct FileHunt {
    float found = -1.0f;      // s after hiding the player was seen again
    float allOut = -1.0f;     // ... until nobody who was searching was any more
    float filesGone = -1.0f;  // ... until the files were gone
    int   firstRank = -9;     // where in its file the one who saw them first was (-1: in none)
    float sinceSweep = 1e9f;  // ... s since it last stopped to sweep round a blind corner
    bool  clearing = false;   // ... it was clearing one (coming up to it at a walk, or sweeping round it)
    bool  lost = false;       // they were out of everyone's sight
    float t = 0.0f;
};

// Seen for two seconds outside the hut's north door, then put at `hide` (the back room, with
// none): the squad comes to look where they were last, and searches from there. Stepped until
// found and `after` s more, or `limit` s. `each` is called every tick, with the time since.
template <class Each>
FileHunt HuntInFile(Simulation& sim, FileWatch& fw, Watch& w, float limit, float after, Each&& each, const glm::vec3* hide = nullptr) {
    PoliceSquad& squad = *sim.Police();
    FileHunt     h;
    Watch        before;
    sim.TeleportPlayer({-31.2f, 0.0f, 6.0f}, 0.0f);
    RunWatched(sim, before, 2.0f);
    if (hide) sim.TeleportPlayer(*hide, 0.0f);
    else if (const auto* room = sim.GetLevel().FindMarker("police_backroom")) sim.TeleportPlayer(room->pos, 0.0f);
    std::vector<bool> was;
    std::vector<int>  ranks;  // where each was in its file before the step (found, the files are gone in it) ...
    std::vector<bool> clears; // ... and whether it was clearing a blind corner
    for (int i = 0; i < static_cast<int>(limit * 60.0f) && (h.found < 0.0f || h.t < h.found + after); ++i) {
        ranks.clear(), clears.clear();
        for (const Cop& cop : squad.Cops()) ranks.push_back(cop.file >= 0 ? cop.rank : -1), clears.push_back(cop.sweepFor > 0.0f || (cop.cornerBlind && !cop.cornerSwept));
        sim.Step(PlayerControls{}, kDt);
        h.t += kDt;
        w.Step(sim);
        fw.Step(sim);
        each(h.t);
        if (static const bool trace = std::getenv("LOCO_FILE_TRACE") != nullptr; trace && i % 20 == 0 && h.t > 9.0f) {
            std::printf("## t %.0f searching %d sinceSeen %.1f lastKnown %.1f %.1f files %zu%c", h.t, squad.Searching() ? 1 : 0, squad.SinceSeen(), squad.LastKnown().x, squad.LastKnown().z, squad.Files().size(), 10);
            for (const Cop& cop : squad.Cops()) {
                const Character* c = sim.GetCharacter(cop.character);
                std::printf("##    %s at %.1f %.1f sees %d file %d rank %d goal %.1f %.1f leg %zu/%zu next %.1f %.1f corner %.1f %.1f blind %d swept %d sweep %.1f on %d%c", PoliceSquad::Name(cop.state), c->Position().x, c->Position().z, cop.sees ? 1 : 0, cop.file, cop.rank, cop.goal.x, cop.goal.z,
                            cop.leg, cop.path.size(), cop.leg < cop.path.size() ? cop.path[cop.leg].x : 0.0f, cop.leg < cop.path.size() ? cop.path[cop.leg].z : 0.0f, cop.cornerAt.x, cop.cornerAt.z, cop.cornerBlind ? 1 : 0, cop.cornerSwept ? 1 : 0, cop.sweepFor, cop.onTrail ? 1 : 0, 10);
            }
        }
        bool any = false;
        int  rank = -9;
        float since = 1e9f;
        bool  clearing = false;
        for (size_t k = 0; k < squad.Cops().size(); ++k) {
            const Cop& cop = squad.Cops()[k];
            if (cop.sees && !any) rank = k < ranks.size() ? ranks[k] : -1, since = k < fw.sweptWhen.size() ? fw.clock - fw.sweptWhen[k] : 1e9f;
            clearing = clearing || (cop.sees && k < clears.size() && clears[k]);
            any      = any || cop.sees;
        }
        if (!any && squad.SinceSeen() > 1.0f) h.lost = true;
        if (h.lost && any && h.found < 0.0f) {
            h.found = h.t, h.firstRank = rank, h.sinceSweep = since, h.clearing = clearing;
            was.clear();
            for (const Cop& cop : squad.Cops()) was.push_back(cop.state == Cop::State::Search);
        }
        if (h.found >= 0.0f) {
            bool none = true;
            for (size_t k = 0; k < squad.Cops().size() && k < was.size(); ++k) none = none && !(was[k] && squad.Cops()[k].state == Cop::State::Search);
            if (none && h.allOut < 0.0f) h.allOut = h.t - h.found;
            if (squad.Files().empty() && h.filesGone < 0.0f) h.filesGone = h.t - h.found;
        }
    }
    return h;
}

void FileAdvance(Simulation&, Report& r) {
    const glm::vec3 kBackCorner{-34.4f, 0.0f, 0.6f};  // the end of the wall between the hut's rooms: the turn into the back room
    auto            flat = [](const glm::vec3& a, const glm::vec3& b) { return glm::length(Flatten(a - b)); };
    // ---- Blind or not: the geometry of a turn ------------------------------------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        const PoliceSquad& squad = *sim->Police();
        // In the hut, turning into the back room from the front of it: the room is behind the wall.
        r.True("blind: the turn into the back room, from the front room", squad.Blind({-31.0f, 1.7f, 1.8f}, {-35.2f, 0.0f, 1.6f}, {-36.2f, 0.0f, -4.2f}));
        // The hut's east door, come at from along the wall: the room is behind it.
        r.True("blind: the east door, come at from along the wall", squad.Blind({-24.0f, 1.7f, 4.0f}, {-27.5f, 0.0f, -2.2f}, {-30.0f, 0.0f, -2.2f}));
        // The north door, come at straight: the room is seen through it.
        r.True("not blind: the north door, come at straight", !squad.Blind({-31.2f, 1.7f, 7.0f}, {-31.2f, 0.0f, 3.5f}, {-31.2f, 0.0f, -1.0f}));
        // A turn on open ground: everything past it is in sight.
        r.True("not blind: a turn on open ground", !squad.Blind({30.0f, 1.7f, 0.0f}, {32.0f, 0.0f, 0.0f}, {32.0f, 0.0f, 6.0f}));
        // (A way that does not go on: nothing past it to see.)
        r.True("not blind: a turn with no way on", !squad.Blind({-31.0f, 1.7f, 1.8f}, {-35.2f, 0.0f, 1.6f}, {-35.2f, 0.0f, 1.6f}));
    }
    // ---- Put somewhere out of sight: not seen there. What the squad knows is what it saw when it
    // looked (it looks ten times a second): a player put in the back room between two looks is
    // not followed there by whoever was looking at them a moment before.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        const PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        sim->TeleportPlayer({-31.2f, 0.0f, 6.0f}, 0.0f);
        Watch w;
        RunWatched(*sim, w, 2.0f);
        r.True("put out of sight: they had been seen", squad.Alerted() && squad.SinceSeen() < 0.5f);
        const glm::vec3 was  = sim->Player().Position();
        const auto*     room = sim->GetLevel().FindMarker("police_backroom");
        if (!room) return;
        sim->TeleportPlayer(room->pos, 0.0f);
        float nearest = 1e9f;
        for (int i = 0; i < 3 * 60; ++i) {
            sim->Step(PlayerControls{}, kDt);
            nearest = std::min(nearest, flat(squad.LastKnown(), room->pos));
        }
        r.Min("put out of sight: the nearest where the squad takes them to be came to where they were put", nearest, 5.0f, "m");
        r.Max("... it is where they were last seen", flat(squad.LastKnown(), was), 1.5f, "m");
    }
    // ---- The happy path: in file, the corner cleared, found, everyone told ------------------------
    float foundCleared = -1.0f;
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        FileHunt  h = HuntInFile(*sim, fw, w, 90.0f, 1.0f, [](float) {});
        foundCleared = h.found;
        r.True("the player, in the back room, was out of everyone's sight", h.lost);
        r.Min("found again after (nobody knew where they were)", h.found < 0.0f ? 0.0f : h.found, 6.0f, "s");
        r.Max("found again after", h.found < 0.0f ? 999.0f : h.found, 80.0f, "s");
        r.Min("the most officers in one file", static_cast<float>(fw.biggest), 3.0f);
        r.Min("blind corners swept round", static_cast<float>(fw.sweeps), 1.0f);
        float nearest = 1e9f;
        for (const glm::vec3& p : fw.sweptAt) nearest = std::min(nearest, flat(p, kBackCorner));
        r.Info("... the nearest of them to the end of the wall between the rooms", nearest, "m");
        r.True("found by one clearing a blind corner (coming up to it at a walk, or sweeping round it)", h.clearing);
        r.Info("... s since the first to see them last swept one", h.sinceSweep, "s");
        r.Info("turns seen past, gone round without stopping", static_cast<float>(fw.seenPast));
        r.Max("sweeping: the fastest the leader went, after its first 0.4 s", fw.sweepMoving, 0.35f, "m/s");
        r.Min("sweeping: crouched, of the time", static_cast<float>(fw.sweepCrouched) / static_cast<float>(std::max(fw.sweepTicks, 1)), 0.8f);
        r.Min("sweeping: the weapon up, of the time", static_cast<float>(fw.sweepAimed) / static_cast<float>(std::max(fw.sweepTicks, 1)), 0.8f);
        r.Min("sweeping: the widest it went round", glm::degrees(fw.sweepArc), 60.0f, "deg");
        // (Half the time at the least: the rest of it, round the corner from what the leader sweeps
        // and with a wall at arm's length the other way, it has nothing in sight to cover, and the
        // weapon stays low.)
        r.Min("the first behind a sweeping leader: its weapon up, of the time", static_cast<float>(fw.coverAimed) / static_cast<float>(std::max(fw.coverTicks, 1)), 0.4f);
        // (At the wall beside it, at arm's length: a sweep across a small room ends on its far wall, and that is no fault.)
        r.Max("sweeping, the weapon up a moment: its muzzle at a wall within 1.5 m, of the time", static_cast<float>(fw.sweepLateWall) / static_cast<float>(std::max(fw.sweepLate, 1)), 0.05f);
        r.Info("found first by the leader of a file (0), one behind (1, 2), one alone (-1)", static_cast<float>(h.firstRank));
        r.Max("found: until everyone who was searching had stopped", h.allOut < 0.0f ? 999.0f : h.allOut, 0.6f, "s");
        r.Max("found: until the files were gone", h.filesGone < 0.0f ? 999.0f : h.filesGone, 0.05f, "s");
        r.Max("searching: an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
        r.Min("searching: the nearest two officers ever were", w.nearestPair, 0.45f, "m");
        r.Info("searching: time a weapon was up at a wall within 3 m, of the time weapons were up", static_cast<float>(w.aimAtWall) / static_cast<float>(std::max(w.aimTicks, 1)));
        if (h.found < 0.0f) Say(*sim, r, "not found");
    }
    // ---- Corners not cleared: nobody stops; the same search otherwise ------------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god          = true;
        sim->Police()->tuning.clearCorners = false;
        FileWatch fw;
        Watch     w;
        FileHunt  h = HuntInFile(*sim, fw, w, 90.0f, 0.5f, [](float) {});
        r.Near("corners not cleared: blind corners swept round", static_cast<float>(fw.sweeps), 0.0f, 0.0f);
        r.Max("corners not cleared: found again after", h.found < 0.0f ? 999.0f : h.found, 80.0f, "s");
        r.Info("... and with them cleared", foundCleared, "s");
    }
    // ---- Each alone (files of one): no files; each still clears the corners it comes to -----------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god      = true;
        sim->Police()->tuning.fileSize = 1;
        FileWatch fw;
        Watch     w;
        FileHunt  h = HuntInFile(*sim, fw, w, 90.0f, 0.5f, [](float) {});
        r.Near("each alone: the most officers in one file", static_cast<float>(fw.biggest), 0.0f, 0.0f);
        r.Min("each alone: blind corners swept round", static_cast<float>(fw.sweeps), 1.0f);
        r.Max("each alone: found again after", h.found < 0.0f ? 999.0f : h.found, 80.0f, "s");
    }
    // ---- In pairs (files of two) ------------------------------------------------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god      = true;
        sim->Police()->tuning.fileSize = 2;
        FileWatch fw;
        Watch     w;
        FileHunt  h = HuntInFile(*sim, fw, w, 90.0f, 0.5f, [](float) {});
        r.Near("in pairs: the most officers in one file", static_cast<float>(fw.biggest), 2.0f, 0.0f);
        r.Max("in pairs: found again after", h.found < 0.0f ? 999.0f : h.found, 80.0f, "s");
    }
    // (Somewhere they never find them, beyond the yard's wall: a long search, files walking far.)
    const glm::vec3 outside{0.0f, 0.0f, 56.0f};
    // ---- A long search in file: each where the one in front stepped, never on top of it ----------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god       = true;
        sim->Police()->tuning.searchFor = 60.0f;
        FileWatch fw;
        Watch     w;
        HuntInFile(*sim, fw, w, 45.0f, 0.0f, [](float) {}, &outside);
        r.Min("long search: the most officers in one file", static_cast<float>(fw.biggest), 3.0f);
        r.Min("long search: officer ticks in line, on the leader's footsteps", static_cast<float>(fw.lineTicks), 20.0f * 60.0f);
        r.Max("long search: ... how far from the leader's footsteps, on average", static_cast<float>(fw.offSum / std::max(fw.lineTicks, 1)), 0.35f, "m");
        r.Max("long search: ... at the most", fw.offMost, 1.0f, "m");
        // (Two metres apart along the way, less a step each overrun when the leader stops short.)
        r.Min("long search: ... the nearest one came to the one in front of it, along the footsteps", fw.nearestAhead, 0.9f, "m");
        r.Min("long search: ... and in a straight line (round a hairpin they are near, not on each other)", fw.nearestStraight, 0.5f, "m");
        r.Info("long search: blind corners swept round", static_cast<float>(fw.sweeps));
        r.Info("long search: turns seen past, gone round without stopping", static_cast<float>(fw.seenPast));
        r.Info("long search: the most times a file turned about (its way went back past it)", static_cast<float>(fw.turns));
        r.Max("long search: the longest a leader stood for the one behind it", fw.waited, sim->Police()->tuning.fileWait + 0.05f, "s");
        r.Max("long search: an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
        r.Min("long search: the nearest two officers ever were", w.nearestPair, 0.45f, "m");
        r.Max("long search: times an officer got nowhere for over a second", static_cast<float>([&] {
                  int n = 0;
                  for (const Cop& cop : sim->Police()->Cops()) n += cop.timesStuck;
                  return n;
              }()),
              8.0f);
    }
    // ---- The leader goes down: the next in line leads, the rest follow it --------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        int       heir = -1, third = -1;
        float     downAt = -1.0f, ledAt = -1.0f, thirdBack = -1.0f;
        glm::vec3 heirFrom{0.0f};
        float     heirWent = 0.0f;
        HuntInFile(*sim, fw, w, 45.0f, 0.0f, [&](float t) {
            const auto& cops = squad.Cops();
            if (downAt < 0.0f) {
                for (const PoliceSquad::File& f : squad.Files()) {
                    if (f.who.size() < 3 || f.gone + f.trail.size() < 12) continue;
                    sim->GetCharacter(cops[static_cast<size_t>(f.who[0])].character)->SetHealth(0.0f);
                    heir = f.who[1], third = f.who[2], downAt = t;
                    heirFrom = sim->GetCharacter(cops[static_cast<size_t>(heir)].character)->Position();
                    break;
                }
                return;
            }
            const Cop& h = cops[static_cast<size_t>(heir)];
            if (ledAt < 0.0f && h.file >= 0 && h.rank == 0) ledAt = t - downAt;
            if (t - downAt < 10.0f) heirWent = std::max(heirWent, flat(sim->GetCharacter(h.character)->Position(), heirFrom));
            const Cop& o = cops[static_cast<size_t>(third)];
            if (thirdBack < 0.0f && ledAt >= 0.0f && o.file == h.file && o.rank == 1 && o.onTrail) thirdBack = t - downAt;
        }, &outside);
        r.True("leader down: a file of three on the move to take it from", downAt >= 0.0f);
        r.Max("leader down: until the next in line leads", ledAt < 0.0f ? 999.0f : ledAt, 0.1f, "s");
        r.Min("leader down: the most leaders a file had", static_cast<float>(fw.leaders), 2.0f);
        r.Min("leader down: how far the new leader went in the next 10 s", heirWent, 3.0f, "m");
        r.Max("leader down: until the last one was in line behind it again", thirdBack < 0.0f ? 999.0f : thirdBack, 10.0f, "s");
    }
    // ---- The first behind goes down: the last closes up --------------------------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        int       lead = -1, last = -1;
        float     downAt = -1.0f, movedUp = -1.0f, closed = -1.0f;
        HuntInFile(*sim, fw, w, 45.0f, 0.0f, [&](float t) {
            const auto& cops = squad.Cops();
            if (downAt < 0.0f) {
                for (const PoliceSquad::File& f : squad.Files()) {
                    if (f.who.size() < 3 || f.gone + f.trail.size() < 12) continue;
                    sim->GetCharacter(cops[static_cast<size_t>(f.who[1])].character)->SetHealth(0.0f);
                    lead = f.who[0], last = f.who[2], downAt = t;
                    break;
                }
                return;
            }
            const Cop& o = cops[static_cast<size_t>(last)];
            if (movedUp < 0.0f && o.file >= 0 && o.file == cops[static_cast<size_t>(lead)].file && o.rank == 1) movedUp = t - downAt;
            if (closed < 0.0f && movedUp >= 0.0f && o.onTrail &&
                flat(sim->GetCharacter(o.character)->Position(), sim->GetCharacter(cops[static_cast<size_t>(lead)].character)->Position()) < squad.tuning.fileGap + 1.5f)
                closed = t - downAt;
        }, &outside);
        r.True("one behind down: a file of three on the move to take it from", downAt >= 0.0f);
        r.Max("one behind down: until the last is the first behind", movedUp < 0.0f ? 999.0f : movedUp, 0.1f, "s");
        r.Max("one behind down: until it has closed up behind the leader", closed < 0.0f ? 999.0f : closed, 10.0f, "s");
    }
    // ---- One left far behind: it leaves the file, and the leader does not wait for it --------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        int       who = -1, from = -1;
        float     movedAt = -1.0f, left = -1.0f;
        HuntInFile(*sim, fw, w, 40.0f, 0.0f, [&](float t) {
            const auto& cops = squad.Cops();
            if (movedAt < 0.0f) {
                for (size_t f = 0; f < squad.Files().size(); ++f) {
                    const PoliceSquad::File& file = squad.Files()[f];
                    if (file.who.size() < 2 || file.gone + file.trail.size() < 12) continue;
                    who = file.who.back(), from = static_cast<int>(f), movedAt = t;
                    Character* c = sim->GetCharacter(cops[static_cast<size_t>(who)].character);
                    glm::vec3  at;
                    const glm::vec3 lc = sim->GetCharacter(cops[static_cast<size_t>(file.who[0])].character)->Position();
                    // (Somewhere on the floor 35 m or more from its leader.)
                    for (const glm::vec3 p : {glm::vec3(40.0f, 0.0f, 40.0f), glm::vec3(-40.0f, 0.0f, 40.0f), glm::vec3(40.0f, 0.0f, -40.0f), glm::vec3(-40.0f, 0.0f, -40.0f)}) {
                        if (flat(p, lc) > 35.0f && squad.Nav().Nearest(p, at, 4.0f)) {
                            c->Teleport(at, 0.0f);
                            break;
                        }
                    }
                    break;
                }
                return;
            }
            if (left < 0.0f && cops[static_cast<size_t>(who)].file != from) left = t - movedAt;
        }, &outside);
        r.True("left behind: one taken out of its file", movedAt >= 0.0f);
        r.Max("left behind: until it was out of the file", left < 0.0f ? 999.0f : left, 0.1f, "s");
        r.Max("left behind: the longest a leader stood for the one behind it", fw.waited, squad.tuning.fileWait + 0.05f, "s");
    }
    // ---- Found from behind: the last in line sees them; everyone knows at once ---------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        float     putAt = -1.0f;
        FileHunt  h = HuntInFile(*sim, fw, w, 45.0f, 1.0f, [&](float t) {
            if (putAt >= 0.0f) return;
            for (const PoliceSquad::File& f : squad.Files()) {
                const Cop& tail = squad.Cops()[static_cast<size_t>(f.who.back())];
                if (f.who.size() < 2 || !tail.onTrail || tail.trailAt < f.gone) continue;
                // On the footsteps, a good way back from the last in line, in its sight.
                const Character* last = sim->GetCharacter(tail.character);
                glm::vec3        at;
                for (size_t k = tail.trailAt - f.gone; k-- > 0;) {
                    if (flat(f.trail[k], last->Position()) > 7.0f && squad.Nav().Nearest(f.trail[k], at, 1.0f) && CoverMap::Clear(last->HeadWorld(), at + kUp * 1.2f, sim->Physics())) {
                        sim->TeleportPlayer(at, 0.0f);
                        putAt = t;
                        break;
                    }
                }
                if (putAt >= 0.0f) break;
            }
        }, &outside);
        r.True("from behind: the player put behind a file", putAt >= 0.0f);
        r.Max("from behind: until they were seen", h.found < 0.0f ? 999.0f : h.found - putAt, 1.0f, "s");
        r.Info("from behind: seen first by the leader of a file (0), one behind (1, 2), one alone (-1)", static_cast<float>(h.firstRank));
        r.Max("from behind: until everyone who was searching had stopped", h.allOut < 0.0f ? 999.0f : h.allOut, 0.6f, "s");
        r.Max("from behind: until the files were gone", h.filesGone < 0.0f ? 999.0f : h.filesGone, 0.05f, "s");
    }
    // ---- Found in the middle of a sweep: the sweep ends there --------------------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        int       who = -1;
        float     putAt = -1.0f, ended = -1.0f;
        FileHunt  h = HuntInFile(*sim, fw, w, 90.0f, 1.0f, [&](float t) {
            const auto& cops = squad.Cops();
            if (putAt < 0.0f) {
                for (size_t i = 0; i < cops.size(); ++i) {
                    const Cop& cop = cops[i];
                    if (cop.sweepFor <= 0.0f || cop.sweepLen - cop.sweepFor > 0.3f) continue;
                    // Where it is about to look: the way on, a few metres past the corner.
                    const Character* c = sim->GetCharacter(cop.character);
                    const glm::vec3  d{std::sin(cop.sweepTo), 0.0f, std::cos(cop.sweepTo)};
                    glm::vec3        at;
                    for (float m : {4.0f, 3.0f, 2.0f}) {
                        if (squad.Nav().Nearest(c->Position() + d * m, at, 0.6f) && CoverMap::Clear(c->HeadWorld(), at + kUp * 1.2f, sim->Physics())) {
                            sim->TeleportPlayer(at, 0.0f);
                            putAt = t, who = static_cast<int>(i);
                            break;
                        }
                    }
                    if (putAt >= 0.0f) break;
                }
                return;
            }
            const Cop& cop = cops[static_cast<size_t>(who)];
            if (ended < 0.0f && cop.sweepFor <= 0.0f && cop.state != Cop::State::Search) ended = t - putAt;
        });
        r.True("mid-sweep: the player put where a sweeping leader is about to look", putAt >= 0.0f);
        r.Max("mid-sweep: until they were seen", h.found < 0.0f ? 999.0f : h.found - putAt, 0.6f, "s");
        r.Max("mid-sweep: until the sweep was over and the leader no longer searching", ended < 0.0f ? 999.0f : ended, 0.8f, "s");
    }
    // ---- The player dies while they search: the files are gone, and the squad stands down ----------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god = true;
        FileWatch fw;
        Watch     w;
        float     diedAt = -1.0f, gone = -1.0f, idle = -1.0f;
        HuntInFile(*sim, fw, w, 40.0f, 0.0f, [&](float t) {
            if (diedAt < 0.0f) {
                if (squad.Files().empty()) return;
                sim->Player().tuning.god = false;
                sim->Player().SetHealth(0.0f);
                diedAt = t;
                return;
            }
            if (gone < 0.0f && squad.Files().empty()) gone = t - diedAt;
            bool any = false;
            for (const Cop& cop : squad.Cops()) any = any || cop.state == Cop::State::Search;
            if (idle < 0.0f && !squad.Alerted() && !any) idle = t - diedAt;
        }, &outside);
        r.True("player dead: they died while the squad searched in file", diedAt >= 0.0f);
        r.Max("player dead: until the files were gone", gone < 0.0f ? 999.0f : gone, 0.05f, "s");
        r.Max("player dead: until the squad stood down, nobody searching", idle < 0.0f ? 999.0f : idle, 3.0f, "s");
    }
    // ---- Never found: the search ends, and the files with it ---------------------------------------
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        PoliceSquad& squad = *sim->Police();
        sim->Player().tuning.god     = true;
        squad.tuning.searchFor       = 12.0f;
        FileWatch fw;
        Watch     w;
        float     ended = -1.0f;
        int       inFile = 0;
        FileHunt  h = HuntInFile(*sim, fw, w, 40.0f, 0.0f, [&](float t) {
            inFile = std::max(inFile, static_cast<int>(squad.Files().size()));
            if (ended < 0.0f && inFile > 0 && !squad.Alerted()) ended = t;
        }, &outside);
        r.True("never found: not seen again", h.found < 0.0f);
        r.Min("never found: files while they searched", static_cast<float>(inFile), 1.0f);
        r.True("never found: the squad stood down", ended >= 0.0f);
        r.Near("never found: files left once it had", static_cast<float>(squad.Files().size()), 0.0f, 0.0f);
        int searching = 0;
        for (const Cop& cop : squad.Cops()) searching += cop.state == Cop::State::Search || cop.file >= 0 ? 1 : 0;
        r.Near("never found: officers still searching, or still in a file", static_cast<float>(searching), 0.0f, 0.0f);
    }
}

// ---- the first look of a search: fanned out the way they were going (doc 09 3.4) ---------------
// What the searchers did with the fan: each line taken (by whom, the spot it went out to), the
// worst a chosen spot of the sweep stood beyond its reach at the time, and where the reach was.
struct FanWatch {
    std::vector<int>       seen, last;
    std::vector<glm::vec3> goals;
    std::vector<float>     angles;
    std::vector<int>       who;
    float                  beyond = -1e9f;  // m: a spot chosen this far out past the sweep's reach (<= 0: none)
    int                    chosen = 0;      // spots chosen while searching
    float                  fromPlayer = 0.0f;  // m, summed: how far each chosen spot was from where the player really is
    void Step(Simulation& sim) {
        const PoliceSquad& squad = *sim.Police();
        const auto&        cops  = squad.Cops();
        seen.resize(cops.size(), 0), last.resize(cops.size(), -1);
        for (size_t i = 0; i < cops.size(); ++i) {
            const Cop& cop = cops[i];
            if (cop.fans > seen[i]) seen[i] = cop.fans, goals.push_back(cop.fanGoal), angles.push_back(cop.fanAngle), who.push_back(static_cast<int>(i));
            if (squad.Searching() && cop.spot >= 0 && cop.spot != last[i]) {
                ++chosen;
                fromPlayer += glm::length(Flatten(squad.Spots()[static_cast<size_t>(cop.spot)].pos - sim.Player().Position()));
                beyond = std::max(beyond, glm::length(Flatten(squad.Spots()[static_cast<size_t>(cop.spot)].pos - squad.SearchCentre())) - squad.SearchRadius());
            }
            last[i] = cop.spot;
        }
    }
};

struct FanRun {
    bool      seen = false;      // the squad had them in sight as they went out of it
    float     found = -1.0f;     // s into the search they were seen again (-1: not)
    float     t = 0.0f;          // s since they went
};

// Seen standing in the open, then running `to` (sprint), then gone, at `hide`, once they are past
// `at` m along the way (a teleport is not seen: the squad has where they were and the way they
// were going at its last look). `limit` s of the search, `after` more once found; `each` every step.
template <class Each>
FanRun RunAndHide(Simulation& sim, FanWatch& fw, Watch& w, const glm::vec3& start, const glm::vec3& to, float at, const glm::vec3& hide, float limit, float after, Each&& each) {
    PoliceSquad& squad = *sim.Police();
    FanRun       run;
    const glm::vec3 way = SafeNormalize(Flatten(to - start), kFwd);
    sim.TeleportPlayer(start, std::atan2(way.x, way.z));
    Watch before;
    RunWatched(sim, before, 2.5f);
    if (at > 0.0f) {
        Route r;
        r.points = {to};
        r.loop   = false;
        for (int i = 0; i < 12 * 60 && glm::dot(Flatten(sim.Player().Position() - start), way) < at; ++i) {
            sim.Step(r.Step(sim), kDt);
            before.Step(sim);
        }
    }
    run.seen = squad.SinceSeen() < 0.3f;
    sim.TeleportPlayer(hide, 0.0f);
    bool lost = false;
    for (int i = 0; i < static_cast<int>(limit * 60.0f) && (run.found < 0.0f || run.t < run.found + after); ++i) {
        sim.Step(PlayerControls{}, kDt);
        run.t += kDt;
        w.Step(sim);
        fw.Step(sim);
        each(run.t);
        lost = lost || squad.Searching();
        if (lost && run.found < 0.0f && squad.SinceSeen() < 0.1f) run.found = run.t;
        if (static const bool trace = std::getenv("LOCO_FILE_TRACE") != nullptr; trace && i % 60 == 0) {
            std::printf("## fan t %.0f searching %d radius %.1f lost at %.1f %.1f going %.2f %.2f%c", run.t, squad.Searching() ? 1 : 0, squad.SearchRadius(), squad.LostFrom().x, squad.LostFrom().z, squad.LostDir().x, squad.LostDir().z, 10);
            for (size_t k = 0; k < squad.Cops().size(); ++k) {
                const Cop&       cop = squad.Cops()[k];
                const Character* c   = sim.GetCharacter(cop.character);
                std::printf("##   %zu %s at %.1f %.1f, file %d rank %d, fanning %d line %.2f to %.1f %.1f, fans %d%c", k, PoliceSquad::Name(cop.state), c->Position().x, c->Position().z, cop.file, cop.rank, cop.fanning ? 1 : 0,
                            cop.fanAngle, cop.fanGoal.x, cop.fanGoal.z, cop.fans, 10);
            }
        }
    }
    return run;
}

void FanOut(Simulation&, Report& r) {
    const glm::vec3 west{-1.0f, 0.0f, 0.0f};
    const glm::vec3 start{6.0f, 0.0f, -8.0f}, end{-24.0f, 0.0f, -8.0f};
    glm::vec3       backroom{-36.4f, 0.0f, -4.2f};
    const glm::vec3 outside{0.0f, 0.0f, 56.0f};  // past the yard's north wall: never found
    // 1. Seen running west across the open, gone into the hut's back room ahead of them: the
    //    searchers go out the way they were going, each on a line of its own, and find them.
    float foundFan = -1.0f;
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        if (const auto* m = sim->GetLevel().FindMarker("police_backroom")) backroom = m->pos;
        FanWatch fw;
        Watch    w;
        glm::vec3 lostDir{0.0f}, lostFrom{0.0f};
        FanRun h = RunAndHide(*sim, fw, w, start, end, 24.0f, backroom, 90.0f, 1.0f, [&](float) {
            if (squad.Searching()) lostDir = squad.LostDir(), lostFrom = squad.LostFrom();
        });
        foundFan = h.found;
        r.True("seen running west as they went out of sight", h.seen);
        r.Min("... the way the squad took them to be going (west: 1)", glm::dot(lostDir, west), 0.9f);
        r.Max("... where it lost them, from where they were (m)", glm::length(Flatten(lostFrom - (start + west * 24.0f))), 3.0f, "m");
        r.Min("searchers who went out along the fan", static_cast<float>(fw.goals.size()), 2.0f);
        // (The lines are the way they were going +-0.75 rad, seen from 6 m behind where they were
        // lost; a spot within 0.35 rad of its line: no further round than 1.1 rad.)
        float widest = 0.0f, aheadLeast = 1e9f, left = 1e9f, right = -1e9f, apart = 1e9f;
        const glm::vec3 from = lostFrom - lostDir * squad.tuning.fanBack;
        for (size_t i = 0; i < fw.goals.size(); ++i) {
            const glm::vec3 g = Flatten(fw.goals[i] - from);
            widest            = std::max(widest, std::acos(std::clamp(glm::dot(SafeNormalize(g, kFwd), lostDir), -1.0f, 1.0f)));
            aheadLeast        = std::min(aheadLeast, glm::dot(Flatten(fw.goals[i] - lostFrom), lostDir));
            const float side  = glm::dot(g, glm::vec3(-lostDir.z, 0.0f, lostDir.x));
            left = std::min(left, side), right = std::max(right, side);
            for (size_t k = i + 1; k < fw.angles.size(); ++k) apart = std::min(apart, std::abs(fw.angles[i] - fw.angles[k]));
        }
        r.Max("... the furthest round from the way they were going a first look went", widest, 1.12f, "rad");
        r.Min("... the least a first look went ahead of where they were lost", aheadLeast, 2.0f, "m");
        r.Min("... how wide across the way the first looks spread", right - left, 10.0f, "m");
        r.Min("... the nearest two lines taken (none on the same line)", apart, 0.2f, "rad");
        r.Min("found again", h.found, 0.0f, "s");
        r.Info("... after", h.found, "s");
        r.Max("the sweep: a spot chosen beyond its reach at the time (m)", std::max(fw.beyond, 0.0f), 0.0f, "m");
        int stuck = 0;
        for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
        r.Max("times an officer got nowhere for over a second", static_cast<float>(stuck), 8.0f);
        r.Max("an officer standing in a wall (ticks)", static_cast<float>(w.offFloor), 0.0f);
    }
    // 2. The same with the fan off: the nearest spots first. (Said, not judged: how much sooner
    //    the fan finds them depends on where each first look happens to end.)
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.fan = false;
        FanWatch fw;
        Watch    w;
        FanRun   h = RunAndHide(*sim, fw, w, start, end, 24.0f, backroom, 90.0f, 1.0f, [](float) {});
        r.Near("fan off: searchers who went out along it", static_cast<float>(fw.goals.size()), 0.0f, 0.0f);
        r.Info("fan off: found again after", h.found, "s");
        r.Info("fan on: found again after", foundFan, "s");
    }
    // 3. Lost standing still: no way they were going, no fan; the sweep finds them all the same.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        FanWatch fw;
        Watch    w;
        FanRun   h = RunAndHide(*sim, fw, w, {-31.2f, 0.0f, 6.0f}, {-31.2f, 0.0f, 0.0f}, 0.0f, backroom, 90.0f, 0.5f, [](float) {});
        r.True("lost standing: seen as they went", h.seen);
        r.Near("lost standing: the way they were going (none)", glm::length(squad.LostDir()), 0.0f, 0.0f);
        r.Near("lost standing: searchers who went out along a fan", static_cast<float>(fw.goals.size()), 0.0f, 0.0f);
        r.Min("lost standing: found again", h.found, 0.0f, "s");
    }
    // 4. Lost running at the yard's east wall: nothing out that way. Each searches from where it is,
    //    and nobody stands about for want of a line.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        FanWatch fw;
        Watch    w;
        int      most = 0;
        FanRun   h = RunAndHide(*sim, fw, w, {20.0f, 0.0f, -8.0f}, {49.0f, 0.0f, -8.0f}, 27.0f, outside, 30.0f, 0.0f, [&](float) {
            // (In a file only the leader has a spot: the ones behind go where it goes.)
            int going = 0;
            for (const Cop& cop : squad.Cops()) going += cop.state == Cop::State::Search && (cop.spot >= 0 || (cop.file >= 0 && cop.rank > 0)) ? 1 : 0;
            most = std::max(most, going);
        });
        r.True("at the wall: seen running at it", h.seen);
        r.True("at the wall: not found (they are not there)", h.found < 0.0f);
        r.Info("at the wall: searchers who found a line of the fan with anywhere on it", static_cast<float>(fw.goals.size()));
        r.Min("at the wall: searchers with somewhere to go at once (a spot, or behind a leader with one), at the most", static_cast<float>(most), 5.0f);
        int moved = 0, stuck = 0;
        for (size_t i = 0; i < w.moved.size(); ++i) moved += w.moved[i] > 8.0f ? 1 : 0;
        for (const Cop& cop : squad.Cops()) stuck += cop.timesStuck;
        r.Min("at the wall: officers who went looking (moved 8 m or more), of 6", static_cast<float>(moved), 5.0f);
        r.Max("at the wall: times an officer got nowhere for over a second", static_cast<float>(stuck), 8.0f);
    }
    // 5. Found while they are still going out along the fan: nobody goes on out along it.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        FanWatch fw;
        Watch    w;
        bool     shown = false;
        int      fanningAfter = 0;
        float    shownAt = -1.0f;
        RunAndHide(*sim, fw, w, start, end, 24.0f, outside, 25.0f, 0.0f, [&](float t) {
            if (!shown && !fw.goals.empty()) {
                for (const Cop& cop : squad.Cops()) {
                    if (!cop.fanning) continue;
                    const Character* c = sim->GetCharacter(cop.character);
                    sim->TeleportPlayer(c->Position() + SafeNormalize(Flatten(cop.fanGoal - c->Position()), kFwd) * 7.0f, 0.0f);
                    shown = true, shownAt = t;
                    break;
                }
            }
            if (shown && t > shownAt + 1.5f) {
                for (const Cop& cop : squad.Cops()) fanningAfter += cop.fanning || cop.fanPending ? 1 : 0;
            }
        });
        r.True("found mid-fan: shown to one going out along it", shown);
        r.True("found mid-fan: the squad is no longer searching", !squad.Searching());
        r.Near("found mid-fan: officer ticks still going out along the fan, 1.5 s on", static_cast<float>(fanningAfter), 0.0f, 0.0f);
    }
    // 6. The player dead while they go out along it: the squad stands down, nobody fans on.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        FanWatch fw;
        Watch    w;
        bool     killed = false;
        float    downAt = -1.0f, ended = -1.0f;
        RunAndHide(*sim, fw, w, start, end, 24.0f, outside, 20.0f, 0.0f, [&](float t) {
            if (!killed && !fw.goals.empty()) sim->Player().tuning.god = false, sim->Player().SetHealth(0.0f), killed = true, downAt = t;
            if (killed && ended < 0.0f && !squad.Alerted()) ended = t - downAt;
        });
        int fanning = 0;
        for (const Cop& cop : squad.Cops()) fanning += cop.fanning || cop.fanPending ? 1 : 0;
        r.True("dead mid-fan: killed while they went out along it", killed);
        r.Min("dead mid-fan: the squad stood down", ended, 0.0f, "s");
        r.Max("... after", ended < 0.0f ? 99.0f : ended, 4.0f, "s");
        r.Near("dead mid-fan: officers still going out along it", static_cast<float>(fanning), 0.0f, 0.0f);
    }
    // 7. One officer left: it goes out ahead by itself.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        for (size_t i = 1; i < squad.Cops().size(); ++i) sim->GetCharacter(squad.Cops()[i].character)->SetHealth(0.0f);
        FanWatch fw;
        Watch    w;
        RunAndHide(*sim, fw, w, start, end, 24.0f, outside, 30.0f, 0.0f, [](float) {});
        r.Near("one left: lines of the fan taken", static_cast<float>(fw.goals.size()), 1.0f, 0.0f);
        if (!fw.goals.empty()) r.Min("one left: its first look ahead of where they were lost", glm::dot(Flatten(fw.goals[0] - squad.LostFrom()), squad.LostDir()), 2.0f, "m");
    }
    // 8. A long search for someone who is not there: the sweep's reach narrows as it goes on, and
    //    no spot is chosen beyond it. (Narrowed over 20 s instead of 120, to see it to its end.)
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.searchNarrow = 20.0f;
        squad.tuning.searchFor    = 60.0f;
        FanWatch fw;
        Watch    w;
        float    at10 = -1.0f, at30 = -1.0f;
        int      lateChosen = 0;
        float    lateFurthest = 0.0f;
        int      lastSpot[16];
        std::fill(std::begin(lastSpot), std::end(lastSpot), -1);
        RunAndHide(*sim, fw, w, start, end, 24.0f, outside, 45.0f, 0.0f, [&](float) {
            if (!squad.Searching()) return;
            const float st = squad.SearchTime();
            if (at10 < 0.0f && st >= 10.0f) at10 = squad.SearchRadius();
            if (at30 < 0.0f && st >= 30.0f) at30 = squad.SearchRadius();
            for (size_t k = 0; k < squad.Cops().size() && k < 16; ++k) {
                const Cop& cop = squad.Cops()[k];
                if (st > 21.0f && cop.spot >= 0 && cop.spot != lastSpot[k]) {
                    ++lateChosen;
                    lateFurthest = std::max(lateFurthest, glm::length(Flatten(squad.Spots()[static_cast<size_t>(cop.spot)].pos - squad.SearchCentre())));
                }
                lastSpot[k] = cop.spot;
            }
        });
        r.Near("narrowing: the reach 10 s in (100 m to 15 m over 20 s)", at10, 57.5f, 0.6f, "m");
        r.Near("narrowing: the reach 30 s in", at30, 15.0f, 0.01f, "m");
        r.Min("narrowing: spots chosen once it is at its nearest", static_cast<float>(lateChosen), 3.0f);
        r.Max("narrowing: ... the furthest of them from the sweep's middle", lateFurthest, 15.0f, "m");
        r.Max("narrowing: a spot chosen beyond the reach at the time (m)", std::max(fw.beyond, 0.0f), 0.0f, "m");
    }
}

// ---- the sweep's middle drifts the way the player really is (doc 09 1.2) ----------------------
void SearchDrift(Simulation&, Report& r) {
    const float     pull = std::getenv("LOCO_SEARCH_PULL") ? static_cast<float>(std::atof(std::getenv("LOCO_SEARCH_PULL"))) : -1.0f;
    const glm::vec3 start{-4.0f, 0.0f, 14.0f};
    const glm::vec3 outside{0.0f, 0.0f, 56.0f};  // past the yard's north wall: never found
    float           meanOn = -1.0f, meanOff = -1.0f, spotsOn = -1.0f, spotsOff = -1.0f;
    // 1. Seen standing in the yard, gone over the north wall: the sweep's middle goes after them,
    //    slower than a walk, and the searchers with it.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        if (pull >= 0.0f) squad.tuning.searchPull = pull;
        FanWatch     fw;
        Watch        w;
        glm::vec3    was{0.0f}, at20{0.0f};
        bool         have = false;
        float        fastest = 0.0f, nearSum = 0.0f;
        int          nearN = 0;
        RunAndHide(*sim, fw, w, start, start, 0.0f, outside, 60.0f, 0.0f, [&](float) {
            if (!squad.Searching()) return;
            const glm::vec3 c = squad.SearchCentre();
            if (have) fastest = std::max(fastest, glm::length(Flatten(c - was)) / kDt);
            was = c, have = true;
            if (squad.SearchTime() <= 20.0f) at20 = c;
            if (squad.SearchTime() < 35.0f) return;  // (late on, with the middle near them)
            float nearest = 1e9f;
            for (const Cop& cop : squad.Cops()) nearest = std::min(nearest, glm::length(Flatten(sim->GetCharacter(cop.character)->Position() - outside)));
            nearSum += nearest, ++nearN;
        });
        const glm::vec3 from = squad.LostFrom();
        const glm::vec3 way  = SafeNormalize(Flatten(outside - from), kFwd);
        meanOn               = nearN ? nearSum / static_cast<float>(nearN) : -1.0f;
        spotsOn              = fw.chosen ? fw.fromPlayer / static_cast<float>(fw.chosen) : -1.0f;
        r.True("drift: they searched", have);
        r.Min("drift: the sweep's middle went toward where they really are (1: straight at them)", glm::dot(SafeNormalize(Flatten(at20 - from), kFwd), way), 0.95f);
        r.Near("drift: ... this far in 20 s (0.8 m/s)", glm::length(Flatten(at20 - from)), 16.0f, 1.0f, "m");
        r.Max("drift: ... never faster than", fastest, 0.81f, "m/s");
        r.Max("drift: a spot chosen beyond the sweep's reach round its middle (m)", std::max(fw.beyond, 0.0f), 0.0f, "m");
    }
    // 2. The same with the drift off: the middle stays where they were lost.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.searchDrift = 0.0f;
        if (pull >= 0.0f) squad.tuning.searchPull = pull;
        FanWatch fw;
        Watch    w;
        float    nearSum = 0.0f, moved = 0.0f;
        int      nearN = 0;
        RunAndHide(*sim, fw, w, start, start, 0.0f, outside, 60.0f, 0.0f, [&](float) {
            if (!squad.Searching()) return;
            moved = std::max(moved, glm::length(Flatten(squad.SearchCentre() - squad.LostFrom())));
            if (squad.SearchTime() < 35.0f) return;
            float nearest = 1e9f;
            for (const Cop& cop : squad.Cops()) nearest = std::min(nearest, glm::length(Flatten(sim->GetCharacter(cop.character)->Position() - outside)));
            nearSum += nearest, ++nearN;
        });
        meanOff  = nearN ? nearSum / static_cast<float>(nearN) : -1.0f;
        spotsOff = fw.chosen ? fw.fromPlayer / static_cast<float>(fw.chosen) : -1.0f;
        r.Max("drift off: the sweep's middle moved", moved, 0.01f, "m");
        r.Info("drift on: the nearest searcher to where they really are, on average after 35 s", meanOn, "m");
        r.Info("drift off: ...", meanOff, "m");
        r.Info("drift on: the spots chosen, from where they really are, on average", spotsOn, "m");
        r.Info("drift off: ...", spotsOff, "m");
        // (Measured 22 m against 52 m late on, and 49 m against 67 m for the spots: a third of
        // that is left for where each search happens to go.)
        r.Max("drift on: late on, the nearest searcher nearer them than with it off (m, on less off)", meanOn - meanOff, -10.0f, "m");
        r.Max("drift on: the spots chosen nearer them than with it off (m, on less off)", spotsOn - spotsOff, -5.0f, "m");
    }
    // 3. A short lag: the middle is never further behind them than that.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        squad.tuning.searchLag = 10.0f;
        FanWatch fw;
        Watch    w;
        float    furthest = 0.0f;
        RunAndHide(*sim, fw, w, start, start, 0.0f, outside, 15.0f, 0.0f, [&](float) {
            if (squad.Searching()) furthest = std::max(furthest, glm::length(Flatten(sim->Player().Position() - squad.SearchCentre())));
        });
        r.Max("lag 10 m: the furthest the sweep's middle was behind them", furthest, 10.01f, "m");
    }
    // 4. A shot heard elsewhere mid-search: the search starts again from there.
    {
        auto sim = Make(r, "police");
        if (!sim) return;
        sim->Player().tuning.god = true;
        PoliceSquad& squad = *sim->Police();
        FanWatch        fw;
        Watch           w;
        const glm::vec3 heard{20.0f, 0.0f, 10.0f};
        bool            told = false, again = false;
        float           off = -1.0f;
        RunAndHide(*sim, fw, w, start, start, 0.0f, outside, 30.0f, 0.0f, [&](float) {
            if (!told && squad.Searching() && squad.SearchTime() > 10.0f) squad.Hear(heard), told = true;
            if (told && !again && !squad.Searching()) again = true;  // (heard: they know about where, for a moment)
            if (again && off < 0.0f && squad.Searching()) off = glm::length(Flatten(squad.SearchCentre() - heard));
        });
        r.True("heard mid-search: heard", told);
        r.Min("heard mid-search: searched again", off, 0.0f, "m");
        r.Max("heard mid-search: ... from where the shot was (m)", off, 1.0f, "m");
    }
}

}  // namespace

std::vector<kit::Scenario> PoliceScenarios() {
    return {
        {"police_nav", Nav},
        {"police_takes_cover", TakesCover},
        {"police_cover_poses", CoverPoses},
        {"police_eliminates", Eliminates},
        {"police_hunts", Hunts},
        {"police_adapts", Adapts},
        {"police_open_ground", OpenGround},
        {"police_alarm", Alarm},
        {"police_suppressed", Suppressed},
        {"police_high_ground", HighGround},
        {"police_losses", Losses},
        {"police_reinforce", Reinforce},
        {"police_moving_target", MovingTarget},
        {"police_soak", Soak},
        {"police_surrounds", Surrounds},
        {"police_covers_moves", CoversMoves},
        {"police_cuts_off", CutsOff},
        {"police_walls", Walls},
        {"police_moves", Moves},
        {"chase_runs_and_turns", ChaseRuns},
        {"chase_round_the_container", ChaseRound},
        {"chase_through_the_hut", ChaseHut},
        {"chase_hides_behind_cover", ChaseHides},
        {"chase_zigzag", ChaseZigzag},
        {"chase_runs_and_shoots", ChaseShoots},
        {"chase_dead_end", ChaseDeadEnd},
        {"police_fear", Fear},
        {"police_aim", Aim},
        {"police_steadies", Steadies},
        {"police_blind_fire", BlindFire},
        {"police_grenade", GrenadeFlight},
        {"police_drives", Drives},
        {"mind_persona", MindPersona},
        {"police_aimed_at", AimedAt},
        {"police_charged", Charged},
        {"police_dodges_car", DodgesCar},
        {"police_found", Found},
        {"police_mood_tactics", MoodTactics},
        {"police_falls_back", FallsBack},
        {"police_stand_off", StandOff},
        {"police_stand_off_ends", StandOffEnds},
        {"police_no_stand_off", NoStandOff},
        {"police_push_edges", PushEdges},
        {"police_fall_back_edges", FallBackEdges},
        {"police_stand_off_fire", StandOffFire},
        {"police_flanks_nav", FlanksNav},
        {"police_flanks", Flanks},
        {"police_file", FileAdvance},
        {"police_fan", FanOut},
        {"police_drift", SearchDrift},
        {"npc_reacts", NpcReacts},
        {"player_under_fire", PlayerUnderFire},
        {"dead_drop_items", DeadDropItems},
        {"police_cost", Cost},
    };
}
