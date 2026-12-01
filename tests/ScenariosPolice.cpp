// The police on foot (sim/Police.h, sim/Nav.h, sim/Cover.h), in the yard built for them
// (BuildPoliceLevel) and on bare ground. Nothing here draws.
//   smoke   police_nav            the floor's grid, ways across it, the places of cover
//   e2e     police_takes_cover    alerted, the squad gets behind things, apart, hidden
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

std::unique_ptr<Simulation> Make(Report& r, const char* level, bool flat = false) {
    auto        sim = std::make_unique<Simulation>();
    SimOptions  opt;
    std::string err;
    opt.level      = level;
    opt.flatLevel  = flat;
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
    int   stateTicks[9] = {};              // officer ticks in each state
    int   shotsIn[9] = {};                 // shots fired from each state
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
    std::vector<float>       health;       // each officer's, a tick ago
    std::vector<std::string> hurts;        // every time one lost some: when, who, how
    int   offFloor = 0;                    // an officer standing where nobody can stand
    int   coverTicks = 0, aliveTicks = 0;  // officers in or on the way to cover, of officers alive
    float nearestPair = 1e9f;              // the nearest two officers ever were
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
        if (start.empty()) {
            for (const Cop& cop : cops) start.push_back(sim.GetCharacter(cop.character)->Position());
            moved.assign(cops.size(), 0.0f);
        }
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
            // (Not the moment it comes up behind its own cover: the weapon is at the top of it then, on purpose.)
            if (c->Aiming() && c->State() == BodyState::Locomotion && !(cop.state == Cop::State::Peek && cop.stateTime < 1.0f)) {
                ++aimTicks;
                const glm::vec3 muzzle = c->Debug().muzzleWorld;
                if (!cop.sees && !CoverMap::Clear(muzzle, muzzle + SafeNormalize(c->Debug().muzzleDirWorld, c->Forward()) * 3.0f, sim.Physics())) ++aimAtWall;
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
                peekOwn += c->Metrics().coverRise ? 1 : 0;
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
                    nearestPair = std::min(nearestPair, glm::length(Flatten(c->Position() - o->Position())));
                }
            }
        }
        seeTicks += anySees ? 1 : 0;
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
    for (int k = 0; k < 9; ++k) {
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
    // Found, and no longer safe from harm: the room is no shelter.
    player.tuning.god = false;
    Watch fight;
    float died = -1.0f;
    for (int i = 0; i < 60 * 60 && died < 0.0f; ++i) {
        sim->Step(PlayerControls{}, kDt);
        fight.Step(*sim);
        if (!player.Alive()) died = fight.time;
    }
    r.Max("cornered in the back room, the player is dead after", died < 0.0f ? 999.0f : died, 60.0f, "s");
    CheckWalls(r, fight, "player in the back room");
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
        Watch w;
        float slowest = 0.0f;
        int   jumps = 0, answered = 0;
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
                slowest = std::max(slowest, squad.LastThinkMs());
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
        r.Max(label("an officer's slowest decision"), slowest, 4.0f, "ms");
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
        const glm::vec3 d = Flatten(to - p.Position());
        if (glm::length(d) < 0.5f) return c;
        yaw += std::clamp(WrapAngle(std::atan2(d.x, d.z) - yaw), -3.2f * kDt, 3.2f * kDt);
        sim.Camera().SetAngles(yaw, 0.05f);
        c.move   = {0.0f, 1.0f};
        c.sprint = true;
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
    r.Min("times one who set off called the hidden ones up to fire", static_cast<float>(calls), 3.0f);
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
                std::snprintf(part, sizeof part, " %c%c %5.1f %5.1f |", "BFC"[static_cast<int>(cop.role)], "itHPOACSD"[static_cast<int>(cop.state)], c->Position().x, c->Position().z);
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
        if (ahead && i > turnedAt + 240) facedAt = i, faced = way, turnedAt = i - 240 + 1;
        if (facedAt >= 0 && i == facedAt + 120) {
            if (glm::dot(way, faced) < -0.2f) ++turned, turnedAt = i;
            facedAt = -1;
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
}

}  // namespace

std::vector<kit::Scenario> PoliceScenarios() {
    return {
        {"police_nav", Nav},
        {"police_takes_cover", TakesCover},
        {"police_eliminates", Eliminates},
        {"police_hunts", Hunts},
        {"police_adapts", Adapts},
        {"police_open_ground", OpenGround},
        {"police_alarm", Alarm},
        {"police_suppressed", Suppressed},
        {"police_high_ground", HighGround},
        {"police_losses", Losses},
        {"police_moving_target", MovingTarget},
        {"police_soak", Soak},
        {"police_surrounds", Surrounds},
        {"police_covers_moves", CoversMoves},
        {"police_cuts_off", CutsOff},
        {"police_walls", Walls},
        {"police_cost", Cost},
    };
}
