#pragma once
/**
 * Police - Officers on foot who go after the player and try to bring them down.
 *
 * Each officer is a Character like any other, driven through the same CharacterInput the player
 * is: it walks, runs, crouches, aims and fires by the character's own rules (crouched behind
 * something low and told to aim, the character rises over it to shoot: nothing here moves a body
 * or a weapon by hand). What is here is the mind: what it knows, where it wants to be, and when
 * it shoots.
 *
 * What an officer knows is what it sees (a clear line from its eyes to the player, within its
 * range and, until the alarm is up, in front of it) and what it hears (shots). The squad shares
 * the last place the player was seen.
 *
 * What it does, as long as that place is fresh:
 *   - picks the best place of cover (sim/Cover.h) for where the danger is: hidden from it, with
 *     a line of fire, at a fair range, not somebody else's, and to one side of where the others
 *     are (the squad comes at the player from several sides);
 *   - gets there by the shortest open way (sim/Nav.h), firing on the move if the player is close;
 *   - then hides and shows itself by turns: hidden, it reloads; shown, it fires in short bursts,
 *     never through a colleague;
 *   - leaves a place that no longer hides it (the player has come round) or that it cannot see
 *     from, for a better one; with no cover to be had, it fights in the open, moving sideways.
 *   - with no cover that gives a line of fire, it goes to a place that does (a vantage), by
 *     the side the others are not on;
 *   - a round that passes close by its head puts it down behind what it has, or sends it looking
 *     for something to get behind; hurt badly, it stays hidden longer and keeps its distance.
 * Together (PoliceSquad::Plan, a few times a second):
 *   - the squad stands round the player in an arc, each officer with a side of its own (its
 *     sector): wide enough to come at them from two sides, never so wide that two officers face
 *     each other across the player. The middle of the arc is the base of fire, its two ends the
 *     flanks. Sides are dealt out in the order the officers already stand in, so nobody crosses
 *     a colleague's line to get to theirs;
 *   - a player who runs is led: the arc is laid round where they will be, it opens wider, and
 *     its ends (the officers nearest the way they run) go ahead of them to cut them off while
 *     the rest follow;
 *   - nobody moves in the player's sight without someone's weapon up: an officer who sets off
 *     calls the hidden ones up to fire, the one firing stays up while a colleague is in the
 *     open, and the squad closes in by turns, some moving while the others cover.
 * Once nobody has seen the player for a few seconds, the squad goes to where they were last
 * seen, each by a way of its own, and then sweeps the place: the floor is a field of spots to
 * look at, each crossed off once an officer has had a clear sight of it, and each officer goes
 * to the nearest one nobody has looked at or is going to. Whatever the place, there is nowhere
 * in it the sweep does not come to.
 */

#include <memory>
#include <vector>

#include "character/Character.h"
#include "sim/Cover.h"
#include "sim/Nav.h"
#include "world/Props.h"

namespace loco {

class Simulation;

struct PoliceTuning {
    float sightRange = 95.0f;      // m
    float hearRange  = 70.0f;      // m: a shot is heard this far
    float frontCos   = 0.2f;       // until alerted: seen only within this cosine of where it faces (about 78 degrees either side)
    float reaction   = 0.45f;      // s of seeing before the first shot
    float idealRange = 15.0f;      // m from the player it likes to shoot from
    float nearest    = 5.0f;       // m: no cover is taken nearer the player than this
    float furthest   = 42.0f;      // m: nor further
    float hideMin = 0.9f, hideMax = 2.2f;   // s hidden between showings
    float peekMin = 1.1f, peekMax = 2.2f;   // s shown
    float aimError   = 0.020f;     // rad (one standard deviation) at a player standing still
    float movingError = 0.022f;    // rad more for each 5 m/s the player moves at
    float lostAfter  = 3.5f;       // s with nobody seeing the player before the squad goes to look
    float searchFor  = 75.0f;      // s it searches before it stands down
    float duckWithin = 1.1f;       // m: a round passing this near its head sends it down
    float searchRadius = 75.0f;    // m round where they were last seen: the sweep goes no further
    float spotSight  = 22.0f;      // m: a spot of the sweep is looked at from no further
    float hurtBelow  = 0.45f;      // of its health: under this it is careful
    float closeFire  = 11.0f;      // m: nearer than this it fires on the move
    float arc        = 150.0f;     // degrees the squad stands round a player who stays
    float arcChasing = 250.0f;     // ... and round one who runs (its ends get ahead of them)
    float lead       = 1.6f;       // s ahead of a running player the squad plans for
    float leadCut    = 6.0f;       // ... and the ones who cut them off
    bool  holdFire   = false;      // (tests) officers do everything but shoot
    // What stands between the weapon and the mark is minded: no round is fired into a wall,
    // no weapon is held up at one, and a place with no line of fire is left. (Off: as it was
    // before this was written, for the tests to show what it is worth.)
    bool  mindWalls  = true;
};

struct Cop {
    enum class State { Idle, ToCover, Hide, Peek, Open, Advance, Chase, Search, Down };
    enum class Role { Base, Flank, Cut };  // the base of fire; an end of the arc; ahead of a running player
    Role      role = Role::Base;
    glm::vec3 sector{0.0f, 0.0f, 1.0f};  // its side of the player: the way from them to where it should be
    glm::vec3 focus{0.0f};               // where it takes the player to be (ahead of them, if they run)
    bool      block = false;             // sent ahead of a runner: `focus` is the way out it goes to shut
    int   character = -1;  // id of its Character in the simulation
    State state     = State::Idle;
    int   cover     = -1;  // index into CoverMap::Points; -1: none
    // The way it is walking, and how far along.
    std::vector<glm::vec3> path;
    size_t                 leg = 0;
    glm::vec3              goal{0.0f};
    // What it knows.
    bool      sees = false;
    bool      seesChest = false, seesHead = false;  // which of the two it has a clear line to
    float     seenFor = 0.0f, unseenFor = 1e9f;
    glm::vec3 lastSeen{0.0f};
    // Its clocks.
    float stateTime = 0.0f, timer = 0.0f, thinkIn = 0.0f, lookIn = 0.0f, fireIn = 0.0f, strafeIn = 0.0f, noiseIn = 0.0f;
    float strafe = 1.0f;
    int   burst  = 0;        // shots left in the burst
    int   blindPeeks = 0;    // showings in a row from which the player was not seen
    bool  stand = false;     // this showing: on its feet (crouched, the character did not rise over the cover by itself)
    glm::vec3 noise{0.0f}, noiseGoal{0.0f};  // m off the point aimed at
    // Getting stuck.
    glm::vec3 progressFrom{0.0f};
    float     progressIn = 0.0f;
    int       stuck = 0;
    int       shunned = -1;   // a place of cover it could not get to: not chosen again for a while
    int       spot = -1;      // the spot of the sweep it is going to look at; -1: none
    size_t    spotCursor = 0; // where its eyes are in the list of spots (a few looked at each time)
    float     shunFor = 0.0f;
    // What it has done (the tests read these).
    int   shots = 0, repaths = 0, coversTaken = 0, timesStuck = 0, ducks = 0, vantages = 0;
    int   coverCalls = 0;    // times it set off and called a hidden colleague up to fire
    int   coverHolds = 0;    // times it stayed up firing because a colleague was in the open
    float held = 0.0f;       // s this showing has been drawn out for that
    float walled = 0.0f;     // s it has had the player in sight and a wall in the way of its weapon
    float out = 0.0f;        // m further out past a high cover's end than usual (its corner was in the weapon's way)
    int   outAt = -1;        // ... at which place of cover
    bool  storm = false;     // going in after them (no place outside has a line of fire); until it has fired or is on them
    int   stormShots = 0;    // its shots when it set off
    int   storms = 0;        // times it went in
    int   heldShots = 0;     // shots not fired because something stood between the muzzle and the mark
    float alertedFor = 0.0f;
    float scatter = 0.01f;   // rad: how wide its weapon throws (a shotgun's pellets, a barrel's own spread)
    float reach   = 50.0f;   // m: it does not fire from further (a pistol is no rifle)
};

class PoliceSquad {
   public:
    explicit PoliceSquad(Simulation& sim) : sim_(sim) {}
    // The floor and the cover of the simulation's level (again after the level changes).
    void Rebuild();
    // Makes an officer of a character already in the simulation.
    int  Add(int character, WeaponModel weapon = WeaponModel::None);
    void Clear() { cops_.clear(), alerted_ = false, sinceSeen_ = 1e9f; }
    // Once a step, before the officers' inputs are asked for.
    void Update(float dt);
    // What the officer does this step.
    CharacterInput Input(int character, float dt);
    // A shot fired at `where` (the squad hears it), or anything else that gives a place away.
    void Hear(const glm::vec3& where);
    // A round the player fired, from there and that way: heard, and ducked from where it passes close.
    void ShotFired(const glm::vec3& from, const glm::vec3& dir);

    // A spot of the sweep: a place on the floor to have looked at.
    struct Spot {
        glm::vec3 pos{0.0f};
        bool      looked = false;
        int       taker  = -1;  // the officer (index) going to it
    };
    const std::vector<Spot>& Spots() const { return spots_; }
    int                      SpotsLeft() const;
    bool                     Searching() const { return searching_; }
    bool                     Chasing() const { return chasing_; }   // the player is running, and is led
    glm::vec3                Focus() const { return focus_; }       // where the squad takes them to be
    static const char*       Name(Cop::Role r);
    // Where someone at `from`, going `going`, would run to keep away from the squad: the open way
    // that leaves the officers furthest off, without doubling back for nothing. (The tour and
    // the tests run the player by it.)
    glm::vec3                FleeFrom(const glm::vec3& from, const glm::vec3& going) const;
    // The ways out from there, the best first (what FleeFrom picks the first of): the squad asks
    // this of a runner too, and sends officers to stand in them.
    std::vector<glm::vec3>   Escapes(const glm::vec3& from, const glm::vec3& going, int count) const;

    bool                    Has(int character) const { return Find(character) != nullptr; }
    const std::vector<Cop>& Cops() const { return cops_; }
    const NavGrid&          Nav() const { return nav_; }
    const CoverMap&         Covers() const { return covers_; }
    bool                    Alerted() const { return alerted_; }
    float                   SinceSeen() const { return sinceSeen_; }
    glm::vec3               LastKnown() const { return lastKnown_; }
    float                   LastThinkMs() const { return thinkMs_; }  // the slowest officer's decision this step
    static const char*      Name(Cop::State s);

    PoliceTuning tuning;

   private:
    const Cop* Find(int character) const;
    Cop*       Find(int character);
    float      Rand();                       // 0..1, its own sequence (the same run gives the same fight)
    float      Rand(float a, float b) { return a + (b - a) * Rand(); }
    void       Think(Cop& cop, Character& c);
    bool       ChooseCover(Cop& cop, const Character& c, bool mustSee, bool closer);
    bool       ChooseVantage(Cop& cop, const Character& c, glm::vec3& out);
    bool       ChooseSpot(Cop& cop, const Character& c);
    void       LookAtSpots(Cop& cop, const Character& c);
    bool       Hurt(const Character& c) const;
    void       Plan();
    int        GunsUp(const Cop* but) const;   // officers showing themselves with a sight of the player
    void       CallCover(Cop& mover);
    bool       GoTo(Cop& cop, const Character& c, const glm::vec3& goal);
    bool       Follow(Cop& cop, const Character& c, CharacterInput& in, bool sprint, float dt);
    void       Enter(Cop& cop, Cop::State state);
    void       Release(Cop& cop);
    bool       LaneClear(const Cop& cop, const glm::vec3& from, const glm::vec3& to) const;
    bool       MuzzleClear(const Character& c, const glm::vec3& mark) const;
    void       Shoot(Cop& cop, Character& c, CharacterInput& in, float dt, float settle);
    glm::vec3  ThreatEye() const;

    Simulation&      sim_;
    NavGrid          nav_;
    CoverMap         covers_;
    std::vector<Cop> cops_;
    bool             alerted_ = false;
    float            sinceSeen_ = 1e9f, sinceHeard_ = 1e9f;
    glm::vec3        lastKnown_{0.0f}, lastVel_{0.0f};
    uint32_t         seed_ = 0x51ed270bu;
    float            thinkMs_ = 0.0f;
    float            standDown_ = 0.0f;
    std::vector<Spot> spots_;
    bool             searching_ = false;
    int              sweeps_ = 0;
    glm::vec3        focus_{0.0f};
    bool             chasing_ = false;
    float            planIn_ = 0.0f;
};

}  // namespace loco
