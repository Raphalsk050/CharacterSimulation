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
 * No two are alike, and none is the same from one minute to the next. Each has its own nerve
 * (how much it takes to frighten it) and its own skill with a weapon, given when it is made;
 * and each has its fear, which is what is happening to it: a round past its head, a round in
 * it, a colleague going down beside it, a blast, the squad down to two. Fear ebbs when nothing
 * happens, faster behind cover. A frightened officer stays down longer and shows itself for
 * less, keeps further off, shoots worse, does not volunteer to go in after anyone, and fires
 * over its cover without looking rather than put its head up. A calm, bold one closes in.
 *
 * Nobody shoots like a machine. Where a round goes is the mark plus an error that is the hand's
 * own (its skill), and grows with everything that makes a hand worse: the distance, the mark
 * moving, the shooter moving, the weapon only just brought up, a string of shots without a
 * pause, being afraid, being hurt, not looking (fired blind over cover: four times as wide).
 * An officer knows how wide it is shooting: firing on the move at someone close and missing, it
 * slows to a stand for a moment to shoot straight, unless it is being shot at with cover a few
 * steps off, when it keeps running; missing from a stand, it takes longer over each shot.
 *
 * A grenade is run from: one that lies near it, or is on its way to land there, sends an officer
 * off at a run to somewhere out of its reach, behind something if there is anything.
 *
 * They are somebody, and they notice (sim/Mind.h). Besides its nerve and its hand each has a
 * temper and a discipline, and besides its fear an anger and the start a surprise gives. What
 * happens is felt by who it happens to: a round past the head frightens the timid and angers the
 * hot-tempered. And four things that nobody shoots at them are noticed all the same:
 *   - a weapon held on it: shown, the ones it frightens get down, or run for anything that hides
 *     them; the bold and the angry stand, and fire sooner. Held on the top of what it is behind,
 *     it does not come up into it (the bold do, after a moment);
 *   - someone running at it: all of them fire as they go, out to fifteen metres; the ones it
 *     frightens give ground facing them, the rest stand;
 *   - a car about to be where it stands: out of its way, sideways, at a run (a roll, with under
 *     a second to spare), whatever it was doing;
 *   - being found: behind what it took for cover with the player suddenly looking at it, or with
 *     no sight of them for a while and there they are, a few steps off. A moment in which it does
 *     nothing but turn (short for the drilled, long for the rest), and then, by who and how it
 *     is, at them where it stands, its first rounds wide, or away to somewhere else.
 * Anger does what fear does the other way about: less time down and more shown, nearer, faster
 * and wider with its fire, readier to go up.
 *
 * They drive. Someone who gets away in a car, or is a long way off, is not caught on foot: the
 * officers nearest the cars that stand about go to them, get in at the driver's door and go after.
 * A car is driven along a way found for something its width (a grid of its own, shut further from
 * every wall), steered at a point some metres along that way, slowed for the bend and for whatever
 * is ahead of its nose (a wall, another car, anybody on foot: nobody is run down), backed out when
 * it has got itself stuck. Near someone on foot, or beside a car that has stopped, it is stopped
 * and they get out and fight on their feet.
 *
 * It stands to shoot. Nobody fires on the run who does not have to: in the open it plants its
 * feet, fires, then shifts a few steps and plants again; on its way somewhere it fires only at
 * a player within a few steps of it. And it moves as a person does, not as a pointer is dragged:
 * what the mind asks for (a way to go, a gait, the weapon up or down) goes to the body through a
 * hand that does not jerk: the way turns at a body's rate, the gait is held for a moment before
 * it changes, a corner of a path is rounded, the weapon is not flicked up and down.
 *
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
 *
 * And the squad as a whole takes stock once a second, and is under one of four orders
 * (SquadOrder), which change what each officer does:
 *   - Normal: all of the above.
 *   - FallBack: a quarter of the squad has gone down within half a minute, or the player holds
 *     a weapon that kills several at once (a grenade launcher). Everyone keeps well off (the range
 *     each likes goes from fifteen metres to over thirty), and nobody goes up out of cover, closes
 *     in or goes in after them. For five seconds at least, and for as long as either holds.
 *   - Lull: for ten seconds nobody has had a clear sight of them (a head that bobs up over a wall
 *     is not one; the chest held in view for a moment is): a stand-off. Rounds at a head that drops
 *     again are rounds wasted: half the rate of fire. Fifteen seconds at most, then:
 *   - Escalate: the stand-off is broken. A third of the squad (those with the best sight of them)
 *     stays up and keeps their head down; the other two thirds go in, round the sides, to a few
 *     steps off. Over as soon as somebody has a clear sight of them, and after thirty seconds
 *     however it went.
 */

#include <memory>
#include <vector>

#include "character/Character.h"
#include "sim/Cover.h"
#include "sim/Mind.h"
#include "sim/Nav.h"
#include "vehicle/Vehicle.h"
#include "world/Props.h"

namespace loco {

class Car;

class Simulation;

bool CoverPosesDefault();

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
    float spotSight  = 22.0f;      // m: a spot of the sweep is looked at from no further
    float hurtBelow  = 0.45f;      // of its health: under this it is careful
    float closeFire  = 7.0f;       // m: nearer than this it fires on the move (it has to); further, it stands to shoot
    float closeHold  = 10.0f;      // m: nearer than this, with a sight of someone not shooting at it, it keeps the sight (no cover that gives it up)
    float arc        = 150.0f;     // degrees the squad stands round a player who stays
    float arcChasing = 250.0f;     // ... and round one who runs (its ends get ahead of them)
    float lead       = 1.6f;       // s ahead of a running player the squad plans for
    float leadCut    = 6.0f;       // ... and the ones who cut them off
    bool  holdFire   = false;      // (tests) officers do everything but shoot
    // What stands between the weapon and the mark is minded: no round is fired into a wall,
    // no weapon is held up at one, and a place with no line of fire is left. (Off: as it was
    // before this was written, for the tests to show what it is worth.)
    bool  mindWalls  = true;
    bool  feelFear      = true;   // (tests) off: every officer as calm as a post
    bool  fleeGrenades  = true;   // (tests) off: a grenade is nothing to them
    bool  blindFire     = true;   // (tests) off: nobody fires over cover without looking
    // At its cover point an officer puts its back to the wall as the player does (Character::
    // TakeCover: the cover clips, along the wall, out round its end or up over it to shoot). Off:
    // it stands or crouches behind it, facing it, as before. (LOCO_POLICE_COVER=0: off from the start.)
    bool  coverPoses    = CoverPosesDefault();
    bool  senses        = true;   // (tests) off: nobody notices a weapon on it, someone running at it, being found
    bool  dodgeCars     = true;   // (tests) off: nobody gets out of a car's way
    float blindWorse    = 6.0f;   // times as wide as an aimed shot, fired blind
    // The squad's orders (SquadOrder, above).
    bool  director      = true;   // (tests) off: the order is always Normal
    float lostShare     = 0.25f;  // of the squad down within `lostWithin`: it falls back
    float lostWithin    = 30.0f;  // s
    float fallBackMin   = 5.0f;   // s it falls back for at the least
    float fallBackRange = 32.0f;  // m from the player it likes to shoot from, falling back
    float clearSight    = 0.6f;   // s the player's chest is held in view for: a clear sight (less is a glimpse)
    float lullAfter     = 10.0f;  // s without a clear sight: a stand-off
    float lullFor       = 15.0f;  // s of it before the squad goes in
    float lullFire      = 0.5f;   // the rate of fire in a stand-off, of what it was
    float escalateFor   = 30.0f;  // s the push lasts at the most
    float nearRange     = 8.0f;   // m: where the ones who go in make for
    // Going round, not at them: a way to somewhere is found as if the floor along the line from the
    // officer to the player cost more to cross (up to `flankWeight` times its length more, out to
    // `flankRadius` from the line): it comes at them from the side. And where a colleague was shot
    // or got stuck on its way, the floor costs more for a while (a bad route, remembered).
    bool  flank        = true;    // (tests) off: the shortest way, whatever it crosses
    float flankRadius  = 20.0f;   // m
    float flankWeight  = 5.0f;
    float badRadius    = 5.0f;    // m round where a way went wrong
    float badWeight    = 2.0f;    // what it adds there, for each time it went wrong
    float badFade      = 0.02f;   // ... less a second
    float flankLonger  = 1.6f;    // a way round at most this many times the shortest (in a corner every way in crosses the line)
    float flankAfterChase = 3.0f; // s after a chase before the line counts again (a runner stopping to shoot runs on: chase_runs_and_shoots)
    // Searching in file: searchers near each other go in line behind a leader, each stepping where
    // it stepped, and the leader stops at a turn of its way it cannot see past, crouches and sweeps
    // round it with its weapon before it goes on. (Off, or files of one: each searches alone, and
    // goes round a turn as it comes to it.)
    int   fileSize     = 3;       // in a file at the most (1: each alone)
    float fileJoin     = 10.0f;   // m: a searcher this near a file's leader falls in behind it
    float fileGap      = 2.0f;    // m along the way from one to the next
    float fileLost     = 25.0f;   // m: one further than this from its leader leaves the file
    float fileWait     = 5.0f;    // s, in all, the leader stands for the one behind it to close up
    bool  clearCorners = true;    // (tests) off: every turn gone round as it comes
    float cornerDot    = 0.98f;   // a turn of the way sharper than this (the cosine of its angle) ...
    float cornerProbe  = 4.0f;    // ... with the way past it out of sight this far along: a blind corner
    float sweepTime    = 1.2f;    // s it sweeps round one (up to twice that, by its discipline)
    // The sweep's reach round where they were last seen narrows as it goes on: early they could
    // be anywhere they could have run to; the longer nobody turns up further out, the likelier
    // they are hiding near where they went. (Doc 09 3.4: 100 m to 15 m over 120 s.)
    float searchFar    = 100.0f;  // m at the start of a search ...
    float searchNear   = 15.0f;   // ... narrowing to this ...
    float searchNarrow = 120.0f;  // ... over this many s
    // The middle of the sweep does not stay where they were lost: it drifts the way they really
    // are, slower than a walk, and is never further behind them than a lag (doc 09 1.2: the
    // searchers stay near enough to matter without being told where the player is).
    float searchDrift  = 0.8f;    // m/s (0: it stays where they were lost)
    float searchLag    = 60.0f;   // m behind them at the most, on foot ...
    float searchLagCar = 30.0f;   // ... and in a car
    // A spot of the sweep is worth this much per m nearer its middle (against 1 per m nearer the
    // searcher). At 0.35 the drift did nothing: late in a search the nearest searcher was 64 m
    // from the player with it and 61 m without; at 0.7, 22 m against 52 (police_drift).
    float searchPull   = 0.7f;
    // The first look, from where they were lost: out ahead the way they were going, the searchers
    // fanned across it, each on a line of its own (the lines open from a point behind the place
    // they were lost, as if each fled from it). Off, or lost standing still: the nearest spots.
    bool  fan      = true;
    float fanAngle = 0.75f;       // rad either side of the way they were going
    float fanBack  = 6.0f;        // m behind where they were lost: the point the fan opens from
    float fanReach = 22.0f;       // m from where they were lost: how far out the first look goes
    float fanSpeed = 1.0f;        // m/s: slower than this when last seen, they were going nowhere
    float fanFor   = 15.0f;       // s into a search: a searcher that comes to choose later looks where it is
};

enum class SquadOrder { Normal, FallBack, Lull, Escalate };

struct Cop {
    enum class State { Idle, ToCover, Hide, Peek, Open, Advance, Chase, Search, Flee, Drive, Down };
    enum class Role { Base, Flank, Cut };  // the base of fire; an end of the arc; ahead of a running player
    Role      role = Role::Base;
    glm::vec3 sector{0.0f, 0.0f, 1.0f};  // its side of the player: the way from them to where it should be
    glm::vec3 focus{0.0f};               // where it takes the player to be (ahead of them, if they run)
    bool      block = false;             // sent ahead of a runner: `focus` is the way out it goes to shut
    float     cutFor = 0.0f;             // s it stays the one sent ahead (a part is not handed from one to another at every plan)
    float     retargetIn = 0.0f;         // s before the place it runs to may be moved again
    bool      longWay = false;           // the way it is on is long enough to run (a few steps are jogged, not sprinted)
    bool      flanked = false;           // ... and was found going round the line of fire (found again so, when it is stuck)
    int       flankRefused = 0;          // ways round found too long to be worth it (the shortest taken)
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
    float     chestFor = 0.0f;   // s it has had the chest in view without a break
    bool      suppress = false;  // the squad is going in (SquadOrder::Escalate) and this one stays up and keeps their head down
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
    // Who it is, and how it is.
    float nerve = 0.5f;      // 0 timid .. 1 bold: its own
    float skill = 0.5f;      // 0 a poor shot .. 1 a marksman: its own
    float fear  = 0.0f;      // 0 calm .. 1 beside itself: what is happening to it
    float fearHeld = 0.0f;   // ... as it was when it last chose where to be (a place is not changed for every flutter of it)
    float temper     = 0.5f; // 0 cool .. 1 hot: its own
    float discipline = 0.5f; // 0 does what it feels .. 1 does what it was taught: its own
    float anger = 0.0f, angerHeld = 0.0f;  // 0 cool .. 1 in a rage
    float startle = 0.0f;    // 1 at a surprise, gone in a second
    // What is happening to it that nobody shoots at it (sim/Mind.h).
    Stimulus stimulus    = Stimulus::None;  // the last thing that got to it
    float    stimulusAge = 1e9f;
    float    aimedFor = 0.0f;    // s the player's weapon has been on it
    float    coveredFor = 0.0f;  // s the player's weapon has been on the top of what it is behind
    float    chargedFor = 0.0f;  // s the player has been running at it
    float    closeFor   = 0.0f;  // s they have been all but on top of it while it gave ground
    float    reactIn = 0.0f;     // s before it does anything about a surprise
    float    foundIn = 0.0f;     // s before it can be surprised again
    float    pinned = 0.0f;      // s it goes for anything that hides it, at a run
    float    duckIn = 0.0f;      // s before a weapon held on it can put it down again
    float    keepDown = 0.0f;    // s it stays down for whoever calls it up: a round just went past its head
    float    dodgeFor = 0.0f, dodgeIn = 0.0f;  // s it is getting out of a car's way; s before it can again
    glm::vec3 dodgeDir{0.0f};
    bool     backing = false;
    int      founds = 0, dodges = 0, aimedDucks = 0, backedOff = 0, stoodGround = 0;
    // Its shooting.
    float sigma = 0.0f;      // rad: how wide of the mark it is shooting just now (one standard deviation)
    float heat  = 0.0f;      // shots just fired, cooling: a string of them walks off the mark
    float care  = 0.0f;      // 0..1: how much longer it takes over each shot (it has been missing)
    int   missed = 0;        // shots in a row that hurt nobody
    float sinceShot = 1e9f;  // s since its last shot
    bool  struck = false;    // its last round hurt the player
    float healthWas = -1.0f; // its own, a step ago
    float steadyFor = 0.0f;  // s it stands still to shoot straight (it was firing on the move, and wide)
    float steadyLen = 0.0f;  // ... of how long
    float haltIn    = 0.0f;  // s before it may halt on the way to shoot at someone running again
    int   halts     = 0;
    bool  blind = false;     // this stretch behind cover: firing over it without looking
    float blindFor = 0.0f;
    int   steadies = 0, blindShots = 0, aimedShots = 0, fled = 0, pushes = 0;
    bool  pushing = false;   // out from behind cover and up to a fair range, while nobody shoots at it
    // A car: the one it is going to, getting into, driving, getting out of (-1: none).
    int   car = -1;
    bool  leaving = false;      // told to get out
    float carFor = 0.0f;        // s since it set off for it
    float replanIn = 0.0f, stuckFor = 0.0f, reverseFor = 0.0f, reverseSteer = 0.0f, sinceStuck = 0.0f, stoppedFor = 0.0f;
    int   timesStuckDriving = 0;
    int   drives = 0;           // cars it has taken
    float driven = 0.0f;        // m at the wheel
    float fastest = 0.0f;       // m/s, the most it drove at
    // Running from a grenade.
    glm::vec3 fleeFrom{0.0f};
    float     fleeFor = 0.0f;
    // In the open: standing to shoot, or shifting to another spot.
    bool      plant = true;
    glm::vec3 shiftTo{0.0f};
    // The hand between the mind and the body (see above).
    int       gait = 1;           // 0 walk, 1 jog, 2 sprint: what it is going at
    float     gaitHold = 0.0f;    // s before the gait may change again
    float     moveYaw = 0.0f, moveMag = 0.0f;  // the way it is being sent, and how hard
    bool      aimOn = false;
    float     aimHold = 0.0f;     // s before the weapon may come up or go down again
    glm::vec3 aimAt{0.0f};        // the last point it aimed at
    bool  storm = false;     // going in after them (no place outside has a line of fire); until it has fired or is on them
    int   stormShots = 0;    // its shots when it set off
    int   storms = 0;        // times it went in
    int   heldShots = 0;     // shots not fired because something stood between the muzzle and the mark
    float alertedFor = 0.0f;
    float scatter = 0.01f;   // rad: how wide its weapon throws (a shotgun's pellets, a barrel's own spread)
    float reach   = 50.0f;   // m: it does not fire from further (a pistol is no rifle)
    // Searching in file (PoliceSquad::Files).
    int       file = -1;           // its file; -1: none
    int       rank = 0;            // 0: it leads; 1, 2: the first, the second behind
    bool      onTrail = false;     // (behind) it has come to the leader's footsteps, and steps where they are
    size_t    trailAt = 0;         // ... the one it is making for (counted from the file's first ever)
    float     rejoinIn = 0.0f;     // (behind, not yet on them) s before the way to its place is found again
    float     trailStill = 0.0f;   // ... s it has made no headway along them
    glm::vec3 cornerAt{1e9f};      // (leading) the turn of its way ahead it has judged ...
    bool      cornerBlind = false; // ... it cannot see past it: it stops at it and sweeps round it
    bool      cornerSwept = false; // ... and has
    float     sweepFor = 0.0f, sweepLen = 0.0f;  // s left of the sweep it is in, of how long
    float     sweepFrom = 0.0f, sweepTo = 0.0f;  // yaw: the way it came along; round past the way on (not wrapped)
    float     waited = 0.0f;       // (leading) s it has stood for the one behind it to close up
    int       cornersSwept = 0;    // blind corners it stopped at and swept round
    int       cornersSeen = 0;     // turns it could see past, gone round without stopping
    bool      fanPending = false;  // its first look of this search is to be out along the fan
    bool      fanning = false;     // on its way out along its line of the fan ...
    float     fanAngle = 0.0f;     // ... this far round from the way they were going (rad, + to their right)
    glm::vec3 fanGoal{0.0f};       // ... to this spot
    int       fans = 0;            // times it went out along the fan
    int       closeHolds = 0;      // times it kept a sight of someone a few steps off rather than take cover
};

class PoliceSquad {
   public:
    explicit PoliceSquad(Simulation& sim) : sim_(sim) {}
    // The floor and the cover of the simulation's level (again after the level changes).
    void Rebuild();
    // Makes an officer of a character already in the simulation.
    int  Add(int character, WeaponModel weapon = WeaponModel::None);
    // The officer that was this character is somebody new (the body was handed out again, the
    // character made anew): its own nerve, hand and temper, nothing of what the last one knew or did.
    void Renew(int character, WeaponModel weapon = WeaponModel::None);
    void Clear() { cops_.clear(), alerted_ = false, sinceSeen_ = 1e9f, order_ = SquadOrder::Normal, orderTime_ = 0.0f, clearAgo_ = 0.0f, chasedAt_ = -1e9f, fallen_.clear(), bad_.clear(), files_.clear(), fanTaken_.clear(), searchTime_ = 0.0f; }
    // Once a step, before the officers' inputs are asked for.
    void Update(float dt);
    // What the officer does this step.
    CharacterInput Input(int character, float dt);
    // A shot fired at `where` (the squad hears it), or anything else that gives a place away.
    void Hear(const glm::vec3& where);
    // A round the player fired, from there and that way: heard, and ducked from where it passes close.
    void ShotFired(const glm::vec3& from, const glm::vec3& dir);
    // Something burst there.
    void Blast(const glm::vec3& at, float radius);
    // A round fired by this one has hit the player.
    void Struck(int shooter);
    // Who an officer is, how it is, and which way the two push it (-1 away .. +1 at them).
    Persona Who(const Cop& cop) const;
    Mood    How(const Cop& cop) const;
    float   DriveOf(const Cop& cop) const { return loco::Drive(Who(cop), How(cop)); }
    // (Tests.) The squad is told where the player is and how they are going.
    void Know(const glm::vec3& at, const glm::vec3& going) { lastKnown_ = at, lastVel_ = going; }
    // This officer to that car: on foot to its driver's door, in, and after the player. False: it cannot.
    bool TakeCar(int cop, int car);
    // Where something a car's width can go.
    const NavGrid& CarNav() const { return carNav_; }
    // The pedals and the wheel that take this car towards a point at about a speed (m/s).
    static DriveInput SteerAt(const Car& car, const glm::vec3& aim, float speed);
    // The point `ahead` metres along a way, from where the car is.
    static glm::vec3 Along(const std::vector<glm::vec3>& path, size_t& leg, const glm::vec3& from, float ahead);
    // How wide of a mark that far off this officer shoots now (rad, one standard deviation).
    float Sigma(const Cop& cop, const Character& c, float dist, float settle, bool blind) const;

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
    float                    SinceChased() const { return clock_ - chasedAt_; }  // s since the player was last chased
    glm::vec3                Focus() const { return focus_; }       // where the squad takes them to be
    static const char*       Name(Cop::Role r);
    // The squad's order (see above), how long it has been under it, the times it has been given
    // each, and how long since anyone had a clear sight of the player.
    SquadOrder               Order() const { return order_; }
    float                    OrderTime() const { return orderTime_; }
    int                      Orders(SquadOrder o) const { return orders_[static_cast<int>(o)]; }
    float                    ClearAgo() const { return clearAgo_; }
    static const char*       Name(SquadOrder o);
    // The range this officer likes to shoot from now (m): its own state of mind, and the order.
    float                    Range(const Cop& cop, const Character& c) const;
    // Where ways went wrong lately (x, z, how many times, fading), and what a way from `from` costs
    // to cross for an officer going round the player's line of fire.
    const std::vector<glm::vec4>& BadRoutes() const { return bad_; }
    // A file of searchers: who is in it, the leader first, and where the leader has stepped since
    // it took the lead (a point every 0.4 m, the oldest first, after `gone` older ones let go).
    struct File {
        std::vector<int>       who;
        std::vector<glm::vec3> trail;
        size_t                 gone = 0;
        int                    leaders = 1;  // it lost its leader and the next took over: more than one
        int                    turns = 0;    // times it turned about (the way on went back past it: the last led)
    };
    const std::vector<File>& Files() const { return files_; }
    // The search: s since it began, how far round where they were last seen it reaches now,
    // where they were lost and the way they were going then (zero: standing, or not known), and
    // the point behind that place the fan opens from.
    float                    SearchTime() const { return searchTime_; }
    float                    SearchRadius() const;
    glm::vec3                LostFrom() const { return lostFrom_; }
    glm::vec3                LostDir() const { return lostDir_; }
    glm::vec3                FanFrom() const { return lostFrom_ - lostDir_ * tuning.fanBack; }
    glm::vec3                SearchCentre() const { return searchCentre_; }  // the middle of the sweep (see searchDrift)
    // Whether what is past a turn of a way (at `corner`, the way going on to `next`) is out of
    // sight from `eye`, at chest height: the way on, `cornerProbe` along it, and round further
    // the way it turns (along the face of what it turns round), as far as there is floor.
    bool                     Blind(const glm::vec3& eye, const glm::vec3& corner, const glm::vec3& next) const;
    // Where an officer sweeping round a blind corner has its weapon now.
    glm::vec3                SweepPoint(const Cop& cop, const Character& c) const;
    void                     BadRoute(const glm::vec3& at);
    PathCost                 FlankCost(const glm::vec3& from) const;
    // Where someone at `from`, going `going`, would run to keep away from the squad: the open way
    // that leaves the officers furthest off, without doubling back for nothing. (The tour and
    // the tests run the player by it.)
    glm::vec3                FleeFrom(const glm::vec3& from, const glm::vec3& going) const;
    // The ways out from there, the best first (what FleeFrom picks the first of): the squad asks
    // this of a runner too, and sends officers to stand in them.
    std::vector<glm::vec3>   Escapes(const glm::vec3& from, const glm::vec3& going, int count) const;

    bool                    Has(int character) const { return Find(character) != nullptr; }
    const std::vector<Cop>& Cops() const { return cops_; }
    std::vector<Cop>&       Edit() { return cops_; }  // (tests: an officer made bold, or frightened, by hand)
    const NavGrid&          Nav() const { return nav_; }
    const CoverMap&         Covers() const { return covers_; }
    bool                    Alerted() const { return alerted_; }
    float                   SinceSeen() const { return sinceSeen_; }
    glm::vec3               LastKnown() const { return lastKnown_; }
    float                   LastThinkMs() const { return thinkMs_; }  // the slowest officer's decision this step
    // Where the slowest decision this step went: ms finding ways (how many, and the most cells one
    // search looked at), ms choosing cover, ms choosing a place with a line of fire.
    struct ThinkCost {
        float ms = 0.0f, pathMs = 0.0f, coverMs = 0.0f, vantageMs = 0.0f;
        int   paths = 0, expanded = 0;
    };
    const ThinkCost&        SlowestThink() const { return slowest_; }
    static const char*      Name(Cop::State s);

    PoliceTuning tuning;

   private:
    const Cop* Find(int character) const;
    Cop*       Find(int character);
    Cop        Fresh(int character, WeaponModel weapon, size_t number);  // an officer as Add makes one; `number` picks who it is
    size_t     renewed_ = 0;
    float      Rand();                       // 0..1, its own sequence (the same run gives the same fight)
    float      Rand(float a, float b) { return a + (b - a) * Rand(); }
    void       Think(Cop& cop, Character& c);
    bool       ChooseCover(Cop& cop, const Character& c, bool mustSee, bool closer);
    bool       ChooseVantage(Cop& cop, const Character& c, glm::vec3& out);
    bool       ChooseSpot(Cop& cop, const Character& c);
    bool       FanSpot(Cop& cop, const Character& c);  // its line of the fan, and the spot out along it
    void       LookAtSpots(Cop& cop, const Character& c);
    void       KeepFiles();
    bool       TurnAbout(Cop& lead);
    void       LeaveFile(Cop& cop);
    void       FollowFile(Cop& cop, const Character& c, CharacterInput& in, float dt);
    void       Corner(Cop& cop, const Character& c, CharacterInput& in);
    void       Sweep(Cop& cop, const Character& c, CharacterInput& in, float dt);
    bool       Hurt(const Character& c) const;
    void       Plan();
    void       Direct();                     // the squad's order, once a second
    void       SetOrder(SquadOrder o);
    int        GunsUp(const Cop* but) const;   // officers showing themselves with a sight of the player
    void       CallCover(Cop& mover);
    bool       GoTo(Cop& cop, const Character& c, const glm::vec3& goal, bool flank = true);
    bool       Follow(Cop& cop, const Character& c, CharacterInput& in, bool sprint, float dt);
    void       Enter(Cop& cop, Cop::State state);
    void       Release(Cop& cop);
    bool       LaneClear(const Cop& cop, const glm::vec3& from, const glm::vec3& to) const;
    bool       MuzzleClear(const Character& c, const glm::vec3& at) const;
    void       Frighten(Cop& cop, float by);
    void       WatchGrenades();
    void       Feel(Cop& cop, Stimulus what, float strength = 1.0f);
    void       Sense(Cop& cop, Character& c, float dt);
    void       Mount(float dt);
    void       Ride(Cop& cop, Character& c, CharacterInput& in, float dt);
    void       Drive(Cop& cop, Character& c, Car& car, CharacterInput& in, float dt);
    bool       FleeFrom(Cop& cop, const Character& c, const glm::vec3& danger, float radius, float until);  // until: s to the burst
    void       Shoot(Cop& cop, Character& c, CharacterInput& in, float dt, float settle);
    void       HoldCover(const Character& c, const CoverPoint& p, CharacterInput& in) const;  // in the character's cover at the point
    glm::vec3  ThreatEye() const;

    Simulation&      sim_;
    NavGrid          nav_;
    NavGrid    carNav_;       // ... and where a car fits
    float      awayFor_ = 0.0f, mountIn_ = 0.0f;  // s the player has been getting away; s to the next look at the cars
    CoverMap         covers_;
    std::vector<Cop> cops_;
    bool             alerted_ = false;
    float            sinceSeen_ = 1e9f, sinceHeard_ = 1e9f;
    int              missedSince_ = 0;  // rounds the squad has fired since one last hit the player
    float            firedLately_ = 0.0f, struckLately_ = 0.0f;  // rounds fired and rounds that hit, fading over a quarter of a minute
    glm::vec3        lastKnown_{0.0f}, lastVel_{0.0f};
    uint32_t         seed_ = 0x51ed270bu;
    float            thinkMs_ = 0.0f;
    ThinkCost        thinking_, slowest_;  // the decision being made; the slowest this step
    float            standDown_ = 0.0f;
    std::vector<Spot> spots_;
    bool             searching_ = false;
    int              sweeps_ = 0;
    glm::vec3        focus_{0.0f};
    bool             chasing_ = false;
    float            planIn_ = 0.0f;
    SquadOrder         order_ = SquadOrder::Normal;
    float              orderTime_ = 0.0f, directIn_ = 0.0f, clock_ = 0.0f, clearAgo_ = 0.0f;
    float              chasedAt_ = -1e9f;       // clock_ when the player was last chased
    std::vector<float> fallen_;              // when officers went down (clock_), the last `lostWithin` s
    std::vector<glm::vec4> bad_;             // bad routes: x, z, times, (unused)
    std::vector<File>      files_;           // searching in file
    float                  searchTime_ = 0.0f;   // s since the search began
    glm::vec3              lostFrom_{0.0f}, lostDir_{0.0f};  // where they were lost, the way they were going
    glm::vec3              searchCentre_{0.0f};  // the middle of the sweep
    std::vector<float>     fanTaken_;            // the fan's lines taken (rad round from lostDir_)
    int                orders_[4] = {};
};

}  // namespace loco
