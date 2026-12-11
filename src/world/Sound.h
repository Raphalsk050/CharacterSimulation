#pragma once
/**
 * Sound - What is to be heard of the simulation, worked out without a loudspeaker.
 *
 * The simulation makes no noise and knows nothing of sound cards. This reads it, a step at a time,
 * and says what a listener at a place would hear: which sound (a Cue: a family of recordings, one
 * of which is played), where, how loud, at what pitch, how late and how dulled by the distance.
 * Whoever has a loudspeaker plays the list (app/Audio.cpp); the tests read it as it is.
 *
 * Where each sound comes from:
 *   feet       a foot coming down (the animation's own contact, the one the foot lock uses): a step
 *              of the kind the body is making (walk, run, sideways, backwards), louder the faster;
 *              pushing off for a jump; landing, by how fast; a hard stop or a turn on the spot (a
 *              scuff); hands on a ledge; a body going down
 *   weapons    each round: the shot itself and its tail (another tail from far off), the action
 *              working; the magazine out and in, the slide; an empty click; a weapon drawn
 *   rounds     what they hit (wall and the bits that fall from it, glass, a car, a body), and the
 *              ones that pass the listener close
 *   blasts     the bang, the noise after it and the body of it; from far off, only its rumble
 *   cars       each engine by its revs and the foot on the pedal, tyres that slide, knocks
 *
 * Distance does three things to a sound (Hear): it is quieter, by how loud a thing it is to begin
 * with (a step is gone at thirty metres, a shot is not at three hundred); its top end is lost in
 * the air; and it arrives late, at 343 m/s (a blast two hundred metres off is seen, then heard).
 *
 * The space does the rest (Space, Occlusion):
 *   the listener's space    26 rays from the ear find the walls, floor and ceiling round it: how
 *                           closed in it is, how big (the mean free way between its walls), and from
 *                           that, by Sabine (the openings taken as perfect absorbers), how long it
 *                           rings and how loud its reverberation is against the sound itself (the
 *                           room constant). A small room rings briefly and close; a hall long; the
 *                           open air hardly at all. The loudspeaker side plays that reverberation.
 *   a shot's tail           the recorded tails are a shot's echo off buildings in the open: played
 *                           as far as the shooter stands in the open (none in a room)
 *   walls between           a sound with a wall between it and the ear comes through dulled and
 *                           low, less so where it finds a way round (a ray past the wall's edge)
 */

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "core/Math.h"

namespace loco {

class Simulation;

enum class Cue : uint8_t {
    // Feet, hands, the body.
    StepWalk, StepRun, StepStrafe, StepBack, StepRunBack, Scuff, Pivot, Jump, Land, HandPlant, BodyFall, Cloth,
    // A round fired: the shot, its tail, the action.
    ShotPistol, ShotRifle, ShotShotgun, TailPistol, TailRifle, TailShotgun, TailFar, MechPistol, MechRifle, MechShotgun, LauncherThump,
    // Handling.
    DryFire, ClipOut, ClipIn, SlideRack, Draw,
    // What a round does where it ends, and as it passes.
    ImpactWall, ImpactDebris, ImpactGlass, GlassDebris, ImpactBody, ImpactHead, ImpactThud, Whiz, WhizFar,
    // Blasts.
    Boom, BlastNoise, BlastBody, BlastFar, Shrapnel, GrenadeBounce,
    // Made, not recorded (app/Audio.cpp): a car's body taking a knock.
    CarCrash,
    // Made too: water. Something going in (big: a body, a car; small: a brick, a crate), a round
    // going into it, legs wading through it, bubbles from what went under.
    SplashBig, SplashSmall, BulletPlip, Wade, Bubbles,
    Count
};

struct CueInfo {
    const char* folder;  // assets/sounds/<folder>/*.wav: the recordings of it, one of which is played
    float       ref;     // m at which it is at its full level: how loud a thing it is
    float       gain;    // its level against the others at that distance
    float       jitter;  // its pitch varies by this much either way, each time
};
const CueInfo& Info(Cue cue);

// What a foot comes down on. Concrete: the sneaker-on-concrete set each foot cue has (walk, run,
// sideways, backwards, scuff, jump, land); the others: the surface pack in assets/sounds/passos,
// one set of steps and one of scrapes each, played for every foot cue on that ground.
enum class Ground : uint8_t { Concrete, Asphalt, Tile, Wood, Metal, Grass, Dirt, Mud, Gravel, Sand, Carpet, Puddle, Snow, Leaves, Count };
constexpr int kGrounds = static_cast<int>(Ground::Count);

struct GroundInfo {
    const char* name;    // what it is called (tests, prints)
    const char* steps;   // the recordings of a foot coming down on it: "folder/name prefix", ';' between
    const char* scuffs;  // ... of a shoe scraping on it
    float       gain;    // its level against the concrete set's (the pack's files are not at one level)
    // Its steps picked by the user, file by file: every one plays, none left out as too short or
    // unlike the rest (app/Audio.cpp); still levelled to the set's middle and cut where they die.
    bool picked = false;
};
const GroundInfo& Info(Ground ground);
// The foot cues: what the ground under them changes.
bool IsFootCue(Cue cue);
// A finish of the level's boxes (world/Level.h Surface) as ground.
enum class Surface;
Ground GroundOf(Surface surface);
// A terrain layer (assets/nature.json ground.* role) as ground: by what its name says.
Ground GroundOfRole(const char* role);
// The ground a point on a height-map field or an island is (its paint, its layers). False: no
// such ground there (a box, a scene's mesh).
struct Level;
bool GroundOfTerrain(const Level& level, const glm::vec3& at, Ground& out);

// What distance does to a sound that is at its full level at `ref` metres.
struct Heard {
    float gain   = 1.0f;  // 0..1
    float cutoff = 0.0f;  // Hz above which the air has taken it (0: nothing lost)
    float delay  = 0.0f;  // s
};
Heard Hear(float dist, float ref);

struct Sound {
    Cue       cue = Cue::StepWalk;
    glm::vec3 pos{0.0f};
    float     gain   = 1.0f;  // of the cue's own level, before distance
    float     pitch  = 1.0f;
    float     delay  = 0.0f;  // s before it is heard (its own, not the distance's)
    int       who    = -1;    // the character it is of, or -1
    float     occluded = 0.0f;  // 0..1: walls between it and the ear (1: no way round them)
    Ground    ground   = Ground::Concrete;  // a foot cue's: what the foot is on
};

// The space round a point, read off the level with rays (SoundDirector::Space).
struct Acoustics {
    float closed = 0.0f;   // 0..1: the share of the ways out of it that a wall, floor or ceiling stops within 60 m
    float roof   = 0.0f;   // 0..1: ... of the ways up
    float open   = 1.0f;   // 0..1: the share of the level and upward ways that run 25 m or more: the open air a shot echoes in
    float size   = 60.0f;  // m: the mean free way between its walls
    float decay  = 0.1f;   // s: how long it rings (60 dB down)
    float wet    = 0.0f;   // 0..1: how loud its reverberation is against the sound
    float early  = 0.0f;   // s: the first reflection back
};
// What it does to the shot's recorded tail (an echo in the open), 0..1.
float TailIn(const Acoustics& at);
// What a wall between does to a sound: its level (x) and its top end (cutoff, Hz; 0: nothing lost).
float OccludedGain(float occluded);
float OccludedCutoff(float occluded);

struct EngineSound {
    int       car = -1;
    glm::vec3 pos{0.0f};
    float     rpm = 0.0f, throttle = 0.0f;
    float     skid = 0.0f;   // 0..1: how hard its tyres are sliding
    float     speed = 0.0f;  // m/s
    float     roll  = 0.0f;  // 0..1: how many of its wheels are on the ground
    uint8_t   kind  = 0;     // EngineKind (world/EngineSynth.h)
    bool      on = false;
};

class SoundDirector {
   public:
    void Reset();
    // What there is to hear of the step the simulation has just made, for a listener at `ear`.
    void Step(Simulation& sim, const glm::vec3& ear, float dt, std::vector<Sound>& out, std::vector<EngineSound>* engines = nullptr);
    // The listener's space, as last measured (eased from one place to the next).
    const Acoustics& Room() const { return room_; }
    // The space round `at` (26 rays against the level).
    static Acoustics Space(Simulation& sim, const glm::vec3& at);
    // Walls between `from` and the ear: 0 none, 1 no way round them (rays past their edges).
    static float Occlusion(Simulation& sim, const glm::vec3& from, const glm::vec3& ear);
    // What is under `at` (a foot): a box's finish, a terrain's painted layer there, an island's
    // sand, grass or road; a prop is wood, a car metal; shallow water a puddle.
    static Ground GroundUnder(Simulation& sim, const glm::vec3& at);

    // Counted since the last Reset (the tests).
    int steps = 0, shots = 0, impacts = 0, whizzes = 0, blasts = 0, landings = 0, falls = 0, handling = 0;
    int splashes = 0, wades = 0, bubbles = 0;  // the water's
    int stepsOn[kGrounds] = {};                // the steps, by what they came down on
    int stepsAtStrike = 0;                     // ... heard as the heel struck the ground
    float strikeLead = 0.0f;                   // s those came before the clip's flag said the foot was down, in all
    int   strikeLeads = 0;                     // ... how many of them the flag came after

   private:
    struct Body {
        bool  down[2]  = {true, true};
        float since[2] = {1.0f, 1.0f};
        // The heel striking (Step): each ankle's height over the feet last tick (m, -1 not yet), the
        // fastest it came down this swing (m/s), its height with the foot planted (m, learnt), the
        // lowest since its step was heard, and whether it has been this stance.
        float ankle[2] = {-1.0f, -1.0f};
        float drop[2]  = {0.0f, 0.0f};
        float rest[2]  = {-1.0f, -1.0f};
        float low[2]   = {0.0f, 0.0f};
        bool  heard[2] = {true, true};
        bool  atStrike[2] = {false, false};  // heard at the strike, the clip's flag not up yet
        int   state    = 0;
        float fallSpeed = 0.0f, speedWas = 0.0f, yawWas = 0.0f, scuffIn = 0.0f;
        bool  reloading = false, out = false, in = false, locked = false, dry = false, drawing = false, climbing = false;
        bool  landed = true;
        int   shotTick = -1;
        float stir = 0.0f, bubbleIn = 0.0f;  // s to the next stir of the water, the next bubbles
        bool  under = false;                 // the head under water
    };
    std::vector<Body> bodies_;
    std::vector<int>  crashSeen_;
    Acoustics         room_;
    bool              roomKnown_ = false;
    // The space round a shooter, by 2 m cell (the level's walls do not move).
    std::unordered_map<int64_t, Acoustics> spaces_;
    const Acoustics& SpaceAt(Simulation& sim, const glm::vec3& at);
    int               tick_ = 0;
    uint32_t          seed_ = 12345u;
    float             Rand();
};

}  // namespace loco
