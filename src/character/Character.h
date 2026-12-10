#pragma once
/**
 * Character - One animated, physical humanoid (the player and every NPC use the same class).
 *
 * Per tick:
 *   intent      CharacterInput (from the player or an AI) -> gait, stance, actions
 *   motion      desired velocity through a critically damped spring -> CharacterMover (capsule)
 *   animation   locomotion blend space (phase-synced) or an action/air clip, switched with
 *               inertialization; upper-body weapon/carry layers; additive hit reactions
 *   procedural  orientation warp, lean, aim IK, hand IK, foot placement + foot locking, look-at
 *   physics     ragdoll bodies follow the pose as hit volumes; on a hard hit they take over
 *
 * The class only depends on loco_core (no rendering): the e2e tests drive it headless.
 */

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "anim/AnimSet.h"
#include "anim/IK.h"
#include "anim/MotionMatcher.h"
#include "anim/PoseAudit.h"
#include "anim/PoseOps.h"
#include "anim/Traversal.h"
#include "physics/CharacterMover.h"
#include "character/ActiveBody.h"
#include "character/Sling.h"
#include "physics/Ragdoll.h"
#include "world/BagWear.h"
#include "world/Props.h"
#include "world/Weapons.h"

namespace loco {

struct CharacterInput {
    glm::vec3 move{0.0f};  // world-space direction, length 0..1
    bool      sprint = false, walk = false, crouch = false, aim = false, fire = false;
    bool      jump = false, interact = false, drop = false, throwItem = false, reload = false;  // edges
    int       equip = -1;                   // edge: 0 holster, 1 pistol, 2 rifle
    bool      vehicle = false;              // edge: get into the nearest car / get out of this one
    glm::vec3 aimDir{0.0f, 0.0f, 1.0f};     // view direction (world)
    glm::vec3 aimPoint{0.0f, 1.5f, 50.0f};  // world point under the crosshair
    glm::vec3 lookPoint{0.0f};              // optional point of interest for the head
    bool      hasLookPoint = false;
    // The weapon comes down from the aim now, not a moment after the last shot (someone getting
    // back down behind cover does not stay up to keep the sights on).
    bool      dropAim = false;
    // Crouched behind something and told to aim: the body stays down and the weapon is held up
    // over the top of it, at arm's length, to fire without showing a head. (Whoever does it is not
    // looking down the sights: where the rounds go is for the one who asks to make worse.)
    bool      blindFire = false;
    // Cover (CharacterCover.cpp). `cover`: an edge (the player's key) that puts the back to the wall
    // or low obstacle in reach, or takes it off again. `coverHold` (people driven by code): 1 be in
    // cover (taken at once if there is something in reach), 0 be out of it, -1 the edge decides.
    bool      cover     = false;
    int       coverHold = -1;
    glm::vec3 coverDir{0.0f};   // where to look for the wall (level; 0: the stick, else the view)
    glm::vec3 coverFace{0.0f};  // which way along it to look (level; 0: the stick, else the view)
    // Swimming (held, not edges): up towards the surface, down under it (from the surface: a dive).
    bool      swimUp = false, swimDown = false;
    // Something held that points where one looks (a torch): standing, the body comes round once
    // the view is 50 degrees off its facing, and goes on until it faces the view.
    bool      faceView = false;
};

struct HitInfo {
    int       part = -1;  // Ragdoll::Part
    glm::vec3 point{0.0f}, dir{0.0f, 0.0f, 1.0f};
    float     impulse = 0.0f, damage = 0.0f;
    bool      bullet = true;
    // The thing that hit is a body in the physics world and brings its momentum with it (a thrown
    // object about to land on a body that is, or now goes, physical): the impulse here is what to
    // expect, it is not added to the body a second time.
    bool      physical = false;
};

// A fist on its way during a punch's window (CharacterMelee.cpp): its knuckles' sphere from where
// it was last tick to where it is now. The world finds the head it meets, if any (only a head: a
// fist that meets a chest, an arm or nothing lands nothing).
struct MeleeStrike {
    int       striker = -1;
    glm::vec3 from{0.0f}, to{0.0f};
    float     radius  = 0.045f;
    int       move    = 0;  // which punch of the three
    float     impulse = 0.0f, damage = 0.0f;
};
struct MeleeResult {
    int       target = -1;    // the character struck, -1 none
    glm::vec3 point{0.0f};    // where the fist met the head's hitbox (world)
    float     depth  = 0.0f;  // m the fist's path went into the head's sphere at its closest
};

struct BulletShot {
    int       shooter = -1;
    glm::vec3 from{0.0f}, dir{0.0f, 0.0f, 1.0f};
    WeaponDef weapon;
};

// Something that leaves a weapon and falls: a spent case out of the port, or the empty magazine.
struct WeaponDrop {
    WeaponModel model  = WeaponModel::None;
    bool        casing = false;
    Xform       weapon;  // the weapon's frame (world) as it lets go
    glm::vec3   velocity{0.0f}, spin{0.0f};
};

class Car;
class Character;

// What a character needs from the world it lives in (implemented by Simulation).
class ICharacterHost {
   public:
    virtual ~ICharacterHost()                       = default;
    virtual PhysicsWorld&      Physics()            = 0;
    virtual std::vector<Prop>& Props()              = 0;
    virtual void               Fire(const BulletShot& shot) = 0;
    virtual void               Launch(const BulletShot&) {}  // a grenade, not a bullet (WeaponDef::launchSpeed)
    virtual void               Drop(const WeaponDrop&) {}
    // Cars (none by default, so a host without vehicles needs nothing).
    virtual int        CarCount() { return 0; }
    virtual Car*       GetCar(int) { return nullptr; }
    virtual Character* GetCharacter(int) { return nullptr; }
    // A punch's fist on its way: what it lands on (none by default).
    virtual MeleeResult Strike(const MeleeStrike&) { return {}; }
    // Something a mission may care about happened to a prop in this character's hands
    // ("wore", "looted", "dropped_bag", "drank").
    virtual void Note(int /*character*/, const char* /*what*/, int /*prop*/) {}
    // Water over the point (none by default): the surface's height over its x and z now, swell and
    // all, and the bottom under the point (the first ground, deck or car roof straight down from it).
    virtual bool WaterAt(const glm::vec3& /*from*/, float& /*surface*/, float& /*bottom*/) { return false; }
};

struct CharacterTuning {
    // Speeds (m/s)
    // The locomotion clips are placed at these speeds (BuildBlendSpaces), within a playback rate
    // of 0.85 to 1.2: keep them near what the clips do, or the steady gaits become blends. (Set for
    // the Epic locomotion: walk 1.94 m/s, relaxed run 3.64, sprint 6.79, strafing run 3.40, back 2.91.)
    float walkSpeed = 1.7f, jogSpeed = 3.2f, sprintSpeed = 6.0f, crouchSpeed = 0.85f, crouchRunSpeed = 2.25f, aimSpeed = 1.6f, aimJogSpeed = 3.0f, carrySpeed = 1.5f;
    // Response
    float accelHalflife = 0.17f, decelHalflife = 0.13f, turnHalflife = 0.11f, aimTurnHalflife = 0.06f;
    // Speeding up against the way the body faces (m/s^2, 0: no limit). Feet push off backwards
    // weakly: someone backing away who turns to run gets going only once turned round. (The
    // response spring alone would take a body from a backward step to a sprint at some 15 m/s^2.)
    float backPush = 0.0f;
    float jumpHeight = 1.05f, jumpDelay = 0.09f, airControl = 0.35f;
    float transitionHalflife = 0.09f;
    // Procedural layers
    bool  footIK = true, footLock = true, lookAt = true, lean = true, orientationWarp = true, aimIK = true, handIK = true, hitSprings = true;
    bool  traverse = true;  // jump in front of a wall climbs or vaults it (CharacterTraverse.cpp)
    // A turn about on the move (the stick swung 130 degrees or more) plays a turning clip, the
    // turn_* slots: the body slows, plants a foot and turns over it, as people do. The capsule goes
    // where the stick says meanwhile; the clip only poses the body. Off, or with no such clips, the
    // body swings round on the spring of turnHalflife.
    bool  turnClips = true;
    // ... the clip played at most this much faster than recorded to keep up with the capsule, and
    // the capsule brought round no quicker than that lets the clip go (TurnClip::accel times this;
    // the spring's own pace below it). The spring alone turns a sprint about at up to 36 m/s^2:
    // the sprinting clip played at 2.5 times to keep up put bones at 2000 rad/s^2, against 400-900
    // for every other turn.
    float turnWarpMax = 1.5f;
    // Motion matching (CharacterMatch.cpp): instead of the blend of walk, jog and sprint (and the
    // turning clips started as actions), the frame of any locomotion clip whose next second goes
    // where the capsule is about to go, from the pose playing now, is looked up and played. The
    // capsule still answers the stick on its spring; the clips only pose the body. Standing only
    // (crouched: the blend).
    bool  motionMatching = true;
    // Getting into cars and out of them with the pack's clips ("car_<kind>_..." in the animset);
    // off, or without the clips, the body is walked through it by IK as before.
    bool  carClips = true;
    float mmSearchEvery  = 0.1f;   // s between two searches (sooner when the stick swings)
    float mmBlend        = 0.1f;   // s: halflife of the inertialized switch to another frame
    // ... and to the idle: stopping from a jog the feet are a stride apart and the idle has them
    // together; at mmBlend the legs snapped in (1100 rad/s2 at every stop of a key tapped).
    float mmStopBlend    = 0.18f;
    float mmKeep         = 0.1f;   // the frame playing is left only for one this much nearer (scaled units)
    // A stop is played by the way left to where the capsule comes to rest (distance matching), at
    // no more than mmStopPace times the clip's own pace, the pace eased with this halflife (s).
    // (Swept 1.5 to 3 and 0.02 to 0.12 over twelve stops: planted feet slid 0.08 m on average
    // whatever the two; at 3 and 0.02 the ankles went at 551 m/s^2, here at 397, the blend's 410.)
    float mmStopPace = 2.5f, mmStopEase = 0.06f;
    float mmHold         = 0.2f;   // s a frame switched to is played at least (unless it runs out)
    // Matched and moving freely, the body faces the way the clip's root turns, pulled towards the
    // facing's spring (turnHalflife) with this halflife and never further from it than mmFacingMax
    // (degrees). The spring alone turns a sprint 90 degrees in a third of a second; no recorded turn
    // comes round that fast, and a search held to it found 180-degree jog turns for a 90-degree
    // sprint turn, three of them in half a second.
    float mmFacingHalflife = 0.2f, mmFacingMax = 75.0f;
    float mmTurnHalflife   = 0.11f;  // the facing's spring itself while matched (turnHalflife otherwise)
    // Matched, the body comes round as fast as a turning clip turns it, slower than the facing's
    // spring: speeding up against the way it faces (over a quarter turn from it) is held to this
    // (m/s^2), a little brake while it turns round, as backPush does. (Unheld, a sprint swung about
    // was running the new way at 3 m/s while the pivot still faced the old.)
    float mmBackPush = 6.0f;
    // A turning clip costs this much more than a gait (scaled units): it is played for a turn the
    // way ahead plainly asks for, not for a curve a bent gait runs as well.
    float mmTurnBias = 0.5f;
    // Of the same turn off either foot, the one whose feet are nearer is begun unless it costs this
    // much more over all (scaled units).
    float mmFootChoice = 0.5f;
    // ... and is looked at only when the way asked for is this far (degrees) from the way the body
    // faces: a key swapped, the stick swung. A camera going round, a stick swept to and fro, keeps
    // the way asked for within a few tens of degrees of the facing, and a gait bent runs that; the
    // first frames of a turn, which go on straight a while, matched it too, and were cut a moment
    // later for the next.
    float mmTurnAngle = 60.0f;
    // s: a turning clip left is not begun again within this, only played on from where it was left
    // (begun again and again, a turn's first steps stuttered while the camera went round).
    float mmReselect = 1.0f;
    // How much each feature counts: the trajectory's points, the way it faces at them, the feet's
    // places, the feet's speeds, the hips' speed. The pose counts little: the clips here seldom go
    // from one into another (no walk that speeds up into a jog), and with the pose weighed as much
    // as the way ahead a jog stayed on a walking turn's frames (feet 1.5 and 1.2 against 0.1 for the
    // way); the switch is inertialized, and within a clip the pose still picks the step.
    float mmWeights[MotionDatabase::kGroups] = {1.5f, 1.5f, 0.25f, 0.3f, 0.5f};
    // Fire pressed without aiming: the weapon comes up only to the hip (a rifle at the waist, a
    // pistol out in the gun hand alone), not to the eye, and the camera stays as it is. Off, a shot
    // raises it to the sights for a moment (characters that only fire aimed).
    bool  hipFire = true;
    float aimPoseAngle = 50.0f;  // degrees the "_aim_up" / "_aim_down" poses were made for, if they cannot be measured
    float leanAmount = 1.0f, pelvisHalflife = 0.07f, footLockMaxDist = 0.12f;  // (0.12: the user's pick, 2026-12-10)
    // Physical reactions
    float ragdollImpulse = 60.0f;  // N*s in one hit that knocks a character down
    float flinchScale = 1.0f, getUpDelay = 1.1f;
    // The muscles of the body once it is knocked off its animation (keeping its feet, falling,
    // getting up): each one's strongest pull, times this. 1 as tuned; less, it gives way sooner.
    float muscleStrength = 1.0f;
    // Bullets, for someone who is to be played: 0, every round that is not in the head takes the
    // body off its animation (it staggers, and often goes down); more than 0, a round is taken
    // standing (the flinch, the springs) and it is the rounds one after another that take it off
    // its feet: their impulses (N s) are added up, a leg's counting for more and an arm's for less,
    // the sum fading in about a second, and at this much the body goes physical.
    float bulletShock = 0.0f;
    // A push this strong (N s) makes the body stagger physically instead of flinching.
    float staggerImpulse = 28.0f;
    // N*s of an object flying in from which the body goes physical just before it lands, so that
    // the collision itself moves the body (mass, speed and where it lands all count). Lighter
    // things bounce off the animated body, which only flinches.
    float physicalImpulse = 9.0f;
    // Fallen this far (m) below the highest point of the jump or the edge stepped off, the body
    // takes over from the animation: it flails, braces for the ground and lands as it can. (The
    // capsule falls with a game gravity; the body starts at the speed real gravity gives for the
    // height, so that landings hurt by the height, not by the game's feel.)
    float bodyFallHeight = 1.8f;
    // ... or once it has fallen this far (m) with the ground under it that far below: the body then
    // has the rest of the drop to get its legs under it.
    float bodyFallCommit = 0.6f;
    float bodyFallRun    = 1.5f;  // m/s across the ground from which the drop is left to the animation until bodyFallHeight
    // Landing: no harm below fallHurtSpeed (m/s of the centre of mass: a drop of about 2.5 m),
    // death from fallDeathSpeed (about 9 m), the harm growing as the 1.5th power between them.
    float fallHurtSpeed = 7.0f, fallDeathSpeed = 13.0f;
    float maxHealth = 100.0f;
    // Fists (CharacterMelee.cpp): with nothing in the hands the fire button punches, three punches
    // one after another while it is pressed again in time. A punch lands only where the fist's
    // knuckles meet a head's hitbox; the body turns its punch to the nearest head within the cone
    // about the aim and the reach, else to the aim.
    bool  punches       = true;
    float punchCone     = 40.0f;  // degrees either side of the aim
    float punchReach    = 2.2f;   // m to a head
    float punchFist     = 0.045f; // m, the knuckles' sphere
    // Aimed at a head the punch is fitted to it as a person fits one: the step in is made longer or
    // shorter (the clip's own step times up to punchLungeMax), and the striking arm is bent towards
    // the head by up to punchAimMax m at the strike. A head further off than that is missed.
    float punchLungeMax = 1.15f;
    float punchAimMax   = 0.35f;
    bool  punchTurn     = true;   // the body turned so the fist meets the head (off: tests)
    float punchImpulse[3] = {12.0f, 14.0f, 32.0f};  // N s on the head (the third is past staggerImpulse: it staggers)
    float punchDamage[3]  = {8.0f, 8.0f, 15.0f};
    // Never dies: hits, falls and cars hurt and knock down as they do anyone, but the health stops
    // at kImmortalFloor, so the body always fights back and gets up; on its feet it heals.
    bool  immortal = false;
    // God mode (the player's, F3): nothing takes any health. The body is still pushed, thrown and
    // knocked down by what hits it; it is only never hurt.
    bool  god = false;
    // Endless rounds (the player's, F4): a shot takes nothing from the magazine, so it never runs
    // dry and never needs a reload.
    bool  endlessAmmo = false;
    // A launcher's round (grenade, the test gun's props) goes out straight along the aim, at the
    // weapon's speed: the arc is the shooter's to make, by tilting the weapon up. With this on
    // (NPCs) it is thrown up by as much as it takes to come down on what the crosshair is on.
    bool  lobAssist = false;
    float healRate = 25.0f, healDelay = 3.0f;  // hp/s, after s without a hit (immortal only)
    // Cover (CharacterCover.cpp): off, the cover key does nothing.
    bool  cover      = true;
    float coverReach = 1.6f;   // m from the body's axis to a face it takes cover at (the way asked; 1.1 any other way)
    float coverSpeed = 1.9f;   // m/s along the wall (the clips are played at the pace that goes with it)
    float coverStepOut = 0.45f;  // m past a high cover's end the body steps to aim round it
    // Ramps (CharacterSlope.cpp): the slope clips ("slope_walk_up", "slope_run_down" ...) laid over
    // the gait as much as the ground is steep, in step with it; and the way up taken slower, at
    // slopeUpPace of the level pace on a 30-degree ramp (the pack's ramp clips go at 0.55 of their
    // level walk and run), less on a gentler one. LOCO_SLOPE_ANIM=0 / LOCO_SLOPE_PACE=0 turn them off.
    bool  slopeClips = true, slopePace = true;
    float slopeUpPace = 0.55f;
    // Swimming (CharacterSwim.cpp). Where the water is deeper than swimDeep (m) the body swims, and
    // stands again where it is under swimStand. On top it floats with the head out, its feet's point
    // swimFloat under the surface, and goes at swimSlow (walking), swimSpeed or swimSprint; under,
    // at diveSpeed or diveSprint where the camera points, and up or down at swimVertical. A body all
    // under, with air in the chest, is a little lighter than the water: swimLift m/s^2 up, so that
    // let go of it comes up at some 0.35 m/s against the water's drag.
    bool  swimming   = true;
    float swimDeep   = 1.5f, swimStand = 1.35f, swimFloat = 1.30f;
    float swimSlow   = 1.1f, swimSpeed = 1.8f, swimSprint = 2.6f;
    float diveSpeed  = 1.5f, diveSprint = 2.3f, swimVertical = 1.4f;
    float swimLift   = 0.5f;
};

// Where a character is in the water (Character::Swim()).
struct SwimStatus {
    bool        on      = false;   // swimming (BodyState::Swim)
    bool        under   = false;   // under the surface (diving), else on top
    float       surface = 0.0f;    // the water's surface over the body (m, world)
    float       bottom  = 0.0f;    // the bottom under it
    float       depth   = 0.0f;    // m the feet's point is under the surface
    float       pitch   = 0.0f;    // rad the body is pitched (up +), as drawn
    glm::vec3   vel{0.0f};         // m/s it swims at (world)
    std::string clip;              // the clip playing
    float       time    = 0.0f;    // s since it began swimming
    int         entered = 0, left = 0, dives = 0, surfaced = 0;  // counts
    std::string why;               // why it last left the water, or did not go in
};

enum class BodyState { Locomotion, JumpStart, Air, Land, Action, Ragdoll, GetUp, Dead, Vehicle, Swim };
// In cover: getting there, still, moving along it, out round its end or up over it to aim.
enum class CoverPhase { None, Enter, Hold, Move, Peek };
const char* ToString(CoverPhase p);

// What a character would take cover at, found by Character::ProbeCover.
struct CoverWall {
    bool        found  = false;
    glm::vec3   point{0.0f};   // where the probe met the face (world, at the probe's height)
    glm::vec3   normal{0.0f};  // out of the face, level, unit
    float       dist   = 0.0f; // m from the body's axis to the face
    float       height = 0.0f; // m from the feet to its top (kCoverTall: at least that)
    int         body   = -1;
    const char* why    = "";   // why nothing was found
};

// Where a character is in cover (Character::Cover()).
struct CoverStatus {
    bool        on    = false;
    CoverPhase  phase = CoverPhase::None;
    bool        low   = false;   // crouched behind it (shorter than kCoverLowBelow)
    int         side  = 1;       // the way it looks along the wall: 0 left, 1 right (as seen facing the wall)
    float       height = 0.0f;   // m, top over the feet
    glm::vec3   normal{0.0f};    // out of the wall
    glm::vec3   wall{0.0f};      // a point on the face, at the feet
    float       edge[2] = {-1.0f, -1.0f};  // m along the wall from the body to its end, each way (-1: further than looked)
    bool        corner = false;  // at the end it looks towards
    bool        blind  = false;  // peeking blind (firing over without looking)
    float       phaseTime = 0.0f;
    float       gap = 0.0f;      // m between the back and the face (the pose's, measured)
    float       clipFor = 0.0f;  // s the clips playing now have played
    std::string clip;            // the clip playing (lower body)
    std::string why;             // why it was last refused or left
    int         taken = 0, refused = 0, left = 0, lost = 0;  // counts
};
// Where a character is in getting into, driving or leaving a car.
enum class CarPhase { None, Approach, OpenDoor, PullOut, GetIn, ShutIn, Seated, OpenOut, GetOut, ShutOut };
const char* ToString(CarPhase p);
enum class ActionKind { None, Pickup, Climb, Knockback, Interact, Vault, Turn, Punch };
const char* ToString(BodyState s);
const char* ToString(ActionKind a);

// Getting over or onto something (CharacterTraverse.cpp): what was found in front, which clip
// plays it and how it is bent to fit.
struct TraverseStatus {
    bool         active = false;
    TraverseKind kind   = TraverseKind::Mantle;
    std::string  slot;                       // the clip in use
    float        height = 0.0f;              // the real top above the feet, m
    float        dist   = 0.0f;              // feet to the front face, along the face's normal
    float        depth  = 0.0f;              // how far the top goes on behind the face (capped at 1.5)
    float        thick  = 0.0f;              // front to back face, for something thin
    float        behind = 0.0f;              // the floor behind a thin wall, relative to the feet
    float        residual = 0.0f;            // m the clip's start was off the real distance
    float        rate = 1.0f, tStart = 0.0f; // playback rate and the clip time it started at
    glm::vec3    edge{0.0f}, normal{0.0f};   // world: top of the face in front of the character, out of the face
    int          started = 0, refused = 0;   // counts
    std::string  why;                        // why the last request did not start one
    std::string  fit;                        // each clip of the kind, and why it did not fit (the last refusal)
    std::string  fitNear;                    // the same, over every try of one request, but where the distance was right
};

// Numbers that say whether the motion is believable. Collected every tick; the e2e tests
// assert on them and the debug UI plots them.
struct CharacterMetrics {
    float footSlide[2]   = {0.0f, 0.0f};  // m/s of a planted foot over the ground
    bool  footPlanted[2] = {false, false};  // the animation has this foot on the ground (footSlide is measured)
    float footError[2]   = {0.0f, 0.0f};  // m between the ankle and where the ground puts it (penetration < 0)
    float legStretch[2]  = {0.0f, 0.0f};  // IK target distance / leg length
    float poseSpeed      = 0.0f;          // fastest bone rotation this tick, rad/s
    float poseAccel      = 0.0f;          // largest change of bone angular velocity, rad/s^2 (pops show up here)
    float aimErrorDeg    = 0.0f;          // muzzle direction vs aim direction
    float speedError     = 0.0f;          // |animation speed - capsule speed|, m/s
    float upperLeak      = 0.0f;          // degrees the upper-body layers turned a leg bone (they must not)
    float handError[2]   = {0.0f, 0.0f};  // m between a hand and its IK target
    float headTilt       = 0.0f;          // head-up vs world-up, degrees
    // Weapon handling
    float gripError      = 0.0f;          // m between the weapon's grip and the right palm
    float weaponRollDeg  = 0.0f;          // sights tilted off vertical while aiming
    float stockGap       = 0.0f;          // rifle: m between the stock and the right shoulder while aiming
    float eyeOffSight    = -1.0f;         // m between the right eye and the sight line while aiming (< 0: not aiming)
    float cheekNeckDeg   = 0.0f;          // how far the neck bent to bring the eye down to the stock, degrees
    // A shouldered long gun's butt plate against the skin of the shoulder (m): half of it is at
    // least plateGap in front of the skin (< 0: in it), and no point of it is deeper than plateIn.
    // plateIn < -0.5: no skin behind it, or not aiming a long gun.
    float plateGap = 0.0f, plateIn = -1.0f;
    float aimMiss        = 0.0f;          // degrees between the barrel and the line to what it should cover
    float muzzleInWall   = 0.0f;          // m of barrel inside level geometry
    float wallBlock      = 0.0f;          // 0 free .. 1 weapon fully pulled in because of an obstacle
    // Aimed over something in front (a wall, a crate): its top (m, world; -1 none or too tall to
    // see), how far the weapon is lifted to clear it (m) and whether a crouch was stood up from.
    float coverTop = -1.0f, coverLift = 0.0f;
    bool  coverRise = false;
    float recoil         = 0.0f;          // current muzzle climb, radians
    float itemGap[2]     = {0.0f, 0.0f};  // m between a carried item and its hand
    float pelvisOffset   = 0.0f;
    float inertialEnergy = 0.0f;
    float carHandError   = 0.0f;          // m between the hand and the door handle while it holds it
    float carWheelError  = 0.0f;          // m between a hand and its place on the steering wheel
    float carSeatError   = 0.0f;          // m between the hips and the seat while seated
};

struct CharacterDebug {
    std::string                                 clipName;
    std::string                                 getUpClip;        // the get-up chosen last, and how near its
    float                                       getUpFit = -1.0f;  // first pose came to the body's (m, laid over it)
    std::vector<std::pair<std::string, float>> blend;  // clip name, weight
    float                                       phase = 0.0f, playRate = 1.0f, strideTime = 0.0f, warpDeg = 0.0f;
    float                                       contact[2] = {0.0f, 0.0f};
    bool                                        locked[2]  = {false, false};
    glm::vec3                                   footTarget[2]{}, footLockPos[2]{}, handTarget[2]{};
    glm::vec3                                   desiredVelocity{0.0f}, aimDirChar{0.0f, 0.0f, 1.0f}, muzzleWorld{0.0f}, muzzleDirWorld{0.0f, 0.0f, 1.0f};
    float                                       weaponAlpha = 0.0f, aimAlpha = 0.0f, carryAlpha = 0.0f, crouchAlpha = 0.0f, muscle = 0.0f;
    float                                       hipAlpha = 0.0f;  // up from the hip (fired without aiming)
    float                                       wallAhead = 0.0f, wallExt = 0.0f, wallFree = -1.0f, wallPull = 0.0f, wallLift = 0.0f;  // obstacle solve
    float                                       coverNeed = 0.0f, coverEyeOver = 0.0f, coverDist = -1.0f, coverEye = 0.0f;   // FindCover as aimed (eye: above the feet)
    float                                       coverLowNeed = 0.0f, coverLowEyeOver = 0.0f, coverLowDist = -1.0f;            // ... with the crouched eyes
    float                                       coverFaceTop = -1.0f, coverDeficit = 0.0f;                                     // the weapon's clearance over it
    float                                       coverNow = 0.0f, coverLowest = 0.0f, coverPalmY = 0.0f, coverTipY = 0.0f;      // m past the face, lowest point, as animated
    float                                       carriedLow = 0.0f; bool careful = false;                                       // the raise as it goes
    int                                         accelBone = -1;  // the bone with the largest poseAccel this tick
    mutable int                                 coverUnder = 0;  // FindFaceUnder: 1 nothing, 2 floor, 3 no top, 4 top out of sight, 5 a face (y of the line in coverUnderY)
    mutable float                               coverUnderY = 0.0f;
    float                                       strafeAlpha = 0.0f;
    float                                       drawTake = 0.0f, drawLeave = 0.0f;  // the hand's reach to the holster, as used
    // The rifle reach's way: where the pose had the palm and where on the way it was sent, from the
    // right shoulder in the trunk's frame (m); the arm's weight to it; which way off the line to
    // the hand the elbow was sent (the trunk's frame).
    glm::vec3                                   drawFrom{0.0f}, drawAt{0.0f}, drawPole{0.0f};
    float                                       drawArm = 0.0f;
    float                                       supportW = 0.0f, supportGap = 0.0f;  // the support hand's weight on the weapon; m from its place on it, as posed
    float                                       foreShare = 0.0f;                 // degrees the right forearm took of the hand's turn, last reach
    float                                       hipSweepT = -1.0f;  // s into the one-handed pistol sweep played (-1: none played)
    float                                       overShoulder = 0.0f, headPush = 0.0f, headWant = 0.0f, headGap = 0.0f;  // the rifle kept off the head: share, m pushed (wanted), m from the head
    int                                         switches = 0;  // locomotion clips replaced at once (lane, gear, reversed cycle), running count
    int                                         resteps = 0;   // corrective steps of a planted foot while moving, running count
    int                                         turns = 0;     // turning clips played on the move, running count
    // Where each foot is going to be put down (SetPlanFeet): the clips' foot at its next plant, carried
    // on with the body (world, ankle), and in how long (s; -1 none: standing, or no plant ahead).
    glm::vec3                                   footPlan[2]{};
    float                                       footPlanIn[2] = {-1.0f, -1.0f};
    float                                       footPlanStride = 0.0f;  // m the body goes in one gait cycle at this speed
    bool                                        gaitReversed = false;   // the gait cycle playing backwards (going against the facing)
    float                                       slopeGrade = 0.0f;      // the ramp's rise per metre the way it goes (eased; stairs: 0)
    float                                       slopeWeight = 0.0f;     // how much of the slope clips is laid over the gait this tick
    float                                       slopePace = 1.0f;       // the pace the way up is taken at, of the level one
    glm::vec3                                   hipWorld[2]{};          // the hip joints (world), for the reach a planted foot is held to
    // Punching (CharacterMelee.cpp).
    int                                         punchStep = -1;         // the punch playing (0..2), -1 none
    int                                         punchTarget = -1;       // whose head the punch was turned to (-1: the aim)
    int                                         punchLanded = -1;       // who this punch landed on (-1: not yet, or missed)
    float                                       punchDepth = 0.0f;      // at the landing: m the fist's path went into the head's sphere
    bool                                        punchLive = false;      // the fist is in its window: it can land now
    float                                       punchAim = 0.0f;        // m the striking arm is bent towards the head this tick
    float                                       punchLunge = 1.0f;      // the step in, times the clip's own
    glm::vec3                                   fistWorld{0.0f};        // the striking fist's knuckles (world)
    // Motion matching (tuning.motionMatching): what was asked for and what plays.
    struct Match {
        bool        on = false;                  // played this tick
        bool        standing = false;            // the stick let go and the capsule at rest: the idle, nothing looked for
        bool        stopping = false;            // a stop played by the way left to where the capsule rests
        bool        sideStep = false;            // keys swapped to and fro: side-stepping, the facing held
        std::string clip;                        // the clip playing
        float       time = 0.0f, rate = 1.0f;    // its time (s) and the pace it plays at
        int         entry = -1, frames = 0;      // which database entry; frames in the database
        float       cost = 0.0f, group[MotionDatabase::kGroups] = {};  // the playing frame against the last query
        float       best = 0.0f;                 // the nearest frame found by the last search
        float       bend = 0.0f;                 // rad/s the gait is bent round (MotionDatabase::Entry::bend)
        float       turnRate = 0.0f;             // rad/s the way asked for turns (the prediction keeps it turning)
        float       sinceSearch = 0.0f, sinceSwitch = 0.0f;
        int         searches = 0;
        // World: the query (the capsule's own prediction, 0.33 / 0.67 / 1 s ahead, and the way it
        // will face) and the playing frame's own trajectory over the same times; the capsule's
        // predicted path every twelfth of a second; the feet as the frame has them, and their speeds.
        glm::vec3   query[MotionDatabase::kTraj]{}, queryDir[MotionDatabase::kTraj]{};
        glm::vec3   playing[MotionDatabase::kTraj]{}, playingDir[MotionDatabase::kTraj]{};
        glm::vec3   path[12]{};
        glm::vec3   feet[2]{}, footVel[2]{};
        struct Switch {
            std::string clip;
            float       time = 0.0f, cost = 0.0f, was = 0.0f, at = 0.0f;  // clip time; new and old cost; when (s)
            bool        forced = false;                                    // the old clip ran out, or was not allowed
        };
        std::vector<Switch> history;  // the last switches, newest last
    } match;
};

class Character {
   public:
    // `like`: a character already made on the same skeleton and clips. What is read off the clips
    // for the body (the elbows' and knees' axes, the climbing moves) is the same for both and is
    // taken from it rather than worked out again (tens of milliseconds: a hitch for someone
    // brought into a running game).
    bool Init(int id, ICharacterHost* host, const Skeleton* sk, const AnimSet* anims, const glm::vec3& feet, float yaw, const Character* like = nullptr);
    void Shutdown();
    void Rebind();  // call after the AnimSet changed
    void SetIdleSlot(const std::string& slot) {  // which animset slot is this character's standing idle
        idleSlot_ = slot;
        if (anims_) Rebind();  // (before Init: Init does it)
    }

    void Update(const CharacterInput& in, float dt);
    void OnHit(const HitInfo& hit);
    void ForceRagdoll(const glm::vec3& impulse);
    // A shove on one part (a shoulder barge, a crate, a car's bumper at low speed): the body takes
    // it physically and tries to keep its feet.
    void Push(int part, const glm::vec3& impulse, const glm::vec3& point);
    // Punched in the head: the hit, then the reaction clip that goes with the blow's way.
    void OnPunched(const HitInfo& hit, int move);
    // What a punch has to meet (world): a capsule from the chin to the crown, fitted to the skin over
    // the head (Skeleton::BodySkin) and carried by the head bone as the pose has it now.
    bool HeadVolume(glm::vec3& a, glm::vec3& b, float& radius) const;
    // The knuckles of a fist (world).
    glm::vec3 FistWorld(Side s) const;
    // The punches as read off their clips (tests): the hand that strikes, the strike, its window
    // and the fist there (the clip's start frame, character space): `at` where it is, `step` the
    // root's way to it, `fist` the knuckles in the root's frame then, `way` the way they go then.
    struct PunchMove {
        const Clip* clip   = nullptr;
        int         hand   = kRight;
        float       strike = 0.0f, from = 0.0f, to = 0.0f;
        glm::vec3   at{0.0f}, step{0.0f}, fist{0.0f}, way{0.0f, 0.0f, 1.0f};
        std::vector<glm::vec3> track;  // the striking fist through the clip, in the root's frame at the time
        float                  trackDt = 0.0f;
    };
    const PunchMove& Punch(int step) const { return punchMoves_[std::clamp(step, 0, 2)]; }
    // The one punched (tests): the reaction clip i (0..2 the three blows from in front; 3 left, 4
    // right, 5 behind), when the blow lands in it and the way the head goes then (level, start frame).
    const Clip* PunchReaction(int i, float* at = nullptr, glm::vec3* way = nullptr) const {
        if (i < 0 || i >= kPunchHits) return nullptr;
        if (at) *at = punchHitAt_[i];
        if (way) *way = punchHitWay_[i];
        return punchHit_[i];
    }
    void Teleport(const glm::vec3& feet, float yaw);
    // Debug: play one clip on the whole body instead of the locomotion blend (null = off).
    // Debug: work out where the feet will be put down (CharacterDebug::footPlan). Costs some
    // samples of the blend every tick, so off unless it is being looked at.
    void SetPlanFeet(bool on) { planFeet_ = on; }
    // Debug: fill CharacterDebug::match with the world positions to draw (costs a few samples a tick).
    void SetMatchDebug(bool on) { mmDraw_ = on; }
    const MotionDatabase* Motion() const { return mmDb_.get(); }
    void SetPreview(const Clip* clip, float time) {
        previewClip_ = clip;
        previewTime_ = time;
    }

    // --- Output -------------------------------------------------------------------------
    int                       Id() const { return id_; }
    // Changes whenever the character was put somewhere by hand (spawn, teleport, seated at once):
    // what it did before does not compare with what it does after.
    // After the physics step: a body riding in a car goes where the car went this tick.
    void FollowCar();
    int                       Cut() const { return cut_; }
    Xform                     World() const { return carWorldOn_ ? carWorld_ : Xform{mover_.Feet() + kUp * visualOffsetY_, YawQuat(yaw_)}; }
    // Cars
    CarPhase                  VehiclePhase() const { return carPhase_; }
    int                       CarIndex() const { return car_; }
    int                       SeatIndex() const { return carSeat_; }
    bool                      InVehicle() const { return state_ == BodyState::Vehicle; }
    bool                      Driving() const;                 // seated at the wheel
    // Walk to the nearest usable door and get in. `only`: that car and no other, and to drive it
    // (nobody is pulled out of it).
    bool                      StartEnterCar(float reach = 7.0f, int only = -1);
    void                      EnterCarNow(int car, int seat);  // already seated (tests, people who start in a car)
    void                      EjectFromCar(const glm::vec3& impulse);  // thrown out, rag doll
    const Pose&               FinalPose() const { return pose_; }
    const std::vector<Xform>& Globals() const { return globals_; }  // character space
    const Skeleton&           Rig() const { return *sk_; }
    Xform                     BoneWorld(int bone) const { return World() * globals_[bone]; }
    const Skeleton&           Skel() const { return *sk_; }
    glm::vec3                 Position() const { return carWorldOn_ ? carWorld_.pos : mover_.Feet(); }
    glm::vec3                 Velocity() const { return mover_.Velocity(); }
    float                     Yaw() const { return yaw_; }
    glm::vec3                 Forward() const { return DirFromYaw(yaw_); }
    glm::vec3                 HeadWorld() const { return BoneWorld(sk_->Map().head).pos; }
    glm::vec3                 ChestWorld() const { return BoneWorld(sk_->Map().chest).pos; }
    glm::vec3                 PalmWorld(Side s) const { return HandGripWorld(s).pos; }
    BodyState                 State() const { return state_; }
    ActionKind                Action() const { return action_; }
    bool                      Alive() const { return health_ > 0.0f; }
    float                     Health() const { return health_; }
    void                      SetHealth(float h) { Hurt(health_ - h); }
    static constexpr float    kImmortalFloor = 1.0f;  // hp an immortal is never brought below
    float                     SinceHurt() const { return sinceHurt_; }  // s since health was last taken
    float                     Shock() const { return shock_; }          // N s of bullets taken lately (tuning.bulletShock)
    bool                      Crouched() const { return crouched_; }
    // The pack's clips getting into or out of a car: which kind ("" none: by IK), the hand working
    // the door and how much it is on it, the clip's mark by the door (car space).
    std::string               CarClipKind() const { return carClipsOn_ ? carClips_.kind : std::string(); }
    Side                      CarHand() const { return carHand_; }
    float                     CarHandOn() const { return handOnDoor_ * carHandReach_; }  // how much the hand holds the door handle (0..1)
    Xform                     CarStandMark() const { return carStand_; }
    float                     CarStepIn() const { return stepIn_; }
    glm::vec3                 CarStepFoot(int side) const { return stepFeet_[side]; }
    bool                      Aiming() const { return aimAlpha_ > 0.5f; }
    // A pull on the trigger now fires now: the weapon is up, on the line and free. (Otherwise a
    // pull is kept and the shot goes off when it can, wherever the weapon points by then.)
    bool                      ReadyToFire() const;
    WeaponKind                Equipped() const { return equipped_; }
    bool                      Drawing() const { return drawT_ >= 0.0f; }  // drawing or holstering right now
    // The long gun's sling: its swing on the back and its strap (Sling.h).
    const Sling&              GunSling() const { return sling_; }
    const Pendulum&           PistolHolster() const { return holster_; }
    // The share of a draw spent getting the hand to the weapon (the rest brings it up): less for a
    // rifle off the back, which has further to come round.
    float                     DrawSplit() const { return drawKind_ == WeaponKind::Rifle ? 0.45f : 0.5f; }
    int                       WeaponProp(WeaponKind k) const { return k == WeaponKind::Pistol ? pistolProp_ : k == WeaponKind::Rifle ? rifleProp_ : -1; }
    // What the hands hold: the two-hand load, else a hand's item, else the weapon out. -1: nothing.
    int HandProp() const {
        return twoHand_ >= 0 ? twoHand_ : item_[kRight] >= 0 ? item_[kRight] : item_[kLeft] >= 0 ? item_[kLeft] : equipped_ != WeaponKind::None ? WeaponProp(equipped_) : -1;
    }
    // Into a car's boot and out of it (Simulation::UseTrunk): let go of where it is, taken in hand.
    void LetGo(int prop) { ReleaseProp(prop, glm::vec3(0.0f), glm::vec3(0.0f)); }
    void TakeInHand(int prop) { GrabProp(prop); }
    int                       ItemInHand(Side s) const { return item_[s]; }
    int                       TwoHandItem() const { return twoHand_; }
    int                       Ammo() const;
    int                       Reserve() const;  // spare rounds for the weapon in hand
    WeaponModel               EquippedModel() const;
    bool                      Reloading() const { return reloadTime_ >= 0.0f; }
    // How far a reload has got, for whoever makes its noises: the old magazine out, the new one
    // in, the action let go. And an empty weapon's click.
    bool                      ReloadOut() const { return Reloading() && reloadRun_.out; }
    bool                      ReloadIn() const { return Reloading() && reloadRun_.in; }
    bool                      ReloadLocked() const { return Reloading() && reloadRun_.locked; }
    bool                      DryFiring() const { return dryTime_ >= 0.0f; }
    float                     ReloadProgress() const;  // 0..1 through the reload in hand (0 when none)
    float                     ReloadClipTime() const { return reloadTime_; }
    // The last reload (or the one going on): m between the new magazine in the palm and the well
    // as it seated (-1 not yet), and the most the drawn magazine was ever off the palm.
    float                     ReloadSeatGap() const { return (reloadRun_.prop >= 0 ? reloadRun_ : lastReload_).seatGap; }
    float                     ReloadSlip() const { return (reloadRun_.prop >= 0 ? reloadRun_ : lastReload_).slip; }
    float                     ReloadFollow() const { return ReloadHandFollow(); }  // s into the reload clip at its own pace (ReloadTimeline's clock), -1 when none
    bool                      Holds(int prop) const;
    // Straight onto the body, no reaching for it (the weapon menu): into its holster, or the hand.
    void                      TakeWeapon(int prop, bool equip);
    void                      EquipWeapon(WeaponKind kind) { Equip(kind); }
    // This prop (one of the character's weapons) has become another weapon: stop what was going on with it.
    void                      WeaponChanged(int prop);
    // Starts a reload of the weapon in hand if it can (not full, spare rounds, hands free).
    bool                      StartReload();
    int                       PickupCandidate() const { return FindPickup(); }  // prop "interact" would take, or -1
    // The reach for something to pick up, as it goes (for tests and the debug view).
    struct ReachState {
        int   prop = -1, hand = 0;
        bool  approach = false, grabbed = false;
        float t = 0.0f, weight = 0.0f, hold = 0.0f, lean = 0.0f, sink = 0.0f, shift = 0.0f, gap = 0.0f;
    };
    ReachState Reach() const { return {reachProp_, static_cast<int>(reachHand_), reachApproach_, reachGrabbed_, reachT_, reachWeight_, reachHold_, reachLean_, reachSink_, reachShift_, ReachGap()}; }
    // m from the hand (both hands, for a crate: the further) to where it takes hold of what it reaches for.
    float ReachGap() const;
    // Where the hand takes hold of a thing (a crate: the height its hands hold it at, between them).
    glm::vec3 ReachPointOf(const Prop& p) const;
    // The thing lying on top of another (-1: none).
    int OnTopOf(int prop) const;
    // Where the player looks from and along (the camera), and how far from the middle of the
    // picture a thing may be and still be what is looked at (the tangent of that angle: a share
    // of the screen). Of the things in reach, the one nearest the crosshair is the one "interact"
    // takes; with nothing there, the nearest in front of the body, as for someone with no camera.
    void                      SetView(const glm::vec3& from, const glm::vec3& along, float tanRadius) { viewFrom_ = from, viewAlong_ = along, viewTan_ = tanRadius; }
    // How far from the crosshair a point is, as the tangent of the angle (1e9: behind the camera, or no view).
    float                     OffCrosshair(const glm::vec3& point) const;
    float                     CrosshairRadius() const { return viewTan_; }
    // A hand reaches to a point in the world and touches it (a handle, a button): the reach of a
    // pick-up, with nothing taken. Refused (false) while the body cannot act or is reaching already.
    // TookTouch() is true once, when the hand got there.
    bool                      StartTouch(const glm::vec3& worldPoint);
    bool                      Touching() const { return reachTouch_; }
    bool                      TookTouch() {
        const bool t = touched_;
        touched_     = false;
        return t;
    }
    // A sip of the drink in a hand: the hand comes up to the mouth and goes back. -1: no drink held.
    int                       DrinkInHand() const;
    bool                      StartSip();
    bool                      Sipping() const { return sipT_ >= 0.0f; }
    int                       WornBag() const { return wornBag_; }  // the bag on the back (a prop), or -1
    void                      RefreshWornBag();  // the worn bag and strap laid again where the body is now (time stopped)
    // Put a bag on the back straight away (the Bag fit editor's button): false when it is no bag
    // or one is worn already.
    bool                      WearBag(int prop);
    // The trunk the worn bag is kept off, laid out for this body: capsules on its bones.
    struct BagRig {
        const Skeleton*          sk = nullptr;
        glm::vec3                half{0.0f};
        std::vector<BoneCapsule> body;
    };
    const BagRig&             BagLayout() const { return bagRig_; }
    // Where a bone takes the bind pose round it now (the world): a worn thing's frame.
    Xform                     WearFrame(WearBone bone) const;
    int                       WearBoneIndex(WearBone bone) const;
    // How a bag of this box is worn when nobody has set it by hand (CharacterBag.cpp).
    BagWear                   DefaultWear(const glm::vec3& half) const;
    const CharacterMetrics&   Metrics() const { return metrics_; }
    const CharacterDebug&     Debug() const { return debug_; }
    // Turning on the move (turn_* slots): what each clip does, read off its root and its steps.
    struct TurnClip {
        const Clip* clip      = nullptr;
        float       angle     = 0.0f;   // rad it turns in all (positive: left)
        float       from      = 0.0f;   // s: the turn begins (the body slows down or swings round)
        float       to        = 0.0f;   // s: ... and is done
        float       speedIn   = 0.0f;   // m/s it runs in at
        float       stride    = 0.0f;   // s per gait cycle of the run-in (0: no steps found)
        float       leftPlant = -1.0f;  // s: the run-in's last left plant before `from`
        float       family    = 0.0f;   // the gait it is in: 0 walking, 1 jogging, 1.5 running, 2 sprinting
        std::vector<glm::vec3> feet;    // the run-in, frame by frame up to `from`: left and right foot (pose space)
        std::vector<float> yaw;          // rad, per frame, unwrapped (a turn of 190 degrees is not one of -170)
        // Per frame, how far the root's velocity has gone from the run-in's to the run-out's (0 to 1,
        // never back): what the capsule's own is matched against (UpdateTurn).
        std::vector<float> prog;
        float       accel = 0.0f;  // m/s^2 the root's velocity comes round at through the turn (0: it ends standing)
        float       YawAt(float t) const;
    };
    const std::vector<TurnClip>& Turns() const { return turns_; }
    int                          TurnPlaying() const { return turn_; }  // the one playing (-1: none)
    CharacterMover&           Mover() { return mover_; }
    const CharacterMover&     Mover() const { return mover_; }
    const BlendSpace2D&       StandSpace() const { return standSpace_; }  // for the blend audit
    const BlendSpace2D&       CrouchSpace() const { return crouchSpace_; }
    Ragdoll&                  GetRagdoll() { return ragdoll_; }
    const Ragdoll&            GetRagdoll() const { return ragdoll_; }
    ActiveBody&               Body() { return body_; }
    const ActiveBody&         Body() const { return body_; }
    // Physics has the body and it is still on its feet (staggering, keeping its balance).
    bool                      Staggering() const { return state_ == BodyState::Ragdoll && body_.Mode() == BodyMode::Balance; }
    float                     ShotsFired() const { return static_cast<float>(shots_); }
    float                     RecoilPitch() const { return recoilAngle_; }  // radians, for the camera
    // How far off the crosshair a round may go now, radians: none standing still (a round goes
    // where the crosshair is), the weapon's own spread and more the faster the body moves. It
    // opens and closes over a moment; the crosshair is drawn as wide.
    float                     AimSpread() const { return aimSpread_; }
    const TraverseStatus&     Traversal() const { return travStatus_; }
    // The obstacle a character standing at `feet` facing `fwd` would meet, the way it would judge it
    // on a jump (no character needed: the level's climbable edges are surveyed with it). Returns the
    // TraverseKind, or -1 and why not; `height` is the top above the feet, `face` where it was met.
    static int ProbeEdge(PhysicsWorld& pw, const glm::vec3& feet, const glm::vec3& fwd, float* height = nullptr, glm::vec3* face = nullptr, std::string* why = nullptr);
    // The clips this character can climb and vault with, and what was read off each.
    struct TraverseMove {
        const Clip*  clip = nullptr;
        std::string  slot;
        TraverseClip info;
        int          gait = 0;  // 0 standing, 1 walking, 2 running
        Side         lead = kLeft;
        // Per clip frame: how far the body has risen in the clip. During the move it rides in the
        // character's root (so the capsule, the camera and everything else go up with the body)
        // and is taken out of the pose.
        std::vector<float> lift;
    };
    const std::vector<TraverseMove>& TraverseMoves() const { return travMoves_; }
    // The set's trav_ slots that could not be read as a move, and why (each is never played).
    const std::vector<std::pair<std::string, std::string>>& TraverseRejects() const { return travRejects_; }
    // Where a holstered weapon rides (the rifle on the back, the pistol on the thigh), in the world.
    Xform HolsterPlace(bool rifle) const { return HolsterWorld(rifle); }

    // Cover (CharacterCover.cpp). Lower than kCoverLeast hides nobody; under kCoverLowBelow one
    // crouches behind it and rises over it to aim; from there up one stands behind it and steps out
    // past its end. (The same heights as the police's cover map, sim/Cover.h.)
    static constexpr float kCoverLeast = 1.0f, kCoverLowBelow = 1.5f, kCoverTall = 3.0f;
    // The face a body standing at `feet` meets going `dir` within `reach` (m, from its axis): upright,
    // turned to it, as wide as a body, as tall as kCoverLeast. Not found: `why` says what was wrong.
    static CoverWall ProbeCover(const PhysicsWorld& pw, const glm::vec3& feet, const glm::vec3& dir, float reach);
    const CoverStatus& Cover() const { return cover_; }
    bool InCover() const { return cover_.on; }
    // Into cover at what is in reach the way `dir` asks (0: the view), as the cover key does. False,
    // and Cover().why says why, when nothing fits.
    bool TakeCover(const glm::vec3& dir, const glm::vec3& face = glm::vec3(0.0f));
    void LeaveCover(const char* why);
    // Swimming (CharacterSwim.cpp).
    const SwimStatus& Swim() const { return swim_; }
    bool              Swimming() const { return state_ == BodyState::Swim; }

    CharacterTuning tuning;

   private:
    // Intent / state
    void UpdateIntent(const CharacterInput& in, float dt);
    void UpdateMotion(const CharacterInput& in, float dt);
    void SetState(BodyState s);
    void StartAction(ActionKind kind, const Clip* clip, float halflife = -1.0f);
    void StartReach(int prop);
    void GrabProp(int prop);
    void ReleaseProp(int prop, const glm::vec3& velocity, const glm::vec3& spin);
    // Of a box turned `rot` (in the body's frame), held by the ends of its axis `across`: the way
    // round to carry it (upright, that axis square across the body), and its half sizes seen that
    // way round (across, up, out from the chest).
    static void CarryWayRound(const glm::quat& rot, const glm::vec3& half, int across, glm::quat& carry, glm::vec3& halfSeen);
    // ... its own axis that lies most across the body, and the way along its axis `across` that
    // points to the body's left (`halfAcross`: its half size along it).
    static int       AcrossAxis(const glm::quat& rot);
    static glm::vec3 BoxSide(const glm::quat& rot, const glm::vec3& half, int across, float& halfAcross);
    void DropSomething(bool throwIt, const CharacterInput& in);
    void Equip(WeaponKind kind);
    void EquipNow(WeaponKind kind);  // no draw motion (the hand is already on the weapon)
    void StartDraw();
    void FreeWeaponHand();
    const Clip* ReloadClip() const;  // for the weapon in hand
    Xform HolsterWorld(bool rifle) const;
    void TryFire(const CharacterInput& in, float dt);
    void EnterRagdoll(const HitInfo* hit, float severity = 1.0f);
    void UpdateRagdoll(float dt);
    void StartGetUp();
    // A get-up clip's first pose laid over the body as it lies: the turn about the vertical (yaw)
    // and the character's place on the ground (at) that bring its joints nearest the body's, by
    // least squares, the trunk counting more than the limbs. Returns how near they come (m, root
    // mean square). ChooseGetUp: the nearest clip so laid (back, front or the plain one).
    float       FitGetUp(const Clip& clip, float& yaw, glm::vec3& at) const;
    const Clip* ChooseGetUp(float& yaw, glm::vec3& at, float* fit = nullptr) const;
    bool        EndsCrouched(const Clip& clip) const;  // the head at its last frame lower than standing, as crouched
    void RecoverFromPhysics();  // the body kept its feet: the animation takes it back
    // The nearest place to `feet` where the capsule has room to stand, on the same ground and in
    // sight of `from` (the hips): where the animation takes the body back.
    glm::vec3 RoomToStand(const glm::vec3& feet, const glm::vec3& from) const;
    void HurtByLanding(float speed);  // downward m/s at touch-down
    bool LongDropBelow() const;       // falling, with the ground under the feet more than bodyFallHeight below the peak
    int  FindPickup() const;
    // Animation
    void BuildBlendSpaces();
    // Upper-body layers over a weapon hold (CharacterUpper.cpp): the hold itself, the sway of an
    // armed walk in step with the legs, and the aim offsets.
    void BuildArmedLayers();
    void SampleCarry(float speed, float dt, Pose& out);
    void MixSocket(const Clip* clip, float time, float weight);
    void ReadSupport(const Pose& hold);
    // Each finger of a hand closes (or opens) until it rests on the weapon, given in character space.
    void WrapFingers(Side side, const Xform& weapon, float weight, float dt);
    // The trigger finger: its pad inside the guard on the trigger's face (weapon in character space).
    void TriggerFinger(const Xform& weapon, const glm::vec3& trigger, float weight);
    void AimOffset(Pose& pose, float yaw, float pitch, bool hip = false) const;  // hip: the hip-fire hold's offsets
    void ApplySway(float weight, float dt);
    std::vector<int> UpperBones() const;  // spine, neck, arms (no fingers)
    void EvaluateBase(float dt, Pose& out);
    // The lower body turned to the way the legs go, the spine turned back (orientation warp, warp_).
    void WarpLowerBody(Pose& out);
    // Motion matching (CharacterMatch.cpp).
    float FitRate(const char* slot, std::initializer_list<float> targets) const;
    void  BuildMotionDatabase();
    // The locomotion pose this tick; false: not used (crouched, off), the blend plays.
    bool  EvaluateMatched(float dt, Pose& out, float speed, const glm::vec3& local);
    // Where the capsule will be `times` s from now and which way it will face (world), on its springs,
    // with the way asked for and the facing's goal turning on as they turn now (in order of time).
    void  PredictPath(int n, const float* times, glm::vec3* pos, float* yaw) const;
    void  PredictCapsule(float ahead, glm::vec3& pos, float& yaw) const { PredictPath(1, &ahead, &pos, &yaw); }
    glm::vec3 Heading() const;  // the way it goes (moving), else the way it faces
    // Where the capsule comes to rest with the stick let go (world), on its spring.
    glm::vec3 StopPoint() const;
    void EvaluateUpper(const CharacterInput& in, float dt, Pose& pose);
    void BuildSlopeClips();
    void ApplySlope(Pose& out);
    void BuildMeleeClips();
    bool CanPunch() const;
    void QueuePunch(const CharacterInput& in);
    void StartPunch(int step, const CharacterInput& in);
    void FitPunch(const PunchMove& pm, float t, const glm::vec3& head, float radius);
    bool UpdatePunch(const CharacterInput& in, float mag, float dt);  // true: the next punch started
    void PunchContact();
    void PunchAim(float dt);  // the striking arm bent towards the head (after the procedural layers)
    void ApplyProcedural(const CharacterInput& in, float dt);
    void JumpHandOver(float dt);
    void SolveFeet(float dt);
    void SolveHands(const CharacterInput& in, float dt);
    void UpdateAttachments(float dt);
    void SetupHolster();  // the pistol in its holster on the belt (Pendulum)
    void SetupSling();    // the long gun on its strap, for the body and the gun on it
    void SlingPhysics(bool on);  // the slung gun made a body of its own (down) or put back on the strap (up)
    void UpdateMetrics(float dt);
    // Weapon in the eye line and the shoulder (CharacterProcedural.cpp).
    glm::vec3 EyeChar() const;  // the right eye, character space
    // lineFrom(muzzle) is the direction the barrel must point from there (character space).
    void      HoldOnTarget(const std::function<glm::vec3(const glm::vec3&)>& lineFrom, const glm::vec3& muzzleNow, float weight);
    float     PlateToSkin(const WeaponLook& look, const glm::quat& rot, const glm::vec3& centre);
    int       PlateDepths(const WeaponLook& look, const glm::quat& rot, const glm::vec3& centre, float* in);
    static constexpr float kPlateMedianIn = 0.002f;  // m half the butt plate presses into the shoulder
    static constexpr float kPlateMostIn   = 0.012f;  // m no point of it further
    std::vector<glm::vec3> skinNow_;              // the shoulder's skin points at this tick (scratch)
    void      CheekToStock();
    // Cars (CharacterVehicle.cpp)
    CharacterInput ApproachCar(const CharacterInput& in, float dt);
    void           BeginCarSequence();
    void           UpdateVehicle(const CharacterInput& in, float dt);
    void           LeaveCar(bool keepMoving);
    void           SetCarPhase(CarPhase p);
    // Getting in and out with the pack's clips (animset "car_<kind>_<d|p>_<step>"), saved in the
    // car's own space: which kind fits the seat, and where its seat, door handle and the hands that
    // work the door are in that space.
    struct CarHandSweep {
        int       hand = 0;
        float     t0 = 0.0f, t1 = 0.0f;  // s into the clip the hand goes across the car
        glm::vec3 p0{0.0f}, p1{0.0f};    // where the hand is at both ends (clip space)
    };
    struct CarClipSet {
        std::string  kind;
        const Clip  *open = nullptr, *in = nullptr, *closeIn = nullptr, *sit = nullptr, *out = nullptr, *closeOut = nullptr;
        const Clip  *jumpOut = nullptr, *jack = nullptr, *jacked = nullptr, *steerL = nullptr, *steerR = nullptr;
        glm::vec3    seat{0.0f};       // the hips seated (the end of `in`), clip space
        float        inX = 0.0f;       // how far out the hips stand at the start of `in` (|x|, clip space)
        glm::vec3    openHips{0.0f};   // the hips at the start of `open` (clip space)
        float        outX = 0.0f;      // ... and at the end of `out`
        glm::vec3    sitHips{0.0f};    // the hips in `sit` (clip space)
        glm::vec3    outHips{0.0f};    // the hips at the start of `out` (clip space)
        CarHandSweep pull, shutIn, shutOut, push;  // the door pulled open, pulled shut from the seat, pushed shut from outside, shoved open getting out
        bool         Ok() const { return open && in && closeIn && sit && out && closeOut; }
    };
    bool         FindCarClips(const Car& car, int seat, CarClipSet& out);
    // The longest stretch of a clip over which a hand goes across the car (in, or out), of `onlyHand`
    // if given (-1: either), up to `until` s into it.
    CarHandSweep FindHandSweep(const Clip& c, bool inward, int onlyHand = -1, float until = 1e9f);
    int          SeatForDoor(const Car& car, int door) const;
    Xform        ClipGround(const Pose& pose);           // under the hips of a clip pose, facing as its chest does (clip space)
    // Clip space to car space: held on the door handle (0) or with `clipSeat` (the clip's hips) on the seat (1).
    Xform        CarClipAnchor(const Car& car, float seatWeight, const glm::vec3& clipSeat) const;
    // One tick of getting in or out with the clips: the pose, and the hand's work on the door. False:
    // the body is out of the car (on its feet again).
    bool         CarClipStep(Car& car, const CharacterInput& in, float dt, Pose& anim, glm::vec3& handGoal, float& handWant, bool& wheelHands);
    void         CarClipFeet(Car& car, float dt);
    // Climbing and vaulting (CharacterTraverse.cpp)
    struct ObstacleProbe;
    void  BuildTraverseMoves();
    void BuildTurns();
    // Every tick on the move: a sharp swing of the stick starts a turn (StartTurn).
    void TryTurn(const glm::vec3& desired, float mag, bool strafe, float dt);
    // Starts the turn that fits a swing of the stick to `desired` (m/s, world) best, if one does.
    bool StartTurn(const glm::vec3& desired);
    // While one plays: its root motion, the turn bent to where the stick points; false when it is over.
    bool UpdateTurn(const glm::vec3& desired, float mag, bool strafe, float dt);
    void EndTurn(float halflife);
    bool  ProbeObstacle(ObstacleProbe& out) const;
    static bool ProbeAt(PhysicsWorld& pw, int self, const glm::vec3& feet, const glm::vec3& fwd, ObstacleProbe& out);
    static int  Classify(const ObstacleProbe& o, const char** why);
    bool  TryTraverse(bool fromJump);
    void  UpdateTraverse(float dt);
    Xform TraverseRoot(float t) const;
    float TraverseLift(float t) const;
    void  EndTraverse();
    void  CancelTraverse();
    float TraverseHandTarget(Side s, glm::vec3& wristWorld) const;  // weight 0..1
    void  TraverseFeet();
    void TransitionNow(float halflife = -1.0f) { pendingTransition_ = halflife > 0.0f ? halflife : tuning.transitionHalflife; }
    Xform HandGripWorld(Side s) const;
    Xform WeaponWorld() const;

    int                id_   = -1, cut_ = 0;
    void               MarkCut();
    ICharacterHost*    host_ = nullptr;
    const Skeleton*    sk_   = nullptr;
    Sling              sling_;  // the long gun on its strap (mutable state: swing, strap)
    WeaponModel        slingModel_ = WeaponModel::None;  // the gun it was laid out for
    Pendulum           holster_;  // the pistol in its holster, swinging on the belt
    BagRig             bagRig_;
    Xform              bagFrameWas_;          // the trunk frame last tick (what the worn bag rides)
    bool               bagFrameSeen_ = false;
    float              bagOn_        = 0.0f;  // seconds since the bag was put on
    void               SetupBagRig(const glm::vec3& half);
    void               StepWornBag(float dt, const Xform& world);
    Xform              WearFrame(const Xform& world, WearBone bone) const;
    std::vector<se::RopeCapsule> BagBody(const Xform& world) const;  // the trunk's capsules now (the world)
    int                slingJoint_ = -1;  // while the body is down: the slung gun is a body of its own on a joint to the chest
    const AnimSet*     anims_ = nullptr;
    int                animVersion_ = -1;
    CharacterMover     mover_;
    Ragdoll            ragdoll_;
    ActiveBody         body_;

    // State
    BodyState  state_  = BodyState::Locomotion;
    ActionKind action_ = ActionKind::None;
    float      stateTime_ = 0.0f, health_ = 100.0f, sinceHurt_ = 1e6f;
    // Takes this much health (negative heals); an immortal stops at kImmortalFloor.
    void       Hurt(float amount);
    void       Heal(float dt);
    // visualOffsetY_: how far the body as drawn is from the capsule, up or down. The capsule goes up a
    // step in one tick (it is a collision shape: it is on the step or it is not); the body takes a
    // moment over it, as a body does, the leg reaching the step first (SolveFeet).
    float      yaw_ = 0.0f, yawVel_ = 0.0f, visualOffsetY_ = 0.0f, visualOffsetVel_ = 0.0f, lastFeetY_ = 0.0f;
    bool       lastOnFeet_ = false;
    bool       crouched_ = false, wantAim_ = false, wantHip_ = false, jumpQueued_ = false;
    bool       viewTurn_ = false;  // standing, coming round after the view (CharacterInput::faceView)
    glm::vec3  simVel_{0.0f}, simAcc_{0.0f};  // spring-smoothed desired velocity (world)
    glm::vec3  airVel_{0.0f};

    // Cars
    CarPhase carPhase_ = CarPhase::None;
    int      car_ = -1, carDoor_ = -1, carSeat_ = -1;
    float    carT_ = 0.0f, handOnDoor_ = 0.0f, wheelGrip_ = 0.0f;
    float    carHandReach_ = 1.0f;  // 0: the handle is out of the arm's reach
    Xform    carRoot_, carFrom_;   // the body's root in the car's space, now and at the start of the phase
    Xform    carWorld_;            // the same in the world (what World() returns while carWorldOn_)
    bool     carWorldOn_ = false;
    Side     carHand_    = kLeft;
    // The pack's clips for the seat being got into or out of (none: done by IK, the old way).
    CarClipSet carClips_;
    bool       carClipsOn_ = false;
    int        carClipsSeat_ = -1;       // the seat they were looked up for
    float      carSeatW_   = 0.0f;       // 0: the clip held on the door handle .. 1: on the seat
    Xform      carEase_;                 // what is left of a step from one mark onto the next (eased out)
    Xform      carPrevRoot_;             // the root as the last step ended
    bool       carEaseNew_ = false;      // a step just began: measure what is left of it
    float      carFloor_   = 0.0f;       // the clip's floor (car space)
    Xform      carStand_;                // the clip's mark by the door (car space)
    glm::vec3  carLock_[2]{};            // a foot planted on the ground while it gets in or out (car space)
    float      carLockW_[2] = {0.0f, 0.0f};

    // Clips in use
    const Clip* actionClip_ = nullptr;
    float       actionTime_ = 0.0f, actionRate_ = 1.0f;
    BlendSpace2D standSpace_, crouchSpace_;
    // Per WeaponKind, standing and crouched, walking forward / left / back / right: each bone's
    // turn away from its own average over the walk (empty clip: not there).
    Clip sway_[3][3][4];
    // Per WeaponKind, down / level / up by right / ahead / left: each bone's turn away from the
    // level-ahead pose, and the angles those poses point at (rad).
    struct AimGrid {
        std::vector<glm::quat> turn[3][3];
        float                  yaw[3]{}, pitch[3]{};
        bool                   ok = false;
    } aimGrid_[3], hipGrid_[3];  // (hipGrid_: the same about the hip-fire hold, the "_hip_ao_" slots)
    // A one-handed pistol hold swept from aiming high to aiming low over its frames ("pistol_hip",
    // "pistol_hip_crouch"): the weapon's pitch at each frame (rad; empty: no such clip, or one that
    // is not a sweep), and the frames between which it goes one way only.
    struct HipSweep {
        std::vector<float> pitch;
        int                lo = 0, hi = -1;
    } hipSweep_[2];
    float SweepTime(int which, float pitch) const;  // the time in that sweep that points at `pitch`
    glm::vec2 gaitVel_{0.0f};  // what the legs are playing: local (x, z), m/s
    float     swayAlpha_ = 0.0f, carryRun_ = 0.0f;
    float        builtFor_[7] = {};
    // Getting into a car and out of it: where each foot stands on the ground beside it (car space).
    glm::vec3    stepFeet_[2]{};
    float        stepIn_ = 0.0f;  // 0 standing outside .. 1 in the seat (for whoever checks it)  // the tuned speeds the blend spaces were laid out for
    std::vector<Xform> warpGlobals_;
    float        phase_ = 0.0f, idleTime_ = 0.0f, crouchAlpha_ = 0.0f, playRate_ = 1.0f, warp_ = 0.0f;
    float        crouchVel_ = 0.0f;  // how fast the crouch is going down or up (per s)
    bool         riseOffGround_ = false;  // standing up out of the crouch a get-up ended in
    int          stride_ = 0;  // gait cycles gone by (which stride of a many-stride clip plays)
    float        cycleTime_ = 0.0f;  // s a gait cycle takes as it is played now (0: standing)
    bool         reverse_ = false, wasMoving_ = false;
    // Out of a climb or a vault: the gait picks up where the clip left the feet (character space).
    bool         matchGait_ = false;
    glm::vec3    matchFeet_[2]{}, matchFootVel_[2]{};
    // ... and with the stick let go, the step in hand is finished before slowing down.
    float        followT_ = 0.0f;
    glm::vec3    followVel_{0.0f};
    bool         moveHeld_ = false;  // the stick or the keys pushed this tick
    bool         carried_  = false;  // carried on a step out of a climb this tick (followT_), the stick let go
    glm::vec3    ditherDir_{0.0f};   // the way last asked for; s since it last swapped about; quick swaps running
    float        ditherSince_ = 1e9f;
    int          ditherFast_  = 0;
    bool         mmDither_    = false;  // keys swapped to and fro: side-stepping, the facing held
    float        contact_[2] = {1.0f, 1.0f};

    // Upper body
    WeaponKind equipped_ = WeaponKind::None;
    int        pistolProp_ = -1, rifleProp_ = -1;
    int        item_[2] = {-1, -1};  // one-hand items per hand
    int        twoHand_ = -1;
    float      weaponAlpha_ = 0.0f, aimAlpha_ = 0.0f, carryAlpha_ = 0.0f, itemAlpha_[2] = {0.0f, 0.0f}, aimHold_ = 0.0f;
    float      hipHold_ = 0.0f, hipAlpha_ = 0.0f;  // fired without aiming: how long it stays up, and how far up it is
    // A pistol not being aimed rides in one hand by the side (1), the body moving as it does
    // empty-handed; aiming, firing or crouching brings it to the two-handed hold (0).
    float      pistolLow_     = 0.0f;
    // The gun arm as it would move with nothing raised (local, by bone index), and which bones
    // are that arm (fingers stay on the grip).
    std::vector<std::pair<int, glm::quat>> freeArm_;
    glm::vec3                              handWall_[2]{};  // how far each empty hand is held back out of a wall (character space, eased)
    std::vector<glm::quat>                 freeArmOff_, freeArmShown_;  // eased over a switch of clips: what is left to ease, what was shown
    float                                  freeArmHl_ = 0.1f;
    float      wrap_[2][5][3]{};    // how much more (or less) each finger joint bends to rest on the weapon
    glm::vec3  thumbWrap_[2]{};     // the same for the support thumb's two bones (axis * angle)
    float      supportW_ = 0.0f;    // how much the left hand is on the weapon this tick
    float      fireAnim_    = -1.0f;  // time into the firing clip (restarted by each shot)
    float      triggerPull_ = 0.0f;   // 0..1: how far the index has the trigger back
    float      gunPitch_ = 0.0f;    // the lasting pitch of an unaimed long gun, before levelling (rad)
    bool       gunPitchKnown_ = false;
    glm::quat  chestFix_      = kQuatIdentity;  // the lasting part of turning the chest back to the hold's
    bool       chestFixKnown_ = false;
    float      fireCooldown_ = 0.0f, recoilAngle_ = 0.0f, recoilVel_ = 0.0f, recoilBack_ = 0.0f, recoilBackVel_ = 0.0f;
    float      upperTime_ = 0.0f, throwTime_ = -1.0f, throwRelease_ = 0.5f, reloadTime_ = -1.0f;
    // The reload in hand (reloadTime_ is the clip's time, at its own pace): what has happened yet,
    // and where the magazines are held.
    struct ReloadRun {
        int       prop = -1;
        bool      out = false, dropped = false, grabbed = false, in = false, locked = false;
        Xform     newInPalm, oldInPalm;  // the weapon's frame in the left palm, for each magazine
        glm::vec3 palmPrev{0.0f}, palmVel{0.0f};
        float     seatGap = -1.0f;  // m between the magazine in the palm and its seat as it went in
        float     slip    = 0.0f;   // m the drawn magazine was ever off the palm holding it
    } reloadRun_, lastReload_;
    float      dryTime_      = -1.0f;  // the dry-fire clip (a pull on an empty weapon)
    float      reloadBlend_  = 0.0f;   // how much of the upper body the reload clip has this tick
    float      reloadSampleT_ = -1.0f; // the reload clip's time in the pose this tick
    Pose               reloadPose_;     // that sample, for the support hand (SolveHands)
    std::vector<Xform> reloadGlobals_;
    // How much the support hand works about the weapon in hand rather than where the clip has it
    // (0..1): while it pulls the old magazine, pushes the new one home and works the slide.
    float      ReloadHandFollow() const;
    float      slideCycle_   = -1.0f;  // s since the last shot: the slide (bolt) goes back and comes home
    float      autoReload_   = -1.0f;  // s until the reload that follows the last round
    void       UpdateWeaponAnim(float dt);  // the weapon's moving parts and the reload's magazines
    void       EndReload();  // the reload is over or was broken off
    const WeaponLook* LookInHand() const;
    int        shots_ = 0;
    bool       triggerHeld_ = false;
    Xform      gripInHand_[2];        // palm frame in hand-bone space
    glm::quat  weaponRotInHand_[3];   // per WeaponKind, calibrated from the aim clips
    // Each hold turns the gun in the hand its own way (Clip::socket): the aim clip's, and what
    // the clips playing now give, mixed as their poses are.
    glm::quat socketAds_[3]{kQuatIdentity, kQuatIdentity, kQuatIdentity};
    glm::quat socketNow_ = kQuatIdentity;
    float     CarriedLow() const { return equipped_ == WeaponKind::Pistol ? SmoothStep01(pistolLow_) : 0.0f; }
    glm::quat GunInHand() const;  // the weapon's frame in the right hand's, for the pose playing
    glm::vec3  fingerAxis_[2]{};      // character-space curl axis at bind
    BoneMask   maskUpper_, maskArm_[2], maskFull_;

    // Reach / pickup
    int       reachProp_ = -1;
    float     reachT_ = 0.0f, reachLow_ = 0.0f;
    Side      reachHand_ = kRight;
    bool      reachGrabbed_ = false;
    bool      rehomeFeet_ = false;  // after a reach: a foot left out front comes back under the body
    glm::vec3 reachPoint_{0.0f};
    bool      reachTouch_ = false, touched_ = false;  // reaching to touch a point, and the hand got there
    bool      Reaching() const { return reachProp_ >= 0 || reachTouch_; }
    float     sipT_ = -1.0f;  // 0..1 through a sip, -1 none
    Side      sipHand_ = kRight;
    bool      sipTaken_ = false;
    int       wornBag_ = -1;

    // Procedural state
    Inertializer inertial_;
    float        pendingTransition_ = 0.0f;
    Pose         pose_, prevPose_, prevPrevPose_, scratch_, scratch2_;
    Pose         carShown_, carShownPrev_;  // the last two poses drawn in a car, reaches and leans included
    int          carShownCount_ = 0;
    float        seatFeet_      = 0.0f;     // 0..1: how much the feet are on the car's floor
    std::vector<Xform> globals_, prevGlobals_;
    glm::vec3    leanAngles_{0.0f}, leanVel_{0.0f};
    float        pelvisOffset_ = 0.0f, pelvisVel_ = 0.0f;
    struct FootState {
        bool      locked = false;
        glm::vec3 lockPos{0.0f};
        float     lockYaw = 0.0f, blend = 0.0f;
        glm::vec3 offset{0.0f};      // world XZ offset from the animated foot (decays when free)
        float     yawOffset = 0.0f, ground = 0.0f;
        float     sinceLock = 1.0f;    // s since it was let go (the pull back to the animation eases in)
        bool      released = false;    // lock given up during the current contact
        glm::vec3 prevWorld{0.0f};
        float     groundY = 0.0f, groundVel = 0.0f;
        glm::vec3 lastAnkle{0.0f};     // where the ankle was a tick ago (world): which way the foot itself is going
        float     speed = 0.0f;        // m/s the animated ankle goes over the ground
        glm::vec3 normal{0.0f, 1.0f, 0.0f};
        // idle re-step
        bool      stepping = false, stepRelative = false;
        float     stepT = 0.0f;
        glm::vec3 stepFrom{0.0f}, stepTo{0.0f};
        float     stepYawFrom = 0.0f, stepYawTo = 0.0f;
    } foot_[2];
    glm::vec3 lookDir_{0.0f, 0.0f, 1.0f};
    float     lookWeight_ = 0.0f;
    // Hit reaction springs (character-space rotation offsets)
    glm::vec3 hitSpine_{0.0f}, hitSpineVel_{0.0f}, hitHead_{0.0f}, hitHeadVel_{0.0f}, hitArm_[2]{}, hitArmVel_[2]{}, hitHips_{0.0f}, hitHipsVel_{0.0f};
    const Clip* flinchClip_ = nullptr;
    float       flinchTime_ = -1.0f;
    // Ragdoll
    float ragdollTime_ = 0.0f, settleTime_ = 0.0f;
    // A dead hand going slack (RelaxFingers): the fingers' turns the moment it died.
    std::vector<glm::quat> slackFrom_;
    void                   RelaxFingers(float dt);
    float aimSpread_ = 0.0f;
    glm::vec3 viewFrom_{0.0f}, viewAlong_{0.0f, 0.0f, 1.0f};
    float     viewTan_ = 0.0f;  // 0: no view (not the player)
    bool  bodyAsleep_ = false;  // dead and at rest: the physics has put the body to sleep
    // Getting ready to get up (see ActiveBody::MatchPose): s spent at it (< 0: not yet), the first pose
    // of the get-up clip and the yaw it is turned by.
    float              riseTime_ = -1.0f, riseYaw_ = 0.0f;
    const Clip*        riseClip_ = nullptr;  // the get-up clip chosen for how the body lies
    std::vector<Xform> riseGlobals_;
    BodyMode lastBodyMode_ = BodyMode::Off;  // to see the body touch down after a long fall
    bool     airFall_      = false;           // airborne since the last touch: the next one is the landing
    float    airPeakY_     = 0.0f;           // highest the feet were in this jump or fall
    Pose  ragdollTarget_;
    std::vector<Xform> ragdollTargetGlobals_;

    // Calibration and small state
    glm::vec3 palmNormalLocal_[2]{};   // out-of-palm direction in the palm frame
    glm::vec3 supportInWeapon_[3]{};   // support-hand palm position in the weapon frame, per WeaponKind
    glm::quat supportRotInWeapon_[3]{};  // ... and how that hand is turned on it
    // The same, read off the hold playing this tick (a run carries the gun further along).
    glm::vec3 supportNow_{0.0f};
    glm::quat supportRotNow_ = kQuatIdentity;
    float     jumpTakeoff_ = 0.25f, landContact_ = 0.0f, reachDuration_ = 0.7f, reachWeight_ = 0.0f, footIKWeight_ = 0.0f;
    bool      fromJump_ = false, airLoop_ = false, shotQueued_ = false;
    // The push before a jump: the hips as shown (world): height, speed, speeding up (ticks seen).
    // Then the hand-over to the flight: the body as shown carried from where the push left it onto
    // the capsule's flight by an offset that fades (JumpHandOver).
    float     jumpHipsY_ = 0.0f, jumpHipsVy_ = 0.0f, jumpHipsAy_ = 0.0f;
    int       jumpHipsSeen_ = 0;
    bool      jumpHandOver_ = false;  // to be laid at the end of this tick's pose
    float     jumpOffT_ = -1.0f, jumpOff0_ = 0.0f, jumpOffV0_ = 0.0f, jumpOffA0_ = 0.0f;
    bool      blindFire_ = false;  // this tick's input asks for it (CharacterInput::blindFire)
    float     shock_ = 0.0f;       // bullets taken lately, N s (tuning.bulletShock)
    bool      jumpContact_[2] = {true, true};  // which feet were on the ground when the jump was asked for
    float     strafeAlpha_ = 0.0f;
    // Draw / holster: the hand goes to the holster and comes back with (or without) the weapon.
    WeaponKind  equipGoal_ = WeaponKind::None, drawKind_ = WeaponKind::None;
    float       drawT_ = -1.0f, drawDuration_ = 0.4f;
    bool        drawOut_ = true, drawSwapped_ = false;
    // How long the draw (or holster) has waited where the hand takes (or lets go of) the weapon for
    // the hand to get there, s.
    float       drawHold_ = 0.0f;
    float       drawHandW_ = 0.0f, holsterFrom_ = 0.0f;
    WeaponKind  drawHandKind_ = WeaponKind::None;
    // ... and the reach it took over from (another weapon's holster, or the same one again before
    // the hand had got back), fading as the new one comes in.
    float       drawLeaveW_ = 0.0f;
    WeaponKind  drawLeaveKind_ = WeaponKind::None;
    // The weights the two reaches are given: they follow the two above no faster than a hand
    // moves. drawRate_ is how far the reaches moved the palm per unit of weight last tick (m), and
    // drawOffsetPrev_ where they had it then (character space, from where the pose had it).
    // drawRateAhead_ is the same worked out from the rifle's path about where the weight is going
    // next (m per unit of weight; 0: none), and drawTurnAhead_ how fast the way the elbow is sent
    // turns about there (rad per unit of weight).
    float       drawTakeUse_ = 0.0f, drawLeaveUse_ = 0.0f, drawRate_ = 0.0f, drawRateAhead_ = 0.0f, drawTurnAhead_ = 0.0f;
    glm::vec3   drawOffsetPrev_{0.0f};
    // The rifle's gap to the head last tick (-1: none), and the push keeping it off the head (in
    // the head's frame).
    float       headGapPrev_ = -1.0f;
    glm::vec3   headPush_{0.0f};
    // A hand riding its forearm over the shoulder (SolveHands): each arm's blends kept the same way
    // round from tick to tick (per pass of the solve), and whether it ran this tick.
    TwoBoneKeep rideKeep_[2][2];
    bool        rideRan_[2] = {false, false};
    // ... how far the riding wrist's limits were open last tick, and the elbow's way out for the
    // rifle reach: each going on from there no faster than a hand and an arm turn
    // (`rideOpenWas_[s]` / `holsterPoleWas_` false: start afresh).
    float       rideOpen_[2] = {0.0f, 0.0f};
    float       rideTwist_[2] = {0.0f, 0.0f};  // radians the riding hand was wrung round on its forearm
    bool        rideOpenWas_[2] = {false, false};
    glm::vec3   holsterPole_{0.0f};
    bool        holsterPoleWas_ = false;
    float       drawAway_ = 0.0f;   // m the reaches to the holsters have the weapon hand off where the pose has it
    glm::vec3   pistolPole_{0.0f};  // ... and for the pistol's reach to the hip
    bool        pistolPoleWas_ = false;
    glm::quat   drawRoll_{1.0f, 0.0f, 0.0f, 0.0f};  // the weapon arm's upper arm last tick, in its parent
    bool        drawRollWas_ = false;
    // Obstacle in front of the muzzle: pull the weapon in.
    glm::vec3   lastAimPoint_{0.0f, 1.5f, 50.0f};
    float       prePelvis_ = 0.0f;
    glm::vec3   wallCorr_{0.0f}, wallRot_{0.0f};  // character space: palm offset, barrel swing (axis * angle)
    glm::vec3   wallRotVel_{0.0f};                // ... and the swing's rate (on a spring)
    glm::vec3   wallPush_{0.0f}, wallCorrVel_{0.0f};  // the palm offset bar the lift over a top, and its rate (on a spring)
    float       coverRaise_ = 0.0f, coverRaiseVel_ = 0.0f;  // m the weapon is lifted to pass over a top, and its rate
    float       coverLiftVel_ = 0.0f;
    bool        careful_ = false;                 // last tick the obstacle corrections were at work: the aim comes up slower
    float       wallBlock_ = 0.0f, aimReach_[3] = {0.6f, 0.6f, 0.9f};
    // Over the top. Aimed with something in the way that the eyes see over, the weapon is lifted
    // until its line clears the top (kCoverLift at most); crouched behind something only standing
    // clears, the body stands while it aims (coverRise_). Higher still, the weapon comes up to high
    // ready, muzzle up, and does not fire.
    struct CoverAhead {
        bool      wall = false, topKnown = false;
        float     top = 0.0f, need = 0.0f, eyeOver = 0.0f, dist = 0.0f;  // m: top (world y), lift to clear it, eye line above it, face from the body's axis
        glm::vec3 at{0.0f}, normal{0.0f};                                // where the line meets the face, and the face's normal (level)
        // Aimed over as it is (lifted if need be); `margin` > 0 lets a little more through.
        bool      Clears(float margin = 0.0f) const { return !wall || (topKnown && need <= kCoverLift + margin && eyeOver >= -0.02f - margin); }
    };
    // What the weapon held on the target meets, as if the eyes were `drop` lower: the line under it
    // (the hands round the grips) as far as the weapon reaches, and the rounds' line beyond. `level`:
    // the lines run level towards the target, not on the sight line; what is decided on them (aim
    // over or not, stand or not) must not follow the crosshair grazing the top up and down.
    CoverAhead  FindCover(const PropDef& def, float reach, float drop, bool level = false) const;
    // The face in front of the weapon at the height of its lowest point `y` (world), below the aim
    // (it is raised or lowered past it): none if there is none, or its top is out of the eyes' sight.
    CoverAhead  FindFaceUnder(float y) const;
    static constexpr float kCoverLift  = 0.16f;  // m the hold lifts a weapon at most
    static constexpr float kBlindLift  = 0.62f;  // ... held up over cover to fire blind: as far as crouched arms reach up
    static constexpr float kCoverClear = 0.05f;  // m the line passes over a top
    static constexpr float kFist       = 0.04f;  // m of closed hand under a grip
    float       coverLift_ = 0.0f;
    bool        coverRise_ = false;
    float       eyeH_[2]   = {1.56f, 1.11f};  // eyes above the feet aiming, standing / crouched (measured as it goes)
    // The face of what is aimed over this tick (valid: the eyes see over it), for the weapon's own
    // clearance: the part of the weapon past it goes up over its top.
    struct {
        bool      valid = false;
        glm::vec3 point{0.0f}, normal{0.0f};
        float     top = 0.0f;
    } coverFace_;
    glm::vec3   prevPalmW_{0.0f}, prevTipW_{0.0f};  // the weapon as posed last tick (world), before the obstacle correction
    bool        prevWeaponKnown_ = false;
    bool        tallAhead_       = false;  // last tick: a face in front of the weapon too tall to aim over
    // The gun's own weight: how far it is left behind the body (character space, metres) and how
    // far round (radians) when the body sets off, stops or turns. `gunFree_`: how much of it the
    // hold lets through (none when aiming).
    glm::vec3   gunLag_{0.0f}, gunLagVel_{0.0f}, gunCarrierVel_{0.0f};
    float       gunTwist_ = 0.0f, gunTwistVel_ = 0.0f, gunCarrierYaw_ = 0.0f, gunFree_ = 0.0f;
    bool        gripPosed_[3]{};  // the hold clips already close the fingers around this weapon
    float       shouldered_ = 0.0f;  // how far the stock is in the shoulder this tick (0..1)
    float       holdHip_    = 0.0f;  // of the weapon laid on the line this tick, the share held from the hip (HoldOnTarget)
    glm::vec3   eyeInChest_{0.0f};   // where the right eye was last, in the chest bone's frame
    float       aimTilt_[3][2]{};  // the pitch the up and the down aim poses point at, per WeaponKind (rad)
    bool        reachApproach_ = false;  // still walking up to the thing being picked up
    float       reachApproachT_ = 0.0f, reachLean_ = 0.0f, reachHold_ = 0.0f, reachShift_ = 0.0f;
    float       gradeAhead_ = 0.0f;  // rise over run of the ground just ahead, the way it is going (stairs: about 0.6 to 0.9)
    float       slopeGrade_ = 0.0f;  // ... of the ground's own tilt there (a ramp's; a flight's treads are level), eased
    // The slope clips, walk [0] and run [1]: up, down, and the level gait of the same take they are
    // measured against; the steepness each was made on (rad).
    const Clip* slopeUp_[2]{}, *slopeDown_[2]{}, *slopeRef_[2]{};
    float       slopeAngle_[2][2]{};
    Pose        slopeA_, slopeB_;
    std::vector<Xform> slopeGa_, slopeGb_, slopeGo_;
    PunchMove   punchMoves_[3];
    glm::vec3   headA_{0.0f}, headB_{0.0f};  // the head's capsule, in the head bone's frame
    float       headR_ = 0.0f;
    // What the one punched plays: the three blows from in front, from the left, the right, behind;
    // when in each the blow lands and which way the head goes then (start frame, level).
    static constexpr int kPunchHits = 6;
    const Clip* punchHit_[kPunchHits]{};
    float       punchHitAt_[kPunchHits]{};
    glm::vec3   punchHitWay_[kPunchHits]{};
    int         punchStep_ = -1;
    bool        punchQueued_ = false, punchLanded_ = false, fistPrevOk_ = false;
    float       punchYawLeft_ = 0.0f;  // rad still to turn before the strike
    float       punchLunge_ = 1.0f;     // the clip's step in, times this
    int         punchTarget_ = -1;      // whose head the punch is aimed at
    glm::vec3   punchAimWant_{0.0f};    // m the fist is to be moved at the strike (world), held from the strike on
    glm::vec3   punchAimOff_[2]{};      // m each fist is moved now (world), eased
    glm::vec3   fistPrev_{0.0f};
    float       reachNeed_ = 0.0f;  // rad of lean the reach has been found to need (it is felt for, not worked out in one go)
    float       reachLeanCap_ = 0.92f, reachSinkCap_ = 0.0f;  // what the pose it starts from leaves of each (crouched, the back is bent already and the hips are low)
    float       reachSink_ = 0.0f, reachSinkNeed_ = 0.0f;  // m the hips go down for it once the back is bent as far as a back bends (the knees take the rest)
    float       reachShiftCut_ = 0.0f;  // m of the hips' slide towards the thing found to take the shoulder out past it (felt for, like the lean)
    // m from the feet to the thing, along the ground, that the walk up to it stops at: nearer for
    // what is lower (bent over a thing on the floor, the shoulder is well out in front of the feet).
    float ReachStandOff() const { return 0.50f - 0.10f * reachLow_; }
    std::string idleSlot_ = "idle";
    const Clip* previewClip_ = nullptr;
    const Clip* previewShown_ = nullptr;
    float       previewTime_ = 0.0f;
    uint32_t  rng_ = 12345u;
    Xform     twoHandChar_, twoHandWorld_;
    Xform     twoHandPick_;  // where a crate was, in the body's frame, as the hands closed on it
    Xform     twoHandCarry_;  // the way round it is carried (upright, its own turn to the nearest quarter), body's frame: rot only
    glm::vec3 twoHandHalf_{0.0f};  // its half sizes as carried: across the body (x), up (y), out from the chest (z)
    int       twoHandAcross_ = 0;  // which of its own axes lies across the body as it is carried
    glm::vec3 twoHandHold_{0.0f};  // the point between the hands, in its own frame
    glm::vec3 twoHandPickHold_{0.0f}, twoHandCarryHold_{0.0f};  // ... where they took it, and where they carry it

    // Climbing and vaulting
    std::vector<TraverseMove> travMoves_;
    std::vector<std::pair<std::string, std::string>> travRejects_;
    std::vector<TurnClip>     turns_;
    BodyModel                 legBody_;  // the legs as capsules, for a swinging leg to go round the planted one
    glm::vec3                 legRound_[2]{}, legRoundVel_[2]{};  // how far each swinging foot is out of its way (character space)
    float                     legGapWas_[2]{1.0f, 1.0f};          // room between a swinging leg and the planted one a tick ago (m)
    int                       turn_ = -1;            // the turn playing (index into turns_)
    float                     turnScale_ = 1.0f;     // the clip's turn, bent to the stick's
    float                     turnSeen_  = -1.0f;    // s the stick has been swung round for (-1: it is not)
    float                     turnSeenAngle_ = 0.0f, turnRest_ = 0.0f;  // the swing last tick; s before another
    glm::vec3                 turnV0_{0.0f};         // the capsule's velocity as the turn began
    float                     turnGoalYaw_ = 0.0f, turnTime_ = 0.0f;  // where the stick pointed then; s into the turn
    float                     turnWarp_    = 1.0f;  // the clip played at this times its pace, to keep to the capsule
    int                       travVersion_ = -1;     // the clips' version they were read off
    bool                      planFeet_    = false;  // SetPlanFeet
    // Motion matching
    std::shared_ptr<MotionDatabase> mmDb_;
    int                       mmEntry_ = -1;         // the entry playing (-1: none yet)
    float                     mmTime_  = 0.0f;       // its clip time
    float                     mmSinceSearch_ = 0.0f, mmSinceSwitch_ = 0.0f, mmClock_ = 0.0f;
    bool                      mmOn_ = false, mmDraw_ = false;
    unsigned                  animTick_ = 0, mmTick_ = 0;  // EvaluateBase calls; the last that matched
    glm::vec3                 mmAsked_{0.0f};        // the desired velocity at the last search
    float                     mmBend_ = 0.0f;        // the bend played (rad/s), eased to the entry's
    // How fast the view turns, and the way asked for and the facing's goal against it (rad/s), and
    // where each was last tick.
    float                     mmViewYaw_ = 0.0f, mmViewWas_ = 0.0f, mmViewRate_ = 0.0f;
    float                     mmAskRelWas_ = 0.0f, mmAskRelRate_ = 0.0f, mmFaceRelWas_ = 0.0f, mmFaceRelRate_ = 0.0f;
    bool                      mmAskWas_ = false;
    float                     mmLetGo_  = 0.0f;  // s the stick has been let go (0 while held)
    WeaponKind                mmWeapon_ = WeaponKind::None;  // the weapon the database was built for (aiming, its legs are its own)
    std::vector<float>        mmLeftAt_, mmLeftTime_;  // per entry: when it was last left (clock), at what clip time
    std::vector<float>        mmTurnTo_;               // per entry: the clip time its turn is round by (turns_)
    std::vector<float>        mmTurnSpeed_;            // ... and the speed it runs in at (0: not known)
    size_t                    mmTurnsSeen_ = 0;
    bool                      mmCommit_    = false;    // playing a turn round, to face mmCommitYaw_ (world)
    bool                      mmFree_      = false;    // matched and moving freely this tick (the body faces the clip's way)
    bool                      mmFaceView_  = false;    // the facing turns with the view (strafing, or the stick held)
    bool                      mmFaceHeld_  = false;    // the facing is held while it moves another way (a step back from a face): the strafing clips
    bool                      mmStop_      = false;    // playing a stop by the way left to where the capsule rests
    float                     mmStopPace_  = 1.0f;     // ... at this many times its own pace
    float                     mmStride_    = 1.0f;     // the stride's length against the clip's own (stride warping), eased
    float                     mmBlockT_    = 0.0f;     // s held by a wall without a break (0: not held)
    // The body's turning speed from the clip (rad/s) last tick, and what is left of the one before
    // a switch: carried over and eased off, so the body's turning does not jump with the clip.
    float                     mmYawRateWas_ = 0.0f, mmYawOff_ = 0.0f;
    bool                      mmSwitched_   = false;
    float                     mmCommitYaw_ = 0.0f;
    // Where the facing spring was sent this tick and how fast (for the prediction).
    float                     faceGoal_ = 0.0f, faceHl_ = 0.1f;
    float                     simYaw_ = 0.0f;  // the facing's spring (yaw_ follows the clip towards it, matched)
    Pose                      planPose_;             // (scratch for it)
    RagdollCalibration        ragdollCal_;           // the body's joint axes, read off the clips
    TraverseStatus            travStatus_;
    int                       travMove_ = -1;        // index into travMoves_ while one plays
    float                     travWant_ = 0.0f;      // s left of a jump press waiting to fit a clip
    glm::vec3                 travOrigin_{0.0f};     // world: the clip's start frame placed on the obstacle (floor height)
    float                     travYaw_ = 0.0f;       // its heading (into the face)
    glm::vec3                 travCorr_{0.0f};       // world offset at the start, blended out by `align`
    float                     travYawCorr_ = 0.0f;
    float                     travDh_ = 0.0f, travExtra_ = 0.0f, travLandDy_ = 0.0f, travY0_ = 0.0f;
    glm::vec3                 travPrevRoot_{0.0f};
    bool                      travSteer_ = false;    // squaring up to a face met at an angle
    bool                      travBack_  = false;    // a step back from a face too near for a climb to begin
    float                     travSteerYaw_ = 0.0f;
    float                     travExit_ = 0.0f;      // clip time locomotion takes over (sooner on a short top)

    // Cover (CharacterCover.cpp)
    void UpdateCoverIntent(const CharacterInput& in, float dt);  // in, out, which way it looks
    void UpdateCoverMotion(const CharacterInput& in, float dt);  // the capsule along the wall
    bool EvaluateCover(float dt, Pose& out);                     // the cover clips (false: not in cover's pose)
    void BuildCoverClips();
    // The face behind the body at `feet` (the cover's normal): where it is, how tall. False: none.
    bool CoverWallAt(const glm::vec3& feet, CoverWall& out) const;
    void CoverEdges();  // how far the wall goes on each way from where the body is
    const char* CoverHold() const;  // the clips' hold for the weapon in hand: "u", "1h", "2h"
    // The body's yaw set at once with the pose kept where it is seen (the last poses turned the
    // other way): the next transition eases the turn instead of the root snapping round.
    void CoverFace(float yaw);
    float CoverBack(const Pose& pose) const;
    void  CoverClear(Pose& pose) const;
    CoverStatus cover_;
    float       coverPose_  = 0.0f;  // how much of the pose is the cover clips' (eased in and out)
    float       coverUpper_ = 0.0f;  // ... of the arms (the weapon's own hold gives way to the clips')
    float       coverClipT_ = 0.0f, coverAway_ = 0.0f, coverRetry_ = 0.0f;
    float       coverFromYaw_ = 0.0f;  // the yaw the body had as it went in (it turns round as it backs on)
    glm::vec3   coverSpot_{0.0f}, coverVel_{0.0f}, coverAcc_{0.0f};
    glm::vec3   coverPeek_{0.0f};  // where it stands to aim (out past the end of a high cover; where it is, low)
    int         coverTick_ = 0;
    float       coverVault_    = 0.0f;  // jumped in low cover: turning round to go over it, time left
    float       coverVaultYaw_ = 0.0f;
    std::string coverPlaying_;
    float       coverPace_[2] = {};  // m/s the walking clips go, high and low
    float       coverShift_   = 0.0f;  // m the pose is moved back to put the back against the face

    // Swimming (CharacterSwim.cpp)
    void UpdateWater(const CharacterInput& in, float dt);  // into the water and out of it
    void EnterSwim(const char* how);
    void LeaveSwim(const char* why, bool stand);
    void UpdateSwim(const CharacterInput& in, float dt);   // the capsule in the water
    void EvaluateSwim(float dt, Pose& out);                // the swimming clips
    bool RecoverIntoWater();                               // a body in the water taken back by the animation, swimming
    SwimStatus  swim_;
    bool        waterOn_ = false;           // water over the body this tick (host's WaterAt)
    float       waterSurface_ = 0.0f, waterBottom_ = 0.0f;
    glm::vec3   swimVel_{0.0f};             // m/s, world
    float       swimPitch_ = 0.0f, swimPitchVel_ = 0.0f;  // rad the body is tipped (up +), on a spring
    int         swimGait_ = -1;             // the clip playing: 0 idle, 1 slow, 2 swim, 3 sprint, 4 under, 5 under moving
    float       swimClipT_ = 0.0f;          // its time
    const Clip* swimOnce_ = nullptr;        // a clip played once over it (going in, coming up), null: none
    float       swimOnceT_ = 0.0f;
    float       swimSince_ = 0.0f;          // s since it began swimming
    bool        swimDived_ = false;         // under by choice (the dive key, or swum down): let go of, it floats up slowly

    CharacterMetrics metrics_;
    CharacterDebug   debug_;
    std::vector<glm::vec3> prevBoneVel_;
};

}  // namespace loco
