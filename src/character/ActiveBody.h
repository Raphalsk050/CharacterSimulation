#pragma once
/**
 * ActiveBody - The nervous system of a physical character: it reads the body (where the centre
 * of mass is going, which feet are on the ground) and decides what every muscle aims for, every
 * tick, so that a pushed or shot person reacts the way a person does instead of falling like a
 * doll. Nothing here moves the body directly: the muscles (Ragdoll + MuscleJoint) turn the joints
 * and the body moves because its feet and hands push on the world.
 *
 * Behaviours, picked from what the body is doing (the order a real reaction goes through):
 *   Balance   feet on the ground. Ankle and hip strategy (the legs move the pelvis so the centre of
 *             mass stays over the feet); when the capture point (where the body would come to rest
 *             if it stepped there) leaves the feet, a step towards it, then another (a stagger),
 *             up to a limit. Standing still and steady again hands the body back to the animation.
 *   Fall      balance lost. Hands go out to where the body will land, the head is protected, the
 *             knees give.
 *   Airborne  no ground under the feet for a while (a high fall, thrown by a car): arms wheel,
 *             legs pedal, and the body braces when the ground comes close.
 *   Ground    lying down: low tone, holding the wound, then the get-up animation takes over.
 *   Limp      dead: the strength drains over a second or so, knees and hips buckle first.
 *
 * Hits weaken the muscles of the part that was hit (a shot leg gives), lean the body along the
 * bullet, and send a hand to the wound.
 */

#include <vector>

#include "anim/AnimSet.h"
#include "physics/Ragdoll.h"

namespace loco {

enum class BodyMode { Off, Balance, Fall, Airborne, Ground, Limp };
const char* ToString(BodyMode m);

struct ActiveBodyTuning {
    // Every muscle's strongest torque, times this (1: as tuned below; 0.3: someone who can hardly
    // hold themselves up; 2: twice as strong). CharacterTuning::muscleStrength sets it.
    float tone = 1.0f;
    // Strongest torque of each muscle, N m.
    float hip = 300.0f, knee = 350.0f, ankle = 220.0f, spine = 350.0f, chest = 250.0f, neck = 60.0f;
    float shoulder = 80.0f, elbow = 50.0f, wrist = 12.0f;
    // Dead (UpdateLimp): what each joint still resists moving, N m by part (Ragdoll::Part order;
    // nothing pulls), and how fast that slows it, 1/s. (The user's values from the Ragdoll debug
    // window, 2026-12-10: against the old ones, 6 N m at the hips and the back, 3.5 at a knee, the
    // dead fell with joints 17 deg past their limits instead of 20, the bones 5 mm apart at a joint
    // instead of 11, and the skin 2.7 cm into the floor instead of 3.7: `physical_dead_limits`.)
    float limpResist[Ragdoll::PartCount] = {6.0f, 20.8f, 10.2f, 11.0f, 11.0f, 3.2f, 3.2f, 30.0f, 30.0f, 24.8f, 24.8f, 10.0f, 10.0f, 27.6f, 30.6f, 30.6f};
    float limpDamping = 0.29f;
    // ... and the tissue at the end of each joint's range (Muscle::endZone): N m by part at most, the
    // zone it acts in from the limits (rad) and how fast it springs back (Hz). (The user's values,
    // 2026-12-10, from the Ragdoll debug window.)
    float limpEnd[Ragdoll::PartCount] = {0.0f, 25.0f, 6.0f, 8.0f, 8.0f, 5.0f, 5.0f, 16.5f, 16.5f, 25.8f, 25.8f, 7.6f, 7.6f, 25.0f, 1.5f, 1.5f};
    // (limpEndRatio: the spring's damping ratio. The drive's damping acts all over the range, not
    // only near the stops: it is also a joint friction, up to the N m above.)
    float limpEndZone = 0.1745f /* 10 deg */, limpEndHz = 0.74f, limpEndRatio = 0.27f;
    // How fast they pull, Hz.
    // (The balance values with four decimals were found by scripts/tune_balance.py, a CMA-ES
    // search over pushes from eight directions and deliberate steps, on both the square Epic stance and
    // the staggered UAL one.)
    float stanceHz = 4.0659f, swingHz = 14.1786f, trunkHz = 5.0f, neckHz = 4.0f, armHz = 3.5f;
    // Share of the body's weight the muscles hold by feed-forward while balancing (gravity
    // compensation). Without it a leg holds the body only by being bent past its aim, like a
    // spring: the hips sag, and the more exactly the solver works the more they sag.
    float gravityComp   = 1.0f;
    float gravityCompRamp = 0.2385f;  // s: time constant of a leg taking up its load after landing
    // N m at most the stance ankles hold by feed-forward. 0: their reaction lands on the foot, a
    // part so light that even 25 N m spins it past what the sole holds (the heel is 6 cm behind the
    // ankle: some 18 N m with half the weight on it) and the feet are kicked over.
    float ankleComp       = 0.0f;
    // Share of the sole (from the ankle to each edge) the stance ankles' feed-forward may put the
    // centre of pressure on (0: the flat ankleComp cap above instead). The bound is the foot's own
    // size and the load on it, so it grows with the weight the leg carries.
    // (Off: at 0.1, 0.25, 0.5 and the whole sole, 7 or 8 of 8 shoves of 15 N s put the body on the
    // floor, against none at 0. The feed-forward is what statics asks of the ankle, but it lands on
    // a foot light enough that the solver lets it turn on the ground: the same failure as ankleComp.)
    float soleShare       = 0.0f;
    float stanceDamping = 2.1401f;  // damping ratio of a lone stance leg's muscles (it carries the body)
    float doubleDamping = 0.3733f;  // the same with both feet down
    // Balance
    float comVelSmoothing = 0.0338f;  // s: time constant of the centre-of-mass velocity the balance reads
    float comDamping    = 0.0476f;  // s: how far behind its velocity the pelvis is aimed (damps the sway)
    float comGain       = 0.7567f;  // pelvis aim per metre of centre-of-mass error (capture point vs the held point)
    float supportMargin = 0.0439f;  // m: the capture point may come this close to the edge of the feet
    // Stance joints aiming at a part's place in the world (pushing off the other part as it is)
    // rather than at the pose. Off: each such joint's push lands on a foot that cannot take it (a
    // sole tips over at a few tens of N m) and the stance gives way within seconds.
    bool  stanceHoldsPelvis = false;  // the stance hips hold the pelvis upright in the world
    bool  ankleHoldsShin    = false;  // planted ankles aim the shin in the world
    float legReach      = 0.969f;  // stance legs are never asked to straighten past this share of their length
    float hipsRise      = 0.3348f;  // m/s: how fast the held hips height may go up (half that on one foot)
    float hipsDrop      = 0.3453f;  // m/s: how fast it may go down
    float hipsShift     = 0.5325f;  // m/s: how fast the pelvis aim may move across the ground
    float footTip       = 3.0f;   // deg a planted foot may tip before its ankle lays it flat again
    float ankleRoll     = 0.12f;  // share of the ankle's strength that resists rolling a planted foot
    float ankleYaw      = 0.15f;  // share that turns a planted foot on the spot against the shin
    float hipTwist      = 0.25f;  // share of a stance hip's strength that turns the pelvis about the leg
    // Postural support while balancing (Ragdoll::Support): N m on the pelvis and the chest, Hz.
    float supportPelvis = 120.0f, supportChest = 60.0f, supportHz = 2.5f;
    float stepTime = 0.2293f, stepLift = 0.018f, stepMax = 0.75f, stepOvershoot = 0.0178f, stanceWidth = 0.0979f;
    // Mean speed a stepping foot may travel at, m/s (a step takes at least its length over this).
    // (99: no limit yet. At 12 m/s, measured, the swing throws the stance foot back 20 cm.)
    float swingSpeed = 99.0f;
    float landReach = 0.1856f;  // a stepping foot plants only this close to its target (or when time is up)
    float stepAlternate = 0.2779f;  // s after a landing in which the next step is taken by the other foot
    // Settling: a step needed while the body moves slower than this shifts the weight over the
    // other foot first (at most shiftTime s, done when the centre of mass is within shiftDone m of
    // it sideways), then puts the foot back where the standing animation has it.
    float settleSpeed = 0.4094f, shiftTime = 0.5159f, shiftDone = 0.0866f, shiftRate = 6.1736f;
    // m the capture point may run further out while the weight shifts: past that the body is
    // falling, not standing awkwardly, and the reactive stepping takes over.
    float shiftAbort  = 0.0758f;
    float holdGain    = 0.8719f;  // pelvis aim per metre the centre of mass strays from a held stance foot
    int   maxSteps        = 14;  // (a guard against stepping for ever, not a decision: nobody falls down because they have stepped enough)
    float fallTilt        = 45.0f;  // deg of trunk lean that cannot be saved
    float fallHeight      = 0.60f;  // hips below this share of their standing height
    float airborneGiveUp  = 0.25f;  // s without a foot on the ground
    // (Still for recoverTime before the animation takes over again: a person takes a second or two
    // to settle after a shove, and the hand-over shows less from a body that has come to rest.)
    float recoverSpeed    = 0.25f, recoverTilt = 12.0f, recoverTime = 0.90f;
    // ... and with the trunk no longer turning (rad/s of the pelvis and the chest): a body that has
    // stopped drifting but still sways about its feet has not settled.
    float recoverSpin     = 0.35f;
    // s ahead the trunk's lean is projected at the rate it leans over: going past fallTilt within
    // that, from well over already (0.6 of it), the body is let go now, not when it gets there.
    float lookAhead       = 0.30f;
    // deg the chest may be bent back over the hips before the body gives up standing (the spine
    // joints allow some 45; a person's lower back about 30).
    float archMax         = 35.0f;
    // A stance left awkward by the steps that caught a push (a foot this far from where the
    // standing pose has it beside the other) is squared up once the body has been calm for
    // postureWait s, at most posturesMax times per reaction.
    float postureOff = 0.20f, postureWait = 0.40f;
    int   posturesMax = 2;
    // Falling, the legs give out one after the other: muscle strength / (1 + rate * joint * side * t),
    // knee 1, hip 0.7, ankle 0.5; the leg on the side the body goes over to 1, the other 0.5.
    float legGiveRate     = 4.0f;
    // Staggering, from a heavy shove or a blast: from severity staggerFrom (an 81 N s shove; the
    // shove matrix stops at 75) up to staggerFull. Each step lands short of where it would catch
    // the body (staggerShort m) and the trunk leans along the run (staggerLean rad), so every step
    // needs another. After staggerFreeSteps the legs tire, staggerTire of their strength a step,
    // down to staggerLegs; a body still running out of its feet with legs that tired goes down.
    bool  stagger          = true;
    float staggerFrom      = 0.45f, staggerFull = 0.80f;
    float staggerShort     = 0.10f, staggerLean = 0.25f;
    float staggerAhead     = 0.12f;  // m ahead along the run the two-foot balance aims the centre of mass
    int   staggerFreeSteps = 2;
    float staggerTire      = 0.054f, staggerLegs = 0.62f;
    // A body that gives. While it reacts, the trunk and the arms are driven softly and under-damped
    // (they yield to the blow and swing back past the rest point, as a person's do), the outside
    // postural torque fades to a small share, and the knees bend: the hips come down.
    // (The outside torque cannot go yet: at 30% of it six medium shoves in eight end on the floor.
    // What gives instead is where the trunk is aimed, see trunkGive.)
    float supportShare = 1.0f, supportReact = 1.0f;        // share of Ragdoll::Support in use: calm, reacting
    // The trunk goes with a push before it comes back, and sways the other way as the body is
    // caught: its aim leans by trunkGive rad per m/s of CHANGE in the body's velocity (what the
    // velocity is against its own average over trunkGiveLag s), through a spring that is
    // under-damped. A lean held for as long as the body moves would carry the weight out over the
    // toes and leave it there: tried, and the body stood bent with its capture point 0.6 m out.
    float trunkGive = 0.50f, trunkGiveLag = 0.35f, trunkGiveMax = 0.40f, trunkGiveRate = 1.5f, trunkGiveZeta = 0.45f;
    float headLevel = 0.9f;  // share of the trunk's lean the neck takes back, so the head stays level
    float trunkGiveHz  = 3.8f, trunkGiveDamping = 0.75f;   // trunk muscles at full reaction (trunkHz and 1 at rest; softer costs falls)
    float armGiveDamping = 0.60f;
    float reactCrouch  = 0.05f;                            // m the hips come down at full reaction
    // Steps as a person takes them: the foot lifts more and takes longer the further it goes.
    float stepLiftPerM = 0.10f, stepLiftMin = 0.04f, stepLiftMax = 0.10f;
    // (The time does not grow with the length yet: at +0.22 s per metre the body sinks while it
    // waits for the foot, and firm shoves that were stepped out of end on the floor.)
    float stepTimePerM = 0.0f, stepTimeMax = 0.36f;
    // The highest a reactive step goes up onto (a tall stair; a crate's top, 0.38 m, is not floor to a
    // stumbling foot), and how far over what it steps over the sole stays.
    float stepUpMax = 0.25f, stepClearance = 0.05f;
    // Shot: the body curls about the wound (rad of curl, of giving along the bullet, of the hit
    // shoulder going back, of the head ducking), then a hand goes to the wound and stays for a while.
    float flinchCurl = 0.30f, flinchGive = 0.15f, flinchTwist = 0.30f, flinchDuck = 0.25f;
    // Struck on the trunk or an arm, not shot (doc 06 2.1): the elbow on that side bends in front
    // of the body, hitFlexAngle rad, from hitFlexLatency s to hitFlexHold s after the blow; an arm
    // that was struck, the other comes up. Blows from hitFlexFrom N s, whole from hitFlexFull;
    // gone again for blows that take the feet (severity hitFlexKnockFrom..To): the arms go out.
    bool  hitFlexOn = true;
    float hitFlexFrom = 4.0f, hitFlexFull = 20.0f, hitFlexAngle = 1.9f, hitFlexLatency = 0.10f, hitFlexHold = 0.45f, hitFlexIn = 0.25f, hitFlexOut = 0.4f;
    float hitFlexKnockFrom = 0.10f, hitFlexKnockTo = 0.25f;
    float guardDelay = 0.20f, guardTime = 4.0f;
    // Balance with the whole body, not the legs alone. The reaction grows as the capture point
    // nears the edge of the feet (from reactAt m inside it to reactFull m outside), and with every
    // step. The arms go out and to the side away from the fall (a counterweight: 8 kg of arms moved
    // 25 cm moves the centre of mass 2.5 cm, and their swing turns the trunk the other way), the
    // trunk leans against the fall, the head turns to where the body is going.
    float reactAt = 0.07f, reactFull = 0.05f;
    float armReact   = 1.0f;   // 0..1: how far the arms go to the balance pose
    float armShift   = 0.30f;  // m the hands move against the fall
    float armReactHz = 5.0f;   // how fast the arms pull while reacting (armHz at rest)
    float trunkReact = 0.0f;   // rad the trunk leans against the fall at full reaction (off: it gives instead, see trunkGive)
    float headLook   = 0.45f;  // rad the head turns towards the fall at full reaction
    float headLookRate = 2.5f; // rad/s at most the look turns (a head does not whip round)
    // A person does not step the instant the balance goes: nerves and muscles take 0.1 - 0.15 s,
    // and in that time the push is fought in place (ankles, hips, arms). A step starts only after
    // the need for it has lasted reactTime (urgentTime when the capture point is urgentOut m out),
    // and not at all if the need has gone by then.
    float reactTime = 0.15f, urgentTime = 0.11f, urgentOut = 0.15f;
    float armLatency = 0.10f, armEase = 0.35f;  // s before the arms begin to answer, and s they take to come in
    // Fall, ground, death
    float catchArms = 0.7f;         // strength of the arms reaching out
    // Catching a fall (doc 06 2.3): a hand on the ground gives under the weight (armGive of its
    // strength a second, down to armFloor) and comes back at armRegain a second off it. Within
    // palmTime s or palmGap m of the ground the palm is laid to it, fingers along the fall.
    float armGive = 2.5f, armRegain = 2.0f, armFloor = 0.2f;
    bool  armHold = true;
    float catchAhead = 0.05f, catchShoulder = 0.55f;  // hand ahead of the shoulder along the fall (+40% forward); shoulder height it is aimed for           // a hand on the ground holds the arm as it met it (off: aimed at the ground each tick)
    float palmTime = 0.5f, palmGap = 0.2f;
    float groundTone = 0.25f;       // share of strength kept lying down
    float deathFade = 1.2f;         // s for a dead body's muscles to drain
    float highFall = 1.2f;          // m of fall below the feet that starts the airborne behaviour
    // Landing a drop on the feet (doc 06: a high fall that lands): the hips are taken down along a
    // path that brakes the body at what a person's legs push, landBrake body weights (a drop landed
    // well puts 4 to 8 through the legs), down to a squat of landSquat of the standing hips height;
    // held there up to landHold s (a hard landing), then up at landRise m/s. What the legs cannot
    // stop by the bottom of the squat they give under, and the hands and knees take the rest. The
    // trunk, head and arms take the shape of the heavy-landing clip at the depth the hips are at.
    bool  landOn = true;
    float landBrake = 6.0f, landSquat = 0.45f, landHold = 0.35f, landRise = 0.55f, landHz = 9.0f;
    // A muscle stretched under load (the legs giving in a landing) holds up to some 1.4-1.8 times
    // what it pushes with (the force-velocity curve, its lengthening side): the legs' strength
    // while they brake a landing.
    float landEccentric = 1.6f;
    // Past the bottom of the squat the legs still brake, down to a full squat and the seat on the
    // heels (the thighs on the calves, the hands to the ground): the landing is lost only when the
    // hips go below this share of their standing height, sitting on the ground. (A person sinks
    // there from a 2.5 m drop with ~2.4 m/s left: hard, but crouched, not lying.)
    float landFloor = 0.20f;
    float landLegsAt = 0.3f;        // s before the feet touch that the legs reach down for the ground, nearly straight
    float landTilt = 35.0f;
    float landFeetTilt = 35.0f;  // deg of trunk tilt past which a body coming down lands as a fall, not on the feet
    float landTiltMost = 75.0f;  // deg the trunk may fold over a landing that has the weight over the feet
    // Folding, the knees carry the hips back at 2 m/s and more (measured: the centre of mass went
    // 0.2-0.5 m behind the feet in 0.2 s, a foot lifted and the body sat down behind them). A person
    // keeps the weight over the feet by driving the knees forward and the hips with them: the
    // pelvis aim may move this fast across the ground while landing (m/s), and this far ahead (m).
    float landShift = 2.5f, landAimMax = 0.30f;
    // In the air the legs reach for the ground where the body would come to rest over them: the
    // centre of mass carried on by its speed for this long (s; the capture point of hips 0.4 to
    // 0.9 m up, sqrt(h/g), is 0.2 to 0.3 s), the legs no more than this far off straight down (deg).
    // (Only for the last of a running drop: the body takes it over late, see Character's
    // bodyFallRun. Over a whole drop the legs reaching ahead folded the hips in the air.)
    float landLead = 0.2f, landLegsLean = 30.0f;
    // Below this height of the centre of mass over the ground (m) a falling body gets ready to land
    // on its feet (about a 4.5 m drop: past it the legs cannot take it); with the trunk leaning
    // less than landLegsWorldAt (deg) the legs are aimed from the hips, more and down in the world.
    float landReady = 5.5f, landLegsWorldAt = 0.0f;
    float landDamping = 1.0f;  // the stance legs' damping ratio while landing
    float landAhead = 0.06f, landStuck = 3.0f;  // m the hips' aim leads them coming back up; s it does so
    // s the aims of the trunk (and head) and of the arms take to come from the pose the body was in
    // when it was let go to the behaviour's own (reflexes act within a tenth of a second or so, a
    // limb's weight takes a little longer to come round).
    float fromPoseTrunk = 0.30f, fromPoseArms = 0.50f;
};

// What the controller sees and decided this tick (tests and the debug panel read it).
struct ActiveBodyState {
    BodyMode  mode = BodyMode::Off;
    float     modeTime = 0.0f, time = 0.0f;
    glm::vec3 com{0.0f}, comVel{0.0f}, capture{0.0f}, support{0.0f};
    float     captureOut = 0.0f;  // m the capture point is outside the feet (negative: inside)
    float     comOut     = 0.0f;  // the same for the centre of mass itself
    float     tilt = 0.0f;        // deg of the trunk from upright
    float     hipsHeight = 0.0f;  // m above the ground
    bool      planted[2] = {false, false};
    float     footGap[2] = {0.0f, 0.0f};  // m from the lowest corner of each foot to the ground under it
    glm::vec3 hipsWant{0.0f};             // where the balance wants the hips bone (world)
    float     legStretch[2] = {0.0f, 0.0f};
    glm::vec3 swingTarget{0.0f};          // where the stepping foot is going (foot body centre)
    float     swingPhase = 0.0f;          // 0..1 through the step  // stance leg IK: distance to the foot / leg length (> 1: out of reach)
    bool      touching[Ragdoll::PartCount] = {};
    bool      supported[Ragdoll::PartCount] = {};  // the world pushes on it from below
    int       steps = 0, swingSide = -1;
    float     strength = 1.0f;
    float     assist   = 0.0f;  // share of the postural support (Ragdoll::Support) in use
    float     airTime = 0.0f, fallHeight = 0.0f;
    glm::vec3 handTarget[2]{};
    bool      handReach[2] = {false, false};
    // Falling: the palm laid to the ground as the hand comes near it (palmOn 0..1), how far the
    // palm faces from the ground (deg, -1 when not aimed), the ground's normal under the hand, and
    // the arm's strength as it gives under the weight (1 in the air).
    float     palmOn[2] = {0.0f, 0.0f};
    float     palmError[2] = {-1.0f, -1.0f};
    glm::vec3 handNormal[2]{glm::vec3(0.0f, 1.0f, 0.0f), glm::vec3(0.0f, 1.0f, 0.0f)};
    float     armStrength[2] = {1.0f, 1.0f};
    const char* lostReason = "";     // why the balance gave up (tests read it)
    int       firstGroundPart = -1;  // the first part to touch the ground after balance was lost
    bool      handsFirst = false;    // a hand touched the ground before the head and the trunk
    float     impactSpeed = 0.0f;    // fastest landing of this fall, m/s
    float     stagger = 0.0f;        // 0..1: how hard the body is staggering (tuning.stagger)
    int       staggerSteps = 0;      // steps since the stagger began
    float     legStrength = 1.0f;    // share of the legs' strength left to them by a stagger
    // Landing a drop on the feet: 0..1 while it lasts, how far down the hips are taken (m below
    // where they touched), and whether the legs gave (still sinking at the bottom of the squat).
    float     landing = 0.0f, landDepth = 0.0f;
    bool      landGave = false;
    // Inner state, for the recorder (tests/BodyTrace.h).
    float     react = 0.0f, crouch = 0.0f, flinch = 0.0f, guard = 0.0f;
    float     hitFlex[2] = {0.0f, 0.0f};  // 0..1: an elbow bent in to cover a blow on the trunk or the other arm
    glm::vec3 give{0.0f};
    bool      shifting = false;
    bool      matching = false;  // taking the pose the get-up starts from
    bool      postureStep = false;  // the step under way (or the weight moving for it) squares up the stance
    float     injury[Ragdoll::PartCount] = {};
};

class ActiveBody {
   public:
    void Init(const Skeleton* sk, const AnimSet* anims, Ragdoll* rd, PhysicsWorld* world, const std::string& idleSlot);
    // Physics takes over. `facingYaw`: where the person was facing. `fromPose`: the pose the body was
    // drawn in at that moment (character space; null: none), the trunk's and the arms' aims start from.
    void Start(float facingYaw, bool alive, const Pose* fromPose = nullptr);
    void Stop();
    bool Active() const { return st_.mode != BodyMode::Off; }
    // Before the physics step.
    void Update(float dt);

    // A hit on a part (the impulse itself goes to the body separately). `severity` 0..1 knocks
    // the balance (a car or a crate: high; a pistol round: low). `wound`: it hurts (a bullet, a
    // blow that does damage): the part's muscles give and the body gives way along the hit. A
    // shove only pushes. `bullet`: a round (no elbow comes in to cover it).
    void OnHit(int part, const glm::vec3& point, const glm::vec3& impulse, float severity, bool wound, bool bullet = false);
    void Kill();
    // The body's velocity was set from outside (a fall's real speed): read it afresh rather than
    // smoothing towards it from the old one.
    void ResyncVelocity() { st_.comVel = rd_->ComVelocity(); }
    // Tests: the next balance tick steps `side` to where it is now plus `offset` (character space:
    // x left, z forward), whatever the capture point says.
    void TestStep(int side, const glm::vec3& offset) {
        testStepSide_   = side;
        testStepOffset_ = offset;
    }

    // Lying down and about to get up: this tick the muscles (and, for the trunk, the postural torque)
    // bring the body into `globals` (character-space globals, turned by `rot`) where it lies, against
    // the real floor. The animation that follows then starts from the pose the body is really in;
    // blending straight from however it fell turned the body over through the ground.
    // Returns how far the trunk still is from the pose, rad.
    float MatchPose(const glm::quat& rot, const std::vector<Xform>& globals);

    BodyMode Mode() const { return st_.mode; }
    // Standing, still and steady for a while: the animation can take over again.
    bool WantsAnimation() const;
    // Lying still.
    bool Resting(float seconds) const { return (st_.mode == BodyMode::Ground || st_.mode == BodyMode::Limp) && restTime_ >= seconds; }
    const ActiveBodyState& State() const { return st_; }
    // The fastest any muscle pulls now, Hz (0: none pulls: a dead body, a limp one). The tissue at
    // the end of a dead joint's range (Muscle::endZone on a `still` one) aims nowhere: not counted.
    float StrongestPull() const {
        float most = 0.0f;
        for (const Muscle& m : muscle_)
            if (!(m.still && m.endZone > 0.0f)) most = std::max(most, m.hertz);
        return most;
    }
    // This tick's muscle aims (world rotation of every part's body) and how each joint aims.
    const glm::quat*       Targets() const { return target_; }
    const unsigned char*   Modes() const { return mode_; }
    const Muscle*          Muscles() const { return muscle_; }
    float                  FacingYaw() const { return facing_; }
    // How hard the whole body is reacting (0..1) and where it takes the fall to be going
    // (character space, scaled by the reaction).
    float                  Reaction() const { return react_; }
    const glm::vec3&       ReactionDir() const { return reactDir_; }

    ActiveBodyTuning tuning;

   private:
    void Sense(float dt);
    void SetMode(BodyMode m);
    void UpdateBalance(float dt);
    // Feed-forward muscle torques that hold the body's weight (Jacobian transpose, as in Coros et
    // al. 2010, "Generalized Biped Walking Control"): the drives then only correct the rest.
    void CompensateGravity(float strength);
    // The same for the arms (and the head) alone, with no feet to stand on: falling, in the air, an
    // arm reaching for a wound lying down.
    void CompensateLimbs(float strength, bool head);
    void UpdateFall(float dt);
    void UpdateAirborne(float dt);
    void UpdateGround(float dt);
    void UpdateLimp(float dt);
    void Command(float dt);

    // Placement of the reference pose: the character-space pose put in the world so that its hips
    // bone lands at `hipsPos`, turned by `rootRot`.
    Xform PlaceAt(const glm::vec3& hipsPos, const glm::quat& rootRot) const;
    Xform PlaceOnActualHips() const;
    void  FootBodyTarget(int side, const glm::vec3& centreXZ, Xform& body) const;
    // Where a step from `fromXZ` towards `toXZ` can go: onto floor no higher than a stair above the
    // stance, over what is low enough to step over (raising `lift` to clear it, `over` set), and
    // short of what is not (a wall, a crate's side, a car).
    glm::vec3 ClearStep(int side, const glm::vec3& fromXZ, glm::vec3 toXZ, float& lift, bool& over) const;
    bool  GroundBelow(const glm::vec3& p, float range, glm::vec3& hit, glm::vec3* normal = nullptr, float movingFrom = 0.3f) const;
    // Edits the target pose's leg / arm so the end bone reaches a world pose (placement `place`).
    float LegTo(Pose& pose, std::vector<Xform>& g, const Xform& place, int side, const Xform& footBodyWorld) const;  // returns the stretch
    void  ArmTo(Pose& pose, std::vector<Xform>& g, const Xform& place, int side, const glm::vec3& handWorld, const glm::vec3& poleWorld) const;
    void  Bend(Pose& pose, std::vector<Xform>& g, int bone, const glm::vec3& axisChar, float angle) const;
    void  PartTargets(const Xform& place, const std::vector<Xform>& g, std::initializer_list<int> parts);
    // Centre of mass of a pose (character space globals) from the middle of its feet, x and z.
    glm::vec2 ComOverFeet(const std::vector<Xform>& g) const;

    const Skeleton* sk_    = nullptr;
    const AnimSet*  anims_ = nullptr;
    Ragdoll*        rd_    = nullptr;
    PhysicsWorld*   world_ = nullptr;
    std::string     idleSlot_ = "idle";
    ActiveBodyState st_;
    float           facing_ = 0.0f;
    bool            alive_  = true;

    // Reference (the standing animation) and its measurements.
    Pose               ref_;
    std::vector<Xform> refG_;
    float              refTime_ = 0.0f;
    float              refHips_ = 0.95f;   // hips bone above the soles
    glm::vec2          refCom_{0.0f};      // its centre of mass from the middle of the feet now (character x, z)
    float              footYaw_[2] = {0.0f, 0.0f};  // each foot's yaw relative to the facing in the reference
    Xform              ankleInFoot_[2];     // foot bone in the foot body's frame

    // The pose the body was in when it was let go (Start), and which bones take from it: 0 none (the
    // root, the legs: the balance places them), 1 trunk, neck and head, 2 the arms.
    Pose                       fromPose_;
    bool                       fromPoseOn_ = false;
    std::vector<unsigned char> boneKind_;

    // Per-tick targets.
    glm::quat target_[Ragdoll::PartCount];
    unsigned char mode_[Ragdoll::PartCount] = {};
    Muscle    muscle_[Ragdoll::PartCount];
    Pose               tp_, sp_;
    std::vector<Xform> tg_, sg_;

    // Balance
    // A step that first moves the weight over the other foot: a deliberate step, or a slow one that
    // squares the feet up (lifting a foot that carries half the body tips the body onto that side).
    struct Shift {
        bool      on = false, test = false;
        int       side = -1;  // the foot that will step
        float     t = 0.0f;
        glm::vec3 offset{0.0f};  // test: where to, from where the foot is (character space)
        float     startOut = 0.0f;  // how far the capture point was outside the feet when it began
        bool      posture  = false;  // squaring up an awkward stance, not catching a fall
    };
    Shift shift_;
    struct Swing {
        bool  on = false, test = false;  // test: kept on its target (a test's step, or a settling one)
        bool  held = false;              // the weight stays over the stance foot meanwhile
        int   side = -1;
        float t = 0.0f;
        float time = 0.23f, lift = 0.05f;  // how long this step takes and how high the foot goes
        bool  over = false;                // something low is in the way: the foot stays up longer to clear it
        bool  posture = false;             // a stance squared up (Shift::posture)
        Xform from, to;
    } swing_;
    float     steadyTime_ = 0.0f, crouch_ = 0.0f, noFootTime_ = 0.0f, restTime_ = 0.0f;
    float     freeTime_ = 0.0f;  // s with no part of the body on anything (falling over or lying)
    // 0..1: a part of the body has just met something hard (the floor, a car). For the fifth of a
    // second after, no muscle holds against it: a limb that lands at a few metres a second is not
    // stopped by its own muscles, it folds, slides and comes back up, and the muscles take it up
    // again after. Held through the blow, the body landed like a wooden figure.
    float     impact_ = 0.0f;
    float     react_ = 0.0f;         // 0..1: how hard the whole body is reacting to keep its balance
    glm::vec3 reactDir_{0.0f};       // character space: where the body is falling to, times react_
    float     lookYaw_ = 0.0f;       // rad the head is turned towards the fall
    float     stepNeed_ = 0.0f;      // s a step has been needed for and not yet taken
    int       hurtSteps_ = 0;        // steps taken on a leg that has just been shot
    float     stagger_ = 0.0f;       // 0..1, see tuning.stagger
    int       staggerStep0_ = 0;     // st_.steps when it began
    float     staggerCalm_ = 0.0f;   // s on both feet with the capture point inside them
    float     staggerWheel_ = 0.0f;  // rad round of the arms' wheel staggering backwards
    int       testStepSide_ = -1;
    glm::vec3 testStepOffset_{0.0f};
    int       lastSwing_ = kRight;
    float     armOn_ = 0.0f, armGate_ = 0.0f;  // s the body has been reacting for (the arms join after armLatency)
    float     landing_ = 0.0f;  // s left of taking a landing on the legs (the hips may go far down)
    // Landing a drop (StartLanding, UpdateBalance): the hips' aim sinks at landV_, landD_ below where
    // they touched (landTop_ above the ground); held at the bottom landHoldT_ s, then up (landUp_).
    bool      land_ = false, landUp_ = false, landGave_ = false;
    float     landV_ = 0.0f, landD_ = 0.0f, landTop_ = 0.0f, landHoldT_ = 0.0f, landW_ = 0.0f, landT_ = 0.0f;
    // The heavy-landing clip, measured once: the hips' drop below its standing end, per frame; the
    // frames where the feet touch, the hips are lowest and are back up.
    const Clip*        landClip_     = nullptr;
    bool               landClipRead_ = false;
    std::vector<float> landDrop_;
    Pose               landPose_;
    std::vector<Xform> landG_;
    glm::quat          landHipsEnd_{1.0f, 0.0f, 0.0f, 0.0f};  // the clip's hips, standing at its end
    int                landTouchF_ = 0, landBottomF_ = 0, landUpF_ = 0;
    void  StartLanding(float speed);
    void  ReadLandClip();
    float LandPhase(float drop, bool rising) const;  // s into the clip whose hips are `drop` m down
    float     seated_  = 0.0f;  // s the buttocks have been down in this fall
    float     sinceLand_ = 1e3f;  // s since a stepping foot last came down
    float     lastTilt_ = -1.0f, tiltRate_ = 0.0f;  // deg, deg/s of the trunk's lean (smoothed)
    float     awkward_ = 0.0f;   // s calm on an awkward stance
    int       postures_ = 0;     // stances squared up since Start
    // Where each planted foot was put down (flat on the ground). The stance leg aims at this, not
    // at wherever the foot is this tick: a foot that slips does not drag its own target along.
    Xform     anchor_[2];
    bool      anchored_[2] = {false, false};
    bool      footFlat_[2] = {false, false};  // the ankle is laying a tipping planted foot flat
    // Where the centre of mass is held while both feet are down: taken from the body when it
    // settles on two feet, then drifting to the middle of the feet. A fixed point is what holds an
    // inverted pendulum up; aiming at wherever the body already is lets it topple.
    glm::vec3 comRef_{0.0f};
    bool      comRefSet_ = false;
    float     hipsY_     = 0.0f;  // the height the hips bone is held at (world y)
    bool      hipsYSet_  = false;
    float     gcShare_[2] = {0.0f, 0.0f};  // share of the weight each leg holds by feed-forward
    float     dtLast_     = 1.0f / 60.0f;
    glm::vec3 wantOff_{0.0f};     // where the pelvis is aimed across the ground, from where it is
    bool      wantOffSet_ = false;
    glm::vec3 lean_{0.0f};      // extra centre-of-mass offset (a hit pushes the body along it), decays
    float     leanTime_ = 0.0f;
    float     knock_ = 0.0f;    // balance strength lost to a heavy hit, recovers
    float     support_ = 0.0f;  // postural support this tick (0..1), set by the balance

    // Hits
    float     injury_[Ragdoll::PartCount] = {};  // 0 healthy .. 1 limp; recovers
    int       wound_ = -1;
    int       guardSide_ = -1;    // the hand that goes to it: chosen once (a wound in the middle of the
    float     guardOn_   = 0.0f;  // chest swapped hands every other tick); and how far that hand is on its way
    glm::vec3 woundLocal_{0.0f};  // in the wounded part's body frame
    float     woundTime_ = 0.0f;
    glm::vec3 flinchDir_{0.0f};  // the way the bullet went, character space
    float     flinch_ = 0.0f;    // how hard the body flinches from the last wound (0..1)
    float     hitFlex_[2] = {0.0f, 0.0f}, hitFlexT_[2] = {10.0f, 10.0f}, hitFlexW_[2] = {0.0f, 0.0f};  // per arm, the elbow covering a blow: how hard, since, now
    bool      hitFlexHigh_[2] = {false, false};  // up to the face (the other arm was struck) rather than across the chest
    int       armBias_ = 1;      // which arm leads this time (+1 left): two arms never do the same thing
    glm::vec3 give_{0.0f}, giveVel_{0.0f};  // rad the trunk's aim leans (character space x, z) and its rate
    glm::vec3 velSlow_{0.0f};               // the body's velocity averaged over trunkGiveLag, character space

    // Fall / ground / death
    glm::vec3 fallDir_{0.0f, 0.0f, 1.0f};
    glm::vec3 handFinger_[2]{}, handPalm_[2]{};  // hand bone frame: where the fingers point, where the palm faces
    float     palmW_[2] = {0.0f, 0.0f};          // 0..1: palm laid to the ground (UpdateFall)
    float     armStr_[2] = {1.0f, 1.0f};         // falling arm's strength, gives on the ground (UpdateFall)
    float     handDown_[2] = {0.0f, 0.0f};       // s left of "the hand is on the ground" since it last touched
    bool      armHeld_[2] = {false, false};      // the arm's pose taken as the hand met the ground (UpdateFall)
    glm::quat armHold_[2][2]{};                  // upper arm, forearm in the chest's frame then
    float     deathTime_ = 0.0f, strengthAtDeath_ = 1.0f;
    float     writhe_ = 0.0f;
    bool               match_ = false;  // MatchPose was asked for this tick
    glm::quat          matchRot_{1.0f, 0.0f, 0.0f, 0.0f};
    float              matchOff_ = 0.0f;  // rad the trunk still is from the pose it is rolling into
    std::vector<Xform> matchG_;
};

}  // namespace loco
