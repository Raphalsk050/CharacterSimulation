//   loco_tests balance [filter] [-v] [-t name=value ...]
//       What the active body DECIDES when it is pushed, read against what a person does. Each case
//       is a shove (impulse, direction, part) on the standing player. It prints the decisions as a
//       short timeline (when the capture point left the feet, when the arms moved and where to,
//       every step: which foot, where to, how long; when the balance was given up and why; what
//       touched the ground first; getting up), and then every decision that a person would not
//       have made, with the number and the human range it is judged by. No pictures: a wrong
//       decision shows as a line starting with "!".
//       -trace <dir>   also records every case to <dir>/<case>.trc (tests/BodyTrace.h; read with scripts/bodylab.py)
//       -shard i/n     runs only every n-th case, starting at the i-th (several processes side by side)
//       -list          prints the case names and stops
//
// Human ranges (reactive balance, young adults; Maki & McIlroy 1997/2006, Horak & Nashner 1986,
// Hof 2008, Pai & Patton 1997, Hsiao & Robinovitch 1998):
//   - Feet in place (ankle and hip strategy) while the capture point stays inside the feet; a step
//     once it leaves them. A push of dv = impulse / mass moves it by dv * sqrt(h / g), some 0.32 s * dv.
//   - Foot-off 0.15 - 0.45 s after the push; the swing lasts 0.15 - 0.40 s; the step goes where
//     the body falls; one or two steps recover up to ~0.6 m/s, three or four up to ~1 m/s forwards
//     (less sideways and backwards).
//   - The arms start within 0.1 - 0.3 s, away from the fall (they trail, then counterweight); the
//     head stays level within some 15 degrees; the trunk bends less than 30 degrees in a recovery.
//   - A fall is broken with the hands (they reach the ground before the trunk and the head).
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "BodyTrace.h"
#include "TestKit.h"

using namespace kit;

namespace {

struct StepRec {
    int       side = 0;
    float     lift = 0.0f, land = -1.0f;
    glm::vec3 from{0.0f}, to{0.0f};   // character space of the shove
    glm::vec3 fall{0.0f};             // where the capture point was heading at lift-off (unit, character space)
    float     outAtLift = 0.0f;       // capture point outside the feet at lift-off, m
    float     outAfter  = 1e3f;       // and 0.15 s after landing
    bool      loaded    = false;      // the weight was on this foot when it lifted
    float     liftY = 0.0f, topY = -1e3f;  // height of the foot at lift-off and at its highest
    bool      crossed   = false;      // the feet ended up on the wrong sides of each other
    bool      posture   = false;      // taken once calm, to square the feet up: not an answer to the push
};

struct Case {
    std::string name;
    int         part = Ragdoll::Torso;
    float       impulse = 0.0f, deg = 0.0f;
    int         kind = 0;                   // 0: an impulse put on the part; 1: a thing thrown at it; 2: a bullet;
                                            // 3: hit part of the way up a climb or a vault
    const char* lane = nullptr;             // kind 3: the lane climbed
    float       at = 0.0f;                  // kind 3: s into the move
    bool        wound = false;              // kind 3: shot (else shoved off)
    float       mass = 0.0f, speed = 0.0f;  // thrown
    float       radius = 0.0f;              // thrown: > 0 a ball, else a box (the padded ram when named so)
    int         weapon = 0;                 // bullet: 1 pistol, 2 rifle
};

struct Trace {
    // Decisions
    float     captureLeft = -1.0f, captureBack = -1.0f, maxOut = -1e3f;
    float     armsAt = -1.0f;
    glm::vec3 armPeak[2]{};  // largest displacement of each hand against the chest (character space)
    float     armPeakLen[2] = {0.0f, 0.0f};
    std::vector<StepRec> steps;
    float     gaveUpAt = -1.0f, gaveUpTilt = 0.0f, gaveUpHips = 0.0f, gaveUpOut = 0.0f;
    std::string gaveUpWhy;
    float     lostFor = 0.0f;         // s the body was past saving (tilt > 45 or hips < 60%) before it gave up
    int       firstGround = -1;
    bool      handsFirst = false, armsReached = false;
    float     groundAt = -1.0f, headHitAt = -1.0f, headHitSpeed = 0.0f, impact = 0.0f;
    float     getUpAt = -1.0f, standAt = -1.0f;
    // Peaks while still on its feet
    float     maxTilt = 0.0f, maxHeadTilt = 0.0f, maxHeadSpin = 0.0f, minHips = 1.0f, maxHandSpeed = 0.0f, maxFootSpeed = 0.0f, maxOver = 0.0f;
    int       overPart = -1;
    // The arms while the body reacts (0.15 - 0.60 s after the push): mean displacement of each hand
    // against the chest, character space.
    glm::vec3 armMean[2]{};
    // How it moves (a person gives, sways back, takes a while to be still; a machine does not)
    float     trunkTurn = 0.0f;     // deg the trunk line turned from where it was at the blow, at most
    float     trunkTurnEarly = 0.0f;  // the same within 0.5 s
    float     assistSum = 0.0f;     // share of the outside postural torque in use, summed over balance ticks
    int       balanceTicks = 0;
    float     pushPeak = 0.0f, pushPeakAt = 0.0f, pushBack = 1e3f, pushEnd = 0.0f;  // travel of the centre of mass along the push, m
    float     handoffSpeed = 0.0f;  // fastest bone in the 0.15 s after the animation took over again, rad/s
    float     armAsym = 0.0f;       // mean distance between the left hand and the mirror image of the right, 0.15-0.8 s
    int       armAsymN = 0;
    float     partKick = 0.0f;      // m the part that was hit moved against the pelvis in the first 0.12 s
    float     woundReach = 1e3f;    // nearest a hand came to the wound in 2 s, m
    float     poseSpeed = 0.0f;  // fastest bone rotation seen, rad/s (how much an animated body flinched)
    float     comPeak = 0.0f;    // fastest the whole body went in the first 0.3 s, m/s
    float     healthLost = 0.0f;
    bool      landed = true, alive = true;
    glm::vec3 reactMean{0.0f};  // what the controller took the fall direction to be, same window
    float     reactLevel = 0.0f;
    int       armSamples = 0;
    // End
    glm::vec3 feetEnd[2]{}, moved{0.0f};
    float     yawDrift = 0.0f;
    bool      fell = false, took = false;
    int       nan = 0;
    // The fall itself: when each part of the body was first borne up by the ground, how the body was
    // when it sat down, and how it lay afterwards. (s from the blow; < 0: never)
    float     seatAt = -1.0f, handAt = -1.0f, backAt = -1.0f, headDownAt = -1.0f, footAt = -1.0f;
    int       firstDown = -1;
    float     headDownSpeed = 0.0f, seatSpeed = 0.0f, seatKnee = 0.0f;
    bool      seatHandBack = false;      // a hand behind the shoulders (towards the fall) and below them as it sat
    float     seatHandLow = 1e3f;        // m above the floor of the lower hand then
    float     restHigh = 0.0f;           // s a hand was held more than 0.45 m up, 1 - 3 s after lying down
    float     restHighest = 0.0f, restHighestAt = -1.0f;
    float     fallAsym = 0.0f;
    int       fallAsymN = 0;
    float     tiltAtBlow = 0.0f;
    glm::vec3 fallVec{0.0f};  // the way the body was going when it was no longer on its feet (character space)
    float     nearHandAt = -1.0f;
    std::vector<std::string> flags;
    std::map<std::string, int>* tally = nullptr;

    void Flag(const char* kind, const char* fmt, ...) {
        char    buf[220];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(buf, sizeof buf, fmt, ap);
        va_end(ap);
        flags.push_back(std::string(kind) + ": " + buf);
        if (tally) ++(*tally)[kind];
    }
};

const char* DirName(const glm::vec3& d) {
    // character space: +x left, +z forward
    float a = Degrees(std::atan2(d.x, d.z));
    if (a < 0.0f) a += 360.0f;
    static const char* names[8] = {"forward", "forward-left", "left", "back-left", "back", "back-right", "right", "forward-right"};
    return names[static_cast<int>(std::floor((a + 22.5f) / 45.0f)) % 8];
}

// How fast a push of this direction can be and still be recovered by a person (m/s of the whole
// body). Forwards the legs can run under it; sideways and backwards they cannot.
float HumanLimit(const glm::vec3& dir) {
    float f = std::max(dir.z, 0.0f), b = std::max(-dir.z, 0.0f), s = std::abs(dir.x);
    return (1.05f * f * f + 0.65f * b * b + 0.75f * s * s) / std::max(f * f + b * b + s * s, 1e-4f);
}

int HumanSteps(float dvShare) {  // dv as a share of the limit above
    return dvShare < 0.38f ? 0 : dvShare < 0.62f ? 2 : dvShare < 0.85f ? 3 : 5;
}

}  // namespace

int RunBalanceAudit(int argc, char** argv) {
    std::string              filter;
    bool                     verbose = false;
    std::vector<std::string> sets;
    std::string              traceDir;
    int                      shard = 0, shards = 1;
    bool                     listOnly = false;
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "-v") verbose = true;
        else if (a == "-list") listOnly = true;
        else if (a == "-trace" && i + 1 < argc) traceDir = argv[++i];
        else if (a == "-shard" && i + 1 < argc) std::sscanf(argv[++i], "%d/%d", &shard, &shards);
        else if (a == "-t" && i + 1 < argc) sets.push_back(argv[++i]);
        else filter = a;
    }
    Simulation  sim;
    SimOptions  opt;
    std::string err;
    if (!sim.Init(opt, &err)) {
        std::fprintf(stderr, "## FAIL simulation init: %s\n", err.c_str());
        return 1;
    }
    const Skeleton& sk  = sim.Skel();
    const float     leg = sk.LegLength(kLeft);

    std::vector<Case> cases;
    for (float j : {15.0f, 25.0f, 40.0f, 55.0f, 75.0f, 100.0f}) {
        for (int d = 0; d < 8; ++d) {
            char n[48];
            std::snprintf(n, sizeof n, "chest_%03d_from_%03d", static_cast<int>(j), d * 45);
            cases.push_back({n, Ragdoll::Torso, j, 45.0f * d});
        }
    }
    for (int d = 0; d < 8; d += 2) {
        char n[48];
        std::snprintf(n, sizeof n, "hips_040_from_%03d", d * 45);
        cases.push_back({n, Ragdoll::Pelvis, 40.0f, 45.0f * d});
        std::snprintf(n, sizeof n, "head_020_from_%03d", d * 45);
        cases.push_back({n, Ragdoll::Head, 20.0f, 45.0f * d});
    }

    // Things thrown (real bodies that collide) and bullets.
    auto thrown = [&](const char* name, int part, float deg, float mass, float speed, float radius) {
        Case c;
        c.name = name, c.part = part, c.deg = deg, c.kind = 1, c.mass = mass, c.speed = speed, c.radius = radius, c.impulse = mass * speed;
        cases.push_back(c);
    };
    thrown("thrown_tennis_chest", Ragdoll::Torso, 180.0f, 0.058f, 25.0f, 0.033f);
    thrown("thrown_football_chest", Ragdoll::Torso, 180.0f, 0.43f, 20.0f, 0.11f);
    thrown("thrown_football_head", Ragdoll::Head, 90.0f, 0.43f, 18.0f, 0.11f);
    thrown("thrown_medball3_chest", Ragdoll::Torso, 180.0f, 3.0f, 8.0f, 0.12f);
    thrown("thrown_medball6_back", Ragdoll::Torso, 0.0f, 6.0f, 8.0f, 0.15f);
    thrown("thrown_sandbag_thigh", Ragdoll::ThighL, 270.0f, 12.0f, 6.0f, 0.0f);
    thrown("thrown_barrel_chest", Ragdoll::Torso, 180.0f, 28.0f, 5.0f, 0.28f);
    for (int d = 0; d < 4; ++d) {
        char n[48];
        std::snprintf(n, sizeof n, "ram_030_from_%03d", d * 90);
        thrown(n, Ragdoll::Torso, 90.0f * d, 6.0f, 5.0f, 0.0f);
        std::snprintf(n, sizeof n, "ram_045_from_%03d", d * 90);
        thrown(n, Ragdoll::Torso, 90.0f * d, 6.0f, 7.5f, 0.0f);
    }
    thrown("ram_020_from_000", Ragdoll::Torso, 0.0f, 6.0f, 20.0f / 6.0f, 0.0f);
    thrown("ram_075_from_000", Ragdoll::Torso, 0.0f, 6.0f, 12.5f, 0.0f);
    thrown("ram_075_from_180", Ragdoll::Torso, 180.0f, 6.0f, 12.5f, 0.0f);
    auto shot = [&](const char* name, int part, float deg, int weapon) {
        Case c;
        c.name = name, c.part = part, c.deg = deg, c.kind = 2, c.weapon = weapon;
        c.impulse = (weapon == 2 ? PropLibrary::Rifle() : PropLibrary::Pistol()).weapon.impulse;
        cases.push_back(c);
    };
    shot("shot_pistol_forearm", Ragdoll::ForeArmL, 180.0f, 1);
    shot("shot_pistol_thigh", Ragdoll::ThighR, 180.0f, 1);
    shot("shot_pistol_calf", Ragdoll::CalfL, 90.0f, 1);
    shot("shot_pistol_chest", Ragdoll::Torso, 180.0f, 1);
    shot("shot_pistol_head", Ragdoll::Head, 180.0f, 1);
    shot("shot_rifle_chest", Ragdoll::Torso, 135.0f, 2);
    shot("shot_rifle_thigh", Ragdoll::ThighL, 0.0f, 2);
    // Knocked off a climb or a vault, from the front, going back down the way it came up.
    auto climbing = [&](const char* name, const char* lane, float at, bool wound) {
        Case c;
        c.name = name, c.kind = 3, c.lane = lane, c.at = at, c.wound = wound, c.deg = 180.0f;
        c.impulse = wound ? 8.0f : 45.0f;
        cases.push_back(c);
    };
    climbing("climb_shot_04", "climb2", 0.4f, true);
    climbing("climb_shot_07", "climb2", 0.7f, true);  // the tour's (segment 27)
    climbing("climb_shot_10", "climb2", 1.0f, true);
    climbing("climb_shot_15", "climb2", 1.5f, true);
    climbing("climb_shot_20", "climb2", 2.0f, true);
    climbing("climb_shove_10", "climb2", 1.0f, false);
    climbing("climb25_shot_15", "climb2_5", 1.5f, true);
    climbing("ledge_shot_04", "mantle1_5", 0.4f, true);
    climbing("ledge_shove_08", "mantle1_5", 0.8f, false);

    if (listOnly) {
        for (const Case& cs : cases)
            if (filter.empty() || cs.name.find(filter) != std::string::npos) std::puts(cs.name.c_str());
        return 0;
    }
    std::map<std::string, int> tally;
    int                        ran = 0, flagged = 0, fell = 0, index = -1;
    BodyTrace                  trace;
    std::printf("#Q balance decisions against what a person does; '!' = a person would not have done that\n");
    for (const Case& cs : cases) {
        if (!filter.empty() && cs.name.find(filter) == std::string::npos) continue;
        if (++index % std::max(shards, 1) != shard) continue;
        sim.Reset();
        sim.TeleportPlayerTo(cs.kind == 3 ? std::string("trav_") + cs.lane + "_near" : std::string("shove"));
        Character& p = sim.Player();
        for (const std::string& kv : sets) {
            size_t eq = kv.find('=');
            if (eq == std::string::npos) continue;
            float             v = static_cast<float>(std::atof(kv.c_str() + eq + 1));
            std::string       k = kv.substr(0, eq);
            ActiveBodyTuning& t = p.Body().tuning;
            const std::pair<const char*, float*> keys[] = {{"armReact", &t.armReact}, {"armShift", &t.armShift}, {"armReactHz", &t.armReactHz},
                                                           {"trunkReact", &t.trunkReact}, {"headLook", &t.headLook}, {"reactAt", &t.reactAt},
                                                           {"reactFull", &t.reactFull}, {"stepTime", &t.stepTime}, {"stepMax", &t.stepMax},
                                                           {"stepOvershoot", &t.stepOvershoot}, {"fallTilt", &t.fallTilt}, {"armHz", &t.armHz},
                                                           {"settleSpeed", &t.settleSpeed}, {"stepAlternate", &t.stepAlternate}, {"stepLift", &t.stepLift},
                                                           {"supportShare", &t.supportShare}, {"supportReact", &t.supportReact}, {"trunkGiveHz", &t.trunkGiveHz},
                                                           {"trunkGiveDamping", &t.trunkGiveDamping}, {"armGiveDamping", &t.armGiveDamping}, {"reactCrouch", &t.reactCrouch},
                                                           {"stepLiftPerM", &t.stepLiftPerM}, {"stepLiftMin", &t.stepLiftMin}, {"stepLiftMax", &t.stepLiftMax},
                                                           {"stepTimePerM", &t.stepTimePerM}, {"stepTimeMax", &t.stepTimeMax}, {"recoverTime", &t.recoverTime},
                                                           {"flinchCurl", &t.flinchCurl}, {"flinchGive", &t.flinchGive}, {"flinchTwist", &t.flinchTwist},
                                                           {"flinchDuck", &t.flinchDuck}, {"trunkGive", &t.trunkGive}, {"trunkGiveLag", &t.trunkGiveLag}, {"trunkGiveMax", &t.trunkGiveMax}, {"headLevel", &t.headLevel}, {"trunkGiveRate", &t.trunkGiveRate}, {"trunkGiveZeta", &t.trunkGiveZeta}, {"hipsDrop", &t.hipsDrop}, {"hipsRise", &t.hipsRise}, {"trunkHz", &t.trunkHz},
                                                           {"doubleDamping", &t.doubleDamping}, {"stanceDamping", &t.stanceDamping}, {"stanceHz", &t.stanceHz}, {"swingHz", &t.swingHz},
                                                           {"swingSpeed", &t.swingSpeed}, {"armLatency", &t.armLatency}, {"armEase", &t.armEase},
                                                           {"staggerFrom", &t.staggerFrom}, {"staggerFull", &t.staggerFull}, {"staggerShort", &t.staggerShort},
                                                           {"staggerLean", &t.staggerLean}, {"staggerAhead", &t.staggerAhead}, {"staggerTire", &t.staggerTire},
                                                           {"staggerLegs", &t.staggerLegs}, {"armGive", &t.armGive}, {"armRegain", &t.armRegain},
                                                           {"armFloor", &t.armFloor}, {"palmTime", &t.palmTime}, {"palmGap", &t.palmGap},
                                                           {"catchAhead", &t.catchAhead}, {"catchShoulder", &t.catchShoulder},
                                                           {"hitFlexIn", &t.hitFlexIn}, {"hitFlexOut", &t.hitFlexOut}, {"hitFlexHold", &t.hitFlexHold},
                                                           {"landBrake", &t.landBrake}, {"landSquat", &t.landSquat}, {"landHold", &t.landHold},
                                                           {"landRise", &t.landRise}, {"landHz", &t.landHz}, {"landTilt", &t.landTilt}, {"landEccentric", &t.landEccentric}, {"landFloor", &t.landFloor}, {"landLegsAt", &t.landLegsAt}, {"landShift", &t.landShift}, {"landAimMax", &t.landAimMax}, {"landLead", &t.landLead}, {"landLegsLean", &t.landLegsLean}, {"landDamping", &t.landDamping}, {"landAhead", &t.landAhead}, {"landStuck", &t.landStuck}, {"landReady", &t.landReady}, {"landLegsWorldAt", &t.landLegsWorldAt}, {"landTiltMost", &t.landTiltMost}};
            for (const auto& [name, ptr] : keys)
                if (k == name) *ptr = v;
            if (k == "maxSteps") t.maxSteps = static_cast<int>(v);
            if (k == "armHold") t.armHold = v != 0.0f;
            if (k == "hitFlexOn") t.hitFlexOn = v != 0.0f;
            if (k == "landOn") t.landOn = v != 0.0f;
        }
        Run(sim, 0.3f, nullptr);
        const float floorY = p.Position().y;
        const float standHips = p.GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos.y - floorY;
        const glm::quat headStand = p.GetRagdoll().PartPose(Ragdoll::Head).rot;
        if (!traceDir.empty()) {
            const glm::vec3 d0(std::sin(Radians(cs.deg)), 0.0f, std::cos(Radians(cs.deg)));
            char            meta[400];
            std::snprintf(meta, sizeof meta, "\"case\":\"%s\",\"part\":%d,\"kind\":%d,\"impulse\":%.3f,\"dir\":[%.4f,0,%.4f],\"dv\":%.4f,\"limit\":%.3f,\"thrownMass\":%.3f,\"thrownSpeed\":%.3f,\"weapon\":%d",
                          cs.name.c_str(), cs.part, cs.kind, cs.impulse, d0.x, d0.z, cs.impulse / p.GetRagdoll().TotalMass(), HumanLimit(d0), cs.mass, cs.speed, cs.weapon);
            trace.Begin(sim, traceDir + "/" + cs.name + ".trc", meta);
        }
        Run(sim, 0.3f, nullptr, nullptr, [&](float) { trace.Sample(sim, kDt); });
        bool started = cs.kind != 3;
        if (cs.kind == 3) {
            // Up to the moment of the blow, as the traverse scenarios do it.
            const int before = p.Traversal().started;
            float     since  = -1.0f;
            for (float t = 0.0f; t < 6.0f && since < cs.at; t += kDt) {
                PlayerControls in;
                in.jump = t >= 0.25f - 0.5f * kDt && t < 0.25f + 0.5f * kDt;
                sim.Step(in, kDt);
                trace.Sample(sim, kDt);
                if (p.Traversal().started > before && p.Traversal().active) since = since < 0.0f ? 0.0f : since + kDt;
                else if (since >= 0.0f) break;
            }
            started = since >= cs.at;
            if (!started) std::printf("#Q    ! %s: the move never got that far\n", cs.name.c_str());
        }
        if (!started) continue;
        const Ragdoll&    rd   = p.GetRagdoll();
        const ActiveBody& body = p.Body();
        const glm::quat   face = YawQuat(p.Yaw());
        const glm::quat   toChar = glm::conjugate(face);
        const glm::vec3   origin = p.Position();
        const glm::vec3   dir  = glm::vec3(std::sin(Radians(cs.deg)), 0.0f, std::cos(Radians(cs.deg)));  // character space
        const float       dv   = cs.impulse / rd.TotalMass();
        const float       limit = HumanLimit(dir);
        const float       yaw0 = p.Yaw();
        glm::vec3         point = cs.part == Ragdoll::Torso ? p.ChestWorld() : rd.PartPose(cs.part).pos;
        const float       health0 = p.Health();
        Trace tr;
        tr.tally = &tally;
        if (cs.kind == 0) {
            p.Push(cs.part, face * dir * cs.impulse, point);
            trace.MarkZero();
        } else if (cs.kind == 1) {
            // A real body, launched 1.8 m away; the trace starts when it lands.
            const bool ram = cs.name.find("ram") != std::string::npos;
            PropDef    def;
            def.name        = ram ? "ram" : "thrown";
            def.mass        = cs.mass;
            def.restitution = ram ? 0.02f : 0.25f;
            def.harm        = ram ? 0.0f : 1.0f;
            if (cs.radius > 0.0f) def.shape.type = ShapeDesc::Sphere, def.shape.radius = cs.radius;
            else def.shape.type = ShapeDesc::Box, def.shape.half = ram ? glm::vec3(0.07f, 0.07f, 0.30f) : glm::vec3(0.16f, 0.11f, 0.24f);
            trace.SetProp(sim.Launch(def, point - face * dir * 1.8f, point, cs.speed));
            tr.landed = false;
            for (int i = 0; i < 120 && !tr.landed; ++i) {
                Run(sim, kDt, nullptr);
                trace.Sample(sim, kDt);
                for (const auto& e : sim.Events()) tr.landed = tr.landed || (e.type == SimEvent::Thump && e.character == 0);
                tr.landed = tr.landed || p.State() == BodyState::Ragdoll;
            }
            trace.MarkZero();
        } else if (cs.kind == 3) {
            if (cs.wound) {
                HitInfo h;
                h.part    = Ragdoll::Torso;
                h.bullet  = true;
                h.point   = p.ChestWorld();
                h.dir     = -p.Forward();
                h.impulse = cs.impulse;
                h.damage  = 20.0f;
                p.OnHit(h);
            } else {
                p.Push(Ragdoll::Torso, -p.Forward() * cs.impulse, p.ChestWorld());
            }
            trace.MarkZero();
        } else {
            BulletShot bs;
            bs.shooter = -1;
            bs.from    = point - face * dir * 8.0f;
            bs.dir     = face * dir;
            bs.weapon  = (cs.weapon == 2 ? PropLibrary::Rifle() : PropLibrary::Pistol()).weapon;
            sim.Fire(bs);
            trace.MarkZero();
        }
        // (Part way up a climb the head is already bent far over the edge: level is as it stands.)
        const glm::quat head0 = cs.kind == 3 ? headStand : rd.PartPose(Ragdoll::Head).rot;
        glm::vec3       trunk0(0.0f), com0(0.0f), partRel0(0.0f);
        const glm::vec3 woundLocal = rd.PartPose(cs.part).Inverse().Apply(point);
        glm::vec3       hand0[2];
        bool            first = true;
        int             lastSteps = 0, open = -1;
        BodyMode        lastMode = BodyMode::Off;
        BodyState       lastState = p.State();
        float           t = 0.0f, done = 0.0f;
        auto chestRel = [&](int part) { return toChar * (rd.PartPose(part).pos - rd.BoneWorld(Ragdoll::Torso).pos); };
        // The surface the body is lying or landing on, from its own lowest part (it may be the top
        // of a wall, not the floor the case started from).
        auto under = [&]() {
            float y = 1e9f;
            for (int part : {Ragdoll::Pelvis, Ragdoll::Spine, Ragdoll::Torso, Ragdoll::Head, Ragdoll::FootL, Ragdoll::FootR})
                y = std::min(y, rd.PartPose(part).pos.y);
            return y - 0.08f;
        };
        auto each = [&](float) {
            t += kDt;
            trace.Sample(sim, kDt);
            for (const auto& g : p.Globals()) tr.nan += std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w) ? 0 : 1;
            tr.poseSpeed    = std::max(tr.poseSpeed, p.Metrics().poseSpeed);
            BodyState state = p.State();
            if (state != lastState) {
                if (state == BodyState::GetUp && tr.getUpAt < 0.0f) tr.getUpAt = t;
                if (state == BodyState::Locomotion && tr.took && tr.standAt < 0.0f) tr.standAt = t;
                lastState = state;
            }
            if (state != BodyState::Ragdoll) {
                if (tr.standAt >= 0.0f) {
                    if (done < 0.15f) tr.handoffSpeed = std::max(tr.handoffSpeed, p.Metrics().poseSpeed);
                    done += kDt;
                }
                return;
            }
            tr.took              = true;
            if (t < 0.3f) tr.comPeak = std::max(tr.comPeak, glm::length(Flatten(rd.ComVelocity())));
            if (std::getenv("LOCO_BALANCE_TRACE") && t < 0.7f) {
                const auto& ss = body.State();
                glm::vec3   cv = rd.ComVelocity();
                std::printf("#T %.3f %-8s hips %.2f tilt %4.1f planted %d%d steps %d swing %d cpOut %+.2f comV %+.2f %+.2f %+.2f knee %.2f %.2f strength %.2f feetY %.2f %.2f maxSpeed %.1f\n", t,
                            ToString(body.Mode()), ss.hipsHeight, ss.tilt, ss.planted[0], ss.planted[1], ss.steps, ss.swingSide, std::min(ss.captureOut, 9.0f), cv.x, cv.y, cv.z,
                            rd.HingeFlex(Ragdoll::CalfL), rd.HingeFlex(Ragdoll::CalfR), ss.strength, rd.PartPose(Ragdoll::FootL).pos.y, rd.PartPose(Ragdoll::FootR).pos.y, rd.MaxSpeed());
            }
            const auto&    s     = body.State();
            const BodyMode mode  = body.Mode();
            const bool     onFeet = mode == BodyMode::Balance;
            if (t <= kDt * 1.5f) tr.tiltAtBlow = s.tilt;
            if (mode != BodyMode::Balance) {
                // The way down, and lying there.
                // (Not the drop off a climb itself: the way it goes once it falls.)
                if (glm::length(tr.fallVec) < 0.5f && mode != BodyMode::Airborne) {
                    glm::vec3 v = toChar * Flatten(s.comVel);
                    if (glm::length(v) < 0.3f) v = toChar * Flatten(rd.BoneWorld(Ragdoll::Torso).pos - rd.BoneWorld(Ragdoll::Pelvis).pos);
                    tr.fallVec = SafeNormalize(v, dir);
                }
                const int sideHand = tr.fallVec.x > 0.0f ? Ragdoll::HandL : Ragdoll::HandR;
                const int sideArm = tr.fallVec.x > 0.0f ? Ragdoll::ForeArmL : Ragdoll::ForeArmR;
                if ((s.supported[sideHand] || s.supported[sideArm]) && tr.nearHandAt < 0.0f && s.fallHeight < 0.8f) tr.nearHandAt = t;
                const bool seat = s.supported[Ragdoll::Pelvis];
                const bool hand = s.supported[Ragdoll::HandL] || s.supported[Ragdoll::HandR] || s.supported[Ragdoll::ForeArmL] || s.supported[Ragdoll::ForeArmR];
                const bool back = s.supported[Ragdoll::Spine] || s.supported[Ragdoll::Torso];
                const bool foot = s.supported[Ragdoll::FootL] || s.supported[Ragdoll::FootR];
                if (tr.firstDown < 0 && s.fallHeight < 0.8f) {  // (not the edge it is dropping from)
                    for (int part = 0; part < Ragdoll::PartCount; ++part)
                        if (s.supported[part] && (tr.firstDown < 0 || part == Ragdoll::FootL || part == Ragdoll::FootR)) tr.firstDown = part;
                }
                if (foot && tr.footAt < 0.0f && s.fallHeight < 1.2f) tr.footAt = t;
                if (hand && tr.handAt < 0.0f && s.fallHeight < 0.8f) tr.handAt = t;
                if (back && tr.backAt < 0.0f) tr.backAt = t;
                if (s.supported[Ragdoll::Head] && tr.headDownAt < 0.0f) tr.headDownAt = t, tr.headDownSpeed = glm::length(rd.PartVelocity(Ragdoll::Head));
                if (seat && tr.seatAt < 0.0f) {
                    tr.seatAt    = t;
                    tr.seatSpeed = glm::length(rd.PartVelocity(Ragdoll::Pelvis));
                    tr.seatKnee  = Degrees(std::max(rd.HingeFlex(Ragdoll::CalfL), rd.HingeFlex(Ragdoll::CalfR)));
                    const glm::vec3 chest = rd.BoneWorld(Ragdoll::Torso).pos;
                    // Where the back is going: from the hips to the chest across the ground.
                    const glm::vec3 to = SafeNormalize(Flatten(chest - rd.BoneWorld(Ragdoll::Pelvis).pos), face * dir);
                    for (int part : {Ragdoll::HandL, Ragdoll::HandR}) {
                        const glm::vec3 h = rd.PartPose(part).pos;
                        tr.seatHandLow    = std::min(tr.seatHandLow, h.y - (rd.PartPose(Ragdoll::Pelvis).pos.y - 0.12f));
                        tr.seatHandBack   = tr.seatHandBack || (glm::dot(Flatten(h - chest), to) > -0.10f && h.y < chest.y - 0.10f);
                    }
                }
                if (tr.groundAt < 0.0f && mode != BodyMode::Ground && mode != BodyMode::Limp) {
                    const glm::vec3 l = chestRel(Ragdoll::HandL), r2 = chestRel(Ragdoll::HandR);
                    tr.fallAsym += glm::length(l - glm::vec3(-r2.x, r2.y, r2.z));
                    ++tr.fallAsymN;
                }
                // (Up to the get-up, the getting ready included: that is where an arm swung up into the air.)
                if (tr.groundAt >= 0.0f && t > tr.groundAt + 1.0f && state == BodyState::Ragdoll) {
                    const float high = std::max(rd.PartPose(Ragdoll::HandL).pos.y, rd.PartPose(Ragdoll::HandR).pos.y) - under();
                    if (high > tr.restHighest) tr.restHighest = high, tr.restHighestAt = t;
                    // Rolling over to rise, the top arm goes over the body: shoulder width up.
                    if (high > (body.State().matching ? 0.60f : 0.40f)) tr.restHigh += kDt;
                }
            }
            if (first) {
                for (int h = 0; h < 2; ++h) hand0[h] = chestRel(h == 0 ? Ragdoll::HandL : Ragdoll::HandR);
                trunk0   = rd.PartPose(Ragdoll::Torso).rot * kUp;  // the chest's own up: how the trunk is turned, not where it is
                com0     = s.com;
                partRel0 = rd.PartPose(cs.part).pos - rd.PartPose(Ragdoll::Pelvis).pos;
                first    = false;
            }
            // (Off a climb the arms answer on the way down, before it is on its feet.)
            if (cs.kind == 3 && tr.armsAt < 0.0f)
                for (int h = 0; h < 2; ++h)
                    if (glm::length(chestRel(h == 0 ? Ragdoll::HandL : Ragdoll::HandR) - hand0[h]) > 0.06f) tr.armsAt = t;
            if (t < 0.12f) tr.partKick = std::max(tr.partKick, glm::length(rd.PartPose(cs.part).pos - rd.PartPose(Ragdoll::Pelvis).pos - partRel0));
            if (t < 2.0f) {
                glm::vec3 w = rd.PartPose(cs.part).Apply(woundLocal);
                for (int hp : {Ragdoll::HandL, Ragdoll::HandR}) {
                    if (hp != cs.part) tr.woundReach = std::min(tr.woundReach, glm::distance(rd.PartPose(hp).pos, w));
                }
            }
            if (onFeet) {
                {
                    glm::vec3 trunk = rd.PartPose(Ragdoll::Torso).rot * kUp;
                    float     turn  = Degrees(std::acos(std::clamp(glm::dot(trunk, trunk0), -1.0f, 1.0f)));
                    tr.trunkTurn    = std::max(tr.trunkTurn, turn);
                    if (t < 0.5f) tr.trunkTurnEarly = std::max(tr.trunkTurnEarly, turn);
                    tr.assistSum += s.assist;
                    ++tr.balanceTicks;
                    float along = glm::dot(toChar * Flatten(s.com - com0), dir);
                    if (along > tr.pushPeak) tr.pushPeak = along, tr.pushPeakAt = t, tr.pushBack = along;
                    tr.pushBack = std::min(tr.pushBack, along);
                    tr.pushEnd  = along;
                    if (t >= 0.15f && t <= 0.8f) {
                        glm::vec3 l = chestRel(Ragdoll::HandL) - hand0[0], r2 = chestRel(Ragdoll::HandR) - hand0[1];
                        tr.armAsym += glm::length(l - glm::vec3(-r2.x, r2.y, r2.z));
                        ++tr.armAsymN;
                    }
                }
                if (s.captureOut < 100.0f) tr.maxOut = std::max(tr.maxOut, s.captureOut);  // (1000: no foot down)
                if (s.captureOut > 0.0f && tr.captureLeft < 0.0f) tr.captureLeft = t;
                if (s.captureOut < -0.02f && tr.captureLeft >= 0.0f && tr.captureBack < 0.0f && !tr.steps.empty()) tr.captureBack = t;
                tr.maxTilt = std::max(tr.maxTilt, s.tilt);
                glm::vec3 up = rd.PartPose(Ragdoll::Head).rot * glm::conjugate(head0) * kUp;
                tr.maxHeadTilt = std::max(tr.maxHeadTilt, Degrees(std::acos(std::clamp(up.y, -1.0f, 1.0f))));
                tr.maxHeadSpin = std::max(tr.maxHeadSpin, glm::length(rd.PartAngularVelocity(Ragdoll::Head)));
                tr.minHips     = std::min(tr.minHips, s.hipsHeight / std::max(standHips, 0.1f));
                const glm::vec3 cv = rd.ComVelocity();
                for (int h = 0; h < 2; ++h) {
                    int       hp = h == 0 ? Ragdoll::HandL : Ragdoll::HandR, fp = h == 0 ? Ragdoll::FootL : Ragdoll::FootR;
                    glm::vec3 d  = chestRel(hp) - hand0[h];
                    if (glm::length(d) > tr.armPeakLen[h]) tr.armPeakLen[h] = glm::length(d), tr.armPeak[h] = d;
                    if (glm::length(d) > 0.06f && tr.armsAt < 0.0f) tr.armsAt = t;
                    tr.maxHandSpeed = std::max(tr.maxHandSpeed, glm::length(rd.PartVelocity(hp) - cv));
                    tr.maxFootSpeed = std::max(tr.maxFootSpeed, glm::length(rd.PartVelocity(fp) - cv));
                }
                for (int j = 1; j < Ragdoll::PartCount; ++j) {
                    float over = rd.Joint(j).overLimit;
                    if (over > tr.maxOver) tr.maxOver = over, tr.overPart = j;
                }
                if (t >= 0.15f && t <= 0.60f) {
                    for (int h = 0; h < 2; ++h) tr.armMean[h] += chestRel(h == 0 ? Ragdoll::HandL : Ragdoll::HandR) - hand0[h];
                    tr.reactMean  += body.ReactionDir();
                    tr.reactLevel += body.Reaction();
                    ++tr.armSamples;
                }
                if (s.tilt > 45.0f || s.hipsHeight < 0.6f * standHips) tr.lostFor += kDt;
                // Steps
                auto footChar = [&](int side) { return toChar * (rd.PartPose(side == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos - origin); };
                if (s.steps > lastSteps) {
                    if (open >= 0 && tr.steps[static_cast<size_t>(open)].land < 0.0f) {
                        StepRec& o = tr.steps[static_cast<size_t>(open)];
                        o.land = t, o.to = footChar(o.side);
                    }
                    StepRec st;
                    st.side      = s.swingSide;
                    st.lift      = t;
                    st.from      = footChar(st.side);
                    st.liftY     = st.from.y;
                    // Where the body is going: its velocity, or the capture point when it hardly moves.
                    glm::vec3 vel = toChar * Flatten(s.comVel);
                    st.fall       = glm::length(vel) > 0.15f ? glm::normalize(vel) : SafeNormalize(toChar * Flatten(s.capture - s.support), dir);
                    st.outAtLift  = std::min(s.captureOut, 9.99f);
                    glm::vec3 com = toChar * (s.com - origin), other = footChar(1 - st.side);
                    st.loaded     = glm::length(Flatten(com - st.from)) + 0.04f < glm::length(Flatten(com - other));
                    st.posture    = s.postureStep;
                    tr.steps.push_back(st);
                    open      = static_cast<int>(tr.steps.size()) - 1;
                    lastSteps = s.steps;
                }
                if (open >= 0) {
                    StepRec& o = tr.steps[static_cast<size_t>(open)];
                    if (o.land < 0.0f) o.topY = std::max(o.topY, footChar(o.side).y);
                    if (o.land < 0.0f && t > o.lift + 0.05f && s.planted[o.side]) {
                        o.land = t, o.to = footChar(o.side);
                        glm::vec3 l = footChar(kLeft), r = footChar(kRight);
                        o.crossed   = l.x < r.x - 0.02f;
                    }
                    if (o.land >= 0.0f && t >= o.land + 0.15f && o.outAfter > 1e2f) o.outAfter = std::min(s.captureOut, 9.99f);
                }
                for (int sd = 0; sd < 2; ++sd) tr.feetEnd[sd] = footChar(sd);
            }
            if (mode != lastMode) {
                if (mode == BodyMode::Fall && tr.gaveUpAt < 0.0f) {
                    tr.gaveUpAt = t, tr.gaveUpTilt = s.tilt, tr.gaveUpHips = s.hipsHeight / std::max(standHips, 0.1f), tr.gaveUpOut = s.captureOut;
                    tr.gaveUpWhy = s.lostReason ? s.lostReason : "";
                    tr.fell      = true;
                }
                if ((mode == BodyMode::Ground || mode == BodyMode::Limp) && tr.groundAt < 0.0f) {
                    tr.groundAt = t, tr.fell = true;
                    if (tr.gaveUpAt < 0.0f) {
                        // Straight to the ground, with no fall in between: say why and from what.
                        char why[120];
                        std::snprintf(why, sizeof why, "%s -> %s, was %s, tilt %.0f, hips %.0f%%", s.lostReason ? s.lostReason : "", ToString(mode), ToString(lastMode), s.tilt,
                                      100.0f * s.hipsHeight / std::max(standHips, 0.1f));
                        tr.gaveUpWhy = why;
                    }
                }
                lastMode = mode;
            }
            if (tr.fell) {
                tr.firstGround = s.firstGroundPart;
                tr.handsFirst  = tr.handsFirst || s.handsFirst;
                tr.armsReached = tr.armsReached || s.handReach[0] || s.handReach[1];
                tr.impact      = std::max(tr.impact, s.impactSpeed);
                if (s.touching[Ragdoll::Head] && tr.headHitAt < 0.0f) tr.headHitAt = t, tr.headHitSpeed = glm::length(rd.PartVelocity(Ragdoll::Head));
            }
        };
        while (t < 14.0f && done < 0.5f && (tr.took || t < 2.5f)) Run(sim, 0.25f, nullptr, nullptr, each);
        tr.healthLost = health0 - p.Health();
        tr.alive      = p.Alive();
        tr.moved    = toChar * (p.Position() - origin);
        tr.yawDrift = Degrees(std::abs(AngleDiff(p.Yaw(), yaw0)));

        // ---- judged against a person ---------------------------------------------------------
        const float share = cs.kind == 3 ? 1.0f : dv / limit;
        // A step taken once the body is calm, to bring an awkward stance back under the hips, is not
        // an answer to the push: the reactive rules below judge only the others.
        std::vector<StepRec> react;
        int                  postureSteps = 0;
        for (const StepRec& st : tr.steps) {
            if (st.posture) ++postureSteps;
            else react.push_back(st);
        }
        const int nSteps = static_cast<int>(react.size());
        if (tr.nan) tr.Flag("nan", "%d non-finite bone values", tr.nan);
        if (!tr.took && cs.kind == 0) tr.Flag("ignored", "the push did not reach the physical body");
        if (cs.kind == 1) {
            // What the collision can give the body: between sticking (m v / (M + m)) and bouncing
            // straight back (twice that).
            const float stick = cs.mass * cs.speed / (rd.TotalMass() + cs.mass);
            if (!tr.landed) tr.Flag("missed", "the thing thrown never reached the body");
            if (tr.took && tr.comPeak < 0.5f * stick) tr.Flag("hit_too_soft", "the body left at %.2f m/s; the collision gives %.2f to %.2f", tr.comPeak, stick, 2.0f * stick);
            if (tr.took && tr.comPeak > 2.3f * stick + 0.05f) tr.Flag("hit_too_hard", "the body left at %.2f m/s; the collision gives %.2f to %.2f", tr.comPeak, stick, 2.0f * stick);
            if (!tr.took && cs.impulse >= 2.0f && tr.poseSpeed < 0.6f) tr.Flag("unfelt", "%.1f N s landed and nothing moved (fastest bone %.2f rad/s)", cs.impulse, tr.poseSpeed);
            if (!tr.took && cs.impulse >= 15.0f) tr.Flag("shrugged_off", "%.0f N s landed and the body stayed in its animation", cs.impulse);
        }
        if (cs.kind == 2) {
            // A bullet weighs grams: it does not throw anyone back. It hurts: the part hit gives way.
            if (tr.poseSpeed < 1.0f) tr.Flag("unfelt", "shot and nothing moved (fastest bone %.2f rad/s)", tr.poseSpeed);
            if (tr.alive && glm::length(Flatten(tr.moved)) > 0.6f && !tr.fell) tr.Flag("bullet_shoves", "a bullet moved the standing body %.2f m", glm::length(Flatten(tr.moved)));
            if (tr.took && tr.comPeak > 0.7f && !Ragdoll::IsLeg(cs.part)) tr.Flag("bullet_throws", "a bullet sent the body off at %.2f m/s", tr.comPeak);
            if (Ragdoll::IsLeg(cs.part) && tr.alive && !tr.took) tr.Flag("leg_shot_shrugged", "shot in the %s and the leg went on carrying the body as before", RagdollPartName(cs.part));
            if (cs.part == Ragdoll::Head && tr.alive) tr.Flag("head_shot_survived", "shot in the head and alive (lost %.0f of %.0f health)", tr.healthLost, health0);
        }
        // (A leg that is shot gives way: going down is what a person does, and no push is being judged.)
        const bool legShot = cs.kind == 2 && Ragdoll::IsLeg(cs.part);
        if (legShot) {
            int hops = 0;
            for (const StepRec& st : react) hops += st.side == Ragdoll::SideOf(cs.part) ? 1 : 0;
            if (hops > 2) tr.Flag("hops_on_shot_leg", "%d steps taken with the leg that was shot", hops);
            if (!tr.fell && react.empty() && tr.minHips > 0.93f) tr.Flag("leg_shot_shrugged", "shot in the %s and it went on carrying the body (hips never below %.0f%%)", RagdollPartName(cs.part), tr.minHips * 100.0f);
        }
        if (tr.fell && share < 0.8f && !legShot) tr.Flag("fell_easily", "fell at dv %.2f m/s; a person recovers up to ~%.2f going %s", dv, limit, DirName(dir));
        if (!tr.fell && share > 1.6f) tr.Flag("superhuman", "kept its feet at dv %.2f m/s; a person falls beyond ~%.2f going %s", dv, limit * 1.3f, DirName(dir));
        if (!tr.fell && nSteps > HumanSteps(share)) tr.Flag("too_many_steps", "%d steps; a person takes at most %d for dv %.2f m/s", nSteps, HumanSteps(share), dv);
        if (tr.fell && nSteps > HumanSteps(share) + 2 && !legShot) tr.Flag("stumbled_on", "%d steps before falling; a person takes %d at most or goes down sooner", nSteps, HumanSteps(share));
        if (postureSteps > 2) tr.Flag("restless", "%d steps to square the feet up once calm; a person takes one or two", postureSteps);
        if (nSteps == 0 && !tr.fell && tr.maxOut > 0.06f) tr.Flag("no_step", "capture point %.2f m outside the feet and no step", tr.maxOut);
        if (nSteps > 0 && tr.maxOut < -0.02f && react[0].outAtLift < -0.03f)
            tr.Flag("needless_step", "stepped with the capture point %.2f m inside the feet", -react[0].outAtLift);
        for (int i = 0; i < nSteps; ++i) {
            const StepRec& st = react[static_cast<size_t>(i)];
            glm::vec3      d  = Flatten(st.to - st.from);
            float          len = glm::length(d), dur = st.land - st.lift;
            if (st.land < 0.0f) {
                if (!tr.fell) tr.Flag("step_unfinished", "step %d (%s) never landed", i + 1, st.side == kLeft ? "L" : "R");
                continue;
            }
            if (i == 0 && st.lift < 0.10f) tr.Flag("step_too_soon", "first foot off %.2f s after the push; a person needs 0.15-0.45 s", st.lift);
            if (i == 0 && tr.captureLeft >= 0.0f && st.lift - tr.captureLeft > 0.55f)
                tr.Flag("step_late", "first foot off %.2f s after the capture point left the feet", st.lift - tr.captureLeft);
            if (dur < 0.10f) tr.Flag("step_too_quick", "step %d took %.2f s; a reactive step swings 0.15-0.40 s", i + 1, dur);
            if (dur > 0.60f) tr.Flag("step_too_slow", "step %d took %.2f s", i + 1, dur);
            if (len < 0.07f) tr.Flag("shuffle", "step %d moved the foot %.2f m", i + 1, len);
            if (len > 1.25f * leg) tr.Flag("overstride", "step %d is %.2f m, the leg is %.2f m (a lunge reaches ~1.2 legs)", i + 1, len, leg);
            if (len >= 0.07f) {
                float off = Degrees(std::acos(std::clamp(glm::dot(SafeNormalize(d, st.fall), st.fall), -1.0f, 1.0f)));
                if (off > 50.0f) tr.Flag("step_wrong_way", "step %d went %s, %.0f deg off the fall (%s)", i + 1, DirName(d), off, DirName(st.fall));
            }
            if (st.loaded && i == 0) tr.Flag("loaded_foot", "the first step lifted the foot the weight was on (%s)", st.side == kLeft ? "L" : "R");
            if (st.crossed) tr.Flag("legs_crossed", "step %d left the feet crossed", i + 1);
        }
        if (!tr.fell && tr.took) {
            if (share > 0.45f && std::max(tr.armPeakLen[0], tr.armPeakLen[1]) < 0.10f)
                tr.Flag("arms_passive", "hands moved %.2f m at most for dv %.2f m/s; a person's arms fly out", std::max(tr.armPeakLen[0], tr.armPeakLen[1]), dv);
            if (share < 0.3f && std::max(tr.armPeakLen[0], tr.armPeakLen[1]) > 0.30f)
                tr.Flag("arms_flail", "hands moved %.2f m on a light push (dv %.2f m/s)", std::max(tr.armPeakLen[0], tr.armPeakLen[1]), dv);
            if (tr.maxTilt > 30.0f) tr.Flag("trunk_folds", "trunk %.0f deg off upright in a recovery; a person stays under ~30", tr.maxTilt);
            if (tr.minHips < 0.78f) tr.Flag("sinks", "hips down to %.0f%% of standing height without falling", tr.minHips * 100.0f);
            float width = tr.feetEnd[kLeft].x - tr.feetEnd[kRight].x, stagger = std::abs(tr.feetEnd[kLeft].z - tr.feetEnd[kRight].z);
            if (width < 0.08f || width > 0.50f || stagger > 0.40f) tr.Flag("odd_stance", "ends with the feet %.2f m apart sideways, %.2f m fore-aft", width, stagger);
            if (tr.yawDrift > 30.0f) tr.Flag("turned", "ends turned %.0f deg", tr.yawDrift);
            if (tr.standAt > 4.0f) tr.Flag("slow_recovery", "steady again only after %.1f s", tr.standAt);
            if (tr.standAt < 0.0f) tr.Flag("never_steady", "still not steady after %.0f s", t);
        }
        if (tr.armSamples > 0) {
            for (int h = 0; h < 2; ++h) tr.armMean[h] /= static_cast<float>(tr.armSamples);
            tr.reactMean  /= static_cast<float>(tr.armSamples);
            tr.reactLevel /= static_cast<float>(tr.armSamples);
        }
        // Fore and aft the arms go against the fall (pushed forwards they trail behind, pushed back
        // they come forward); sideways both go out, and the one away from the fall goes higher.
        if (std::abs(dir.z) > 0.6f && share > 0.45f && tr.armSamples > 0) {
            float with = 0.5f * (tr.armMean[0].z + tr.armMean[1].z) * (dir.z > 0.0f ? 1.0f : -1.0f);
            if (with > 0.06f) tr.Flag("arms_with_fall", "falling %s, the hands went %.2f m the same way in the first 0.6 s", DirName(dir), with);
        }
        if (std::abs(dir.x) > 0.6f && share > 0.45f && tr.armSamples > 0) {
            int cw = dir.x > 0.0f ? 1 : 0;  // falling left: the right arm is the counterweight
            if (tr.armMean[cw].y < tr.armMean[1 - cw].y + 0.04f)
                tr.Flag("no_counterweight", "falling %s, the far hand rose %.2f m and the near one %.2f m in the first 0.6 s", DirName(dir), tr.armMean[cw].y,
                        tr.armMean[1 - cw].y);
        }
        if (tr.armsAt > 0.45f && share > 0.45f) tr.Flag("arms_late", "arms started %.2f s after the push; a person's start within 0.1-0.3 s", tr.armsAt);
        // --- does it move like a person, or like a machine? -----------------------------------
        if (tr.took && !tr.fell && cs.kind != 2) {
            const float assist = tr.balanceTicks > 0 ? tr.assistSum / static_cast<float>(tr.balanceTicks) : 0.0f;
            if (assist > 0.3f) tr.Flag("held_up", "a torque from outside held the pelvis and chest upright (%.0f%% in use); a person has only muscles", assist * 100.0f);
            if (share >= 0.3f && tr.trunkTurn < 5.0f + 12.0f * share)
                tr.Flag("stiff_trunk", "the trunk gave %.0f deg; a person gives %.0f or more to a push like this", tr.trunkTurn, 5.0f + 12.0f * share);
            if (share >= 0.4f && tr.minHips > 0.965f) tr.Flag("stiff_legs", "hips never below %.0f%% of standing height; a person bends the knees (92-97%%)", tr.minHips * 100.0f);
            if (share >= 0.3f && tr.standAt >= 0.0f && tr.standAt < 1.0f) tr.Flag("snaps_back", "still and back in its animation %.2f s after the blow; a person takes 1.5-3 s to settle", tr.standAt);
            if (nSteps == 0 && tr.pushPeak > 0.03f) {
                float swing = tr.pushPeak - tr.pushEnd, past = tr.pushEnd - tr.pushBack;
                if (swing > 0.01f && past / swing < 0.05f) tr.Flag("overdamped", "came back %.2f m without swaying past the rest point; a person overshoots a little", swing);
            }
            if (share >= 0.45f && tr.armAsymN > 0 && std::max(tr.armPeakLen[0], tr.armPeakLen[1]) > 0.15f && tr.armAsym / tr.armAsymN < 0.035f)
                tr.Flag("arms_mirror", "the two arms did the same thing (%.3f m apart on average)", tr.armAsym / tr.armAsymN);
        }
        if (tr.handoffSpeed > 6.0f) tr.Flag("handoff_pop", "bones at %.1f rad/s as the animation took over again", tr.handoffSpeed);
        {
            std::vector<float> durs;
            for (const StepRec& st : react) {
                if (st.land < 0.0f) continue;
                durs.push_back(st.land - st.lift);
                float len = glm::length(Flatten(st.to - st.from));
                if (len > 0.15f && st.topY - std::max(st.liftY, st.to.y) < 0.03f)
                    tr.Flag("foot_drags", "the foot rose %.3f m in a %.2f m step; a person lifts it 0.04-0.08", std::max(st.topY - std::max(st.liftY, st.to.y), 0.0f), len);
            }
            if (durs.size() >= 3 && *std::max_element(durs.begin(), durs.end()) - *std::min_element(durs.begin(), durs.end()) < 0.03f)
                tr.Flag("metronome", "%zu steps all took %.2f s", durs.size(), durs[0]);
        }
        if (cs.kind == 2 && tr.took && tr.alive) {
            if (tr.partKick < 0.02f) tr.Flag("no_recoil", "the %s moved %.3f m when the bullet struck", RagdollPartName(cs.part), tr.partKick);
            if (!Ragdoll::IsArm(cs.part) && cs.part != Ragdoll::Head && tr.woundReach > 0.20f)
                tr.Flag("wound_unguarded", "no hand came nearer than %.2f m to the wound", tr.woundReach);
            // (One hand going up to the wound is right; both going up and out is the answer to a shove.)
            if (std::min(tr.armPeak[0].y, tr.armPeak[1].y) > 0.25f && tr.armPeak[0].x > 0.15f && tr.armPeak[1].x < -0.15f) tr.Flag("arms_fly_on_shot", "both hands went up %.2f m as if pushed; a person shot curls in", std::min(tr.armPeak[0].y, tr.armPeak[1].y));
            if (!Ragdoll::IsLeg(cs.part) && tr.trunkTurnEarly < 6.0f) tr.Flag("no_flinch", "the trunk moved %.0f deg in the first 0.5 s after the shot", tr.trunkTurnEarly);
        }
        if (tr.maxHeadTilt > 25.0f) tr.Flag("head_lolls", "head %.0f deg off level while on its feet; a person keeps it within ~15", tr.maxHeadTilt);
        if (tr.maxHeadSpin > 9.0f && cs.part != Ragdoll::Head) tr.Flag("head_whips", "head turning at %.1f rad/s", tr.maxHeadSpin);
        if (tr.maxHandSpeed > 9.0f) tr.Flag("hand_too_fast", "hand at %.1f m/s against the body", tr.maxHandSpeed);
        if (tr.maxFootSpeed > 7.5f) tr.Flag("foot_too_fast", "foot at %.1f m/s against the body", tr.maxFootSpeed);
        if (tr.maxOver > 0.2f) tr.Flag("joint_over", "%s %.2f rad past its joint limit while on its feet", tr.overPart >= 0 ? RagdollPartName(tr.overPart) : "?", tr.maxOver);
        // ---- falling backwards -------------------------------------------------------------------
        // (Hsiao & Robinovitch 1998; Tan et al. 2006; Robinovitch et al. 2004: a person falling back
        // flexes hips and knees, lands on the buttocks with the hands down behind at about the same
        // moment, keeps the head off the ground with the chin tucked, then lies with the arms at rest.)
        if (tr.fell && !legShot && tr.headDownAt >= 0.0f && tr.headDownSpeed > 0.8f)
            tr.Flag("head_down", "the head reached the ground at %.2f s, %.1f m/s; it is kept off it", tr.headDownAt, tr.headDownSpeed);
        // (Which way it was going when it left its feet: steps can turn a push from the front into
        // a fall to the side.)
        if (tr.fell && std::abs(tr.fallVec.x) > 0.7f && !legShot) {
            const float down = tr.seatAt >= 0.0f ? tr.seatAt : tr.backAt;
            if (down >= 0.0f && (tr.nearHandAt < 0.0f || tr.nearHandAt > down + 0.15f))
                tr.Flag("side_hand_late", "falling %s, the body was down at %.2f s and the hand that side at %.2f s", DirName(tr.fallVec), down, tr.nearHandAt);
        }
        if (tr.fell && tr.fallVec.z < -0.7f && !legShot) {
            if (tr.backAt >= 0.0f && (tr.seatAt < 0.0f || tr.backAt < tr.seatAt - 0.05f))
                tr.Flag("back_lands_first", "the back was down at %.2f s, the buttocks at %.2f s", tr.backAt, tr.seatAt);
            const float down = tr.seatAt >= 0.0f ? tr.seatAt : tr.backAt;
            if (down >= 0.0f && (tr.handAt < 0.0f || tr.handAt > down + 0.15f))
                tr.Flag("hands_late", "the body was down at %.2f s, a hand at %.2f s; the hands meet the ground with the buttocks", down, tr.handAt);
            if (tr.seatAt >= 0.0f && !tr.seatHandBack) tr.Flag("hands_not_back", "sat down with neither hand down behind (lower hand %.2f m up)", tr.seatHandLow);
            if (tr.seatAt >= 0.0f && tr.seatKnee < 35.0f) tr.Flag("stiff_seat", "sat down with the knees bent %.0f deg; a person folds them to lower the seat", tr.seatKnee);
            if (tr.seatAt >= 0.0f && tr.seatSpeed > 3.5f) tr.Flag("hard_seat", "the hips struck at %.1f m/s", tr.seatSpeed);
            if (tr.fallAsymN > 6 && tr.fallAsym / tr.fallAsymN < 0.05f) tr.Flag("arms_mirror_fall", "the two arms did the same thing on the way down (%.3f m apart)", tr.fallAsym / tr.fallAsymN);
        }
        if (tr.fell && tr.restHigh > 0.2f)
            tr.Flag("arm_stays_up", "lying down, a hand went %.2f m above what the body lies on, for %.1f s (highest at %.2f s, down at %.2f s)", tr.restHighest, tr.restHigh, tr.restHighestAt, tr.groundAt);
        if (cs.kind == 3 && tr.took) {
            if (tr.tiltAtBlow < 40.0f && tr.firstDown >= 0 && !(tr.firstDown == Ragdoll::FootL || tr.firstDown == Ragdoll::FootR))
                tr.Flag("not_feet_first", "dropped off upright and landed on the %s", RagdollPartName(tr.firstDown));
        }
        if (tr.fell) {
            if (tr.gaveUpAt >= 0.0f && tr.gaveUpTilt < 22.0f && tr.gaveUpHips > 0.8f && tr.gaveUpWhy != "knocked out" && tr.gaveUpWhy != "leg gave way")
                tr.Flag("gave_up_early", "let go at %.2f s still upright (tilt %.0f deg, hips %.0f%%): \"%s\"", tr.gaveUpAt, tr.gaveUpTilt, tr.gaveUpHips * 100.0f,
                        tr.gaveUpWhy.c_str());
            if (tr.lostFor > 0.2f) tr.Flag("gave_up_late", "past saving for %.2f s before it let go", tr.lostFor);
            if (!tr.handsFirst && tr.firstGround >= 0 && !Ragdoll::IsArm(tr.firstGround) && !Ragdoll::IsLeg(tr.firstGround))
                tr.Flag("fall_unbroken", "the %s reached the ground first, not a hand or a knee", RagdollPartName(tr.firstGround));
            if (tr.headHitAt >= 0.0f && tr.headHitSpeed > 2.5f) tr.Flag("head_hits", "the head hit the ground at %.1f m/s", tr.headHitSpeed);
            if (tr.getUpAt >= 0.0f && tr.groundAt >= 0.0f && tr.getUpAt - tr.groundAt > 5.0f) tr.Flag("lies_long", "lay %.1f s before getting up", tr.getUpAt - tr.groundAt);
            if (tr.standAt < 0.0f) tr.Flag("stays_down", "not back on its feet after %.0f s", t);
        }

        // ---- print ---------------------------------------------------------------------------
        ++ran;
        if (tr.fell) ++fell;
        if (!tr.flags.empty()) ++flagged;
        const char* outcome = !tr.alive ? "DIED" : tr.fell ? "FELL" : tr.took ? "kept" : "animated (flinch only)";
        trace.End(sim, outcome);
        if (tr.fell && (verbose || !tr.flags.empty()))
            std::printf("#Q    (fall %s: first %s | feet %.2f seat %.2f hands %.2f back %.2f head %.2f s | knees at seat %.0f deg, hips %.1f m/s, hand back %s, low hand %.2f m | after: hand up to %.2f m for %.1f s)\n",
                        DirName(tr.fallVec), tr.firstDown >= 0 ? RagdollPartName(tr.firstDown) : "-", tr.footAt, tr.seatAt, tr.handAt, tr.backAt, tr.headDownAt, tr.seatKnee, tr.seatSpeed,
                        tr.seatHandBack ? "yes" : "no", tr.seatHandLow, tr.restHighest, tr.restHigh);
        if (tr.flags.empty() && !verbose) {
            std::printf("#Q ok %-22s dv %.2f (%2.0f%% of what a person takes %s): %s, %d step%s, arms %.2f/%.2f m, tilt %.0f, bones %.1f rad/s, health -%.0f\n",
                        cs.name.c_str(), dv, share * 100.0f, DirName(dir), outcome, nSteps, nSteps == 1 ? "" : "s", tr.armPeakLen[0], tr.armPeakLen[1], tr.maxTilt,
                        tr.poseSpeed, tr.healthLost);
            continue;
        }
        if (cs.kind == 1) std::printf("#Q    (thrown: %.2g kg at %.0f m/s, the body left at %.2f m/s; fastest bone %.1f rad/s; health -%.0f)\n", cs.mass, cs.speed, tr.comPeak, tr.poseSpeed, tr.healthLost);
        if (cs.kind == 2) std::printf("#Q    (bullet: the body left at %.2f m/s; fastest bone %.1f rad/s; health -%.0f)\n", tr.comPeak, tr.poseSpeed, tr.healthLost);
        std::printf("#Q -- %-22s %s %.0f N s going %s: dv %.2f m/s = %.0f%% of what a person takes -> %s\n", cs.name.c_str(), RagdollPartName(cs.part), cs.impulse,
                    DirName(dir), dv, share * 100.0f, outcome);
        std::string line = "0.00 push";
        char        b[200];
        auto add = [&](float at, const char* fmt, ...) {
            va_list ap;
            va_start(ap, fmt);
            std::vsnprintf(b, sizeof b, fmt, ap);
            va_end(ap);
            char head[24];
            std::snprintf(head, sizeof head, " | %.2f ", at);
            line += head;
            line += b;
        };
        struct Ev {
            float       t;
            std::string s;
        };
        std::vector<Ev> evs;
        auto ev = [&](float at, const char* fmt, ...) {
            va_list ap;
            va_start(ap, fmt);
            std::vsnprintf(b, sizeof b, fmt, ap);
            va_end(ap);
            evs.push_back({at, b});
        };
        if (tr.captureLeft >= 0.0f) ev(tr.captureLeft, "capture point leaves the feet (peak %+.2f m)", tr.maxOut);
        if (tr.armsAt >= 0.0f)
            ev(tr.armsAt, "arms move (L %+.2f %+.2f %+.2f, R %+.2f %+.2f %+.2f: left/up/forward m)", tr.armPeak[0].x, tr.armPeak[0].y, tr.armPeak[0].z,
               tr.armPeak[1].x, tr.armPeak[1].y, tr.armPeak[1].z);
        for (size_t i = 0; i < tr.steps.size(); ++i) {
            const StepRec& st = tr.steps[i];
            glm::vec3      d  = Flatten(st.to - st.from);
            if (st.land < 0.0f) ev(st.lift, "step %zu %s lifts, never lands", i + 1, st.side == kLeft ? "L" : "R");
            else
                ev(st.lift, "step %zu %s %.2f m %s in %.2f s (falling %s, cp %+.2f -> %+.2f)%s", i + 1, st.side == kLeft ? "L" : "R", glm::length(d), DirName(d),
                   st.land - st.lift, DirName(st.fall), st.outAtLift, st.outAfter > 1e2f ? 0.0f : st.outAfter, st.posture ? " POSTURE" : st.loaded ? " LOADED" : "");
        }
        if (tr.gaveUpAt >= 0.0f) ev(tr.gaveUpAt, "LETS GO: %s (tilt %.0f, hips %.0f%%, cp %+.2f)", tr.gaveUpWhy.c_str(), tr.gaveUpTilt, tr.gaveUpHips * 100.0f, tr.gaveUpOut);
        if (tr.groundAt >= 0.0f)
            ev(tr.groundAt, "on the ground (first: %s, hands first %s, impact %.1f m/s)%s%s", tr.firstGround >= 0 ? RagdollPartName(tr.firstGround) : "?",
               tr.handsFirst ? "yes" : "no", tr.impact, tr.gaveUpAt < 0.0f ? " NO FALL PHASE: " : "", tr.gaveUpAt < 0.0f ? tr.gaveUpWhy.c_str() : "");
        if (tr.getUpAt >= 0.0f) ev(tr.getUpAt, "gets up");
        if (tr.standAt >= 0.0f) ev(tr.standAt, "steady, animation again (moved %+.2f left %+.2f forward)", tr.moved.x, tr.moved.z);
        std::sort(evs.begin(), evs.end(), [](const Ev& x, const Ev& y) { return x.t < y.t; });
        for (const Ev& e : evs) add(e.t, "%s", e.s.c_str());
        std::printf("#Q    %s\n", line.c_str());
        std::printf("#Q    peaks on its feet: trunk %.0f deg, head %.0f deg %.0f rad/s, hips %.0f%%, hand %.1f m/s, foot %.1f m/s | hands 0.15-0.6 s: L %+.2f %+.2f %+.2f R %+.2f %+.2f %+.2f | reaction %.2f towards %+.2f left %+.2f forward | trunk gave %.0f deg, com went %.2f m and came back %.2f, hit part moved %.3f m, hand to wound %.2f m\n",
                    tr.maxTilt, tr.maxHeadTilt, tr.maxHeadSpin, tr.minHips * 100.0f, tr.maxHandSpeed, tr.maxFootSpeed, tr.armMean[0].x, tr.armMean[0].y,
                    tr.armMean[0].z, tr.armMean[1].x, tr.armMean[1].y, tr.armMean[1].z, tr.reactLevel, tr.reactMean.x, tr.reactMean.z, tr.trunkTurn, tr.pushPeak,
                    tr.pushPeak - tr.pushEnd, tr.partKick, std::min(tr.woundReach, 9.99f));
        for (const std::string& f : tr.flags) std::printf("#Q    ! %s\n", f.c_str());
    }
    std::printf("#Q ==== %d cases, %d fell, %d with decisions a person would not make\n", ran, fell, flagged);
    std::vector<std::pair<int, std::string>> order;
    for (const auto& [k, n] : tally) order.push_back({n, k});
    std::sort(order.rbegin(), order.rend());
    for (const auto& [n, k] : order) std::printf("#Q   %3d  %s\n", n, k.c_str());
    return 0;
}
