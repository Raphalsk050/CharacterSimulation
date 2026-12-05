// Every locomotion move the player can make, played with each animation set as it is, and judged on
// what shows on screen (character/CharacterMatch.cpp, CharacterAnim.cpp):
//   e2e   anim_battery   bare hands, pistol and rifle; walking, jogging and sprinting; setting off and
//                        stopping, turning 90 degrees and back the way it came on the move, turning
//                        round from a stand, crouched, and the gun raised once stopped. Per case:
//                          jump   the hips leaping against the capsule in one tick (m/s): the body
//                                 thrown and brought back ("teleporting")
//                          back   the hips going back against the way they went, once the stick is
//                                 let go (m/s): a stop that rocks back and forth
//                          turn   degrees the chest turned away, once the stick is let go (a stop
//                                 that looks back over its shoulder), and the capsule's own facing
//                          floor  the lowest point of the skin against the floor (m; under it < 0)
//                          knee   a knee off its hinge (deg, p99), bent backwards (ticks)
//                          thru   one leg through the other (m, p99)
//                          slide  planted feet sliding (m/s, p95); accel: pose pops (rad/s2, p99)
//                          off    the hips the furthest off the capsule (m): a body that walks
//                                 away from where the game has it ("moves too far" strafing)
//                          shift  the hips against the capsule over 0.1 s (m/s): a leap spread over
//                                 a few ticks (a blend between two clips far apart)
//                          cap    the capsule's own speed in one tick (m/s): the whole body put
//                                 somewhere else
//                          spin   the chest's turn in one tick (deg): the body snapped round
//                          face   unaimed, once the stick has held one way for 0.8 s: the chest
//                                 against the way the body goes (deg, median); 180 = walking
//                                 backwards with the front behind
//                        Tapping: left and right (A and D), ahead and back, at 0.2, 0.4 and 0.8 s a
//                        press, then the last way held; crouched every way.
//                        Armed, aimed: strafing left, a change of side, back then ahead, a
//                        diagonal; there the facing is the view's and must not swing ("aim").
//                        and the clip playing at the worst jump and at the lowest skin.
// LOCO_BATTERY_CASE=<part of a case name> plays that case alone; LOCO_BATTERY_LOG=1 prints, for each
// case, every tick the hips leapt or the skin went under the floor, with the clip playing.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "TestKit.h"
#include "anim/PoseAudit.h"

using namespace kit;
using namespace loco;

namespace {

struct Move3 {
    const char*                       name;
    float                             seconds;
    float                             release;  // s the stick is let go at (the stop is judged after it)
    std::function<PlayerControls(float)> input;
    bool                              aimed = false;  // the gun up throughout: the facing is the view's
};

PlayerControls Gait(PlayerControls c, int gait) {  // 0 walk, 1 jog, 2 sprint
    c.walk   = gait == 0;
    c.sprint = gait == 2;
    return c;
}

std::vector<Move3> Moves(int gait, bool armed) {
    std::vector<Move3> out;
    auto               held = [gait](float fwd, float right) { return Gait(Move(fwd, right), gait); };
    // One way then the other from 0.5 s, a press every `period`, as a player rocks A and D; from 4 s
    // the last way is held, let go at 5 s.
    auto taps = [held](float period, glm::vec2 a, glm::vec2 b, bool crouch, bool aim) {
        return [=](float t) {
            PlayerControls c;
            if (t >= 0.5f && t < 5.0f) {
                const bool first = static_cast<int>((std::min(t, 3.999f) - 0.5f) / period) % 2 == 0;
                c                = first ? held(a.y, a.x) : held(b.y, b.x);
            }
            c.crouch = crouch;
            c.aim    = aim;
            return c;
        };
    };
    const glm::vec2 left(-1.0f, 0.0f), right(1.0f, 0.0f), ahead(0.0f, 1.0f), back(0.0f, -1.0f);
    out.push_back({"start and stop", 5.0f, 2.5f, [=](float t) { return t < 2.5f ? held(1.0f, 0.0f) : PlayerControls{}; }});
    out.push_back({"turn 90 left on the move", 5.5f, 4.0f, [=](float t) { return t < 2.0f ? held(1.0f, 0.0f) : t < 4.0f ? held(0.0f, -1.0f) : PlayerControls{}; }});
    out.push_back({"turn 90 right on the move", 5.5f, 4.0f, [=](float t) { return t < 2.0f ? held(1.0f, 0.0f) : t < 4.0f ? held(0.0f, 1.0f) : PlayerControls{}; }});
    out.push_back({"back the way it came", 5.5f, 4.0f, [=](float t) { return t < 2.0f ? held(1.0f, 0.0f) : t < 4.0f ? held(-1.0f, 0.0f) : PlayerControls{}; }});
    out.push_back({"turn round from a stand", 4.5f, 3.0f, [=](float t) { return t < 0.5f ? PlayerControls{} : t < 3.0f ? held(-1.0f, 0.0f) : PlayerControls{}; }});
    out.push_back({"turn left from a stand", 4.5f, 3.0f, [=](float t) { return t < 0.5f ? PlayerControls{} : t < 3.0f ? held(0.0f, -1.0f) : PlayerControls{}; }});
    // A jump: on the spot, or on the move held on through the landing. The body flies where the
    // capsule does (a take-off clip that leaps ahead on its own is thrown off it and back).
    auto jumpAt = [held](float fwd) {
        return [=](float t) {
            PlayerControls c = fwd > 0.0f && t < 3.0f ? held(fwd, 0.0f) : PlayerControls{};
            c.jump           = t >= 1.0f && t < 1.0f + kDt;
            return c;
        };
    };
    if (gait == 0) out.push_back({"jump on the spot", 3.5f, 3.0f, jumpAt(0.0f)});
    out.push_back({"jump on the move", 4.0f, 3.0f, jumpAt(1.0f)});
    out.push_back({"tap left and right", 6.5f, 5.0f, taps(0.4f, left, right, false, false)});
    out.push_back({"tap left and right fast", 6.5f, 5.0f, taps(0.2f, left, right, false, false)});
    out.push_back({"tap left and right slow", 6.5f, 5.0f, taps(0.8f, left, right, false, false)});
    out.push_back({"tap ahead and back", 6.5f, 5.0f, taps(0.4f, ahead, back, false, false)});
    out.push_back({"ahead, tapping left and right", 6.5f, 5.0f, taps(0.4f, glm::vec2(-0.7f, 0.7f), glm::vec2(0.7f, 0.7f), false, false)});
    if (gait < 2) {
        auto crouched = [held](float fwd, float right) {
            PlayerControls c = held(fwd, right);
            c.crouch         = true;
            return c;
        };
        auto down = [] {
            PlayerControls c;
            c.crouch = true;
            return c;
        };
        out.push_back({"crouched start and stop", 5.0f, 2.5f, [=](float t) { return t < 2.5f ? crouched(1.0f, 0.0f) : down(); }});
        out.push_back({"crouched: turn 90 left on the move", 5.5f, 4.0f, [=](float t) { return t < 2.0f ? crouched(1.0f, 0.0f) : t < 4.0f ? crouched(0.0f, -1.0f) : down(); }});
        out.push_back({"crouched: back the way it came", 5.5f, 4.0f, [=](float t) { return t < 2.0f ? crouched(1.0f, 0.0f) : t < 4.0f ? crouched(-1.0f, 0.0f) : down(); }});
        out.push_back({"crouched: left from a stand", 4.5f, 3.0f, [=](float t) { return t < 0.5f ? down() : t < 3.0f ? crouched(0.0f, -1.0f) : down(); }});
        out.push_back({"crouched: tap left and right", 6.5f, 5.0f, taps(0.4f, left, right, true, false)});
    }
    if (armed && gait < 2) {
        auto aimed = [held](float fwd, float right) {
            PlayerControls c = held(fwd, right);
            c.aim            = true;
            return c;
        };
        auto still = [] {
            PlayerControls c;
            c.aim = true;
            return c;
        };
        out.push_back({"aimed: strafe left and stop", 4.5f, 3.0f, [=](float t) { return t < 0.5f ? still() : t < 3.0f ? aimed(0.0f, -1.0f) : still(); }, true});
        out.push_back({"aimed: right, then left", 5.5f, 4.5f, [=](float t) { return t < 0.5f ? still() : t < 2.5f ? aimed(0.0f, 1.0f) : t < 4.5f ? aimed(0.0f, -1.0f) : still(); },
                       true});
        out.push_back({"aimed: back, then ahead", 5.5f, 4.5f, [=](float t) { return t < 0.5f ? still() : t < 2.5f ? aimed(-1.0f, 0.0f) : t < 4.5f ? aimed(1.0f, 0.0f) : still(); },
                       true});
        out.push_back({"aimed: ahead, then right", 5.5f, 4.5f, [=](float t) { return t < 0.5f ? still() : t < 2.5f ? aimed(1.0f, 0.0f) : t < 4.5f ? aimed(0.0f, 1.0f) : still(); },
                       true});
        out.push_back({"aimed: back-left and stop", 4.5f, 3.0f, [=](float t) { return t < 0.5f ? still() : t < 3.0f ? aimed(-0.7f, -0.7f) : still(); }, true});
        out.push_back({"aimed: tap left and right", 6.5f, 5.0f, taps(0.3f, left, right, false, true), true});
        out.push_back({"aimed: tap ahead and back", 6.5f, 5.0f, taps(0.3f, ahead, back, false, true), true});
        out.push_back({"aimed crouched: tap left and right", 6.5f, 5.0f, taps(0.4f, left, right, true, true), true});
        out.push_back({"aimed crouched: back, then ahead", 5.5f, 4.5f, [=](float t) {
                           PlayerControls c = t < 0.5f ? still() : t < 2.5f ? aimed(-1.0f, 0.0f) : t < 4.5f ? aimed(1.0f, 0.0f) : still();
                           c.crouch         = true;
                           return c;
                       },
                       true});
    }
    if (armed) {
        out.push_back({"stop, then the gun raised", 5.0f, 2.5f, [=](float t) {
                           PlayerControls c = t < 2.5f ? held(1.0f, 0.0f) : PlayerControls{};
                           c.aim            = t > 3.3f;
                           return c;
                       }});
    }
    return out;
}

// What showed, tick by tick.
struct Seen {
    Recorder    rec;
    Stat        kneeSide, through;
    int         kneeBack = 0;
    float       jump = 0.0f, back = 0.0f, floor = 1e9f, turn = 0.0f, yawTurn = 0.0f, off = 0.0f, aimYaw = 0.0f;
    float       shift = 0.0f, cap = 0.0f, spin = 0.0f;
    float       hipsLow = 1e9f, hipsHigh = 0.0f;  // hips over the capsule's feet (m)
    Stat        face;
    std::string shiftClip, spinClip, faceClip;
    float       shiftAt = 0.0f, spinAt = 0.0f, faceWorst = 0.0f;
    std::string turnClip;
    float       turnAt = 0.0f;
    std::string jumpClip, floorClip;
    float       jumpAt = 0.0f, floorAt = 0.0f;
    bool        armed = true;
    std::string log;
};

std::string Playing(const Character& p) { return p.Debug().match.on ? p.Debug().match.clip : p.Debug().clipName; }

// Which way the chest faces (world yaw), from the line of the shoulders.
float ChestYaw(const Character& p) {
    const auto&     g   = p.Globals();
    const auto&     m   = p.Skel().Map();
    const glm::vec3 lr  = p.World().rot * (g[static_cast<size_t>(m.clavicle[kLeft])].pos - g[static_cast<size_t>(m.clavicle[kRight])].pos);
    const glm::vec3 fwd = glm::cross(lr, glm::vec3(0.0f, 1.0f, 0.0f));
    return YawOf(Flatten(fwd));
}

// The fastest the capsule should go in a case: its gait, crouched or aimed.
float TopSpeed(const CharacterTuning& t, int gait, const Move3& mv) {
    const PlayerControls c = mv.input(1.5f);
    if (c.crouch) return gait == 0 ? t.crouchSpeed : t.crouchRunSpeed;
    if (mv.aimed) return gait == 0 ? t.aimSpeed : t.aimJogSpeed;
    return gait == 0 ? t.walkSpeed : gait == 1 ? t.jogSpeed : t.sprintSpeed;
}

glm::vec3 HipsWorld(const Character& p) {
    const Xform w = p.World();
    return w.pos + w.rot * p.Globals()[static_cast<size_t>(p.Skel().Map().hips)].pos;
}

Seen Play(Simulation& sim, WeaponModel weapon, const Move3& mv, const BodyModel& body, bool logs) {
    const char* logEnv    = std::getenv("LOCO_BATTERY_LOG");
    const bool  floorLogs = logEnv && std::string(logEnv) == "floor";
    Seen out;
    sim.Reset();
    sim.TeleportPlayerTo("track");
    Run(sim, 0.3f, nullptr);
    Character& p = sim.Player();
    if (weapon != WeaponModel::None) {
        sim.GiveWeapon(p, weapon, true);
        Run(sim, 1.2f, nullptr);
        out.armed = p.Equipped() != WeaponKind::None;
    }
    Run(sim, 0.5f, nullptr);
    glm::vec3 hipsWas = HipsWorld(p), feetWas = p.Position();
    float     chestWas = ChestYaw(p);
    std::vector<glm::vec3> rels;  // the hips against the capsule, tick by tick
    glm::vec3 heading(0.0f);  // the way the hips went as the stick was let go
    float     now = 0.0f, chestAt = 0.0f, yawAt = 0.0f;
    const float yaw0 = p.Yaw();
    Run(
        sim, mv.seconds, mv.input, &out.rec, [&](float t) {
            now                   = t;
            const glm::vec3 hips  = HipsWorld(p);
            const glm::vec3 feet  = p.Position();
            // The hips against the capsule: their own sway is slow; a leap in one tick is the body
            // thrown somewhere else and (most often) brought back.
            const glm::vec3 rel   = Flatten((hips - feet) - (hipsWas - feetWas)) / kDt;
            const float     jump  = glm::length(rel);
            const glm::vec3 hipsV = Flatten(hips - hipsWas) / kDt;
            if (t < mv.release) {
                if (glm::length(hipsV) > 0.3f) heading = glm::normalize(hipsV);
                chestAt = ChestYaw(p), yawAt = p.Yaw();
            } else {
                if (glm::length(heading) > 0.5f) out.back = std::max(out.back, -glm::dot(hipsV, heading));
                const float turn = std::abs(Degrees(AngleDiff(ChestYaw(p), chestAt)));
                if (turn > out.turn) out.turn = turn, out.turnClip = Playing(p), out.turnAt = t;
                out.yawTurn = std::max(out.yawTurn, std::abs(Degrees(AngleDiff(p.Yaw(), yawAt))));
            }
            // The same over 0.1 s, the whole body put somewhere else, and the chest snapping round.
            rels.push_back(Flatten(hips - feet));
            constexpr size_t kWin = 6;
            float            shift = 0.0f;
            if (rels.size() > kWin) {
                shift = glm::length(rels.back() - rels[rels.size() - 1 - kWin]) / (kDt * kWin);
                if (shift > out.shift) out.shift = shift, out.shiftClip = Playing(p), out.shiftAt = t;
            }
            out.cap          = std::max(out.cap, glm::length(Flatten(feet - feetWas)) / kDt);
            const float chest = ChestYaw(p);
            const float spin  = std::abs(Degrees(AngleDiff(chest, chestWas)));
            if (spin > out.spin) out.spin = spin, out.spinClip = Playing(p), out.spinAt = t;
            // Unaimed and the stick held one way for 0.8 s: the chest goes the way the body does.
            const PlayerControls ctl = mv.input(t);
            const glm::vec2      was = mv.input(std::max(0.0f, t - 0.8f)).move, mid = mv.input(std::max(0.0f, t - 0.4f)).move;
            const glm::vec3      capV = Flatten(feet - feetWas) / kDt;
            if (!ctl.aim && glm::length(ctl.move) > 0.5f && ctl.move == was && ctl.move == mid && glm::length(capV) > 0.3f) {
                const float away = std::abs(Degrees(AngleDiff(chest, YawOf(capV))));
                out.face.Add(away);
                if (away > out.faceWorst) out.faceWorst = away, out.faceClip = Playing(p);
            }
            chestWas = chest;
            hipsWas = hips, feetWas = feet;
            out.off      = std::max(out.off, glm::length(Flatten(hips - feet)));
            out.hipsLow  = std::min(out.hipsLow, hips.y - feet.y);
            out.hipsHigh = std::max(out.hipsHigh, hips.y - feet.y);
            if (mv.aimed && t > 0.6f) out.aimYaw = std::max(out.aimYaw, std::abs(Degrees(AngleDiff(p.Yaw(), yaw0))));
            if (jump > out.jump) out.jump = jump, out.jumpClip = Playing(p), out.jumpAt = t;
            // The skin's lowest point against the ground under it (not the capsule's: a foot put
            // down off a kerb stands lower than the capsule, and is not in the floor). Each point
            // takes the ground under the nearer foot.
            const Skeleton& sk = p.Skel();
            const Xform     w  = p.World();
            glm::vec3       footW[2];
            float           ground[2];
            for (int s = 0; s < 2; ++s) {
                footW[s] = w.pos + w.rot * p.Globals()[static_cast<size_t>(sk.Map().foot[s])].pos;
                RayHit hit;
                ground[s] = sim.Physics().Raycast(footW[s] + glm::vec3(0.0f, 0.6f, 0.0f), footW[s] - glm::vec3(0.0f, 1.0f, 0.0f), hit, Layer::Static) ? hit.point.y : feet.y;
            }
            float low = 1e9f;
            for (const SkinVertex& v : sk.BodySkin()) {
                const glm::vec3 at   = w.pos + w.rot * sk.Skinned(v, p.Globals());
                const int       closer = glm::length(Flatten(at - footW[0])) < glm::length(Flatten(at - footW[1])) ? 0 : 1;
                low                  = std::min(low, at.y - ground[closer]);
            }
            if (low < out.floor) out.floor = low, out.floorClip = Playing(p), out.floorAt = t;
            if (logs && (jump > 2.0f || shift > 1.2f || (floorLogs && low < -0.03f)) && out.log.size() < 4000) {
                char            line[220];
                const glm::vec3 off = glm::conjugate(p.World().rot) * (hips - p.World().pos);  // the hips on the body's own frame
                std::snprintf(line, sizeof(line), "##       t %.2f jump %.1f shift %.1f m/s floor %+.3f m  hips on body %+.2f %+.2f %+.2f yaw %4.0f  %s @%.2f x%.2f\n", t, jump, shift, low, off.x, off.y, off.z,
                              Degrees(p.Yaw()), Playing(p).c_str(), p.Debug().match.time, p.Debug().match.rate);
                out.log += line;
            }
            // The legs.
            thread_local std::vector<PoseFault> faults;
            faults.clear();
            CheckPose(sk, body, p.Globals(), faults);
            auto leg = [&](int cap) {
                for (int s = 0; s < 2; ++s)
                    if (cap == body.thigh[s] || cap == body.shin[s] || cap == body.foot[s]) return s;
                return -1;
            };
            float in = 0.0f, side = 0.0f;
            for (const PoseFault& f : faults) {
                if (f.kind == FaultKind::SelfHit) {
                    const BodyPair& pr = body.pairs[static_cast<size_t>(f.subject)];
                    const int       a = leg(pr.a), b = leg(pr.b);
                    if (a >= 0 && b >= 0 && a != b) in = std::max(in, f.value);
                }
                if (f.kind == FaultKind::KneeSide) side = std::max(side, f.value);
                if (f.kind == FaultKind::KneeBack) ++out.kneeBack;
            }
            out.through.Add(in);
            out.kneeSide.Add(side);
        });
    (void)now;
    return out;
}

void Battery(Simulation& sim, Report& r) {
    const char* only = std::getenv("LOCO_BATTERY_CASE");
    const bool  logs = std::getenv("LOCO_BATTERY_LOG") != nullptr;
    BodyModel   body;
    body.Build(sim.Skel());
    if (const Clip* idle = sim.Anims().Get("idle")) {
        Pose               pose;
        std::vector<Xform> g;
        for (int i = 0; i < 8; ++i) {
            idle->Sample(idle->duration * static_cast<float>(i) / 8.0f, pose, sim.Skel());
            ComputeGlobals(sim.Skel(), pose, g);
            body.Calibrate(sim.Skel(), g);
        }
    }
    std::printf("##   %-50s %5s %5s %5s %5s %4s %4s %4s %6s %5s %4s %5s %5s %6s %4s %4s %4s %4s | %s\n", "case", "jump", "shift", "cap", "spin", "face", "back", "turn", "floor", "knee", "kbk",
                "thru", "slide", "accel", "off", "aim", "hlo", "hhi", "worst jump / shift / spin / lowest skin / most turned / most away (clip @ s)");
    struct Arm {
        const char* name;
        WeaponModel model;
    };
    const Arm   arms[]  = {{"bare", WeaponModel::None}, {"pistol", WeaponModel::Pistol}, {"rifle", WeaponModel::Rifle}};
    const char* gaits[] = {"walk", "jog", "sprint"};
    for (const Arm& arm : arms) {
        for (int gait = 0; gait < 3; ++gait) {
            for (const Move3& mv : Moves(gait, arm.model != WeaponModel::None)) {
                char name[128];
                std::snprintf(name, sizeof(name), "%s %s: %s", arm.name, gaits[gait], mv.name);
                if (only && std::string(name).find(only) == std::string::npos) continue;
                const Seen s = Play(sim, arm.model, mv, body, logs);
                std::printf("##   %-50s %5.1f %5.2f %5.2f %5.1f %4.0f %4.2f %4.0f %+6.3f %5.0f %4d %5.3f %5.2f %6.0f %4.2f %4.0f %4.2f %4.2f | %s @%.2f / %s @%.2f / %s @%.2f / %s @%.2f / %s @%.2f / %s\n",
                            name, s.jump, s.shift, s.cap, s.spin, s.face.Pct(0.5f), s.back, s.turn, s.floor, s.kneeSide.Pct(0.99f), s.kneeBack, s.through.Pct(0.99f), s.rec.slide.Pct(0.95f),
                            s.rec.poseAccel.Pct(0.99f), s.off, s.aimYaw, s.hipsLow, s.hipsHigh, s.jumpClip.c_str(), s.jumpAt, s.shiftClip.c_str(), s.shiftAt, s.spinClip.c_str(), s.spinAt, s.floorClip.c_str(),
                            s.floorAt, s.turnClip.c_str(), s.turnAt, s.faceClip.c_str());
                if (logs) std::printf("%s", s.log.c_str());
                r.prefix = name;
                r.quiet  = true;
                r.True("armed", s.armed);
                // A body's sway against its own feet stays under 2 m/s (a sprint's hips swing ~1);
                // a stop does not walk back; the skin is not in the floor (1 cm is its give).
                r.Max("hips leap against the capsule", s.jump, 2.5f, "m/s");
                r.Max("hips going back after the stop", s.back, 0.35f, "m/s");
                // Stopping, the body keeps the way it faced: a settling sway, not a look back.
                r.Max("chest turned after the stop", s.turn, 30.0f, "deg");
                r.Max("facing turned after the stop", s.yawTurn, 20.0f, "deg");
                r.Min("lowest skin over the floor", s.floor, -0.03f, "m");
                r.Max("knee off its hinge p99", s.kneeSide.Pct(0.99f), 10.0f, "deg");
                r.Max("knee bent back (ticks)", static_cast<float>(s.kneeBack), 0.0f);
                r.Max("one leg through the other p99", s.through.Pct(0.99f), 0.01f, "m");
                r.Max("foot slide p95", s.rec.slide.Pct(0.95f), 0.3f, "m/s");
                r.Max("pose accel p99", s.rec.poseAccel.Pct(0.99f), 900.0f, "rad/s2");
                r.True("no NaN in pose", s.rec.nanFrames == 0);
                // The hips stay over the feet the game moves (a stride swings them ~0.3 m off).
                r.Max("hips off the capsule", s.off, 0.45f, "m");
                // Over a few ticks too, the capsule not put somewhere else, the chest not snapped.
                r.Max("hips shifting against the capsule over 0.1 s", s.shift, 1.6f, "m/s");
                r.Max("capsule speed in one tick", s.cap, 1.3f * TopSpeed(sim.Player().tuning, gait, mv) + 0.3f, "m/s");
                r.Max("chest turn in one tick", s.spin, 12.0f, "deg");
                if (!s.face.Empty()) r.Max("chest away from the way it goes (median)", s.face.Pct(0.5f), 30.0f, "deg");
                // The hips over the feet the game has: not flown above the capsule, not sunk into it.
                r.Max("hips over the capsule's feet, highest", s.hipsHigh, 1.15f * sim.Skel().HipHeight(), "m");
                r.Min("hips over the capsule's feet, lowest", s.hipsLow, 0.45f * sim.Skel().HipHeight(), "m");
                if (mv.aimed) r.Max("facing swung while aimed", s.aimYaw, 10.0f, "deg");
                r.quiet = false;
                r.prefix.clear();
            }
        }
    }
}

}  // namespace

std::vector<kit::Scenario> AnimBatteryScenarios() { return {{"anim_battery", Battery}}; }
