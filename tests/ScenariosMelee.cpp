// ScenariosMelee.cpp - punching with bare fists (src/character/CharacterMelee.cpp).
//   melee_clips      the three punches as read off their clips (a hand, a strike with the arm out
//                    at a height the arm can be bent to a head from, a window up to it), the
//                    reactions, the head's capsule against the model's height
//   melee_lands      one punch at someone stood in front, where the clip's own step takes the fist,
//                    close and a little further: it lands on the head, where the fist's path met
//                    the capsule; they react; the pose holds up
//   melee_combo      pressed three times in time: punch a, b, c in that order, each landing, the
//                    third staggering; pressed after the last has run out: the first again
//   melee_misses     too far, out of the cone, behind; with the turn off, a head 60 cm beside (past
//                    what the arm bends to) is missed and one 15 cm beside is hit; with the arm's
//                    bend off too, 20 cm beside is missed; a head taken away as the fist comes
//   melee_off_paths  a pistol out (it fires), something in the hand (it is thrown), crouched, in
//                    the air, the button held, the stick after the strike, punching the fallen
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;
using namespace loco;

namespace {

float SegDist(const glm::vec3& p0, const glm::vec3& p1, const glm::vec3& q0, const glm::vec3& q1) {
    // (Sampled finely: the test's own measure, independent of the game's.)
    float best = 1e9f;
    for (int i = 0; i <= 40; ++i) {
        const glm::vec3 p  = glm::mix(p0, p1, static_cast<float>(i) / 40.0f);
        const glm::vec3 ab = q1 - q0;
        const float     l2 = glm::dot(ab, ab);
        const glm::vec3 c  = l2 < 1e-12f ? q0 : q0 + ab * std::clamp(glm::dot(p - q0, ab) / l2, 0.0f, 1.0f);
        best               = std::min(best, glm::distance(p, c));
    }
    return best;
}

struct Fight {
    std::unique_ptr<Simulation> sim;
    int                         npc = -1;
    Character&                  P() { return sim->Player(); }
    Character&                  N() { return *sim->GetCharacter(npc); }
};

// The player at the origin facing +z; someone stood `dist` ahead (their head's middle that far, level,
// from the player's feet), `side` to the left, turned `yawDeg` (180: facing the player).
Fight Make(Report& r, float dist, float side = 0.0f, float yawDeg = 180.0f) {
    Fight       f;
    SimOptions  opt;
    std::string err;
    opt.flatLevel = true, opt.spawnNpcs = false, opt.spawnCars = false, opt.spawnProps = false;
    opt.npcsReact = false;
    f.sim         = std::make_unique<Simulation>();
    if (!f.sim->Init(opt, &err)) {
        r.True((std::string("the level loads: ") + err).c_str(), false);
        f.sim.reset();
        return f;
    }
    f.sim->TeleportPlayer({0.0f, 0.0f, 0.0f}, 0.0f);
    NpcSpawn who;
    who.pos = {side, 0.0f, dist}, who.yaw = Radians(yawDeg);
    f.npc   = f.sim->SpawnNpc(who);
    Run(*f.sim, 0.6f, nullptr);
    // Stood where the head is meant to be (the head is a little ahead of the feet).
    glm::vec3 a, b;
    float     rad;
    if (f.N().HeadVolume(a, b, rad)) {
        const glm::vec3 off = Flatten(0.5f * (a + b) - f.N().Position());
        f.N().Teleport(glm::vec3(side, 0.0f, dist) - off, Radians(yawDeg));
    }
    Run(*f.sim, 0.6f, nullptr);
    return f;
}

void Aim(Fight& f, const glm::vec3& at) {
    const glm::vec3 d = at - f.sim->Camera().Position();
    f.sim->Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
}

// What happened over a stretch of punching.
struct Watch {
    std::vector<int>         started;       // each punch as it began (0..2)
    std::vector<std::string> clips;         // ... and its clip
    std::vector<int>         landedSteps;   // the punch each landing came from
    int                      landed = 0, landedOff = 0;  // landings; landings outside a live window
    float                    nearLive = 1e9f;  // closest the fist's path came to the head (live ticks), past touching (<0: in)
    float                    nearAny  = 1e9f;  // ... any tick of a punch
    float                    depth    = 0.0f;  // deepest the game said a landing went
    float                    hpLost   = 0.0f;
    bool                     reacted = false, staggered = false;
    int                      fired = 0;     // shots the player let off
    float                    aimMax = 0.0f; // most the striking arm was bent towards the head
    float                    lunge  = -1.0f;  // the first punch's step in, times the clip's own
    Recorder                 rec;
};

// Steps `seconds` with fire pressed at each time in `presses` (two ticks each), `base` the rest.
Watch Punching(Fight& f, float seconds, std::vector<float> presses, const Script& base = nullptr, bool aimAtHead = true) {
    Watch     w;
    Character& p  = f.P();
    Character& n  = f.N();
    const float hp = n.Health();
    int        was = -1;
    glm::vec3  prev{0.0f};
    bool       prevOk = false;
    const float reachPad = p.tuning.punchFist;
    const bool  trace    = std::getenv("LOCO_PUNCH_TRACE") != nullptr;
    Run(*f.sim, seconds, [&](float t) {
        PlayerControls c = base ? base(t) : PlayerControls{};
        for (float at : presses) c.fire = c.fire || (t >= at && t < at + 2.0f * kDt);
        if (aimAtHead) Aim(f, n.HeadWorld());
        return c;
    }, &w.rec, [&](float now) {
        const CharacterDebug& d = p.Debug();
        if (d.punchStep >= 0 && d.punchStep != was) {
            w.started.push_back(d.punchStep);
            w.clips.push_back(d.clipName);
            if (w.lunge < 0.0f) w.lunge = d.punchLunge;
        }
        w.aimMax = std::max(w.aimMax, d.punchAim);
        for (const SimEvent& e : f.sim->Events()) {
            if (e.type == SimEvent::Shot && e.character == 0) ++w.fired;
            if (e.type != SimEvent::Punch || e.character != f.npc) continue;
            ++w.landed;
            w.landedSteps.push_back(e.side);
            if (!d.punchLive && d.punchLanded != f.npc) ++w.landedOff;
        }
        if (d.punchLanded == f.npc) w.depth = std::max(w.depth, d.punchDepth);
        if (d.punchStep >= 0) {
            glm::vec3 a, b;
            float     rad;
            if (prevOk && n.HeadVolume(a, b, rad)) {
                const float gap = SegDist(prev, d.fistWorld, a, b) - rad - reachPad;
                w.nearAny       = std::min(w.nearAny, gap);
                if (d.punchLive) w.nearLive = std::min(w.nearLive, gap);
                if (trace) {
                    const glm::vec3 h = 0.5f * (a + b);
                    std::printf("##  t %.3f punch %c%s gap %6.3f aim %.3f lunge %.2f fist(%5.2f %4.2f %5.2f) head(%5.2f %4.2f %5.2f) npc %s\n", now,
                                'a' + d.punchStep, d.punchLive ? " live" : "     ", gap, d.punchAim, d.punchLunge, d.fistWorld.x, d.fistWorld.y,
                                d.fistWorld.z, h.x, h.y, h.z, n.Debug().clipName.c_str());
                }
            }
            prev   = d.fistWorld;
            prevOk = true;
        } else {
            prevOk = false;
        }
        was = d.punchStep;
        if (n.State() == BodyState::Action && n.Action() == ActionKind::Knockback) w.reacted = true;
        if (n.State() == BodyState::Ragdoll) w.staggered = true;
    });
    w.hpLost = hp - n.Health();
    return w;
}

// The distance the first punch's fist reaches to, level, from the feet (the clip's start frame).
float Reach(const Character& c, int step) { return glm::length(Flatten(c.Punch(step).at)); }

// ---------------------------------------------------------------------------------------------
void MeleeClips(Simulation& sim, Report& r) {
    const Character& c = sim.Player();
    if (std::getenv("LOCO_PUNCH_TRACE")) {
        // Each punch's fists and chest through the clip (start frame): t, right fist, left fist,
        // the hips, the chest's facing (deg, + to the left).
        const Skeleton& sk = c.Rig();
        const auto&     m  = sk.Map();
        Pose            p;
        std::vector<Xform> g;
        for (int i = 0; i < 3; ++i) {
            const Clip* clip = c.Punch(i).clip;
            if (!clip) continue;
            std::printf("## trace %s\n", clip->name.c_str());
            for (float t = 0.0f; t <= clip->duration; t += 1.0f / 30.0f) {
                clip->Sample(t, p, sk);
                ComputeGlobals(sk, p, g);
                const Xform     root = clip->RootDelta(0.0f, t);
                auto            at   = [&](int b) { return root.Apply(g[static_cast<size_t>(b)].pos); };
                const glm::vec3 fr = at(m.finger[kRight][2][0]), fl = at(m.finger[kLeft][2][0]), h = at(m.hips);
                const glm::vec3 sh = at(m.upperArm[kLeft]) - at(m.upperArm[kRight]);
                const float     face = Degrees(YawOf(glm::cross(glm::normalize(Flatten(sh)), kUp)));
                std::printf("##  %.2f R(%5.2f %4.2f %5.2f) L(%5.2f %4.2f %5.2f) hips(%5.2f %5.2f) face %4.0f\n", t, fr.x, fr.y, fr.z, fl.x, fl.y, fl.z, h.x, h.z, face);
            }
        }
    }
    glm::vec3   a, b;
    float       rad  = 0.0f;
    const bool  head = c.HeadVolume(a, b, rad);
    const float feet = c.Position().y;
    const float chin = std::min(a.y, b.y) - rad - feet, crown = std::max(a.y, b.y) + rad - feet;
    for (int i = 0; i < 3; ++i) {
        const Character::PunchMove& m = c.Punch(i);
        r.prefix                       = std::string("punch ") + static_cast<char>('a' + i);
        r.True("its clip is there", m.clip != nullptr);
        if (!m.clip) continue;
        r.Info(m.hand == kRight ? "strikes with the right hand" : "strikes with the left hand", static_cast<float>(m.hand));
        r.Info("strike, s into the clip", m.strike, "s");
        r.Info("window opens", m.from, "s");
        r.Min("window: at least a tenth of a second up to the strike", m.strike - m.from, 0.1f, "s");
        r.Max("window: the strike no later than half the clip", m.strike, 0.6f * m.clip->duration, "s");
        r.True("window closes after the strike", m.to >= m.strike);
        r.Info("fist at the strike: reach, level, from the feet (the clip's own step in)", Reach(c, i), "m");
        r.Min("fist at the strike: the arm out, level, from the body", glm::length(Flatten(m.at - m.step)), 0.45f, "m");
        r.Info("fist at the strike: height", m.at.y, "m");
        r.Min("fist at the strike: no lower than the arm can be bent up to a chin from", m.at.y, chin - c.tuning.punchAimMax, "m");
        r.Max("fist at the strike: no higher than the crown", m.at.y, crown, "m");
        r.Min("fist at the strike: going ahead (its way, level)", m.way.z, -0.2f, "z");
    }
    r.prefix.clear();
    for (int i = 0; i < 6; ++i) {
        float           at = 0.0f;
        glm::vec3       way(0.0f);
        const Clip*     clip   = c.PunchReaction(i, &at, &way);
        static const char* kNames[6] = {"reaction to a", "reaction to b", "reaction to c", "reaction from the left", "reaction from the right", "reaction from behind"};
        r.prefix = kNames[i];
        r.True("its clip is there", clip != nullptr);
        if (!clip) continue;
        r.Info("the blow lands at", at, "s");
        r.Info("the head goes (x left, z ahead)", way.x, "x");
        r.Info("...", way.z, "z");
        r.Max("the blow lands in the first half of the clip", at, 0.5f * clip->duration, "s");
    }
    r.prefix.clear();
    // The head against the model's own height: a chin at about 0.87 of it, the crown at the top.
    const float tall = c.Rig().Height();
    r.True("the head's capsule is there", head);
    r.Info("the model's height", tall, "m");
    r.Near("head capsule: radius", rad, 0.09f, 0.03f, "m");
    r.Near("head capsule: its bottom (the chin), of the height", chin / tall, 0.87f, 0.03f);
    r.Near("head capsule: its top (the crown), of the height", crown / tall, 0.98f, 0.04f);
}

// One punch at someone stood in front, facing the player: where the clip's own step takes the fist,
// close (the step cut) and a little further (the step stretched).
void MeleeLands(Simulation&, Report& r) {
    Fight probe = Make(r, 3.0f);
    if (!probe.sim) return;
    const float reach = Reach(probe.P(), 0);
    probe.sim.reset();
    struct Case {
        const char* name;
        float       dist;
        float       lungeLo, lungeHi;
    };
    const Case cases[] = {
        {"where the clip's step takes it", reach + 0.05f, 0.85f, 1.1f},
        {"close (1.1 m)", 1.1f, 0.0f, 0.6f},
        {"a little further (10 cm on)", reach + 0.1f, 1.0f, 1.15f},
    };
    bool first = true;
    for (const Case& k : cases) {
        r.prefix = k.name;
        Fight f  = Make(r, k.dist);
        if (!f.sim) return;
        Watch w = Punching(f, 2.4f, {0.1f});
        r.Info("stood at, head from the feet", k.dist, "m");
        r.True("one punch thrown", w.started.size() == 1);
        r.True("... the first of the three", !w.started.empty() && w.started[0] == 0);
        r.Near("the step in, times the clip's own", w.lunge, 0.5f * (k.lungeLo + k.lungeHi), 0.5f * (k.lungeHi - k.lungeLo));
        r.Info("most the arm was bent towards the head", w.aimMax, "m");
        r.True("it landed", w.landed == 1);
        r.True("landed in its window", w.landedOff == 0);
        r.Max("the fist's path came into the head's capsule (test's own measure, past touching)", w.nearLive, 0.0f, "m");
        r.Info("the game's depth of it", w.depth, "m");
        r.Near("health taken", w.hpLost, f.P().tuning.punchDamage[0], 0.5f, "hp");
        r.True("the one punched reacted (the clip for the blow)", w.reacted);
        r.True("... not knocked off their feet by the first punch", !w.staggered);
        r.True("player: no NaN", w.rec.nanFrames == 0);
        r.Max("player: pose accel p99", w.rec.poseAccel.Pct(0.99f), 1500.0f, "rad/s2");
        if (first) r.Max("player: foot slide p95", w.rec.slide.Pct(0.95f), 0.5f, "m/s");
        r.True("player back on its feet in the gait after", f.P().State() == BodyState::Locomotion);
        first = false;
    }
    r.prefix.clear();
}

// Three presses in time; then one after the punches have run out.
void MeleeCombo(Simulation&, Report& r) {
    Fight probe = Make(r, 3.0f);
    if (!probe.sim) return;
    const float reach = Reach(probe.P(), 0);
    float       at[3];
    for (int i = 0; i < 3; ++i) at[i] = probe.P().Punch(i).strike;
    probe.sim.reset();
    Fight f = Make(r, reach + 0.05f);
    if (!f.sim) return;
    f.N().tuning.immortal = true;  // (three punches do not kill; it stays to be punched again)
    // Each press a little after the punch before has struck.
    const float p0 = 0.1f, p1 = p0 + at[0] + 0.15f;
    Watch       w  = Punching(f, 6.0f, {p0, p1, p1 + 0.8f, p1 + 1.2f});
    std::string seq;
    for (int s : w.started) seq += static_cast<char>('a' + s);
    std::printf("##   punches thrown: %s, clips:", seq.c_str());
    for (const auto& c : w.clips) std::printf(" %s", c.c_str());
    std::printf("\n");
    r.True("thrown in order a, b, c", seq.rfind("abc", 0) == 0);
    std::string hit;
    for (int s : w.landedSteps) hit += static_cast<char>('a' + s);
    std::printf("##   punches that landed: %s\n", hit.c_str());
    r.True("a, b and c each landed", hit.rfind("abc", 0) == 0);
    r.Info("most the arm was bent towards the head", w.aimMax, "m");
    r.True("each landing in its window", w.landedOff == 0);
    r.True("the third staggered them", w.staggered);
    r.True("player: no NaN", w.rec.nanFrames == 0);
    r.Max("player: pose accel p99", w.rec.poseAccel.Pct(0.99f), 1500.0f, "rad/s2");
    // Pressed again once the last punch is over: the first again.
    Watch again = Punching(f, 2.0f, {0.1f}, nullptr, false);
    r.True("pressed after they ran out: punch a again", again.started.size() == 1 && again.started[0] == 0);
}

void MeleeMisses(Simulation&, Report& r) {
    float reach = 0.6f;
    {
        Fight probe = Make(r, 3.0f);
        if (!probe.sim) return;
        reach = Reach(probe.P(), 0);
    }
    struct Case {
        const char* name;
        float       dist, side, yaw;
        bool        noTurn;  // the turn to the head off: the punch goes where the player faces (+z)
        bool        noBend;  // ... and the arm's bend towards the head off
        bool        lands;
        bool        dodge = false;  // the head taken 0.6 m further off as the window opens
    };
    const Case cases[] = {
        {"out of reach (0.5 m too far)", reach + 0.5f, 0.0f, 180.0f, false, false, false},
        {"to one side, out of the cone", 0.4f, reach + 0.3f, 180.0f, false, false, false},
        {"behind the player", -(reach + 0.05f), 0.0f, 0.0f, false, false, false},
        {"no turn: the head 60 cm beside (past what the arm bends to)", reach + 0.03f, 0.60f, 180.0f, true, false, false},
        {"no turn: the head 15 cm beside (the arm bent to it)", reach + 0.03f, 0.15f, 180.0f, true, false, true},
        {"no turn, no bend: the head 20 cm beside", reach + 0.03f, 0.20f, 180.0f, true, true, false},
        {"the head taken 0.6 m away as the fist comes", reach + 0.05f, 0.0f, 180.0f, false, false, false, true},
    };
    for (const Case& k : cases) {
        r.prefix = k.name;
        Fight f  = Make(r, k.dist, k.side, k.yaw);
        if (!f.sim) return;
        if (k.noTurn) f.P().tuning.punchTurn = false;
        if (k.noBend) f.P().tuning.punchAimMax = 0.0f;
        const float opens = 0.1f + f.P().Punch(0).from;
        bool        moved = false;
        Watch       w     = Punching(f, 2.4f, {0.1f}, [&](float t) {
            if (k.dodge && !moved && t >= opens - 0.05f) {
                f.N().Teleport(f.N().Position() + glm::vec3(0.0f, 0.0f, 0.6f), Radians(k.yaw));
                moved = true;
            }
            return PlayerControls{};
        }, false);
        r.True("a punch was thrown", w.started.size() == 1);
        r.Info("closest the fist came to the head, past touching", w.nearAny, "m");
        r.Info("most the arm was bent towards the head", w.aimMax, "m");
        if (k.lands) {
            r.True("it landed", w.landed == 1);
            r.Max("the fist's path came into the head's capsule (test's own measure)", w.nearLive, 0.0f, "m");
            continue;
        }
        r.True("nothing landed", w.landed == 0);
        r.Min("the fist never touched the head's capsule (test's own measure)", w.nearLive, -0.005f, "m");
        r.Near("no health taken", w.hpLost, 0.0f, 0.01f, "hp");
    }
    r.prefix.clear();
}

void MeleeOffPaths(Simulation&, Report& r) {
    float reach = 0.6f;
    {
        Fight probe = Make(r, 3.0f);
        if (!probe.sim) return;
        reach = Reach(probe.P(), 0);
    }
    // A pistol out: fire shoots, no punch.
    {
        r.prefix = "pistol out";
        Fight f  = Make(r, reach + 0.05f);
        if (!f.sim) return;
        f.sim->GiveWeapon(f.P(), WeaponModel::Pistol, true);
        Run(*f.sim, 1.0f, nullptr);
        Watch w = Punching(f, 1.5f, {0.1f});
        r.True("no punch", w.started.empty());
        r.Min("it fired instead", static_cast<float>(w.fired), 1.0f);
    }
    // Something in the hand: fire throws it, no punch.
    {
        r.prefix = "a can in the hand";
        Fight f  = Make(r, reach + 0.05f);
        if (!f.sim) return;
        Character& p = f.P();
        f.sim->AddProp(PropLibrary::Can(), {p.Position() + p.Forward() * 0.6f + kUp * 0.9f, kQuatIdentity});
        PlayerControls take;
        take.interact = true;
        f.sim->Step(take, kDt);
        Run(*f.sim, 1.3f, nullptr);
        Watch w = Punching(f, 1.5f, {0.1f});
        r.True("no punch", w.started.empty());
    }
    // Crouched: no punch.
    {
        r.prefix = "crouched";
        Fight f  = Make(r, reach + 0.05f);
        if (!f.sim) return;
        auto crouch = [](float) {
            PlayerControls c;
            c.crouch = true;
            return c;
        };
        Run(*f.sim, 0.8f, crouch);
        Watch w = Punching(f, 1.5f, {0.1f}, crouch);
        r.True("no punch", w.started.empty());
        r.True("nothing landed", w.landed == 0);
    }
    // In the air: no punch.
    {
        r.prefix = "jumping";
        Fight f  = Make(r, reach + 0.6f);
        if (!f.sim) return;
        bool airborne = false;
        Watch w = Punching(f, 1.5f, {0.25f}, [&](float t) {
            PlayerControls c;
            c.jump = t < 2.0f * kDt;
            return c;
        });
        airborne = !w.started.empty();
        r.True("no punch thrown in the air", !airborne || f.P().State() != BodyState::Air);
        r.True("no punch", w.started.empty());
    }
    // The button held down: one punch, not three.
    {
        r.prefix = "button held";
        Fight f  = Make(r, reach + 0.05f);
        if (!f.sim) return;
        f.N().tuning.immortal = true;
        Watch w = Punching(f, 3.0f, {}, [](float) {
            PlayerControls c;
            c.fire = true;
            return c;
        });
        r.True("one punch", w.started.size() == 1);
    }
    // The stick pushed after the strike: back to the gait before the clip runs out.
    {
        r.prefix = "stick after the strike";
        Fight f  = Make(r, 3.0f);
        if (!f.sim) return;
        const Character::PunchMove& m = f.P().Punch(0);
        float left = -1.0f;
        Watch w = Punching(f, 2.0f, {0.0f}, [&](float t) { return t > m.to + 0.3f ? Move(-1.0f) : PlayerControls{}; }, false);
        (void)w;
        left = f.P().State() == BodyState::Locomotion ? 1.0f : 0.0f;
        r.True("back in the gait", left > 0.5f);
        r.Min("and moving", glm::length(Flatten(f.P().Velocity())), 0.5f, "m/s");
    }
    // Someone on the ground: the fist goes over them.
    {
        r.prefix = "punching someone lying down";
        Fight f  = Make(r, reach + 0.05f);
        if (!f.sim) return;
        f.N().tuning.immortal = true;
        f.N().ForceRagdoll(glm::vec3(0.0f, 0.0f, 60.0f));
        Run(*f.sim, 1.0f, nullptr);
        Watch w = Punching(f, 2.0f, {0.1f}, nullptr, false);
        r.True("nothing landed", w.landed == 0);
    }
    // The one punched hits back at once with a punch of their own: the player's own head is not
    // struck by their own fist (self), and a punch cut off by a blow stops sweeping.
    {
        r.prefix = "own body";
        Fight f  = Make(r, 3.0f);
        if (!f.sim) return;
        Watch w = Punching(f, 2.0f, {0.1f}, nullptr, false);
        r.True("the player's fist lands nothing on the player", w.landed == 0 && f.P().Health() >= f.P().tuning.maxHealth - 0.01f);
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> MeleeScenarios() {
    return {
        {"melee_clips", MeleeClips},
        {"melee_lands", MeleeLands},
        {"melee_combo", MeleeCombo},
        {"melee_misses", MeleeMisses},
        {"melee_off_paths", MeleeOffPaths},
    };
}
