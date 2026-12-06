// The active body's rules, one check each: what a joint's limits allow, where a let-go body's
// muscles start from, what it does with what is in its way, how it gives up and gets back up.
// Every check here was added with the change that made it pass; each would fail without it.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <string>
#include <vector>

#include "TestKit.h"

using namespace kit;

namespace {

// A knee's limits measured as a box (the bend and the play across it, each on its own) rather than
// one ellipse: across-play no longer eats the bend's room, and a muscle's aim past either bound is
// brought inside both.
void JointBoxLimits(Simulation&, Report& r) {
    JointDesc knee;
    knee.boxSwing = true;
    knee.swingY   = 1.58f;  // bend about the cone's middle
    knee.swingZ   = 0.10f;  // play across it
    knee.twistLo  = -0.25f;
    knee.twistHi  = 0.25f;
    const glm::vec3 X(1, 0, 0), Y(0, 1, 0);
    const glm::quat id(1.0f, 0.0f, 0.0f, 0.0f);
    // Bent 1.2 rad from the middle, then 0.05 rad across.
    const glm::quat bend  = glm::angleAxis(1.2f, Y);
    const glm::vec3 xb    = bend * X;
    const glm::quat q     = glm::angleAxis(0.05f, glm::normalize(glm::cross(xb, Y))) * bend;
    JointMeasure    box   = MeasureJoint(knee, id, q);
    JointDesc       oval  = knee;
    oval.boxSwing         = false;
    JointMeasure    round = MeasureJoint(oval, id, q);
    r.Near("bend room left with 0.05 rad across (box)", box.flexDist, 1.58f - 1.2f, 0.005f, "rad");
    r.Near("across room left", box.sideDist, 0.10f - 0.05f, 0.005f, "rad");
    r.Info("bend room the ellipse left for the same", round.swingDist, "rad");
    r.Min("the ellipse ate more of the bend than the box", box.flexDist - round.swingDist, 0.05f, "rad");
    // An aim past both bounds comes back inside both, by the margin.
    const glm::quat past    = glm::angleAxis(0.30f, glm::normalize(glm::cross(glm::angleAxis(1.9f, Y) * X, Y))) * glm::angleAxis(1.9f, Y);
    const glm::quat clamped = ClampToLimits(knee, past, 0.02f);
    JointMeasure    in      = MeasureJoint(knee, id, clamped);
    r.Near("aim past the bend: brought to the bound less the margin", in.flexDist, 0.02f, 0.005f, "rad");
    r.Near("aim past the play: the same", in.sideDist, 0.02f, 0.005f, "rad");
    // An aim inside is left as it is.
    const glm::quat inside = ClampToLimits(knee, q, 0.02f);
    r.Max("aim inside: unchanged", 2.0f * std::acos(std::min(std::abs(glm::dot(inside, q)), 1.0f)), 1e-3f, "rad");
    JointDesc ball;
    ball.swingY = 0.8f;
    ball.swingZ = 0.4f;
    ball.twistLo = -0.5f;
    ball.twistHi = 0.5f;
    const glm::quat wide = glm::angleAxis(1.4f, glm::normalize(glm::vec3(0, 1, 1))) * glm::angleAxis(0.7f, X);  // swing * twist
    JointMeasure    bm  = MeasureJoint(ball, id, ClampToLimits(ball, wide, 0.02f));
    r.Near("ellipse: aim past the cone brought to its edge less the margin", bm.swingDist, 0.02f, 0.005f, "rad");
    r.Near("ellipse: twist past its bound the same", bm.twistDist, 0.02f, 0.005f, "rad");
}

// ---------------------------------------------------------------------------------------------
// Helpers

// The fastest any part moves against the body as a whole, m/s.
float PartSpread(const Ragdoll& rd) {
    const glm::vec3 v    = rd.ComVelocity();
    float           most = 0.0f;
    for (int k = 0; k < Ragdoll::PartCount; ++k) most = std::max(most, glm::length(rd.PartVelocity(k) - v));
    return most;
}
float FastestPart(const Ragdoll& rd) {
    float most = 0.0f;
    for (int k = 0; k < Ragdoll::PartCount; ++k) most = std::max(most, glm::length(rd.PartVelocity(k)));
    return most;
}
// The knee's bend (rad, 0 straight) from where the hip, the knee and the ankle are.
float KneeBend(const Ragdoll& rd, int side) {
    const glm::vec3 hip = rd.JointPivot(side == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR), knee = rd.JointPivot(side == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR),
                    ankle = rd.JointPivot(side == kLeft ? Ragdoll::FootL : Ragdoll::FootR);
    const glm::vec3 a = glm::normalize(hip - knee), b = glm::normalize(ankle - knee);
    return kPi - std::acos(std::clamp(glm::dot(a, b), -1.0f, 1.0f));
}
// The player standing with the crate in both hands.
int CarryCrate(Simulation& sim) {
    sim.TeleportPlayer({0.0f, 0.0f, 0.0f}, 0.0f);
    const int idx = sim.AddProp(PropLibrary::Crate(), {{0.0f, 0.19f, 0.75f}, kQuatIdentity});
    Run(sim, 0.5f, nullptr);
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 1.6f, nullptr);
    return idx;
}

// Knocked down mid-sprint, and let go again the first tick it is animated again (getting up): the
// bodies start from what the animation does now, not from the sprint they were last let go in.
void StaleSpeeds(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Character& p = sim.Player();
    Run(sim, 2.0f, [](float) {
        PlayerControls c = Move(1.0f);
        c.sprint         = true;
        return c;
    });
    p.Push(Ragdoll::Torso, p.Forward() * 75.0f, p.ChestWorld());
    int   phase = 0;
    float worst = -1.0f, sprint = 0.0f;
    Run(sim, 14.0f, nullptr, nullptr, [&](float) {
        const Ragdoll& rd = p.GetRagdoll();
        if (phase == 0 && rd.Simulated()) {
            sprint = std::max(sprint, FastestPart(rd));
            phase  = 1;
        } else if (phase == 1 && !rd.Simulated()) {
            p.Push(Ragdoll::Torso, p.Forward() * 0.001f, p.ChestWorld());
            phase = 2;
        } else if (phase == 2 && rd.Simulated()) {
            worst = FastestPart(rd);
            phase = 3;
        }
    });
    r.Info("fastest part as the sprint was let go", sprint, "m/s");
    r.True("let go again as it began to get up", phase == 3);
    // (The get-up itself moves a hand or a foot at some 2.5 m/s; the sprint's speeds were 6.6.)
    r.Max("fastest part let go from getting up", worst, 4.0f, "m/s");
}

// Let go with the crate in the arms (the forearms pressed into the chest by it): the parts the pose
// pressed into each other are not thrown apart, and the arms start from where the pose had them.
void LetGoCarrying(Simulation& sim, Report& r) {
    CarryCrate(sim);
    Character& p = sim.Player();
    r.True("carrying with two hands", p.TwoHandItem() >= 0);
    const Ragdoll& rd = p.GetRagdoll();
    const float    hands0 = 0.5f * (rd.BoneWorld(Ragdoll::HandL).pos.y + rd.BoneWorld(Ragdoll::HandR).pos.y);
    p.Push(Ragdoll::Torso, p.Forward() * 15.0f, p.ChestWorld());
    int   ticks = 0, pressed = -1;
    float spread = 0.0f, drop = 0.0f;
    Run(sim, 0.5f, nullptr, nullptr, [&](float t) {
        if (!rd.Simulated()) return;
        if (pressed < 0) pressed = rd.PressedPairs();
        if (++ticks <= 3) spread = std::max(spread, PartSpread(rd));
        if (t < 0.15f) drop = std::max(drop, hands0 - 0.5f * (rd.BoneWorld(Ragdoll::HandL).pos.y + rd.BoneWorld(Ragdoll::HandR).pos.y));
    });
    r.Info("part pairs pressed into each other when let go", static_cast<float>(pressed));
    r.Max("fastest part against the body, first 3 ticks", spread, 2.5f, "m/s");
    r.Max("hands dropped in the first 0.15 s", drop, 0.10f, "m");
    r.Max("pressed pairs still held apart after 0.5 s", static_cast<float>(rd.Simulated() ? rd.PressedPairs() : 0), 0.0f);
}

// A shot leg: its muscles are softer and slower, not only weaker.
void InjuredLegSlower(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character& p = sim.Player();
    HitInfo    h;
    h.part    = Ragdoll::ThighL;
    h.point   = p.GetRagdoll().PartPose(Ragdoll::ThighL).pos;
    h.dir     = p.Forward();
    h.impulse = 4.0f;
    h.damage  = 10.0f;
    h.bullet  = true;
    p.OnHit(h);
    float hurt = 0.0f, whole = 0.0f;
    Run(sim, 0.3f, nullptr, nullptr, [&](float) {
        // (Both legs in the same role: a stepping leg pulls faster than a standing one.)
        if (!p.Body().Active() || p.Body().Mode() != BodyMode::Balance || p.Body().State().swingSide >= 0) return;
        hurt  = p.Body().Muscles()[Ragdoll::ThighL].hertz;
        whole = p.Body().Muscles()[Ragdoll::ThighR].hertz;
    });
    r.Info("shot thigh's muscle", hurt, "Hz");
    r.Info("the other thigh's", whole, "Hz");
    r.True("balancing after the shot", whole > 0.0f);
    r.Max("shot thigh pulls slower (share of the other)", hurt / std::max(whole, 1e-3f), 0.85f);
}

// Getting up beside a crate: the body is stood where its capsule has room, so the crate is not
// shoved aside and the capsule is not put inside it.
void GetUpBesideCrate(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character& p = sim.Player();
    p.ForceRagdoll(p.Forward() * 70.0f + kUp * 10.0f);
    int       crate = -1;
    glm::vec3 at(0.0f);
    float     upAt  = -1.0f, pen = 0.0f;
    Run(sim, 14.0f, nullptr, nullptr, [&](float t) {
        const Ragdoll& rd = p.GetRagdoll();
        if (crate < 0 && rd.Simulated() && p.Body().Mode() == BodyMode::Ground && p.Body().Resting(0.3f)) {
            // Beside the hips, on the side with more room from the limbs.
            const glm::vec3 hips = rd.PartPose(Ragdoll::Pelvis).pos, side = glm::normalize(glm::cross(kUp, p.Forward()));
            glm::vec3       best(0.0f);
            float           room = -1.0f;
            for (float s : {1.0f, -1.0f}) {
                const glm::vec3 spot = Flatten(hips) + side * (0.45f * s);
                float           near_ = 1e9f;
                for (int k = 0; k < Ragdoll::PartCount; ++k) near_ = std::min(near_, glm::length(Flatten(rd.PartPose(k).pos) - spot));
                if (near_ > room) room = near_, best = spot;
            }
            at    = best + kUp * 0.19f;
            crate = sim.AddProp(PropLibrary::Crate(), {at, kQuatIdentity});
        }
        if (crate >= 0 && upAt < 0.0f && p.State() == BodyState::Locomotion) upAt = t;
        if (upAt > 0.0f && t < upAt + 0.5f) pen = std::max(pen, p.Mover().Penetration(p.Position()));
    });
    r.True("a crate put down beside it lying", crate >= 0);
    r.True("got up", upAt > 0.0f);
    if (crate < 0) return;
    const glm::vec3 now = sim.Physics().GetPose(sim.Props()[static_cast<size_t>(crate)].body).pos;
    r.Max("crate moved", glm::length(Flatten(now - at)), 0.05f, "m");
    r.Max("capsule inside something after getting up", pen, 0.01f, "m");
}

// A crate in the way of the step that catches a shove: the foot does not land on its top (0.36 m is
// not a step a stumbling foot takes) and does not kick it away.
void StepAroundCrate(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character&      p     = sim.Player();
    const glm::vec3 start = p.Position();
    const glm::vec3 at    = start + p.Forward() * 0.55f + kUp * 0.19f;
    const int       crate = sim.AddProp(PropLibrary::Crate(), {at, YawQuat(p.Yaw())});
    Run(sim, 0.3f, nullptr);
    p.Push(Ragdoll::Torso, p.Forward() * 30.0f, p.ChestWorld());
    float highFoot = 0.0f;
    bool  fell     = false;
    Run(sim, 5.0f, nullptr, nullptr, [&](float) {
        if (!p.Body().Active()) return;
        const auto& s = p.Body().State();
        fell          = fell || p.Body().Mode() != BodyMode::Balance;
        for (int sd = 0; sd < 2; ++sd)
            if (s.planted[sd]) highFoot = std::max(highFoot, p.GetRagdoll().PartPose(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos.y - start.y);
    });
    const glm::vec3 now = sim.Physics().GetPose(sim.Props()[static_cast<size_t>(crate)].body).pos;
    r.Info("fell", fell ? 1.0f : 0.0f);
    r.Max("highest a planted foot stood (foot centre over the floor)", highFoot, 0.15f, "m");
    r.Max("crate pushed along", glm::length(Flatten(now - at)), 0.10f, "m");
}

// A foot sent wider than the leg reaches (the weight already over the other foot) comes down
// short of where it was aimed, as a person's does: it does not hang in the air until the body
// gives up.
void WideStepLands(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 1.0f, nullptr);
    Character& p = sim.Player();
    p.Push(Ragdoll::Torso, p.Forward() * 0.001f, p.ChestWorld());
    // (0.28 m out from a 0.33 m stance: past the leg's reach once the hips are over the right foot.)
    p.Body().TestStep(kLeft, glm::vec3(0.28f, 0.0f, 0.0f));
    float air = 0.0f;
    bool  fell = false;
    Run(sim, 3.0f, nullptr, nullptr, [&](float) {
        if (!p.Body().Active()) return;
        fell = fell || p.Body().Mode() == BodyMode::Fall || p.Body().Mode() == BodyMode::Ground;
        if (p.Body().State().swingSide == kLeft) air += kDt;
    });
    r.Info("left foot in the air", air, "s");
    r.True("kept its feet", !fell);
    // (A sideways step swings 0.2-0.4 s; the body gives up on one 0.3 s past its time.)
    r.Max("left foot in the air", air, 0.60f, "s");
}

// Feet left staggered by a step: once calm, the body squares them up before the animation takes
// over.
void SquaresUp(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 1.0f, nullptr);
    Character& p = sim.Player();
    p.Push(Ragdoll::Torso, p.Forward() * 0.001f, p.ChestWorld());
    p.Body().TestStep(kLeft, glm::vec3(0.0f, 0.0f, 0.40f));
    float stagger = 0.0f, last = 0.0f;
    int   steps = 0;
    Run(sim, 6.0f, nullptr, nullptr, [&](float) {
        if (!p.Body().Active()) return;
        const Ragdoll&  rd = p.GetRagdoll();
        const glm::vec3 d  = rd.PartPose(Ragdoll::FootL).pos - rd.PartPose(Ragdoll::FootR).pos;
        last               = std::abs(glm::dot(Flatten(d), p.Forward()));
        stagger            = std::max(stagger, last);
        steps              = p.Body().State().steps;
    });
    r.Info("left foot ahead after the step", stagger, "m");
    r.Info("steps", static_cast<float>(steps));
    r.Min("the step was taken (left foot ahead)", stagger, 0.30f, "m");
    // (The posture step brings a foot back once it is 0.2 m off its place beside the other.)
    r.Max("left foot ahead when the animation took over", last, 0.20f, "m");
}

// Going over sideways, the legs give out one after the other: the knee on the side it falls to
// folds first.
void LegsGiveInTurn(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character&      p    = sim.Player();
    const glm::vec3 left = glm::normalize(glm::cross(kUp, p.Forward()));
    p.Push(Ragdoll::Torso, left * 75.0f, p.ChestWorld());
    float lead = -1e9f;
    int   side = -1;
    Run(sim, 2.0f, nullptr, nullptr, [&](float) {
        if (!p.Body().Active() || p.Body().Mode() != BodyMode::Fall || p.Body().State().modeTime > 0.5f) return;
        const Ragdoll& rd = p.GetRagdoll();
        const float    l = KneeBend(rd, kLeft), rt = KneeBend(rd, kRight);
        lead             = std::max(lead, l - rt);
        side             = kLeft;
    });
    r.True("fell (to the left)", side == kLeft);
    r.Min("the near knee bent ahead of the far one by", lead, 0.10f, "rad");
}

// A shove forward nobody stays on their feet from, N s. A person takes some 1.05 m/s of the whole
// body going forward (the balance audit's limit) and may keep their feet a little past it; past
// 1.6 times it the audit calls standing superhuman. (At 100 N s, 1.28 m/s, the body is caught in
// six steps, the trunk leaning 21 deg at most: a test of how it goes down needs it to go down.)
float PastSaving(const Character& p) { return 1.8f * 1.05f * p.GetRagdoll().TotalMass(); }

// A body shoved forward onto a table-high crate (0.76 m, below the hips) lies over it: the balance
// lets go of it rather than standing it up from there. (Against the big crate, 0.9 m, the hips
// meet its top edge and shove it away, 55 kg sliding 22 cm, and the trunk leans 16 deg at most:
// leaning on it, not lying over it. A hip holds that: some 20 N m s of trunk stopped in a tenth
// of a second.)
void DrapedOverCrate(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character& p     = sim.Player();
    PropDef    crate = PropLibrary::BigCrate();
    crate.shape.half.y = 0.38f;
    sim.AddProp(crate, {p.Position() + p.Forward() * 0.65f + kUp * crate.shape.half.y, YawQuat(p.Yaw())});
    Run(sim, 0.3f, nullptr);
    p.Push(Ragdoll::Torso, p.Forward() * PastSaving(p), p.ChestWorld());
    std::string why;
    float       onIt = -1.0f, letGo = -1.0f, leanOn = 0.0f;
    Run(sim, 4.0f, nullptr, nullptr, [&](float t) {
        if (!p.Body().Active()) return;
        const auto& s = p.Body().State();
        if (onIt < 0.0f && (s.supported[Ragdoll::Torso] || s.supported[Ragdoll::Spine])) onIt = t;
        if (s.supported[Ragdoll::Torso] || s.supported[Ragdoll::Spine] || s.supported[Ragdoll::Head]) leanOn = std::max(leanOn, s.tilt);
        if (letGo < 0.0f && p.Body().Mode() != BodyMode::Balance) {
            letGo = t;
            why   = s.lostReason;
        }
    });
    r.Summary(("let go: " + why).c_str());
    r.Info("trunk lean while on the crate, at most", leanOn, "deg");
    r.True("the trunk came down on the crate", onIt >= 0.0f);
    r.True("let go", letGo >= 0.0f);
    r.Max("let go after the trunk lay on the crate by", letGo < 0.0f ? 9.0f : letGo - std::max(onIt, 0.0f), 0.10f, "s");
}

// Handed back to the animation only once the trunk has stopped turning, not just drifting.
void SettledBeforeHandOver(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character&      p    = sim.Player();
    const glm::vec3 left = glm::normalize(glm::cross(kUp, p.Forward()));
    p.Push(Ragdoll::Torso, left * 35.0f, p.ChestWorld());
    float spin = -1.0f;
    bool  back = false;
    Run(sim, 8.0f, nullptr, nullptr, [&](float) {
        const Ragdoll& rd = p.GetRagdoll();
        if (rd.Simulated()) spin = std::max(glm::length(rd.PartAngularVelocity(Ragdoll::Pelvis)), glm::length(rd.PartAngularVelocity(Ragdoll::Torso)));
        else if (spin >= 0.0f) back = true;
    });
    r.True("back to the animation", back);
    r.Max("trunk turning on the last physical tick", spin, p.Body().tuning.recoverSpin, "rad/s");
}

// A hard shove forward: the body is let go as it tips past saving, not only once it is there.
void LetGoWhileTipping(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character& p = sim.Player();
    p.Push(Ragdoll::Torso, p.Forward() * PastSaving(p), p.ChestWorld());
    float       tilt = -1.0f, most = 0.0f;
    std::string why;
    Run(sim, 3.0f, nullptr, nullptr, [&](float) {
        if (p.Body().Active()) most = std::max(most, p.Body().State().tilt);
        if (tilt >= 0.0f || !p.Body().Active() || p.Body().Mode() == BodyMode::Balance) return;
        tilt = p.Body().State().tilt;
        why  = p.Body().State().lostReason;
    });
    r.Summary(("let go: " + why).c_str());
    r.Info("trunk lean at most", most, "deg");
    r.Info("steps", static_cast<float>(p.Body().State().steps));
    r.True("let go", tilt >= 0.0f);
    r.Max("trunk lean when let go", tilt, p.Body().tuning.fallTilt - 3.0f, "deg");
}

// Falling, the arms' muscles hold up the arms' weight (as standing): the hands get to where they
// are sent rather than hanging below it.
void ArmsHeldFalling(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character& p = sim.Player();
    p.Push(Ragdoll::Torso, p.Forward() * PastSaving(p), p.ChestWorld());
    float sum = 0.0f;
    int   n   = 0;
    Run(sim, 3.0f, nullptr, nullptr, [&](float) {
        if (!p.Body().Active() || p.Body().Mode() != BodyMode::Fall || p.Body().State().modeTime < 0.15f) return;
        const auto& s = p.Body().State();
        for (int sd = 0; sd < 2; ++sd) {
            if (!s.handReach[sd]) continue;
            const glm::vec3 hand = p.GetRagdoll().BoneWorld(sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR).pos;
            sum += glm::length(hand - s.handTarget[sd]);
            ++n;
        }
    });
    r.True("fell reaching out", n > 0);
    r.Max("hands from where they were sent, on average", n > 0 ? sum / static_cast<float>(n) : 9.0f, 0.45f, "m");
}

// Knocked onto its back it gets up as one does from the back; face down, as from face down. The
// clip is chosen by laying each one's first pose over the body (a turn and a shift along the
// ground, least squares over fifteen joints): face down, the back clip's left side lands on the
// body's right, and fits worse. Both of those end crouched: the body stands up the rest of the way
// no faster than an actor does, and with its feet under it.
void GetsUpAsItLies(Simulation& sim, Report& r) {
    const int head = sim.Skel().Map().head;
    // How fast the actor of the plain get-up stands up out of its crouch (the head's rise over
    // 0.1 s, from where it is higher than the ALS get-ups leave it, 0.93 m).
    float actorRise = 0.0f;
    if (const Clip* c = sim.Anims().Get("getup")) {
        Pose               pose;
        std::vector<Xform> g;
        std::vector<float> hy;
        for (float t = 0.0f; t <= c->duration; t += 1.0f / 60.0f) {
            c->Sample(t, pose, sim.Skel());
            ComputeGlobals(sim.Skel(), pose, g);
            hy.push_back(g[static_cast<size_t>(head)].pos.y);
        }
        for (size_t i = 6; i < hy.size(); ++i)
            if (hy[i - 6] > 0.9f) actorRise = std::max(actorRise, (hy[i] - hy[i - 6]) / 0.1f);
    }
    // Which way the pelvis faces (radians), from whichever of its axes is level: face down or on the
    // back the left-right one (a quarter turn from it; the front points at the floor or the sky),
    // on a side the front (left-right points up), standing both.
    const auto& map       = sim.Skel().Map();
    auto        pelvisYaw = [&](const std::vector<Xform>& g, const glm::quat& rot) {
        const glm::vec3 left  = SafeNormalize(rot * (g[static_cast<size_t>(map.thigh[0])].pos - g[static_cast<size_t>(map.thigh[1])].pos), kFwd);
        const glm::vec3 up    = SafeNormalize(rot * (g[static_cast<size_t>(map.chest)].pos - g[static_cast<size_t>(map.hips)].pos), kUp);
        const glm::vec3 front = Flatten(glm::cross(left, up));
        const glm::vec3 side(-left.z, 0.0f, left.x);
        return YawOf(side * glm::length(side) + front * glm::length(front));
    };
    // Each get-up's root (the character's facing as it plays) against the pelvis it carries. Read
    // from the hips' forward axis, the face-down get-up of the new pack had a root that swung 178 deg
    // round while the actor did not turn: the facing, and the camera that follows it, spun round
    // the still body. The two never agree exactly (the root is read from the hips bone, this from
    // the hip joints and the spine: 20 deg apart in the side get-up's stance), so what is checked
    // is how far apart they drift over the clip; the root, smoothed, may lag a quick turn a little.
    for (const AnimSlot& slot : sim.Anims().Slots()) {
        if (!slot.clip || (slot.name != "getup" && slot.name.rfind("getup_", 0) != 0)) continue;
        const Clip&        c = *slot.clip;
        Pose               pose;
        std::vector<Xform> g;
        float              first = 0.0f, lo = 0.0f, hi = 0.0f;
        for (float t = 0.0f; t <= c.duration + 1e-3f; t += 1.0f / 30.0f) {
            c.Sample(std::min(t, c.duration), pose, sim.Skel());
            ComputeGlobals(sim.Skel(), pose, g);
            const float off = pelvisYaw(g, kQuatIdentity);  // (the pose is on its root: the root faces +z)
            if (t == 0.0f) first = off;
            lo = std::min(lo, AngleDiff(off, first)), hi = std::max(hi, AngleDiff(off, first));
        }
        r.Max((slot.name + ": its facing and its pelvis's drift apart by").c_str(), glm::degrees(hi - lo), 50.0f, "deg");
    }
    for (int back = 1; back >= 0; --back) {
        r.prefix = back ? "on its back" : "face down";
        sim.Reset();
        sim.TeleportPlayerTo("shove");
        Run(sim, 0.6f, nullptr);
        Character& p = sim.Player();
        p.Push(Ragdoll::Torso, p.Forward() * (back ? -1.0f : 1.0f) * PastSaving(p), p.ChestWorld());
        float             faceUp = 0.0f, rose = -1.0f, stood = -1.0f, rising = 0.0f, offFirst = 9.0f, offLo = 0.0f, offHi = 0.0f;
        std::deque<float> heads;  // the head's height over the last 0.1 s (character space), once the clip is over
        Run(sim, 12.0f, nullptr, nullptr, [&](float t) {
            if (p.State() == BodyState::Ragdoll) {
                // Which way the chest faces: the body's forward is left (shoulder to shoulder)
                // crossed with up (hips to head).
                const Ragdoll&  rd  = p.GetRagdoll();
                const glm::vec3 lft = rd.BoneWorld(Ragdoll::UpperArmL).pos - rd.BoneWorld(Ragdoll::UpperArmR).pos;
                const glm::vec3 up  = rd.BoneWorld(Ragdoll::Head).pos - rd.BoneWorld(Ragdoll::Pelvis).pos;
                faceUp              = SafeNormalize(glm::cross(lft, up), kUp).y;
            }
            if (rose < 0.0f && p.State() == BodyState::GetUp) rose = t;
            // The character's facing against the body's while it gets up.
            if (p.State() == BodyState::GetUp) {
                const float off = AngleDiff(p.Yaw(), pelvisYaw(p.Globals(), p.World().rot));
                if (offFirst > 8.0f) offFirst = off;
                offLo = std::min(offLo, AngleDiff(off, offFirst)), offHi = std::max(offHi, AngleDiff(off, offFirst));
            }
            if (rose >= 0.0f && stood < 0.0f && p.State() == BodyState::Locomotion) stood = t;
            if (stood >= 0.0f && t < stood + 2.0f) {
                heads.push_back(p.Globals()[static_cast<size_t>(head)].pos.y);
                if (heads.size() > 7) heads.pop_front();
                if (heads.size() == 7) rising = std::max(rising, (heads.back() - heads.front()) / 0.1f);
            }
        });
        const std::string clip = p.Debug().getUpClip;
        r.Summary(("get-up: " + clip).c_str());
        r.Info("chest facing up (1) or down (-1) as it began to get up", faceUp);
        r.True("lay as it was knocked", back ? faceUp > 0.5f : faceUp < -0.5f);
        r.True("began to get up", rose >= 0.0f);
        // (The ALS clips are named "..._Back", "..._Front"; the new pack's "back", "front".)
        std::string lower = clip;
        for (char& ch : lower) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        r.True("the get-up for how it lies", lower.find(faceUp > 0.0f ? "back" : "front") != std::string::npos);
        // (The facing swung 178 deg round the still body in the new pack's face-down get-up.)
        r.Max("its facing and its pelvis's drift apart while it gets up by", glm::degrees(offHi - offLo), 50.0f, "deg");
        // (The limbs are taken to the clip's first pose physically before it plays; what is left
        // is how differently a body lies from how the actor lay.)
        r.Max("the clip's first pose from the body's, laid over it (rms)", p.Debug().getUpFit, 0.25f, "m");
        r.True("on its feet again", stood >= 0.0f);
        // (Handed to the idle at the clip's end, the body sprang up in 0.4 s, the head at 1.9-2.1
        // m/s; a tenth over the actor's own for the blend.)
        r.Max("head rising, standing up the rest of the way", rising, 1.1f * actorRise, "m/s");
        r.Min("standing (head height)", p.HeadWorld().y - p.Position().y, 1.45f, "m");
        // (The idle stands with them 0.10 m apart and a step is 0.3 m and more; face down, the feet
        // stayed where the crouch had them, 0.48 m apart, and the hips sank to reach them.)
        const glm::vec3 fl = p.Globals()[static_cast<size_t>(sim.Skel().Map().foot[0])].pos, fr = p.Globals()[static_cast<size_t>(sim.Skel().Map().foot[1])].pos;
        r.Max("feet under it, one ahead of the other by", std::abs(fl.z - fr.z), 0.25f, "m");
    }
    r.prefix.clear();
}


// --- Staggering (doc 06 2.2) ----------------------------------------------------------------
// A heavy shove (past the shove matrix's 75 N s) or a blast is a stagger: a run of steps that each
// land short, the trunk carried ahead, the legs tiring step by step, then down with the arms out.
struct StaggerRun {
    bool               fell = false, handsFirst = false, armsOut = false, standing = false;
    std::string        why;
    int                steps = 0, nan = 0;
    float              stagger = 0.0f, legs = 1.0f, fellAt = -1.0f, lowPelvis = 9.0f, fastest = 0.0f, travel = 0.0f, lean = 0.0f;
    // Arms while staggering: the hands' middle ahead of the chest along the run (m, on average),
    // and how far a hand went up and down against the chest (a wheel goes round).
    float              ahead = 0.0f, handLow = 9.0f, handHigh = -9.0f;
    int                aheadN = 0;
    // Going down: the first part on the ground, and the trunk's lean along the push as it lands
    // (chest over pelvis, m: > 0 went down the way it was pushed, < 0 sat back against it).
    int                firstPart = -1;
    float              downLean = 0.0f;
    std::vector<float> stepLen;
    float Ahead() const { return aheadN > 0 ? ahead / static_cast<float>(aheadN) : 0.0f; }
    float Mean(size_t from) const {
        float s = 0.0f;
        int   n = 0;
        for (size_t i = from; i < stepLen.size(); ++i) s += stepLen[i], ++n;
        return n > 0 ? s / static_cast<float>(n) : 0.0f;
    }
};

// Shoved on the chest at `marker`, `impulse` N s, `deg` off straight ahead (0 pushes forward, 90 to
// the left, 180 back). `before` runs once the body stands (a prop to put down, or the push itself
// when `impulse` is 0); `during` every tick after, with the time since the push.
template <class B, class D>
StaggerRun StaggerAt(Simulation& sim, const char* marker, float impulse, float deg, bool on, B&& before, D&& during) {
    sim.Reset();
    sim.TeleportPlayerTo(marker);
    Run(sim, 0.6f, nullptr);
    Character& p = sim.Player();
    p.Body().tuning.stagger = on;
    // (A/B switches for tuning by hand: LOCO_STAGGER_SHORT, LOCO_STAGGER_AHEAD, LOCO_STAGGER_LEAN.)
    if (const char* v = std::getenv("LOCO_STAGGER_SHORT")) p.Body().tuning.staggerShort = static_cast<float>(std::atof(v));
    if (const char* v = std::getenv("LOCO_STAGGER_AHEAD")) p.Body().tuning.staggerAhead = static_cast<float>(std::atof(v));
    if (const char* v = std::getenv("LOCO_STAGGER_LEAN")) p.Body().tuning.staggerLean = static_cast<float>(std::atof(v));
    before(p);
    const glm::vec3 start = p.Position();
    const glm::vec3 dir   = YawQuat(p.Yaw()) * glm::vec3(std::sin(Radians(deg)), 0.0f, std::cos(Radians(deg)));
    if (impulse > 0.0f) p.Push(Ragdoll::Torso, dir * impulse, p.ChestWorld());
    StaggerRun e;
    int        swing = -1;
    glm::vec3  from(0.0f);
    Run(sim, 6.0f, nullptr, nullptr, [&](float t) {
        for (const auto& g : p.Globals()) e.nan += std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w) ? 0 : 1;
        if (p.State() != BodyState::Ragdoll && p.State() != BodyState::Dead) {
            e.standing = p.State() == BodyState::Locomotion;
            return;
        }
        during(p, t);
        const auto&    s  = p.Body().State();
        const Ragdoll& rd = p.GetRagdoll();
        e.stagger         = std::max(e.stagger, s.stagger);
        e.legs            = std::min(e.legs, s.legStrength);
        e.lowPelvis       = std::min(e.lowPelvis, rd.PartPose(Ragdoll::Pelvis).pos.y - start.y);
        e.fastest         = std::max(e.fastest, rd.MaxSpeed());
        const BodyMode m  = p.Body().Mode();
        if (m == BodyMode::Balance) {
            e.steps = s.steps;
            e.lean  = std::max(e.lean, s.tilt);
            const glm::vec3 v = Flatten(s.comVel);
            if (s.steps >= 1 && glm::length(v) > 0.3f) {
                const glm::vec3 chest = rd.PartPose(Ragdoll::Torso).pos;
                const glm::vec3 hl = rd.BoneWorld(Ragdoll::HandL).pos, hr = rd.BoneWorld(Ragdoll::HandR).pos;
                e.ahead += glm::dot(Flatten(0.5f * (hl + hr) - chest), glm::normalize(v));
                ++e.aheadN;
                e.handLow  = std::min(e.handLow, hl.y - chest.y);
                e.handHigh = std::max(e.handHigh, hl.y - chest.y);
            }
            // A step's length: where its foot was as it lifted to where it came down.
            if (s.swingSide != swing) {
                if (swing >= 0) e.stepLen.push_back(glm::length(Flatten(rd.PartPose(swing == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos - from)));
                swing = s.swingSide;
                if (swing >= 0) from = rd.PartPose(swing == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos;
            }
        } else if (!e.fell) {
            e.fell   = true;
            e.fellAt = t;
            e.why    = s.lostReason;
        }
        if (e.firstPart < 0 && s.firstGroundPart >= 0) {
            e.firstPart = s.firstGroundPart;
            e.downLean  = glm::dot(Flatten(rd.PartPose(Ragdoll::Torso).pos - rd.PartPose(Ragdoll::Pelvis).pos), dir);
        }
        if (m == BodyMode::Fall) {
            e.handsFirst = e.handsFirst || s.handsFirst;
            e.armsOut    = e.armsOut || s.handReach[0] || s.handReach[1];
        }
        e.travel = glm::length(Flatten(rd.PartPose(Ragdoll::Pelvis).pos - start));
    });
    p.Body().tuning.stagger = true;
    return e;
}

StaggerRun StaggerAt(Simulation& sim, const char* marker, float impulse, float deg, bool on = true) {
    return StaggerAt(sim, marker, impulse, deg, on, [](Character&) {}, [](Character&, float) {});
}

void Line(Report& r, const char* name, const StaggerRun& e) {
    std::string lens;
    for (float l : e.stepLen) {
        char b[16];
        std::snprintf(b, sizeof b, " %.2f", l);
        lens += b;
    }
    char b[400];
    std::snprintf(b, sizeof b, "%s: %s (%s) | steps %d | stagger %.2f, legs %.2f | down at %.2f s | lean %.0f deg | %.2f m | hands first %s | first down %s, lean along the push %.2f | hands ahead %.2f, up-down %.2f | steps m:%s", name,
                  e.fell ? "FELL" : "kept", e.why.c_str(), e.steps, e.stagger, e.legs, e.fellAt, e.lean, e.travel, e.handsFirst ? "yes" : "no",
                  e.firstPart >= 0 ? RagdollPartName(e.firstPart) : "-", e.downLean, e.Ahead(),
                  e.aheadN > 0 ? e.handHigh - e.handLow : 0.0f, lens.c_str());
    r.Summary(b);
}

// Every run: nothing blew up.
void Sane(Report& r, const StaggerRun& e) {
    r.True("no NaN", e.nan == 0);
    r.Min("pelvis above the floor", e.lowPelvis, 0.05f, "m");
    r.Max("peak body speed", e.fastest, 20.0f, "m/s");
}

void Staggers(Simulation& sim, Report& r) {
    const float heavy = 110.0f;  // N s: severity 0.61, a stagger of 0.46
    // On and off over shoves of three strengths from behind and the two back corners: each run on
    // its own is chaotic (a step a few centimetres longer and the next one lands elsewhere), the
    // averages are not.
    // (Steps and time are counted over the runs that went down: a run kept on its feet has no time
    // to fall to, and counting it as the whole run's length weighed the kept ones in.)
    struct Tally {
        int   runs = 0, fell = 0, steps = 0, along = 0;
        float down = 0.0f, ahead = 0.0f, longest = 0.0f;
    } tally[2];
    for (int on = 1; on >= 0; --on) {
        for (float imp : {95.0f, 115.0f, 135.0f}) {
            for (float deg : {0.0f, 45.0f, 315.0f}) {
                r.prefix           = on ? "matrix" : "matrix, off";
                const StaggerRun e = StaggerAt(sim, "shove", imp, deg, on == 1);
                char name[48];
                std::snprintf(name, sizeof name, "%s %.0f @%.0f", on ? "on" : "off", imp, deg);
                Line(r, name, e);
                Sane(r, e);
                Tally& t = tally[on];
                ++t.runs;
                if (e.fell) {
                    ++t.fell;
                    t.steps += e.steps;
                    t.down += e.fellAt;
                    t.along += e.downLean > 0.0f ? 1 : 0;
                }
                t.ahead += e.Ahead();
                for (float l : e.stepLen) t.longest = std::max(t.longest, l);
            }
        }
    }
    r.prefix = "matrix";
    const float n = static_cast<float>(tally[1].runs);
    auto per = [](float v, int k) { return k > 0 ? v / static_cast<float>(k) : 0.0f; };
    r.Info("went down, off (of 9)", static_cast<float>(tally[0].fell));
    r.Info("steps before going down on average, off", per(static_cast<float>(tally[0].steps), tally[0].fell));
    r.Info("time to go down on average, off", per(tally[0].down, tally[0].fell), "s");
    r.Info("hands ahead of the chest on average, off", tally[0].ahead / n, "m");
    // A stagger ends on the floor more often than a plain catch does, after more steps and later.
    r.Min("went down (of 9)", static_cast<float>(tally[1].fell), static_cast<float>(tally[0].fell));
    r.Min("steps before going down on average", per(static_cast<float>(tally[1].steps), tally[1].fell),
          per(static_cast<float>(tally[0].steps), tally[0].fell) + 1.5f);
    r.Min("time to go down on average", per(tally[1].down, tally[1].fell), per(tally[0].down, tally[0].fell) + 0.5f, "s");
    r.Min("hands ahead of the chest on average", tally[1].ahead / n, tally[0].ahead / n + 0.10f, "m");
    // Down the way it was going, onto the hands: not sat back against the push.
    // (Measured 7 of 8; off, 5 of 6.)
    r.Min("went down the way it was pushed (share of falls)", per(static_cast<float>(tally[1].along), tally[1].fell), 0.75f);
    r.Info("longest step", tally[1].longest, "m");

    r.prefix = "light";
    const StaggerRun light = StaggerAt(sim, "shove", 75.0f, 0.0f), lightOff = StaggerAt(sim, "shove", 75.0f, 0.0f, false);
    Line(r, "forward 75", light);
    Line(r, "forward 75 off", lightOff);
    r.Max("no stagger below staggerFrom", light.stagger, 0.0f);
    r.True("as with it off: same steps", light.steps == lightOff.steps && light.fell == lightOff.fell);

    const float dirs[2] = {90.0f, 180.0f};
    const char* names[2] = {"sideways", "backwards"};
    for (int i = 0; i < 2; ++i) {
        r.prefix           = names[i];
        const StaggerRun e = StaggerAt(sim, "shove", heavy, dirs[i]);
        Line(r, names[i], e);
        Sane(r, e);
        r.Min("staggered", e.stagger, 0.3f);
        if (i == 1) {
            // Going back, the arms wheel: a hand goes up and down in front of the chest.
            const StaggerRun o = StaggerAt(sim, "shove", heavy, dirs[i], false);
            Line(r, "backwards off", o);
            const float upDown = e.aheadN > 0 ? e.handHigh - e.handLow : 0.0f, upDownOff = o.aheadN > 0 ? o.handHigh - o.handLow : 0.0f;
            r.Min("a hand up and down against the chest (the wheel)", upDown, upDownOff + 0.15f, "m");
        }
    }

    r.prefix = "into a wall";
    {
        const StaggerRun e = StaggerAt(
            sim, "shove", heavy, 0.0f, true,
            [&](Character& p) {
                PropDef wall    = PropLibrary::BigCrate();
                wall.shape.half = {1.5f, 1.0f, 0.2f};
                wall.mass       = 5000.0f;
                sim.AddProp(wall, {p.Position() + p.Forward() * 1.4f + kUp * 1.0f, YawQuat(p.Yaw())});
                Run(sim, 0.3f, nullptr);
            },
            [](Character&, float) {});
        Line(r, "into a wall 1.4 m ahead", e);
        Sane(r, e);
    }

    r.prefix = "killed";
    {
        int   stepsAtDeath = -1, stepsAfter = 0;
        bool  limp         = false;
        const StaggerRun e = StaggerAt(sim, "shove", heavy, 0.0f, true, [](Character&) {}, [&](Character& p, float) {
            const auto& s = p.Body().State();
            if (stepsAtDeath < 0 && s.staggerSteps >= 2) {
                HitInfo h;
                h.part = Ragdoll::Torso, h.point = p.ChestWorld(), h.dir = p.Forward(), h.impulse = 5.0f, h.damage = 1000.0f, h.bullet = true;
                p.OnHit(h);
                stepsAtDeath = p.Body().State().steps;
            } else if (stepsAtDeath >= 0) {
                limp       = limp || p.Body().Mode() == BodyMode::Limp;
                stepsAfter = std::max(stepsAfter, p.Body().State().steps - stepsAtDeath);
            }
        });
        Line(r, "killed two steps in", e);
        Sane(r, e);
        r.True("killed mid-stagger", stepsAtDeath >= 0);
        r.True("went limp", limp);
        r.Max("steps after death", static_cast<float>(stepsAfter), 0.0f);
    }

    r.prefix = "shoved again";
    {
        bool             again = false;
        const StaggerRun e     = StaggerAt(sim, "shove", heavy, 0.0f, true, [](Character&) {}, [&](Character& p, float) {
            if (again || p.Body().State().staggerSteps < 2) return;
            again = true;
            p.Push(Ragdoll::Torso, -p.Forward() * 60.0f, p.ChestWorld());
        });
        Line(r, "shoved back 60 two steps in", e);
        Sane(r, e);
        r.True("shoved again mid-stagger", again);
        r.Max("steps", static_cast<float>(e.steps), static_cast<float>(sim.Player().Body().tuning.maxSteps + 1));
    }

    r.prefix = "a blast";
    {
        const StaggerRun e = StaggerAt(sim, "shove", 0.0f, 0.0f, true, [&](Character& p) {
            // 2.5 m behind, radius 6: (1 - 2.5/6)^2 = 0.34 of 330 N s, 112 N s, thrown forward and a little up.
            sim.Explode(p.Position() - p.Forward() * 2.5f + kUp * 0.3f, 6.0f, 0.0f, 330.0f, -1);
        }, [](Character&, float) {});
        Line(r, "blast 2.5 m behind", e);
        Sane(r, e);
        r.Min("staggered", e.stagger, 0.3f);
    }

    const char* hills[2] = {"stairs", "slope20"};
    for (const char* h : hills) {
        r.prefix           = std::string("up the ") + h;
        const StaggerRun e = StaggerAt(sim, h, heavy, 0.0f);
        Line(r, r.prefix.c_str(), e);
        Sane(r, e);
    }
    r.prefix.clear();
}


// --- Catching a fall (doc 06 2.3) ------------------------------------------------------------
// The hands go to the ground under them (a step up, a slope, a crate), not the ground under the
// body; the palm is laid to it as the hand comes near; the arm gives under the weight a little at
// a time, not all at once.
struct CatchRun {
    bool  fell = false, handsFirst = false, limp = false;
    int   nan = 0;
    float aimGap = 0.0f;                          // worst |hand's aim - the ground under it| while reaching, m
    float touchGap[2] = {-1.0f, -1.0f};           // the hand above the ground under it the tick it touched, m
    float palmAtTouch[2] = {-1.0f, -1.0f};        // how far the palm faced from the ground then, deg
    float strengthAtTouch[2] = {-1.0f, -1.0f};    // the arm's strength then
    float strengthLow[2] = {1.0f, 1.0f};          // its weakest after
    float palmOn = 0.0f, lowPelvis = 9.0f, fastest = 0.0f;
    float down[2]  = {0.0f, 0.0f};                // s the hand was on the ground while falling
    float chestHit = -1.0f;                       // the chest's fastest down over its last 0.35 m to the ground, m/s
    float feetUp   = 0.0f;                        // highest a foot went off the ground once falling, m
    int   Touched() const { return (touchGap[0] >= 0.0f ? 1 : 0) + (touchGap[1] >= 0.0f ? 1 : 0); }
    float Mean(const float (&v)[2]) const {
        float s = 0.0f;
        int   n = 0;
        for (int i = 0; i < 2; ++i)
            if (v[i] >= 0.0f) s += v[i], ++n;
        return n > 0 ? s / static_cast<float>(n) : -1.0f;
    }
};

float GroundUnder(Simulation& sim, const glm::vec3& p) {
    RayHit h;
    return sim.Physics().Raycast(p + kUp * 1.0f, p - kUp * 3.0f, h, Layer::Static | Layer::Prop | Layer::Vehicle) ? h.point.y : -1e9f;
}

template <class B, class D>
CatchRun CatchAt(Simulation& sim, const char* marker, float deg, float impulse, B&& before, D&& during) {
    sim.Reset();
    sim.TeleportPlayerTo(marker);
    Run(sim, 0.6f, nullptr);
    Character& p = sim.Player();
    before(p);
    const glm::vec3 dir = YawQuat(p.Yaw()) * glm::vec3(std::sin(Radians(deg)), 0.0f, std::cos(Radians(deg)));
    p.Push(Ragdoll::Torso, dir * impulse, p.ChestWorld());
    // (A/B by hand: LOCO_CATCH_AHEAD, LOCO_CATCH_SHOULDER.)
    if (const char* v = std::getenv("LOCO_CATCH_AHEAD")) p.Body().tuning.catchAhead = static_cast<float>(std::atof(v));
    if (const char* v = std::getenv("LOCO_CATCH_SHOULDER")) p.Body().tuning.catchShoulder = static_cast<float>(std::atof(v));
    CatchRun e;
    const float floor = p.Position().y;
    Run(sim, 4.0f, nullptr, nullptr, [&](float t) {
        for (const auto& g : p.Globals()) e.nan += std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w) ? 0 : 1;
        if (p.State() != BodyState::Ragdoll && p.State() != BodyState::Dead) return;
        if (p.Body().Mode() == BodyMode::Fall) e.fell = true;
        during(p, t);
        const auto&    s  = p.Body().State();
        const Ragdoll& rd = p.GetRagdoll();
        static const bool trace = std::getenv("LOCO_CATCH_TRACE") != nullptr;
        if (trace) {
            const glm::vec3 hl = rd.BoneWorld(Ragdoll::HandL).pos, hr = rd.BoneWorld(Ragdoll::HandR).pos;
            std::printf("## catch t %.3f mode %d | L touch %d str %.2f aim %.2f under %.2f hand %.2f palm %.2f | R touch %d str %.2f aim %.2f under %.2f hand %.2f palm %.2f | pelvis %.2f chest %.2f vy %.2f trunk %d%d%d\n",
                        t, static_cast<int>(p.Body().Mode()), s.touching[Ragdoll::HandL] || s.touching[Ragdoll::ForeArmL], s.armStrength[0], s.handTarget[0].y,
                        GroundUnder(sim, s.handTarget[0]), hl.y, s.palmOn[0], s.touching[Ragdoll::HandR] || s.touching[Ragdoll::ForeArmR], s.armStrength[1],
                        s.handTarget[1].y, GroundUnder(sim, s.handTarget[1]), hr.y, s.palmOn[1], rd.PartPose(Ragdoll::Pelvis).pos.y - floor,
                        rd.PartPose(Ragdoll::Torso).pos.y - floor, rd.PartVelocity(Ragdoll::Torso).y, s.touching[Ragdoll::Spine], s.touching[Ragdoll::Torso],
                        s.touching[Ragdoll::Head]);
            const glm::vec3 sh = rd.BoneWorld(Ragdoll::UpperArmL).pos, el = rd.BoneWorld(Ragdoll::ForeArmL).pos, wr = rd.BoneWorld(Ragdoll::HandL).pos;
            const glm::vec3 tg = s.handTarget[0];
            std::printf("##   armL shoulder y %.2f | hand ahead of shoulder %.2f m | elbow %.0f deg | shoulder->target %.2f m (arm %.2f) | target ahead of shoulder %.2f\n", sh.y - floor,
                        glm::length(Flatten(wr - sh)), Degrees(std::acos(std::clamp(glm::dot(glm::normalize(el - sh), glm::normalize(wr - el)), -1.0f, 1.0f))),
                        glm::length(tg - sh), glm::length(el - sh) + glm::length(wr - el), glm::length(Flatten(tg - sh)));
        }
        e.lowPelvis       = std::min(e.lowPelvis, rd.PartPose(Ragdoll::Pelvis).pos.y - floor);
        if (e.fell && (p.Body().Mode() == BodyMode::Fall || p.Body().Mode() == BodyMode::Ground))
            for (int f : {Ragdoll::FootL, Ragdoll::FootR}) e.feetUp = std::max(e.feetUp, rd.PartPose(f).pos.y - GroundUnder(sim, rd.PartPose(f).pos));
        e.fastest         = std::max(e.fastest, rd.MaxSpeed());
        e.limp            = e.limp || p.Body().Mode() == BodyMode::Limp;
        // (Not read as the trunk touches: the contact flag comes ticks after the contact has
        // stopped it, and read there every landing was 0.1-0.2 m/s.)
        if (rd.PartPose(Ragdoll::Torso).pos.y - GroundUnder(sim, rd.PartPose(Ragdoll::Torso).pos) < 0.35f)
            e.chestHit = std::max(e.chestHit, -rd.PartVelocity(Ragdoll::Torso).y);
        if (p.Body().Mode() != BodyMode::Fall) return;
        e.handsFirst = e.handsFirst || s.handsFirst;
        for (int sd = 0; sd < 2; ++sd) {
            e.palmOn = std::max(e.palmOn, s.palmOn[sd]);
            if (s.handReach[sd]) e.aimGap = std::max(e.aimGap, std::abs(s.handTarget[sd].y - 0.03f - GroundUnder(sim, s.handTarget[sd])));
            const int  ha      = sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR, fa = sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR;
            const bool touches = s.touching[ha] || s.touching[fa];
            if (touches && e.touchGap[sd] < 0.0f) {
                const glm::vec3 h   = rd.BoneWorld(ha).pos;
                e.touchGap[sd]        = std::max(0.0f, h.y - GroundUnder(sim, h));
                e.palmAtTouch[sd]     = s.palmError[sd];
                e.strengthAtTouch[sd] = s.armStrength[sd];
            }
            if (e.touchGap[sd] >= 0.0f) e.strengthLow[sd] = std::min(e.strengthLow[sd], s.armStrength[sd]);
            if (touches) e.down[sd] += kDt;
        }
    });
    return e;
}

CatchRun CatchAt(Simulation& sim, const char* marker, float deg, float impulse) {
    return CatchAt(sim, marker, deg, impulse, [](Character&) {}, [](Character&, float) {});
}

void CatchLine(Report& r, const char* name, const CatchRun& e) {
    char b[300];
    std::snprintf(b, sizeof b, "%s: %s | hands first %s | aim off the ground %.3f m | touched %d: gap %.3f m, palm %.0f deg, arm %.2f then %.2f over %.2f s | palm on %.2f | chest hit %.2f m/s", name,
                  e.fell ? "fell" : "kept", e.handsFirst ? "yes" : "no", e.aimGap, e.Touched(), e.Mean(e.touchGap), e.Mean(e.palmAtTouch),
                  e.Mean(e.strengthAtTouch), std::min(e.strengthLow[0], e.strengthLow[1]), std::max(e.down[0], e.down[1]), e.palmOn, e.chestHit);
    r.Summary(b);
    r.True("no NaN", e.nan == 0);
    r.Min("pelvis above the floor", e.lowPelvis, 0.05f, "m");
    r.Max("peak body speed", e.fastest, 20.0f, "m/s");
}

void CatchesFall(Simulation& sim, Report& r) {
    const float past = PastSaving(sim.Player());

    r.prefix = "flat";
    {
        const CatchRun e = CatchAt(sim, "shove", 0.0f, past);
        CatchLine(r, "forward on the flat", e);
        r.True("hands first", e.handsFirst);
        r.Max("hands aimed at the ground, off it by", e.aimGap, 0.05f, "m");
        // (The palm faces the ground within a hand's play when it lands: the wrist's own limits
        // and the forearm's angle leave some 20-40 deg.)
        r.Max("palm from facing the ground as it touched", e.Mean(e.palmAtTouch), 45.0f, "deg");
        r.Min("arm's strength as the hand touched (not given at once)", e.Mean(e.strengthAtTouch), 0.85f);
        // It gives while the hand is down: at least half of armGive a second for the time it was.
        // (The hand bounces as it lands; the contact is held 0.1 s, so the arm still gives.)
        const int   sd   = e.down[0] >= e.down[1] ? 0 : 1;
        const float gave = e.strengthAtTouch[sd] - e.strengthLow[sd];
        r.Min("time the hand was down falling", e.down[sd], 0.03f, "s");
        r.Min("arm gave while down, per second", gave / std::max(e.down[sd], 1e-3f), 0.5f * sim.Player().Body().tuning.armGive);
    }

    // What the catch is for: the hands meet the ground with the arms nearly straight and take the
    // fall a little at a time, so the chest comes down slower than with the old arms (hands aimed
    // 0.3 m ahead of the shoulder and at the ground every tick, half the shoulder and a quarter of
    // the elbow the tick the hand touched) or none. Over pushes ahead and to each side of ahead, harder and
    // softer. Chaotic one by one: compared on the mean.
    r.prefix = "chest A/B";
    {
        const ActiveBodyTuning t0     = sim.Player().Body().tuning;
        float                  sum[3] = {0.0f, 0.0f, 0.0f}, feet[3] = {0.0f, 0.0f, 0.0f};
        int                    n[3]   = {0, 0, 0};
        // (Set once the body stands, after the reset.) 0: as it is; 1: the old rule; 2: no arms.
        for (int k = 0; k < 3; ++k) {
            auto way = [&](Character& p) {
                ActiveBodyTuning& T = p.Body().tuning;
                T                   = t0;
                if (k == 1) T.armGive = 1000.0f, T.armFloor = 0.5f, T.armHold = false, T.catchAhead = 0.22f, T.catchShoulder = 0.25f;
                if (k == 2) T.catchArms = 0.0f;
            };
            for (float deg : {-25.0f, 0.0f, 25.0f})
                for (float j : {1.0f, 1.25f}) {
                    const CatchRun e = CatchAt(sim, "shove", deg, past * j, way, [](Character&, float) {});
                    if (e.chestHit < 0.0f) continue;
                    sum[k] += e.chestHit;
                    feet[k] += e.feetUp;
                    ++n[k];
                }
        }
        sim.Player().Body().tuning = t0;
        auto        mean    = [&](int k) { return n[k] ? sum[k] / static_cast<float>(n[k]) : 99.0f; };
        const float gradual = mean(0), atOnce = mean(1);
        char        b[240];
        std::snprintf(b, sizeof b, "chest down speed as the trunk lands: arms held and giving a little at a time %.2f m/s (%d), the old arms %.2f m/s (%d), no arms %.2f m/s (%d)", gradual, n[0], atOnce, n[1],
                      mean(2), n[2]);
        r.Summary(b);
        std::snprintf(b, sizeof b, "feet up off the ground in the fall, mean: now %.2f m, the old arms %.2f m, no arms %.2f m", feet[0] / std::max(n[0], 1), feet[1] / std::max(n[1], 1),
                      feet[2] / std::max(n[2], 1));
        r.Summary(b);
        r.Min("falls with the trunk landing, each way", static_cast<float>(std::min({n[0], n[1], n[2]})), 5.0f);
        // (Six falls each way vary some 0.2 m/s between settings that should match: the margins
        // are past that. Measured: 3.2 now, 3.9 the old way, 4.1 with no arms.)
        r.Max("chest down speed, against the old arms", gradual - atOnce, -0.3f, "m/s");
        r.Max("chest down speed, against no arms", gradual - mean(2), -0.5f, "m/s");
        // (Arms that hold the chest up could tip the body over them, heels to the sky: not more
        // than the old arms. The feet rise some 0.28 m either way, from the knees bent in a fall.)
        r.Max("feet up off the ground, against the old arms", feet[0] / std::max(n[0], 1) - feet[1] / std::max(n[1], 1), 0.08f, "m");
    }

    // Onto higher ground than the body stands on: the hands go to it, not through it.
    const char* hills[2] = {"stairs", "slope20"};
    for (const char* h : hills) {
        r.prefix         = std::string("up the ") + h;
        const CatchRun e = CatchAt(sim, h, 0.0f, past);
        CatchLine(r, r.prefix.c_str(), e);
        r.True("fell", e.fell);
        r.Max("hands aimed at the ground, off it by", e.aimGap, 0.05f, "m");
    }

    r.prefix = "onto a crate";
    {
        const CatchRun e = CatchAt(
            sim, "shove", 0.0f, past,
            [&](Character& p) {
                PropDef crate      = PropLibrary::BigCrate();
                crate.shape.half.y = 0.38f;
                sim.AddProp(crate, {p.Position() + p.Forward() * 0.9f + kUp * crate.shape.half.y, YawQuat(p.Yaw())});
                Run(sim, 0.3f, nullptr);
            },
            [](Character&, float) {});
        CatchLine(r, "forward onto a table-high crate", e);
        r.Max("hands aimed at what is under them, off it by", e.aimGap, 0.05f, "m");
    }

    const float dirs[2]  = {90.0f, 180.0f};
    const char* names[2] = {"sideways", "backwards"};
    for (int i = 0; i < 2; ++i) {
        r.prefix         = names[i];
        const CatchRun e = CatchAt(sim, "shove", dirs[i], past);
        CatchLine(r, names[i], e);
        r.True("fell", e.fell);
        r.Max("hands aimed at the ground, off it by", e.aimGap, 0.05f, "m");
        r.Min("a palm laid to the ground", e.palmOn, 0.5f);
    }

    r.prefix = "killed falling";
    {
        bool           shot = false;
        const CatchRun e    = CatchAt(sim, "shove", 0.0f, past, [](Character&) {}, [&](Character& p, float) {
            if (shot || p.Body().Mode() != BodyMode::Fall) return;
            shot = true;
            HitInfo h;
            h.part = Ragdoll::Torso, h.point = p.ChestWorld(), h.dir = p.Forward(), h.impulse = 5.0f, h.damage = 1000.0f, h.bullet = true;
            p.OnHit(h);
        });
        CatchLine(r, "killed as it went over", e);
        r.True("killed mid-fall", shot);
        r.True("went limp", e.limp);
    }
    r.prefix.clear();
}

// --- Covering a blow with an elbow (doc 06 2.1) ----------------------------------------------
// Struck on the trunk, the elbow on that side bends in front of the body for a moment (both, for a
// blow in the middle); struck on an arm, the other arm comes up. Not for a bullet, not dead, not
// for a tap.
struct FlexRun {
    float elbow[2]   = {0.0f, 0.0f};    // most the elbow bent within 0.6 s of the blow, rad
    float flex[2]    = {0.0f, 0.0f};    // most of the covering elbow (0..1)
    float flexLate[2] = {0.0f, 0.0f};   // the covering elbow 0.9 s after (held to 0.45, down over 0.4)
    float wristUp[2] = {-9.0f, -9.0f};  // highest wrist above its shoulder within 0.6 s, m
    float elbowRate = 0.0f;             // fastest an elbow bent or straightened, rad/s
    float guard     = 0.0f;
    bool  fell = false, handsFirst = false;
    int   nan  = 0;
};

// `blow(p, t)` every tick from t = 0 (the first call is the blow itself, before the first step).
template <class B>
FlexRun FlexAt(Simulation& sim, bool on, B&& blow) {
    sim.Reset();
    sim.TeleportPlayerTo("shove");
    Run(sim, 0.6f, nullptr);
    Character& p              = sim.Player();
    p.Body().tuning.hitFlexOn = on;
    FlexRun e;
    float   prev[2] = {0.0f, 0.0f};
    bool    first   = true;
    blow(p, 0.0f);
    Run(sim, 2.0f, nullptr, nullptr, [&](float t) {
        blow(p, t);
        for (const auto& g : p.Globals()) e.nan += std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w) ? 0 : 1;
        if (p.State() != BodyState::Ragdoll && p.State() != BodyState::Dead) return;
        const auto&    s  = p.Body().State();
        const Ragdoll& rd = p.GetRagdoll();
        for (int sd = 0; sd < 2; ++sd) {
            const int   fa = sd == kLeft ? Ragdoll::ForeArmL : Ragdoll::ForeArmR, ua = sd == kLeft ? Ragdoll::UpperArmL : Ragdoll::UpperArmR;
            const int   ha = sd == kLeft ? Ragdoll::HandL : Ragdoll::HandR;
            // (The bend from the bones, not HingeFlex: that is the sine of it, 1 at 90 deg and past.)
            const glm::vec3 sh = rd.BoneWorld(ua).pos, el = rd.BoneWorld(fa).pos, wr = rd.BoneWorld(ha).pos;
            const float     f  = std::acos(std::clamp(glm::dot(SafeNormalize(el - sh, kUp), SafeNormalize(wr - el, kUp)), -1.0f, 1.0f));
            if (t < 0.6f) {
                e.elbow[sd]   = std::max(e.elbow[sd], f);
                e.wristUp[sd] = std::max(e.wristUp[sd], rd.BoneWorld(ha).pos.y - rd.BoneWorld(ua).pos.y);
            }
            if (!first) e.elbowRate = std::max(e.elbowRate, std::abs(f - prev[sd]) / kDt);
            prev[sd]    = f;
            e.flex[sd]  = std::max(e.flex[sd], s.hitFlex[sd]);
            if (t > 0.9f && t < 0.95f) e.flexLate[sd] = std::max(e.flexLate[sd], s.hitFlex[sd]);
        }
        first   = false;
        e.guard = std::max(e.guard, s.guard);
        if (p.Body().Mode() == BodyMode::Fall) e.fell = true, e.handsFirst = e.handsFirst || s.handsFirst;
    });
    p.Body().tuning.hitFlexOn = true;
    return e;
}

void FlexLine(Report& r, const char* name, const FlexRun& e) {
    char b[300];
    std::snprintf(b, sizeof b, "%s: elbows L %.2f R %.2f rad | covering L %.2f R %.2f (0.9 s on: %.2f %.2f) | wrists over shoulders L %.2f R %.2f m | elbow rate %.1f rad/s | guard %.2f%s", name,
                  e.elbow[0], e.elbow[1], e.flex[0], e.flex[1], e.flexLate[0], e.flexLate[1], e.wristUp[0], e.wristUp[1], e.elbowRate, e.guard, e.fell ? " | fell" : "");
    r.Summary(b);
    r.True("no NaN", e.nan == 0);
}

void CoversBlows(Simulation& sim, Report& r) {
    // A shove on the chest `lat` m to the character's left of the middle, from the front.
    auto chest = [](float j, float lat) {
        return [j, lat, done = false](Character& p, float) mutable {
            if (done) return;
            done                = true;
            const glm::vec3 fwd = p.Forward(), left = glm::normalize(glm::cross(kUp, fwd));
            p.Push(Ragdoll::Torso, -fwd * j, p.ChestWorld() + left * lat + fwd * 0.1f);
        };
    };
    const float j = 20.0f;  // hitFlexFull: the whole of it

    r.prefix = "middle";
    {
        const FlexRun on = FlexAt(sim, true, chest(j, 0.0f)), off = FlexAt(sim, false, chest(j, 0.0f));
        FlexLine(r, "20 N s on the middle of the chest", on);
        FlexLine(r, "the same, covering off", off);
        for (int sd = 0; sd < 2; ++sd) {
            const char* n = sd == kLeft ? "left" : "right";
            // (20 N s is the whole of it less the little a blow of 0.11 severity takes for the feet.)
            r.Min((std::string(n) + " covering").c_str(), on.flex[sd], 0.85f);
            // (Measured, not the aim: the muscle gets an elbow most of the way to 1.9 rad in the time.)
            r.Min((std::string(n) + " elbow bent most").c_str(), on.elbow[sd], 1.4f, "rad");
            r.Min((std::string(n) + " elbow, against covering off").c_str(), on.elbow[sd] - off.elbow[sd], 0.3f, "rad");
            r.Max((std::string(n) + " covering 0.9 s on (over)").c_str(), on.flexLate[sd], 0.0f);
        }
        r.True("kept its feet", !on.fell);
        // (An elbow driven to 1.9 rad in 0.08 s: not a snap. Arms flung out by the push alone bend
        // and unbend near this fast; the margin is for the covering on top.)
        r.Max("fastest elbow, against covering off", on.elbowRate - off.elbowRate, 8.0f, "rad/s");
    }

    const float lats[2]   = {0.12f, -0.12f};
    const char* sides[2]  = {"on the left", "on the right"};
    for (int i = 0; i < 2; ++i) {
        r.prefix        = sides[i];
        const FlexRun e = FlexAt(sim, true, chest(j, lats[i]));
        FlexLine(r, (std::string("20 N s ") + sides[i] + " of the chest").c_str(), e);
        const int hitSide = i == 0 ? kLeft : kRight, other = 1 - hitSide;
        r.Min("that side's elbow covering", e.flex[hitSide], 0.85f);
        r.Max("the other's", e.flex[other], 0.0f);
        r.Min("that side's elbow bent more than the other", e.elbow[hitSide] - e.elbow[other], 0.3f, "rad");
    }

    r.prefix = "arm struck";
    {
        auto onArm = [j](bool on) {
            return [j, on, done = false](Character& p, float) mutable {
                (void)on;
                if (done) return;
                done                = true;
                const glm::vec3 fwd = p.Forward(), left = glm::normalize(glm::cross(kUp, fwd));
                p.Push(Ragdoll::UpperArmL, -left * j, p.GetRagdoll().PartPose(Ragdoll::UpperArmL).pos);
            };
        };
        const FlexRun e = FlexAt(sim, true, onArm(true)), off = FlexAt(sim, false, onArm(false));
        FlexLine(r, "20 N s on the left upper arm", e);
        FlexLine(r, "the same, covering off", off);
        r.Min("the right arm comes up (covering)", e.flex[kRight], 0.85f);
        r.Max("the struck arm does not cover", e.flex[kLeft], 0.0f);
        r.Min("right wrist up, against covering off", e.wristUp[kRight] - off.wristUp[kRight], 0.15f, "m");
    }

    // Off the path: a tap, a bullet, a dead body, two blows on top of each other, a fall.
    r.prefix = "tap";
    {
        const FlexRun e = FlexAt(sim, true, chest(3.0f, 0.0f));
        FlexLine(r, "3 N s on the chest", e);
        r.Max("covering", std::max(e.flex[0], e.flex[1]), 0.0f);
    }
    r.prefix = "bullet";
    {
        const FlexRun e = FlexAt(sim, true, [done = false](Character& p, float) mutable {
            if (done) return;
            done = true;
            HitInfo h;
            h.part = Ragdoll::Torso, h.point = p.ChestWorld(), h.dir = -p.Forward(), h.impulse = 20.0f, h.damage = 20.0f, h.bullet = true;
            p.OnHit(h);
        });
        FlexLine(r, "a round in the chest", e);
        r.Max("covering (a shot is not a blow)", std::max(e.flex[0], e.flex[1]), 0.0f);
        r.Min("a hand goes to the wound", e.guard, 0.3f);
    }
    r.prefix = "dead";
    {
        const FlexRun e = FlexAt(sim, true, [j, step = 0](Character& p, float t) mutable {
            if (step == 0) {
                step = 1;
                HitInfo h;
                h.part = Ragdoll::Head, h.point = p.GetRagdoll().PartPose(Ragdoll::Head).pos, h.dir = -p.Forward(), h.impulse = 5.0f, h.damage = 1000.0f, h.bullet = true;
                p.OnHit(h);
            } else if (step == 1 && t > 0.1f) {
                step = 2;
                p.Push(Ragdoll::Torso, -p.Forward() * j, p.ChestWorld());
            }
        });
        FlexLine(r, "dead, then struck", e);
        r.Max("covering", std::max(e.flex[0], e.flex[1]), 0.0f);
    }
    r.prefix = "two blows";
    {
        const FlexRun e = FlexAt(sim, true, [j, step = 0](Character& p, float t) mutable {
            const glm::vec3 fwd = p.Forward(), left = glm::normalize(glm::cross(kUp, fwd));
            if (step == 0) step = 1, p.Push(Ragdoll::Torso, -fwd * j, p.ChestWorld() + left * 0.12f + fwd * 0.1f);
            else if (step == 1 && t > 0.15f) step = 2, p.Push(Ragdoll::Torso, -fwd * j, p.ChestWorld() - left * 0.12f + fwd * 0.1f);
        });
        const FlexRun one = FlexAt(sim, true, chest(j, 0.12f));
        FlexLine(r, "left, then right 0.15 s later", e);
        r.Min("left covered", e.flex[kLeft], 0.85f);
        r.Min("then the right", e.flex[kRight], 0.85f);
        r.Max("fastest elbow, against one blow", e.elbowRate - one.elbowRate, 8.0f, "rad/s");
    }
    r.prefix = "thrown";
    {
        // A real 3 kg medicine ball at 8 m/s, through the prop hits (a blow that hurts: a hand goes to it after).
        const FlexRun e = FlexAt(sim, true, [&sim, done = false](Character& p, float) mutable {
            if (done) return;
            done = true;
            PropDef def;
            def.name        = "medball";
            def.mass        = 3.0f;
            def.restitution = 0.25f;
            def.harm        = 1.0f;
            def.shape.type   = ShapeDesc::Sphere;
            def.shape.radius = 0.12f;
            sim.Launch(def, p.ChestWorld() + p.Forward() * 1.8f, p.ChestWorld(), 8.0f);
        });
        FlexLine(r, "3 kg ball at 8 m/s on the chest", e);
        // (24 N s, 0.13 severity: a fifth of it gone to the feet.)
        r.Min("covering", std::max(e.flex[0], e.flex[1]), 0.6f);
    }
    r.prefix = "heavy shove";
    {
        // A shove that takes the feet: the arms go out for balance, nothing covers.
        const FlexRun e = FlexAt(sim, true, chest(60.0f, 0.0f));
        FlexLine(r, "60 N s on the chest", e);
        r.Max("covering", std::max(e.flex[0], e.flex[1]), 0.0f);
    }
    r.prefix = "falls";
    {
        const float   past = PastSaving(sim.Player());
        const FlexRun e    = FlexAt(sim, true, [past, done = false](Character& p, float) mutable {
            if (done) return;
            done = true;
            p.Push(Ragdoll::Torso, p.Forward() * past, p.ChestWorld());
        });
        FlexLine(r, "shoved past saving from behind", e);
        r.Max("covering", std::max(e.flex[0], e.flex[1]), 0.0f);
        r.True("fell", e.fell);
        r.True("hands first all the same", e.handsFirst);
    }
    r.prefix.clear();
}

// ---- Landing a drop ------------------------------------------------------------------------
struct DropRun {
    bool        body = false, fell = false, ground = false, stood = false, nan = false;
    float       impact = 0.0f, touchAt = -1.0f, lowPelvis = 10.0f, standAt = -1.0f, health = 0.0f, fellAfter = -1.0f;
    float       kneeMin = 10.0f;      // the smallest knee angle (rad between thigh and shin lines; pi = straight)
    int         firstOther = -1;      // the first part other than a foot on the ground after touching
    std::string lost, modes;
};

// Dropped from `h` m (feet) over the open pad, standing still; or walked off a tower (`marker`).
// The knee's inner angle (180 straight), degrees.
float KneeDeg(const Ragdoll& rd, int sd) {
    const glm::vec3 hip = rd.BoneWorld(sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR).pos, knee = rd.BoneWorld(sd == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR).pos,
                    ank = rd.BoneWorld(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos;
    return Degrees(std::acos(std::clamp(glm::dot(SafeNormalize(hip - knee, kUp), SafeNormalize(ank - knee, -kUp)), -1.0f, 1.0f)));
}

// The trunk's lean, pelvis to chest, degrees: + forwards (the character faces +z).
float Lean(const Ragdoll& rd) {
    const glm::vec3 t = rd.BoneWorld(Ragdoll::Torso).pos - rd.BoneWorld(Ragdoll::Pelvis).pos;
    return Degrees(std::atan2(t.z, t.y));
}

// Pelvis to chest, unit.
glm::vec3 Trunk(const Ragdoll& rd) { return SafeNormalize(rd.BoneWorld(Ragdoll::Torso).pos - rd.BoneWorld(Ragdoll::Pelvis).pos, kUp); }

// How far a part is turned from its muscle's aim, degrees.
float AimErr(const ActiveBody& b, const Ragdoll& rd, int part) {
    const glm::quat d = glm::normalize(b.Targets()[part] * glm::conjugate(rd.PartPose(part).rot));
    // (Signed about +x, the character's left as it faces +z: + when the aim is pitched further
    // forward than the part.)
    glm::quat q = d.w < 0.0f ? -d : d;
    const float ang = Degrees(2.0f * std::acos(std::min(q.w, 1.0f)));
    const glm::vec3 ax(q.x, q.y, q.z);
    return glm::length(ax) > 1e-5f && ax.x < 0.0f ? -ang : ang;
}

// A foot from the pelvis across the ground (x, z), and its height (y), metres.
glm::vec3 FootOff(const Ragdoll& rd, int sd) {
    const glm::vec3 f = rd.PartPose(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos, p = rd.PartPose(Ragdoll::Pelvis).pos;
    return {f.x - p.x, f.y, f.z - p.z};
}

// `setup` runs once the player stands at the start; `during` every tick of the drop (the unhappy
// paths: a shot, a shove in the air, the landing behaviour off).
using DropHook = std::function<void(Character&, float, const DropRun&)>;
DropRun DropFrom(Simulation& sim, float h, const char* marker = nullptr, const std::function<void(Character&)>& setup = {}, const DropHook& during = {}) {
    sim.Reset();
    sim.TeleportPlayerTo(marker ? marker : "shove");
    Run(sim, 0.4f, nullptr);
    Character& p = sim.Player();
    if (setup) setup(p);
    if (!marker) sim.TeleportPlayer(p.Position() + kUp * h, p.Yaw());
    DropRun e;
    BodyMode last = BodyMode::Off;
    Run(sim, 12.0f, [&](float t) { return marker && t < 1.6f && p.State() != BodyState::Ragdoll ? Move(1.0f) : PlayerControls{}; }, nullptr, [&](float t) {
        for (const auto& g : p.Globals()) e.nan = e.nan || !std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w);
        if (during) during(p, t, e);
        if (p.State() != BodyState::Ragdoll && p.State() != BodyState::Dead) {
            if (e.body && e.standAt < 0.0f && p.State() == BodyState::Locomotion) e.standAt = t;
            return;
        }
        e.body           = true;
        const auto&    b  = p.Body();
        const auto&    s  = b.State();
        const Ragdoll& rd = p.GetRagdoll();
        if (b.Mode() != last) {
            e.modes += (e.modes.empty() ? "" : ">") + std::string(ToString(b.Mode()));
            last = b.Mode();
        }
        e.impact = std::max(e.impact, s.impactSpeed);
        const bool down = s.touching[Ragdoll::FootL] || s.touching[Ragdoll::FootR];
        if (e.touchAt < 0.0f && down && b.Mode() != BodyMode::Airborne) e.touchAt = t;
        if (e.touchAt < 0.0f) {
            if (std::getenv("LOCO_LAND_TRACE"))
                std::printf("#A %5.2f %-8s lean %4.0f err pel %3.0f tor %3.0f thL %3.0f | hips %.2f vy %5.2f | trunk %5.2f %5.2f vel %5.2f %5.2f yaw %4.0f face %4.0f tilt %4.1f\n", t, ToString(b.Mode()), Lean(rd),
                            AimErr(b, rd, Ragdoll::Pelvis), AimErr(b, rd, Ragdoll::Torso), AimErr(b, rd, Ragdoll::ThighL), s.hipsHeight, s.comVel.y, Trunk(rd).x, Trunk(rd).z,
                            s.comVel.x, s.comVel.z, Degrees(YawOfQuat(rd.PartPose(Ragdoll::Pelvis).rot)), Degrees(b.FacingYaw()), s.tilt);
            return;
        }
        if (std::getenv("LOCO_LAND_TRACE") && t - e.touchAt < 1.6f)
            std::printf("#L %5.2f %-8s pel %.2f want %.2f kneeL %3.0f kneeR %3.0f fL %5.2f %5.2f %4.2f fR %5.2f %5.2f %4.2f | err pel %3.0f tor %3.0f com-sup %5.2f cap %5.2f lean %4.0f | hips %.2f vy %5.2f landing %.2f depth %.2f gave %d tilt %4.1f | L hip %3.0f/%3.0f knee %3.0f/%3.0f ankle %3.0f/%3.0f hz %.1f lim %3.0f planted %d%d sup %d%d sw %d %.2f fup %.2f %.2f v %5.2f %5.2f\n",
                        t - e.touchAt, ToString(b.Mode()), rd.BoneWorld(Ragdoll::Pelvis).pos.y, s.hipsWant.y, KneeDeg(rd, kLeft), KneeDeg(rd, kRight), FootOff(rd, kLeft).x, FootOff(rd, kLeft).z, FootOff(rd, kLeft).y, FootOff(rd, kRight).x, FootOff(rd, kRight).z, FootOff(rd, kRight).y, AimErr(b, rd, Ragdoll::Pelvis), AimErr(b, rd, Ragdoll::Torso), s.com.z - s.support.z, s.captureOut, Lean(rd), s.hipsHeight, s.comVel.y, s.landing, s.landDepth, s.landGave ? 1 : 0, s.tilt,
                        glm::length(rd.Joint(Ragdoll::ThighL).driveTorque), b.Muscles()[Ragdoll::ThighL].maxTorque, glm::length(rd.Joint(Ragdoll::CalfL).driveTorque),
                        b.Muscles()[Ragdoll::CalfL].maxTorque, glm::length(rd.Joint(Ragdoll::FootL).driveTorque), b.Muscles()[Ragdoll::FootL].maxTorque,
                        b.Muscles()[Ragdoll::CalfL].hertz, rd.Joint(Ragdoll::CalfL).limitTorque[0] + rd.Joint(Ragdoll::CalfL).limitTorque[1], s.planted[0] ? 1 : 0,
                        s.planted[1] ? 1 : 0, s.supported[Ragdoll::FootL] ? 1 : 0, s.supported[Ragdoll::FootR] ? 1 : 0, s.swingSide, s.swingPhase,
                        (rd.PartPose(Ragdoll::FootL).rot * kUp).y, (rd.PartPose(Ragdoll::FootR).rot * kUp).y, s.comVel.x, s.comVel.z);
        e.lowPelvis = std::min(e.lowPelvis, rd.PartPose(Ragdoll::Pelvis).pos.y);
        for (int sd = 0; sd < 2; ++sd) {
            const glm::vec3 hip = rd.BoneWorld(sd == kLeft ? Ragdoll::ThighL : Ragdoll::ThighR).pos, knee = rd.BoneWorld(sd == kLeft ? Ragdoll::CalfL : Ragdoll::CalfR).pos,
                            ank = rd.BoneWorld(sd == kLeft ? Ragdoll::FootL : Ragdoll::FootR).pos;
            e.kneeMin = std::min(e.kneeMin, std::acos(std::clamp(glm::dot(SafeNormalize(hip - knee, kUp), SafeNormalize(ank - knee, -kUp)), -1.0f, 1.0f)));
        }
        for (int q = 0; q < Ragdoll::PartCount && e.firstOther < 0; ++q)
            if (q != Ragdoll::FootL && q != Ragdoll::FootR && s.touching[q]) e.firstOther = q;
        if ((b.Mode() == BodyMode::Fall || b.Mode() == BodyMode::Ground) && !e.fell) e.fell = true, e.fellAfter = t - e.touchAt, e.lost = s.lostReason ? s.lostReason : "";
        e.ground = e.ground || b.Mode() == BodyMode::Ground;
    });
    e.stood  = p.State() == BodyState::Locomotion;
    e.health = p.Health();
    return e;
}

void DropLine(Report& r, const char* name, const DropRun& e) {
    char b[400];
    std::snprintf(b, sizeof b, "%s: %s | impact %.1f m/s | %s | pelvis down to %.2f m | knees to %.0f deg | first else down %s | fell %s%s | stood %s | health %.0f", name,
                  e.body ? "body" : "animation", e.impact, e.modes.c_str(), e.lowPelvis, Degrees(e.kneeMin), e.firstOther >= 0 ? RagdollPartName(e.firstOther) : "-",
                  e.fell ? ("after " + std::to_string(e.fellAfter).substr(0, 4) + " s (").c_str() : "no", e.fell ? (e.lost + ")").c_str() : "",
                  e.standAt >= 0.0f ? ("at " + std::to_string(e.standAt).substr(0, 4) + " s").c_str() : (e.stood ? "yes" : "no"), e.health);
    r.Summary(b);
    r.True("no NaN", !e.nan);
}

bool HandFirst(const DropRun& e) {
    return e.firstOther == Ragdoll::HandL || e.firstOther == Ragdoll::HandR || e.firstOther == Ragdoll::ForeArmL || e.firstOther == Ragdoll::ForeArmR;
}

// Dropped onto the feet: a person takes it in the legs and stands back up from a drop of a storey
// or so; higher, the legs brake what they can and give, the hands go down first, and it hurts more
// the higher it was.
void LandsDrops(Simulation& sim, Report& r) {
    const float hs[] = {2.0f, 2.5f, 3.0f, 3.5f, 4.0f, 5.0f, 6.0f, 7.0f};
    const char* only = std::getenv("LOCO_LAND_ONLY");  // one case, by its name (tracing)
    float       prevHealth = 101.0f;
    for (float h : hs) {
        char n[32];
        std::snprintf(n, sizeof n, "%.1f m", h);
        if (only && std::string(only) != n) continue;
        r.prefix      = n;
        const DropRun e = DropFrom(sim, h);
        DropLine(r, n, e);
        r.True("taken by the body", e.body);
        r.True("got up", e.standAt > 0.0f);
        if (h <= 3.5f) {
            // A storey: landed in a squat and stood up out of it.
            r.True("kept its feet", !e.fell);
            r.Max("knees bent to", Degrees(e.kneeMin), 90.0f, "deg");
            // (The seat stays off the ground: the pelvis body sits ~0.1 m above its underside.)
            r.Min("pelvis kept off the ground, down to", e.lowPelvis, 0.18f, "m");
            r.Min("health", e.health, 90.0f);
        } else {
            // Past what the legs stop: they brake first, then give, onto the hands.
            r.Min("hurt more than the drop below, health under", prevHealth - e.health, 0.5f);
            if (e.fell) {
                r.Min("the legs braked a while before giving", e.fellAfter, 0.3f, "s");
                // Tipped over: onto the hands. The legs giving under it: the seat, a knee or the
                // hands go down first, as a person crumples; never the head or the chest.
                if (e.lost == "tipping over") r.True("the hands went down first", HandFirst(e));
                else r.True("not the head or the chest first", e.firstOther != Ragdoll::Head && e.firstOther != Ragdoll::Torso && e.firstOther != Ragdoll::Spine);
            }
        }
        prevHealth = e.health;
    }
    for (const char* m : {"drop2_5", "drop5"}) {
        if (only && std::string(only) != m) continue;
        r.prefix        = m;
        const DropRun e = DropFrom(sim, 0.0f, m);
        DropLine(r, m, e);
        r.True("taken by the body", e.body);
        r.True("got up", e.standAt > 0.0f);
        // Walked off at a jog: the legs take the landing and hold it a while; what is left of the run
        // can still pitch the body over afterwards (onto the hands).
        if (std::string(m) == "drop2_5") {
            r.Min("held the landing for", e.fell ? e.fellAfter : 9.0f, 0.5f, "s");
            r.Min("health", e.health, 90.0f);
        } else {
            r.Max("hurt, health", e.health, 95.0f);
        }
        // (Stumbling out of a running landing, a knee may go down before the hands, as a person's
        // does: the shin on the ground, not the trunk or the head.)
        if (e.fell) r.True("a hand or a knee went down first", HandFirst(e) || e.firstOther == Ragdoll::CalfL || e.firstOther == Ragdoll::CalfR);
    }

    // ---- unhappy paths
    auto pick = [&](const char* n) { return !only || std::string(only) == n; };
    if (pick("low")) {
        // Too low a drop for the body: the animation lands it (the ground is not far enough below).
        for (float h : {1.0f, 1.5f}) {
            char n[32];
            std::snprintf(n, sizeof n, "low %.1f m", h);
            r.prefix        = n;
            const DropRun e = DropFrom(sim, h);
            DropLine(r, n, e);
            r.True("the animation lands it", !e.body);
        }
    }
    if (pick("no landing")) {
        // The same 3 m with the landing behaviour off: the legs do not take it, the body falls.
        r.prefix        = "no landing";
        const DropRun e = DropFrom(sim, 3.0f, nullptr, [](Character& p) { p.Body().tuning.landOn = false; });
        DropLine(r, "3 m, landing off", e);
        r.True("falls without it", e.fell);
    }
    if (pick("killed in the air")) {
        r.prefix  = "killed in the air";
        bool shot = false;
        const DropRun e = DropFrom(sim, 3.0f, nullptr, {}, [&](Character& p, float, const DropRun& d) {
            if (shot || d.touchAt >= 0.0f || p.State() != BodyState::Ragdoll || p.Body().Mode() != BodyMode::Airborne) return;
            shot = true;
            HitInfo hi;
            hi.part = Ragdoll::Torso, hi.point = p.ChestWorld(), hi.dir = p.Forward(), hi.impulse = 5.0f, hi.damage = 1000.0f, hi.bullet = true;
            p.OnHit(hi);
        });
        DropLine(r, "shot dead falling 3 m", e);
        r.True("shot in the air", shot);
        r.True("went limp", e.modes.find("Limp") != std::string::npos);
        r.True("did not land on its feet", e.modes.find("Balance") == std::string::npos);
        r.True("stays down", e.standAt < 0.0f);
    }
    if (pick("shot landing")) {
        // A bullet in the thigh at the bottom of the squat: that leg is no support any more.
        r.prefix  = "shot landing";
        bool shot = false;
        const DropRun e = DropFrom(sim, 3.0f, nullptr, {}, [&](Character& p, float t, const DropRun& d) {
            if (shot || d.touchAt < 0.0f || t - d.touchAt < 0.15f || p.State() != BodyState::Ragdoll) return;
            shot = true;
            HitInfo hi;
            hi.part = Ragdoll::ThighL, hi.point = p.GetRagdoll().PartPose(Ragdoll::ThighL).pos, hi.dir = p.Forward(), hi.impulse = 4.0f, hi.damage = 30.0f, hi.bullet = true;
            p.OnHit(hi);
        });
        DropLine(r, "3 m, thigh shot in the squat", e);
        r.True("shot", shot);
        r.True("the leg gave, it went down", e.fell);
        r.True("got up", e.standAt > 0.0f);
    }
    if (pick("shoved in the air")) {
        // Knocked forwards in the air (60 N s on the back): lands pitched over, hands first.
        r.prefix   = "shoved in the air";
        bool shoved = false;
        const DropRun e = DropFrom(sim, 3.0f, nullptr, {}, [&](Character& p, float, const DropRun& d) {
            if (shoved || d.touchAt >= 0.0f || p.State() != BodyState::Ragdoll || p.Body().Mode() != BodyMode::Airborne) return;
            shoved = true;
            HitInfo hi;
            hi.part = Ragdoll::Torso, hi.point = p.ChestWorld(), hi.dir = p.Forward(), hi.impulse = 60.0f, hi.bullet = false;
            p.OnHit(hi);
        });
        DropLine(r, "3 m, shoved forwards falling", e);
        r.True("shoved", shoved);
        if (e.fell) r.True("the hands went down first", HandFirst(e));
        r.True("got up", e.standAt > 0.0f);
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> BodyRuleScenarios() {
    return {
        {"body_joint_box_limits", JointBoxLimits},
        {"body_stale_speeds", StaleSpeeds},
        {"body_let_go_carrying", LetGoCarrying},
        {"body_injured_leg_slower", InjuredLegSlower},
        {"body_get_up_beside_crate", GetUpBesideCrate},
        {"body_step_around_crate", StepAroundCrate},
        {"body_wide_step_lands", WideStepLands},
        {"body_squares_up", SquaresUp},
        {"body_legs_give_in_turn", LegsGiveInTurn},
        {"body_draped_over_crate", DrapedOverCrate},
        {"body_settled_before_hand_over", SettledBeforeHandOver},
        {"body_let_go_while_tipping", LetGoWhileTipping},
        {"body_arms_held_falling", ArmsHeldFalling},
        {"body_gets_up_as_it_lies", GetsUpAsItLies},
        {"body_stagger", Staggers},
        {"body_catch_fall", CatchesFall},
        {"body_hit_flex", CoversBlows},
        {"body_drop_landing", LandsDrops},
    };
}
