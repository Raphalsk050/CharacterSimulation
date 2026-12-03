// The active body's rules, one check each: what a joint's limits allow, where a let-go body's
// muscles start from, what it does with what is in its way, how it gives up and gets back up.
// Every check here was added with the change that made it pass; each would fail without it.
#include <algorithm>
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
    for (int back = 1; back >= 0; --back) {
        r.prefix = back ? "on its back" : "face down";
        sim.Reset();
        sim.TeleportPlayerTo("shove");
        Run(sim, 0.6f, nullptr);
        Character& p = sim.Player();
        p.Push(Ragdoll::Torso, p.Forward() * (back ? -1.0f : 1.0f) * PastSaving(p), p.ChestWorld());
        float             faceUp = 0.0f, rose = -1.0f, stood = -1.0f, rising = 0.0f;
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
        r.True("the get-up for how it lies", clip.find(faceUp > 0.0f ? "Back" : "Front") != std::string::npos);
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
    };
}
