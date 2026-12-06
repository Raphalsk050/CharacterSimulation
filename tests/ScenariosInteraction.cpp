// Scenarios for hands and physics: picking up, carrying, throwing, shooting (standing, moving,
// crouched, with an object in the other hand), ragdolls and how bystanders react.
#include <cstdio>
#include <cstdlib>
#include "TestKit.h"
#include "world/Marks.h"

using namespace kit;

namespace {

// Hands the player a prop through the real pick-up path: spawn it in front, press interact.
int Give(Simulation& sim, const PropDef& def, float height = 0.9f) {
    Character& p   = sim.Player();
    int        idx = sim.AddProp(def, {p.Position() + p.Forward() * 0.55f + kUp * height, kQuatIdentity});
    sim.Physics().SetKinematic(sim.Props()[idx].body, true);  // hold it in the air until taken
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 1.4f, nullptr);
    return idx;
}

// Points the camera so the crosshair is on `target`.
void LookAt(Simulation& sim, const glm::vec3& target) {
    glm::vec3 d = target - sim.Camera().Position();
    sim.Camera().SetAngles(YawOf(d), std::atan2(d.y, glm::length(Flatten(d))));
}

int CountEvents(Simulation& sim, SimEvent::Type type, int character) {
    int n = 0;
    for (const auto& e : sim.Events()) n += (e.type == type && (character < 0 || e.character == character)) ? 1 : 0;
    return n;
}

float PropToHand(Simulation& sim, int prop, Side side) {
    Character& p = sim.Player();
    return glm::distance(sim.Physics().GetPose(sim.Props()[prop].body).pos, p.BoneWorld(p.Skel().Map().hand[side]).pos);
}

// ---------------------------------------------------------------------------------------------
void PickupAt(Simulation& sim, Report& r, const glm::vec3& propPos, const PropDef& def, const char* label) {
    sim.TeleportPlayer({0.0f, 0.0f, 0.0f}, 0.0f);
    Run(sim, 0.4f, nullptr);
    int idx = sim.AddProp(def, {propPos, kQuatIdentity});
    sim.Physics().SetKinematic(sim.Props()[idx].body, true);  // as if resting on a shelf at that height
    Run(sim, 0.1f, nullptr);
    Recorder rec;
    float    handErr = 1.0f, headMin = 10.0f;
    Run(sim, 2.6f, [](float t) {
        PlayerControls c;
        c.interact = t < kDt * 0.5f;
        return c;
    }, &rec, [&](float) {
        Character& p = sim.Player();
        // Closest the reaching hand's palm gets to the grip point, before the grab.
        if (sim.Props()[idx].heldBy < 0) {
            glm::vec3 grip = sim.Physics().GetPose(sim.Props()[idx].body).Apply(sim.Props()[idx].def.grip);
            for (int s = 0; s < 2; ++s) handErr = std::min(handErr, glm::distance(grip, p.PalmWorld(static_cast<Side>(s))));
        }
        headMin = std::min(headMin, p.HeadWorld().y - p.Position().y);
    });
    Character& p = sim.Player();
    std::string k = std::string(label) + ": ";
    r.True((k + "holds it").c_str(), sim.Props()[idx].heldBy == 0 && p.Holds(idx));
    // The object eases into the hand over the last few centimetres.
    r.Max((k + "palm to grip at reach").c_str(), handErr, 0.10f, "m");
    r.Min((k + "lowest head height").c_str(), headMin, 0.40f, "m");
    r.Max((k + "pose accel p99").c_str(), rec.poseAccel.Pct(0.99f), 1300.0f, "rad/s2");
    r.Max((k + "foot slide p95").c_str(), rec.slide.Pct(0.95f), 0.25f, "m/s");
    r.True((k + "no NaN").c_str(), rec.nanFrames == 0);
    r.Min((k + "back to standing (head)").c_str(), p.HeadWorld().y - p.Position().y, 1.45f, "m");
    const auto&     m     = p.Skel().Map();
    const glm::vec3 apart = p.BoneWorld(m.foot[kLeft]).pos - p.BoneWorld(m.foot[kRight]).pos;
    r.Max((k + "not left in a stride").c_str(), std::abs(glm::dot(apart, p.Forward())), 0.20f, "m");
}

void PickupHeights(Simulation& sim, Report& r) {
    struct Case {
        const char* label;
        float       height;
    };
    for (const Case& c : {Case{"floor", 0.07f}, Case{"knee", 0.45f}, Case{"table", 0.82f}, Case{"shoulder", 1.35f}}) {
        sim.Reset();
        PickupAt(sim, r, {0.0f, c.height, 0.62f}, PropLibrary::Can(), c.label);
    }
    // The floor case must really fold the body down, the shoulder case must not.
}

void PickupKinds(Simulation& sim, Report& r) {
    struct Case {
        const char* label;
        PropDef     def;
    };
    for (const Case& c : {Case{"ball", PropLibrary::Ball()}, Case{"bottle", PropLibrary::Bottle()}, Case{"brick", PropLibrary::Brick()}, Case{"box", PropLibrary::SmallBox()}}) {
        sim.Reset();
        sim.TeleportPlayer({0.0f, 0.0f, 0.0f}, 0.0f);
        int idx = Give(sim, c.def, 0.8f);
        Character& p = sim.Player();
        r.True((std::string(c.label) + ": in the right hand").c_str(), p.ItemInHand(kRight) == idx);
        // Carry it around: it must stay in the hand.
        float worst = 0.0f;
        Run(sim, 2.5f, [](float t) { return Move(1.0f, std::sin(t * 2.0f)); }, nullptr, [&](float) { worst = std::max(worst, PropToHand(sim, idx, kRight)); });
        r.Max((std::string(c.label) + ": distance hand to object").c_str(), worst, 0.22f, "m");
        // Drop it: it becomes a free body again and comes to rest on the ground.
        PlayerControls drop;
        drop.drop                 = true;
        const float     paceBefore = glm::length(Flatten(p.Velocity()));
        const glm::vec3 letGo      = sim.Physics().GetPose(sim.Props()[idx].body).pos;
        sim.Step(drop, kDt);
        // Letting go does not stop the body (it goes on through what it dropped, the way its own
        // physics body does) and the object does not get shoved off ahead of it.
        r.Min((std::string(c.label) + ": pace kept through the drop").c_str(), glm::length(Flatten(p.Velocity())) / std::max(paceBefore, 0.1f), 0.8f, "x");
        r.Max((std::string(c.label) + ": leaves the hand at the body's pace").c_str(), glm::length(Flatten(sim.Physics().LinearVelocity(sim.Props()[idx].body))), paceBefore + 0.8f, "m/s");
        Run(sim, 2.0f, nullptr);
        r.True((std::string(c.label) + ": released").c_str(), sim.Props()[idx].heldBy < 0 && p.ItemInHand(kRight) < 0);
        r.Max((std::string(c.label) + ": rests on the ground").c_str(), sim.Physics().GetPose(sim.Props()[idx].body).pos.y, 0.25f, "m");
        r.Summary((std::string(c.label) + ": came to rest " + std::to_string(glm::length(Flatten(sim.Physics().GetPose(sim.Props()[idx].body).pos - letGo))).substr(0, 4) + " m from where it was let go at " +
                   std::to_string(paceBefore).substr(0, 4) + " m/s").c_str());
    }
}

void CarryCrate(Simulation& sim, Report& r) {
    sim.TeleportPlayer({0.0f, 0.0f, 0.0f}, 0.0f);
    int idx = sim.AddProp(PropLibrary::Crate(), {{0.0f, 0.19f, 0.75f}, kQuatIdentity});
    Run(sim, 0.5f, nullptr);
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 1.6f, nullptr);
    Character& p = sim.Player();
    r.True("carrying with two hands", p.TwoHandItem() == idx);
    Recorder  rec;
    glm::vec3 start = p.Position();
    float     farthest = 0.0f;
    Run(sim, 4.0f, [](float) { return Move(1.0f); }, &rec, [&](float) {
        farthest = std::max(farthest, glm::distance(sim.Physics().GetPose(sim.Props()[idx].body).pos, p.ChestWorld()));
    });
    r.Near("carry speed", glm::length(Flatten(p.Position() - start)) / 4.0f, p.tuning.carrySpeed, 0.15f, "m/s");
    r.Max("crate to chest max", farthest, 0.75f, "m");
    r.Max("hands on the crate (error max)", rec.handError.Max(), 0.05f, "m");
    GaitChecks(r, rec, 0.3f, 1000.0f, 35.0f);
    // Heave it.
    PlayerControls t;
    t.throwItem = true;
    sim.Step(t, kDt);
    float maxSpeed = 0.0f;
    Run(sim, 1.5f, nullptr, nullptr, [&](float) { maxSpeed = std::max(maxSpeed, glm::length(sim.Physics().LinearVelocity(sim.Props()[idx].body))); });
    r.True("crate released", p.TwoHandItem() < 0);
    r.Min("heave speed", maxSpeed, 3.0f, "m/s");
}

void WeaponsPickup(Simulation& sim, Report& r) {
    sim.TeleportPlayer({0.0f, 0.0f, 0.0f}, 0.0f);
    int        pistol = Give(sim, PropLibrary::Pistol());
    Character& p      = sim.Player();
    r.True("pistol equipped on pick-up", p.Equipped() == WeaponKind::Pistol && p.WeaponProp(WeaponKind::Pistol) == pistol);
    int rifle = Give(sim, PropLibrary::Rifle());
    r.True("rifle goes to its slot", p.WeaponProp(WeaponKind::Rifle) == rifle && p.Equipped() == WeaponKind::Pistol);
    // Holstered rifle rides on the back.
    r.Max("holstered rifle to chest", glm::distance(sim.Physics().GetPose(sim.Props()[rifle].body).pos, p.ChestWorld()), 0.45f, "m");
    PlayerControls c;
    c.equip = 2;
    sim.Step(c, kDt);
    Recorder rec;
    Run(sim, 2.0f, nullptr, &rec);
    r.True("switched to rifle", p.Equipped() == WeaponKind::Rifle);
    r.Max("rifle to right hand", PropToHand(sim, rifle, kRight), 0.30f, "m");
    r.Max("support hand on the rifle", p.Metrics().handError[kLeft], 0.04f, "m");
    r.Max("switch pose accel p99", rec.poseAccel.Pct(0.99f), 1300.0f, "rad/s2");
    c.equip = 0;
    sim.Step(c, kDt);
    Run(sim, 0.8f, nullptr);
    r.True("holstered", p.Equipped() == WeaponKind::None);
}

// Aim at a bystander and shoot. `mode`: 0 standing, 1 strafing, 2 crouched + strafing + can in the left hand.
void Shoot(Simulation& sim, Report& r, WeaponKind kind, int mode) {
    sim.TeleportPlayerTo("range");
    Run(sim, 0.3f, nullptr);
    Character& p = sim.Player();
    int        can = -1;
    if (mode == 2) can = Give(sim, PropLibrary::Can());
    // Without dispersion: the bystander staggers and ends up on the floor, a thin target on which
    // the weapon's random spread alone decides a hit or two. What is measured here is the shooter:
    // that a round goes from the muzzle to where the crosshair is.
    PropDef weapon         = kind == WeaponKind::Pistol ? PropLibrary::Pistol() : PropLibrary::Rifle();
    weapon.weapon.spreadDeg = 0.0f;
    Give(sim, weapon);
    if (mode == 2) r.True("can moved to the left hand", p.ItemInHand(kLeft) == can);
    Character& npc = *sim.Characters()[1];  // first range bystander, 8 m away
    npc.SetHealth(1e6f);                    // keep them standing: this test is about the shooter
    float      health0   = npc.Health();
    Recorder   rec;
    int        hits = 0, shots0 = static_cast<int>(p.ShotsFired());
    int        downAfter = 0;  // how many rounds the bystander had taken when they went down (0: never)
    // The rounds fired at the bystander on their feet, and those that hit: once they are down, how
    // the body lies on the floor decides a hit, not the shooter.
    int        shotsUp = 0, hitsUp = 0, shotsWas = shots0;
    bool       upWas = true;
    float      npcPoseSpeed = 0.0f;
    bool       automatic = kind == WeaponKind::Rifle;
    Run(sim, 4.0f, [&](float t) {
        LookAt(sim, npc.ChestWorld());
        PlayerControls c;
        c.aim    = true;
        c.crouch = mode == 2;
        if (mode >= 1) c.move.x = std::sin(t * 2.2f);
        if (t > 0.8f) c.fire = automatic ? std::fmod(t, 1.0f) < 0.45f : std::fmod(t, 0.4f) < 0.12f;
        return c;
    }, &rec, [&](float) {
        const int got = CountEvents(sim, SimEvent::Hit, 1);
        hits += got;
        if (upWas) shotsUp += static_cast<int>(p.ShotsFired()) - shotsWas, hitsUp += got;
        shotsWas = static_cast<int>(p.ShotsFired());
        upWas    = npc.State() != BodyState::Ragdoll || npc.Staggering();  // (staggering is on their feet)
        npcPoseSpeed = std::max(npcPoseSpeed, npc.Metrics().poseSpeed);
        if (downAfter == 0 && npc.State() == BodyState::Ragdoll && !npc.Staggering()) downAfter = std::max(hits, 1);
    });
    int shots = static_cast<int>(p.ShotsFired()) - shots0;
    r.Min("shots fired", static_cast<float>(shots), automatic ? 12.0f : 6.0f);
    // (Over all the rounds it was 9 of 15 and 8 of 15 with the same first seven, the rest at the
    // bystander lying on the floor: one round more or less into a body that lay a little otherwise.)
    r.Min("rounds at the bystander on their feet", static_cast<float>(shotsUp), 4.0f);
    r.Min("hit ratio, at the bystander on their feet", shotsUp > 0 ? static_cast<float>(hitsUp) / shotsUp : 0.0f, mode == 0 ? 0.9f : 0.6f);
    r.Info("hit ratio, every round", shots > 0 ? static_cast<float>(hits) / shots : 0.0f);
    r.Max("aim error p95", rec.aimError.Pct(0.95f), mode == 0 ? 2.5f : 4.0f, "deg");
    r.Info("aim error mean", rec.aimError.Mean(), "deg");
    r.True("bystander took damage", npc.Health() < health0);
    r.Min("bystander flinched (pose speed)", npcPoseSpeed, 1.0f, "rad/s");
    // Shots in the trunk stagger (the body takes them physically, on its feet); they do not throw
    // anyone down. (A leg that is shot does give way: these are aimed at the chest.)
    r.Info("bystander health left", npc.Health());
    // A round or two in the chest staggers; it does not throw anyone down. Round after round does
    // put a person on the floor (this bystander cannot die, so it shows): not before the third.
    r.Info("rounds taken before going down (0: stayed up)", static_cast<float>(downAfter));
    if (!automatic) r.True("up for the first two rounds", downAfter == 0 || downAfter >= 3);
    r.Max("pose accel p99", rec.poseAccel.Pct(0.99f), 1600.0f, "rad/s2");
    r.True("no NaN", rec.nanFrames == 0);
    if (mode >= 1) {
        r.Max("foot slide p95 while strafing", rec.slide.Pct(0.95f), 0.35f, "m/s");
        r.Min("foot penetration min", rec.penetration.Min(), -0.05f, "m");
    }
    if (kind == WeaponKind::Rifle && mode != 2) r.Max("support hand error max", rec.handError.Max(), 0.05f, "m");
    if (mode == 2) {
        r.True("still crouched", p.Crouched());
        r.True("still holding the can", p.ItemInHand(kLeft) == can);
    }
}

void KillShot(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("range");
    Run(sim, 0.3f, nullptr);
    Give(sim, PropLibrary::Rifle());
    Character& npc = *sim.Characters()[1];
    Run(sim, 3.0f, [&](float t) {
        LookAt(sim, npc.State() == BodyState::Locomotion ? npc.ChestWorld() : npc.GetRagdoll().PartPose(Ragdoll::Torso).pos);
        PlayerControls c;
        c.aim  = true;
        c.fire = t > 0.8f && npc.Alive();
        return c;
    });
    r.True("bystander is dead", !npc.Alive() && npc.State() == BodyState::Dead);
    Recorder rec;
    float    low = 10.0f, fastest = 0.0f;
    Run(sim, 4.0f, nullptr, nullptr, [&](float) {
        low     = std::min(low, npc.GetRagdoll().PartPose(Ragdoll::Pelvis).pos.y);
        fastest = std::max(fastest, npc.GetRagdoll().MaxSpeed());
    });
    r.Max("body on the ground (pelvis height)", npc.GetRagdoll().PartPose(Ragdoll::Pelvis).pos.y, 0.45f, "m");
    r.Min("did not sink through the floor", low, 0.02f, "m");
    r.Max("came to rest (max body speed)", npc.GetRagdoll().MaxSpeed(), 0.5f, "m/s");
    r.Max("no explosion (peak body speed)", fastest, 25.0f, "m/s");
    r.True("stays down", npc.State() == BodyState::Dead);
}

void ThrowBall(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("range");
    Run(sim, 0.3f, nullptr);
    int        ball = Give(sim, PropLibrary::Ball());
    Character& p    = sim.Player();
    Character& npc  = *sim.Characters()[1];
    r.True("holding the ball", p.ItemInHand(kRight) == ball);
    int       thumps = 0;
    float     speed = 0.0f, npcPoseSpeed = 0.0f, closest = 1e9f, releaseSpeed = 0.0f;
    glm::vec3 closestAt(0.0f);
    bool      released = false;
    Run(sim, 3.5f, [&](float t) {
        LookAt(sim, npc.ChestWorld());
        PlayerControls c;
        c.fire = t > 0.3f && t < 0.4f;  // unarmed: fire throws
        return c;
    }, nullptr, [&](float) {
        thumps += CountEvents(sim, SimEvent::Thump, 1);
        speed        = std::max(speed, glm::length(sim.Physics().LinearVelocity(sim.Props()[ball].body)));
        npcPoseSpeed = std::max(npcPoseSpeed, npc.Metrics().poseSpeed);
        if (sim.Props()[ball].heldBy < 0) {
            glm::vec3 at = sim.Physics().GetPose(sim.Props()[ball].body).pos;
            if (!released) releaseSpeed = glm::length(sim.Physics().LinearVelocity(sim.Props()[ball].body));
            released = true;
            if (glm::distance(at, npc.ChestWorld()) < closest) {
                closest   = glm::distance(at, npc.ChestWorld());
                closestAt = at - npc.ChestWorld();
            }
        }
    });
    r.Info("speed at release", releaseSpeed, "m/s");
    r.Info("ball closest to the chest", closest, "m");
    r.Info("  sideways at that point", closestAt.x, "m");
    r.Info("  above at that point", closestAt.y, "m");
    r.True("ball left the hand", p.ItemInHand(kRight) < 0 && sim.Props()[ball].heldBy < 0);
    r.Min("throw speed", speed, 9.0f, "m/s");
    r.Min("hit the bystander", static_cast<float>(thumps), 1.0f);
    r.Min("bystander flinched (pose speed)", npcPoseSpeed, 1.0f, "rad/s");
    r.True("a ball does not knock anyone down", npc.State() == BodyState::Locomotion);
}

void KnockDown(Simulation& sim, Report& r) {
    // A crate heaved from close range knocks a bystander over; they get back up.
    Character& npc = *sim.Characters()[1];
    sim.TeleportPlayer(npc.Position() + npc.Forward() * 1.7f, WrapAngle(npc.Yaw() + kPi));
    int idx = sim.AddProp(PropLibrary::Crate(), {sim.Player().Position() + sim.Player().Forward() * 0.6f + kUp * 0.19f, kQuatIdentity});
    Run(sim, 0.4f, nullptr);
    PlayerControls c;
    c.interact = true;
    sim.Step(c, kDt);
    Run(sim, 1.6f, nullptr);
    r.True("got the crate", sim.Player().TwoHandItem() == idx);
    bool  down = false;
    float downAt = -1.0f, upAt = -1.0f, low = 10.0f, fastest = 0.0f, nearest = 100.0f, crateSpeed = 0.0f;
    int   nan = 0, thumps = 0;
    Run(sim, 14.0f, [&](float t) {
        PlayerControls k;
        k.throwItem = t > 0.2f && t < 0.3f;
        return k;
    }, nullptr, [&](float t) {
        thumps += CountEvents(sim, SimEvent::Thump, -1);
        nearest    = std::min(nearest, glm::distance(sim.Physics().GetPose(sim.Props()[idx].body).pos, npc.ChestWorld()));
        crateSpeed = std::max(crateSpeed, glm::length(sim.Physics().LinearVelocity(sim.Props()[idx].body)));
        if (npc.State() == BodyState::Ragdoll && !down) {
            down   = true;
            downAt = t;
        }
        if (down && upAt < 0.0f && npc.State() == BodyState::Locomotion) upAt = t;
        if (npc.State() == BodyState::Ragdoll) {
            low     = std::min(low, npc.GetRagdoll().PartPose(Ragdoll::Pelvis).pos.y);
            fastest = std::max(fastest, npc.GetRagdoll().MaxSpeed());
        }
        for (const auto& g : npc.Globals()) nan += std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w) ? 0 : 1;
    });
    r.Info("crate closest to the bystander", nearest, "m");
    r.Info("crate peak speed", crateSpeed, "m/s");
    r.Info("impacts registered", static_cast<float>(thumps));
    r.Info("bystander health", npc.Health());
    r.True("knocked down", down);
    r.Min("pelvis stayed above the floor", low, 0.02f, "m");
    r.Max("peak body speed", fastest, 25.0f, "m/s");
    r.True("got back up", upAt > 0.0f);
    r.Info("seconds on the ground", upAt - downAt, "s");
    r.Min("standing again (head height)", npc.HeadWorld().y - npc.Position().y, 1.45f, "m");
    r.True("alive", npc.Alive());
    r.True("no NaN", nan == 0);
}

void PlayerRagdoll(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("spawn");
    Run(sim, 1.0f, [](float) { return Move(1.0f); });
    Character& p = sim.Player();
    PlayerControls c;
    c.ragdoll = true;
    sim.Step(c, kDt);
    r.True("ragdoll started", p.State() == BodyState::Ragdoll);
    Recorder rec;
    float    low = 10.0f, fastest = 0.0f, upAt = -1.0f;
    int      kneeFrames = 0, kneeWrong = 0, elbowFrames = 0, elbowWrong = 0;
    Run(sim, 12.0f, nullptr, &rec, [&](float t) {
        if (p.State() == BodyState::Ragdoll) {
            const Ragdoll& rd = p.GetRagdoll();
            low     = std::min(low, rd.PartPose(Ragdoll::Pelvis).pos.y);
            fastest = std::max(fastest, rd.MaxSpeed());
            // Knees and elbows only fold the anatomical way.
            for (int part : {Ragdoll::CalfL, Ragdoll::CalfR}) {
                ++kneeFrames;
                if (rd.HingeFlex(part) < -0.12f) ++kneeWrong;
            }
            for (int part : {Ragdoll::ForeArmL, Ragdoll::ForeArmR}) {
                ++elbowFrames;
                if (rd.HingeFlex(part) < -0.12f) ++elbowWrong;
            }
        }
        if (upAt < 0.0f && p.State() == BodyState::Locomotion) upAt = t;
    });
    r.Min("pelvis stayed above the floor", low, 0.02f, "m");
    r.Max("peak body speed", fastest, 25.0f, "m/s");
    r.Max("knees bending the wrong way (share of frames)", kneeFrames ? static_cast<float>(kneeWrong) / kneeFrames : 0.0f, 0.03f);
    r.Max("elbows bending the wrong way (share of frames)", elbowFrames ? static_cast<float>(elbowWrong) / elbowFrames : 0.0f, 0.03f);
    r.True("got back up", upAt > 0.0f);
    r.Info("time until standing", upAt, "s");
    r.Min("standing again (head height)", p.HeadWorld().y - p.Position().y, 1.45f, "m");
    r.True("no NaN", rec.nanFrames == 0);
    // And walks away normally.
    Recorder after;
    Run(sim, 2.5f, [](float) { return Move(1.0f); }, &after);
    r.Max("walks normally afterwards (slide p95)", after.slide.Pct(0.95f), 0.3f, "m/s");
}

void Bystanders(Simulation& sim, Report& r) {
    // The walker near the spawn does laps; its gait must hold up to the same checks as the player's.
    Character* walker = sim.Characters().back().get();
    Recorder   rec;
    glm::vec3  start = walker->Position();
    float      travelled = 0.0f;
    glm::vec3  prev      = start;
    for (int i = 0; i < 600; ++i) {
        sim.Step({}, kDt);
        rec.Sample(*walker);
        travelled += glm::length(Flatten(walker->Position() - prev));
        prev = walker->Position();
    }
    r.Min("walker distance in 10 s", travelled, 6.0f, "m");
    r.Max("walker foot slide p95", rec.slide.Pct(0.95f), 0.25f, "m/s");
    r.Max("walker pose accel p99", rec.poseAccel.Pct(0.99f), 900.0f, "rad/s2");
    r.True("no NaN", rec.nanFrames == 0);
}

// Shooting at something close: the round strikes what the crosshair is on, though the weapon is
// held beside the eye and the target is nearer the muzzle than a metre.
void ShootUpClose(Simulation& sim, Report& r) {
    // A tall wall of the CLIMB EDGES station, from 1.3 m and from 2 m.
    const ClimbEdge* wall = nullptr;
    for (const ClimbEdge& e : sim.ClimbEdges()) {
        const glm::vec3 m = 0.5f * (e.a + e.b);
        if (m.x > 30.0f && m.x < 44.5f && m.z > 10.5f && m.z < 26.5f && e.height > 2.0f && glm::distance(e.a, e.b) > 1.6f) wall = &e;
    }
    r.True("a tall wall to shoot at", wall != nullptr);
    if (!wall) return;
    const glm::vec3 mid = 0.5f * (wall->a + wall->b), along = SafeNormalize(wall->b - wall->a, glm::vec3(1.0f, 0.0f, 0.0f));
    for (WeaponKind kind : {WeaponKind::Pistol, WeaponKind::Rifle}) {
        for (float back : {1.3f, 2.0f}) {
            sim.Reset();
            Character&      p    = sim.Player();
            const glm::vec3 feet = glm::vec3(mid.x, wall->stand.y, mid.z) + wall->normal * back;
            sim.TeleportPlayer(feet, YawOf(-wall->normal));
            Run(sim, 0.3f, nullptr);
            PropDef weapon          = kind == WeaponKind::Pistol ? PropLibrary::Pistol() : PropLibrary::Rifle();
            weapon.weapon.spreadDeg = 0.0f;
            Give(sim, weapon);
            char label[64];
            std::snprintf(label, sizeof(label), "%s, %.1f m from the wall", kind == WeaponKind::Pistol ? "pistol" : "rifle", back);
            r.prefix = label;
            // Three spots on the wall: ahead at chest height, off to the left, low to the right.
            const glm::vec3 spots[3] = {glm::vec3(mid.x, feet.y + 1.35f, mid.z), glm::vec3(mid.x, feet.y + 1.5f, mid.z) - along * 0.45f,
                                        glm::vec3(mid.x, feet.y + 0.9f, mid.z) + along * 0.4f};
            float worst = 0.0f, nearest = 1e9f;
            int   struck = 0;
            for (const glm::vec3& spot : spots) {
                glm::vec3 last{0.0f};
                bool      any = false;
                Run(sim, 2.2f, [&](float t) {
                    LookAt(sim, spot);
                    PlayerControls c;
                    c.aim = true;
                    if (t > 1.0f) c.fire = std::fmod(t, 0.4f) < 0.12f;
                    return c;
                }, nullptr, [&](float) {
                    for (const SimEvent& e : sim.Events()) {
                        if (e.type == SimEvent::Shot) nearest = std::min(nearest, glm::distance(e.a, spot));
                        if (e.type != SimEvent::Impact) continue;
                        last = e.a, any = true;
                    }
                });
                if (!any) continue;
                ++struck;
                worst = std::max(worst, glm::distance(last, spot));
            }
            r.Near("spots struck (of the three aimed at)", static_cast<float>(struck), 3.0f, 0.0f);
            r.Max("furthest a round struck from where the crosshair was", worst, 0.06f, "m");
            r.Info("the muzzle's nearest to a spot", nearest, "m");
        }
    }
    r.prefix.clear();
}

// Two things in reach: the one the crosshair is on is the one "interact" takes, whichever is
// nearer; looking at neither, the nearer (as before, and as for someone with no camera).
void PickByCrosshair(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("track");
    Run(sim, 0.4f, nullptr);
    Character&      p     = sim.Player();
    const glm::vec3 fwd   = p.Forward(), right = glm::cross(fwd, kUp);
    const int       near_ = sim.AddProp(PropLibrary::Can(), {p.Position() + fwd * 0.55f + kUp * 0.08f, kQuatIdentity});
    const int       far_  = sim.AddProp(PropLibrary::Ball(), {p.Position() + fwd * 0.95f + right * 0.55f + kUp * 0.12f, kQuatIdentity});
    Run(sim, 0.8f, nullptr);  // they settle
    const auto at = [&](int prop) { return sim.Physics().GetPose(sim.Props()[static_cast<size_t>(prop)].body).pos; };
    const auto looking = [&](const glm::vec3& target) {
        Run(sim, 0.3f, [&](float) {
            LookAt(sim, target);
            return PlayerControls{};
        });
        return p.PickupCandidate();
    };
    r.True("looking at the far one: it is the one", looking(at(far_)) == far_);
    r.True("looking at the near one: it is the one", looking(at(near_)) == near_);
    r.True("looking at the sky: the nearer", looking(p.HeadWorld() + fwd * 5.0f + kUp * 6.0f) == near_);
    // A little off it, inside the share of the screen that counts (12% of its height).
    const glm::vec3 eye = sim.Camera().Position();
    const float     d   = glm::distance(eye, at(far_));
    r.True("a little off the far one (6% of the screen): still it", looking(at(far_) + kUp * (d * 0.12f * std::tan(Radians(sim.Camera().Fov()) * 0.5f))) == far_);
    // (To the side: up from a thing on the floor, seen from above, is hardly off it on the screen.)
    const int well = looking(at(far_) + right * (d * 0.9f * std::tan(Radians(sim.Camera().Fov()) * 0.5f)));
    r.True("well off it to the side (about 45% of the screen's height): the nearer", well == near_);
    r.Info("... it was (0 the near one, 1 the far one, -1 none)", well == near_ ? 0.0f : well == far_ ? 1.0f : -1.0f);
    r.Info("... the near one, off the crosshair then (share of the half height)", p.OffCrosshair(at(near_)) / std::tan(Radians(sim.Camera().Fov()) * 0.5f));
    r.Info("... the far one", p.OffCrosshair(at(far_)) / std::tan(Radians(sim.Camera().Fov()) * 0.5f));
    // And taken.
    looking(at(far_));
    Run(sim, 3.0f, [&](float t) {
        LookAt(sim, at(far_));
        PlayerControls c;
        c.interact = t >= 0.1f && t < 0.1f + kDt;
        return c;
    });
    r.True("interact, looking at the far one: it is in a hand", p.ItemInHand(kLeft) == far_ || p.ItemInHand(kRight) == far_);
}

// A weapon's precision: standing still every round is on the crosshair, with the weapon's own
// spread left as it is (not set to none, as the other shooting scenarios do); strafing, the rounds
// spread, and the spread that the crosshair is drawn with opens with the body's speed and closes
// again when it stops.
void ShootPrecision(Simulation& sim, Report& r) {
    const ClimbEdge* wall = nullptr;
    for (const ClimbEdge& e : sim.ClimbEdges()) {
        const glm::vec3 m = 0.5f * (e.a + e.b);
        if (m.x > 30.0f && m.x < 44.5f && m.z > 10.5f && m.z < 26.5f && e.height > 2.0f && glm::distance(e.a, e.b) > 1.6f) wall = &e;
    }
    r.True("a tall wall to shoot at", wall != nullptr);
    if (!wall) return;
    const glm::vec3 mid = 0.5f * (wall->a + wall->b), along = SafeNormalize(wall->b - wall->a, glm::vec3(1.0f, 0.0f, 0.0f));
    for (WeaponKind kind : {WeaponKind::Pistol, WeaponKind::Rifle}) {
        sim.Reset();
        Character&      p    = sim.Player();
        const glm::vec3 feet = glm::vec3(mid.x, wall->stand.y, mid.z) + wall->normal * 6.0f;
        sim.TeleportPlayer(feet, YawOf(-wall->normal));
        Run(sim, 0.3f, nullptr);
        Give(sim, kind == WeaponKind::Pistol ? PropLibrary::Pistol() : PropLibrary::Rifle());
        r.prefix = kind == WeaponKind::Pistol ? "pistol" : "rifle";
        const glm::vec3 spot(mid.x, feet.y + 1.4f, mid.z);
        float           still = 0.0f, moving = 0.0f, spreadStill = 0.0f, spreadMoving = 0.0f, spreadAfter = 1.0f;
        int             shotsStill = 0, shotsMoving = 0;
        // Standing: 3 s of fire.
        Run(sim, 3.5f, [&](float t) {
            LookAt(sim, spot);
            PlayerControls c;
            c.aim = true;
            if (t > 1.0f) c.fire = std::fmod(t, 0.3f) < 0.1f;
            return c;
        }, nullptr, [&](float t) {
            if (t > 1.0f) spreadStill = std::max(spreadStill, p.AimSpread());
            for (const SimEvent& e : sim.Events()) {
                // (From where the crosshair is then: the recoil lifts it off the spot between rounds.)
                if (e.type == SimEvent::Impact) still = std::max(still, glm::distance(e.a, sim.AimPoint())), ++shotsStill;
            }
        });
        // Strafing from side to side: 4 s of fire.
        Run(sim, 4.0f, [&](float t) {
            LookAt(sim, spot);
            PlayerControls c;
            c.aim    = true;
            c.move.x = std::sin(t * 2.2f) > 0.0f ? 1.0f : -1.0f;
            c.fire   = std::fmod(t, 0.3f) < 0.1f;
            return c;
        }, nullptr, [&](float t) {
            if (t > 0.5f) spreadMoving = std::max(spreadMoving, p.AimSpread());
            for (const SimEvent& e : sim.Events()) {
                // (How far from the line the crosshair was on then: the aim point moves as the body does.)
                if (e.type == SimEvent::Impact) moving = std::max(moving, glm::distance(e.a, sim.AimPoint())), ++shotsMoving;
            }
        });
        // Stopped again.
        Run(sim, 1.5f, [&](float) {
            LookAt(sim, spot);
            PlayerControls c;
            c.aim = true;
            return c;
        }, nullptr, [&](float t) {
            if (t > 1.0f) spreadAfter = p.AimSpread();
        });
        r.Min("rounds fired standing", static_cast<float>(shotsStill), 4.0f);
        r.Max("standing: the spread (the crosshair's)", Degrees(spreadStill), 0.0f, "deg");
        r.Max("standing: furthest a round struck from the crosshair, 6 m off", still, 0.03f, "m");
        r.Min("rounds fired strafing", static_cast<float>(shotsMoving), 4.0f);
        r.Min("strafing: the spread opens", Degrees(spreadMoving), 0.3f, "deg");
        r.Min("strafing: rounds off the crosshair (furthest)", moving, 0.03f, "m");
        r.Max("stopped again: the spread closes", Degrees(spreadAfter), 0.02f, "deg");
    }
    r.prefix.clear();
}

// The grenade launcher. Its round flies in an arc and comes down on what the crosshair is on (near
// and far); the burst kills who stands in it, throws a crate beside them and leaves the one who
// fired, out of its reach, unhurt; fired at a wall two metres off it is not armed: it comes off the
// wall and bursts when its fuse runs out.
void GrenadeLauncher(Simulation& sim, Report& r) {
    const PropDef launcher = PropLibrary::Weapon(WeaponModel::GrenadeLauncher);
    r.True("the launcher is a weapon of its own, fed 6 rounds", launcher.weapon.model == WeaponModel::GrenadeLauncher && launcher.weapon.magazine == 6 && launcher.weapon.launchSpeed > 0.0f);
    // (All of it with the arc worked out to land on the crosshair, as NPCs fire it.)
    // Fires one round at `spot` and waits for it to burst: where, and after how long (-1: it did not).
    auto fireAt = [&](const glm::vec3& spot, float wait, glm::vec3& where) {
        float at = -1.0f, pulled = -1.0f;
        Run(sim, wait + 1.2f, [&](float t) {
            LookAt(sim, spot);
            PlayerControls c;
            c.aim  = true;
            c.fire = t > 1.0f && t < 1.15f;
            return c;
        }, nullptr, [&](float t) {
            for (const SimEvent& e : sim.Events()) {
                if (e.type == SimEvent::Shot && pulled < 0.0f) {
                    pulled = t;
                    if (std::getenv("LOCO_SHOT_TRACE")) std::printf("## shot at t %.3f from %.4f %.4f %.4f dir %.4f %.4f %.4f feet %.4f %.4f %.4f%c", t, e.a.x, e.a.y, e.a.z, e.normal.x, e.normal.y, e.normal.z,
                                                                    sim.Player().Position().x, sim.Player().Position().y, sim.Player().Position().z, 10);
                }
                if (e.type == SimEvent::Explosion && at < 0.0f) {
                    at = t - pulled, where = e.a;
                    if (std::getenv("LOCO_SHOT_TRACE")) std::printf("## burst at %.3f %.3f %.3f%c", e.a.x, e.a.y, e.a.z, 10);
                }
            }
        });
        return at;
    };

    // 1. On flat ground, near and far.
    for (float far_ : {12.0f, 25.0f, 45.0f}) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.4f, nullptr);
        sim.GiveWeapon(sim.Player(), WeaponModel::GrenadeLauncher, true);
        sim.Player().tuning.lobAssist = true;  // (the arc worked out: the player's own way is straight, prop_gun)
        Run(sim, 0.8f, nullptr);
        Character&      p    = sim.Player();
        const glm::vec3 spot = p.Position() + p.Forward() * far_ + kUp * 0.02f;
        glm::vec3       where(0.0f);
        const float     took = fireAt(spot, 4.0f, where);
        char            name[96];
        std::snprintf(name, sizeof(name), "%.0f m", far_);
        r.prefix = name;
        r.True("the round bursts", took >= 0.0f);
        if (took < 0.0f) continue;
        r.Max("... this far from what the crosshair was on", glm::distance(where, spot), 1.5f, "m");
        r.Min("... after a flight of at least (30 m/s, in an arc)", took, far_ / 33.0f, "s");
        r.Max("... and of at most", took, far_ / 30.0f * 1.6f + 0.2f, "s");
        r.Near("the one who fired, out of its reach, is unhurt", p.Health(), 100.0f, 0.01f);
        r.Near("one round gone from six", static_cast<float>(sim.Props()[static_cast<size_t>(p.WeaponProp(WeaponKind::Rifle))].ammo), 5.0f, 0.0f);
    }

    // 2. At someone's feet, a crate beside them.
    r.prefix = "at a person";
    sim.Reset();
    sim.TeleportPlayerTo("range");
    Run(sim, 0.5f, nullptr);
    Character* npc = nullptr;
    for (size_t i = 1; i < sim.Characters().size() && !npc; ++i) {
        if (glm::distance(sim.Characters()[i]->Position(), sim.GetLevel().FindMarker("range_npc")->pos) < 0.5f) npc = sim.Characters()[i].get();
    }
    r.True("someone down the range", npc != nullptr);
    if (npc) {
        sim.GiveWeapon(sim.Player(), WeaponModel::GrenadeLauncher, true);
        sim.Player().tuning.lobAssist = true;  // (the arc worked out: the player's own way is straight, prop_gun)
        Run(sim, 1.4f, nullptr);  // (the weapon up and still in both hands before it is fired)
        const glm::vec3 stood = npc->Position();
        const int       crate = sim.AddProp(PropLibrary::Crate(), {stood + glm::vec3(1.3f, 0.25f, 0.0f), kQuatIdentity});
        Run(sim, 0.5f, nullptr);
        const glm::vec3 crateAt = sim.Physics().GetPose(sim.Props()[static_cast<size_t>(crate)].body).pos;
        glm::vec3       where(0.0f);
        const float     took = fireAt(stood + kUp * 0.05f, 2.5f, where);
        r.True("the round bursts", took >= 0.0f);
        r.Max("... this far from their feet", glm::distance(where, stood), 1.5f, "m");
        Run(sim, 2.5f, nullptr);
        r.True("they are dead", !npc->Alive());
        r.Min("... and thrown from where they stood", glm::distance(npc->GetRagdoll().CentreOfMass(), stood + kUp * 0.9f), 1.0f, "m");
        r.Min("the crate beside them is thrown", glm::distance(sim.Physics().GetPose(sim.Props()[static_cast<size_t>(crate)].body).pos, crateAt), 1.5f, "m");
        r.Near("the one who fired, 9 m off, is unhurt", sim.Player().Health(), 100.0f, 0.01f);
        r.True("... and on their feet", sim.Player().State() == BodyState::Locomotion);
    }

    // 3. Too near: not armed.
    r.prefix = "a wall 2.5 m off";
    sim.Reset();
    const ClimbEdge* wall = nullptr;
    for (const ClimbEdge& e : sim.ClimbEdges()) {
        const glm::vec3 m = 0.5f * (e.a + e.b);
        if (m.x > 30.0f && m.x < 44.5f && m.z > 10.5f && m.z < 26.5f && e.height > 2.0f && glm::distance(e.a, e.b) > 1.6f) wall = &e;
    }
    r.True("a tall wall", wall != nullptr);
    if (wall) {
        const glm::vec3 mid = 0.5f * (wall->a + wall->b);
        sim.TeleportPlayer(glm::vec3(mid.x, wall->stand.y, mid.z) + wall->normal * 2.5f, YawOf(-wall->normal));
        Run(sim, 0.4f, nullptr);
        sim.GiveWeapon(sim.Player(), WeaponModel::GrenadeLauncher, true);
        sim.Player().tuning.lobAssist = true;  // (the arc worked out: the player's own way is straight, prop_gun)
        Run(sim, 0.8f, nullptr);
        glm::vec3   where(0.0f);
        const float took = fireAt(glm::vec3(mid.x, wall->stand.y + 1.3f, mid.z), 3.5f, where);
        r.True("the round bursts in the end", took >= 0.0f);
        r.Min("... not as it meets the wall: when its fuse runs out", took, launcher.weapon.fuse - 0.1f, "s");
        r.Max("... and no later", took, launcher.weapon.fuse + 0.1f, "s");
        r.Info("where it burst: from the one who fired", glm::distance(where, sim.Player().Position()), "m");
        r.Min("where it burst: over the ground, not under it", where.y - wall->stand.y, -0.05f, "m");
        r.Max("the one who fired, beside it, is hurt", sim.Player().Health(), 95.0f);
        // The same from a little to one side and the other, higher and lower (the round once went
        // down the seam between two tiles of the ground and burst under the level).
        float lowest = 1e9f;
        int   bursts = 0;
        for (int k = 0; k < 10; ++k) {
            sim.Reset();
            const glm::vec3 side = glm::cross(kUp, wall->normal) * (0.07f * static_cast<float>(k - 5));
            sim.TeleportPlayer(glm::vec3(mid.x, wall->stand.y, mid.z) + wall->normal * (2.2f + 0.15f * static_cast<float>(k % 4)) + side, YawOf(-wall->normal));
            Run(sim, 0.4f, nullptr);
            sim.GiveWeapon(sim.Player(), WeaponModel::GrenadeLauncher, true);
        sim.Player().tuning.lobAssist = true;  // (the arc worked out: the player's own way is straight, prop_gun)
            Run(sim, 0.8f, nullptr);
            glm::vec3 at(0.0f);
            if (fireAt(glm::vec3(mid.x, wall->stand.y + 0.9f + 0.1f * static_cast<float>(k), mid.z) + side, 3.5f, at) >= 0.0f) ++bursts, lowest = std::min(lowest, at.y - wall->stand.y);
        }
        r.Near("ten more rounds at the wall: bursts", static_cast<float>(bursts), 10.0f, 0.0f);
        r.Min("... the lowest of them, over the ground", lowest, -0.05f, "m");
    }
    r.prefix.clear();
}

// The test gun: each load flies along the arc to what the crosshair is on, clears the one who
// fired, lands on the level and stays there; what the wheel picked is what comes out; past
// kMaxFired the oldest of its props is taken back, so a long session does not fill the level.
void PropGun(Simulation& sim, Report& r) {
    const PropDef gun   = PropLibrary::Weapon(WeaponModel::PropGun);
    const auto&   loads = PropLibrary::GunLoads();
    r.True("the test gun is a weapon of its own that fires props", gun.weapon.model == WeaponModel::PropGun && gun.weapon.firesProps && gun.weapon.launchSpeed > 0.0f);
    r.Near("six loads: ball, brick, small box, crate, heavy box, barrel", static_cast<float>(loads.size()), 6.0f, 0.0f);

    // Out with the gun at a marker, the load picked through the controls (as the mouse wheel does);
    // `assist`: the arc worked out to land on the crosshair (else straight along the aim).
    auto ready = [&](const char* marker, int load, bool assist) {
        sim.Reset();
        sim.TeleportPlayerTo(marker);
        Run(sim, 0.4f, nullptr);
        sim.Player().tuning.lobAssist = assist;
        sim.GiveWeapon(sim.Player(), WeaponModel::PropGun, true);
        Run(sim, 0.1f, [&](float) {
            PlayerControls c;
            c.gunLoad = load;
            return c;
        });
        Run(sim, 1.3f, nullptr);
    };
    // One pull of the trigger at `spot`: the prop it made (-1: none); `each` every tick after.
    auto fireAt = [&](const glm::vec3& spot, float wait, const std::function<void(int, float)>& each, bool walk) {
        const size_t before = sim.FiredProps().size();
        int          prop   = -1;
        Run(sim, wait, [&](float t) {
            LookAt(sim, spot);
            PlayerControls c;
            c.aim  = true;
            c.fire = t > 0.3f && t < 0.45f;
            if (walk) c.move = {0.0f, 1.0f}, c.walk = true;
            return c;
        }, nullptr, [&](float t) {
            if (prop < 0 && sim.FiredProps().size() > before) prop = sim.FiredProps().back();
            if (prop >= 0 && each) each(prop, t);
        });
        return prop;
    };
    auto posOf = [&](int prop) { return sim.Physics().GetPose(sim.Props()[static_cast<size_t>(prop)].body).pos; };

    // 1. Each load at a spot on the track 12 m ahead (the arc worked out).
    for (int i = 0; i < static_cast<int>(loads.size()); ++i) {
        ready("track", i, true);
        Character&      p      = sim.Player();
        const glm::vec3 stood  = p.Position();
        const glm::vec3 spot   = stood + p.Forward() * 12.0f + kUp * 0.02f;
        const int       weapon = p.WeaponProp(WeaponKind::Rifle);
        const int       ammo   = weapon >= 0 ? sim.Props()[static_cast<size_t>(weapon)].ammo : 0;
        const size_t    props  = sim.Props().size();
        float           far_ = 0.0f, nearSpot = 1e9f, lowest = 1e9f, speed = 0.0f;
        const int       prop = fireAt(spot, 7.0f, [&](int q, float) {
            const glm::vec3 at = posOf(q);
            far_     = std::max(far_, glm::length(Flatten(at - stood)));
            nearSpot = std::min(nearSpot, glm::distance(at, spot));
            lowest   = std::min(lowest, at.y - stood.y);
            speed    = glm::length(sim.Physics().LinearVelocity(sim.Props()[static_cast<size_t>(q)].body));
        }, false);
        const PropDef& def  = loads[static_cast<size_t>(i)].def;
        const float    half = def.shape.type == ShapeDesc::Sphere ? def.shape.radius : std::max(def.shape.half.x, std::max(def.shape.half.y, def.shape.half.z));
        r.prefix            = loads[static_cast<size_t>(i)].label;
        r.True("a round comes out", prop >= 0);
        if (prop < 0) continue;
        r.True("... of the load picked", sim.Props()[static_cast<size_t>(prop)].def.name == def.name);
        r.Near("... one prop more in the level", static_cast<float>(sim.Props().size() - props), 1.0f, 0.0f);
        r.Near("... one round gone", static_cast<float>(ammo - sim.Props()[static_cast<size_t>(weapon)].ammo), 1.0f, 0.0f);
        r.Max("its path passes this near what the crosshair was on", nearSpot, 0.5f + half, "m");
        r.Min("it went at least this far out", far_, 9.0f, "m");
        r.Min("its middle never under the ground", lowest, 0.0f, "m");
        if (def.shape.type == ShapeDesc::Box) r.Max("at rest 7 s later", speed, 0.2f, "m/s");
        else r.Info("speed 7 s later (it rolls)", speed, "m/s");
        r.Near("the one who fired is unhurt", p.Health(), 100.0f, 0.01f);
        r.True("... on their feet", p.State() == BodyState::Locomotion);
        r.Max("... and not pushed by it", glm::length(Flatten(p.Position() - stood)), 0.15f, "m");
    }
    r.prefix.clear();

    // 2. The wheel's choice wraps round both ways.
    sim.SetPropGunLoad(-1);
    r.Near("before the first load: the last", static_cast<float>(sim.PropGunLoad()), static_cast<float>(loads.size() - 1), 0.0f);
    sim.SetPropGunLoad(static_cast<int>(loads.size()));
    r.Near("after the last: the first", static_cast<float>(sim.PropGunLoad()), 0.0f, 0.0f);

    // 3. Fired on and on: never more than kMaxFired of its props; the oldest is the one taken back.
    r.prefix = "ring";
    ready("track", 1, true);
    {
        Character& p          = sim.Player();
        p.tuning.endlessAmmo  = true;
        const size_t     props = sim.Props().size();
        const glm::vec3  spot  = p.Position() + p.Forward() * 10.0f;
        const int        more  = 4;
        std::vector<int> full;
        int              shots = 0;
        Run(sim, 0.5f * static_cast<float>(Simulation::kMaxFired + more) + 1.0f, [&](float t) {
            LookAt(sim, spot);
            PlayerControls c;
            c.aim  = true;
            c.fire = std::fmod(t, 0.5f) < 0.1f;
            return c;
        }, nullptr, [&](float) {
            shots += CountEvents(sim, SimEvent::Shot, 0);
            if (full.empty() && static_cast<int>(sim.FiredProps().size()) == Simulation::kMaxFired) full = sim.FiredProps();
        });
        const auto& now = sim.FiredProps();
        r.Min("rounds fired", static_cast<float>(shots), static_cast<float>(Simulation::kMaxFired + more), "");
        r.Near("props it keeps", static_cast<float>(now.size()), static_cast<float>(Simulation::kMaxFired), 0.0f);
        r.Near("props added to the level, all told", static_cast<float>(sim.Props().size() - props), static_cast<float>(Simulation::kMaxFired), 0.0f);
        // Each round past kMaxFired took back the oldest: the last of them are the first ones, in order.
        const int reused      = std::min(shots - Simulation::kMaxFired, Simulation::kMaxFired);
        bool      oldestFirst = full.size() == now.size() && reused > 0;
        for (int k = 0; k < reused && oldestFirst; ++k) oldestFirst = now[now.size() - static_cast<size_t>(reused - k)] == full[static_cast<size_t>(k)];
        r.True("the oldest ones were taken back, in order", oldestFirst);
        float lowest = 1e9f;
        for (int q : now) lowest = std::min(lowest, posOf(q).y - p.Position().y);
        r.Min("none of them under the ground", lowest, 0.0f, "m");
    }

    // 4. A barrel at someone down the range.
    r.prefix = "at a person";
    ready("range", static_cast<int>(loads.size()) - 1, true);
    Character* npc = nullptr;
    for (size_t i = 1; i < sim.Characters().size() && !npc; ++i) {
        if (glm::distance(sim.Characters()[i]->Position(), sim.GetLevel().FindMarker("range_npc")->pos) < 0.5f) npc = sim.Characters()[i].get();
    }
    r.True("someone down the range", npc != nullptr);
    if (npc) {
        bool      hit  = false;
        const int prop = fireAt(npc->ChestWorld(), 3.0f, [&](int, float) { hit = hit || npc->GetRagdoll().Simulated() || npc->Health() < 99.0f; }, false);
        r.True("a barrel comes out", prop >= 0);
        r.True("it knocks them down or hurts them", hit);
        r.Near("the one who fired is unhurt", sim.Player().Health(), 100.0f, 0.01f);
    }

    // 5. Fired walking: it does not meet the one who fired, and goes on ahead of them.
    r.prefix = "walking";
    ready("track", 2, true);
    {
        Character&      p     = sim.Player();
        const glm::vec3 spot  = p.Position() + p.Forward() * 14.0f;
        float           ahead = 0.0f;
        const int       prop  = fireAt(spot, 2.0f, [&](int q, float) { ahead = std::max(ahead, glm::dot(Flatten(posOf(q) - p.Position()), p.Forward())); }, true);
        r.True("a round comes out", prop >= 0);
        r.Min("it gets this far ahead of the one who fired", ahead, 3.0f, "m");
        r.Near("the one who fired is unhurt", p.Health(), 100.0f, 0.01f);
        r.True("... on their feet", p.State() == BodyState::Locomotion);
    }

    // 6. Straight along the aim (the player's own way): it leaves along the line to what the
    // crosshair is on; aimed level it comes down short of a spot 12 m off, tilted up it goes further.
    r.prefix = "straight";
    {
        float land[2] = {-1.0f, -1.0f};
        for (int up = 0; up < 2; ++up) {
            ready("track", 1, false);
            Character&      p     = sim.Player();
            const glm::vec3 stood = p.Position();
            const glm::vec3 spot  = stood + p.Forward() * 12.0f + kUp * (up ? 7.5f : 1.45f);
            glm::vec3       first(0.0f), firstVel(0.0f), aimed(0.0f);
            bool            seen = false;
            const int       prop = fireAt(spot, 4.0f, [&](int q, float) {
                const glm::vec3 at = posOf(q);
                if (!seen) seen = true, first = at, firstVel = sim.Physics().LinearVelocity(sim.Props()[static_cast<size_t>(q)].body), aimed = sim.AimPoint();
                if (land[up] < 0.0f && at.y - stood.y < 0.2f) land[up] = glm::length(Flatten(at - stood));
            }, false);
            r.True(up ? "tilted up: a round comes out" : "level: a round comes out", prop >= 0);
            const float off = Degrees(std::acos(std::clamp(glm::dot(SafeNormalize(firstVel, kFwd), SafeNormalize(aimed - first, kFwd)), -1.0f, 1.0f)));
            r.Max(up ? "tilted up: it leaves along the aim" : "level: it leaves along the aim", off, 2.0f, "deg");
        }
        r.Min("level: it comes down on the ground", land[0], 3.0f, "m");
        r.Max("... short of the spot aimed at, 12 m off", land[0], 11.0f, "m");
        r.Min("tilted up: it comes down further than level by", land[1] - land[0], 5.0f, "m");
    }

    // 7. A heavy box at a wall 1.2 m off: it starts on this side of the wall and stays there.
    r.prefix = "a wall 1.2 m off";
    sim.Reset();
    const ClimbEdge* wall = nullptr;
    for (const ClimbEdge& e : sim.ClimbEdges()) {
        const glm::vec3 m = 0.5f * (e.a + e.b);
        if (m.x > 30.0f && m.x < 44.5f && m.z > 10.5f && m.z < 26.5f && e.height > 2.0f && glm::distance(e.a, e.b) > 1.6f) wall = &e;
    }
    r.True("a tall wall", wall != nullptr);
    if (wall) {
        const glm::vec3 mid  = 0.5f * (wall->a + wall->b);
        const glm::vec3 base(mid.x, wall->stand.y, mid.z);
        sim.TeleportPlayer(base + wall->normal * 1.2f, YawOf(-wall->normal));
        Run(sim, 0.4f, nullptr);
        sim.GiveWeapon(sim.Player(), WeaponModel::PropGun, true);
        sim.SetPropGunLoad(4);
        Run(sim, 1.3f, nullptr);
        float     behind = 1e9f;
        const int prop   = fireAt(base + kUp * 1.3f, 3.0f, [&](int q, float) { behind = std::min(behind, glm::dot(Flatten(posOf(q) - base), wall->normal)); }, false);
        if (prop < 0) {
            r.Info("no round: the muzzle is too near the wall to fire", 0.0f, "");
        } else {
            r.Min("its middle never past the face of the wall", behind, 0.0f, "m");
        }
    }
    r.prefix.clear();
}

// God mode: a burst at the player's feet takes no health and does not kill, and still throws the
// body; without it the same burst kills.
void GodMode(Simulation& sim, Report& r) {
    for (int god = 1; god >= 0; --god) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.5f, nullptr);
        Character& p = sim.Player();
        p.tuning.god = god == 1;
        const glm::vec3 stood = p.Position();
        sim.Explode(stood + p.Forward() * 0.6f + kUp * 0.05f, 6.5f, 260.0f, 620.0f, -1);
        float far_ = 0.0f;
        Run(sim, 2.0f, nullptr, nullptr, [&](float) { far_ = std::max(far_, glm::distance(p.GetRagdoll().Simulated() ? p.GetRagdoll().CentreOfMass() : p.Position() + kUp * 0.9f, stood + kUp * 0.9f)); });
        r.prefix = god ? "god mode" : "without it";
        if (god) {
            r.Near("health after a burst at the feet", p.Health(), 100.0f, 0.01f);
            r.True("alive", p.Alive());
            r.Min("... and still thrown by it", far_, 0.8f, "m");
        } else {
            r.True("the same burst kills", !p.Alive());
        }
        p.tuning.god = false;
    }
    r.prefix.clear();
}

// Endless rounds: three magazines' worth fired without the magazine going down or a reload
// starting; without it the same pull empties the magazine.
void EndlessAmmo(Simulation& sim, Report& r) {
    for (int endless = 1; endless >= 0; --endless) {
        sim.Reset();
        sim.TeleportPlayerTo("track");
        Run(sim, 0.4f, nullptr);
        Character& p = sim.Player();
        p.tuning.endlessAmmo = endless == 1;
        sim.GiveWeapon(p, WeaponModel::Rifle, true);
        Run(sim, 0.8f, nullptr);
        const int weapon = p.WeaponProp(WeaponKind::Rifle);
        const int full   = sim.Props()[static_cast<size_t>(weapon)].def.weapon.magazine;
        int       shots = 0, least = full;
        Run(sim, 12.0f, [&](float) {
            PlayerControls c;
            c.aim = c.fire = true;
            return c;
        }, nullptr, [&](float) {
            for (const SimEvent& e : sim.Events()) shots += e.type == SimEvent::Shot ? 1 : 0;
            least = std::min(least, sim.Props()[static_cast<size_t>(weapon)].ammo);
        });
        r.prefix = endless ? "endless rounds" : "without it";
        if (endless) {
            r.Min("rounds fired with the trigger held 12 s", static_cast<float>(shots), static_cast<float>(full * 3));
            r.Near("the magazine never went down", static_cast<float>(least), static_cast<float>(full), 0.0f);
        } else {
            r.Near("the magazine ran dry", static_cast<float>(least), 0.0f, 0.0f);
        }
        p.tuning.endlessAmmo = false;
    }
    r.prefix.clear();
}

// What shots leave on the scenery (world/Marks.h): a hole where each round struck the floor,
// lying on it, and no more kept or drawn than the renderer is given room for.
void MarksFromShots(Simulation& sim, Report& r) {
    sim.TeleportPlayerTo("range");
    Run(sim, 0.3f, nullptr);
    Character& p      = sim.Player();
    PropDef    weapon = PropLibrary::Pistol();
    weapon.weapon.spreadDeg = 0.0f;
    Give(sim, weapon);
    // A spot on the floor, 3.5 m towards the range.
    const glm::vec3 towards = SafeNormalize(Flatten(sim.Characters()[1]->Position() - p.Position()), kFwd);
    const glm::vec3 spot    = p.Position() + towards * 3.5f;
    MarkLayer       marks;
    int             struck = 0, elsewhere = 0;
    Run(sim, 4.0f, [&](float t) {
        LookAt(sim, spot);
        PlayerControls c;
        c.aim = true;
        if (t > 0.8f) c.fire = std::fmod(t, 0.4f) < 0.12f;
        return c;
    }, nullptr, [&](float) {
        for (const SimEvent& e : sim.Events()) {
            if (e.type != SimEvent::Impact) continue;
            // As the game does (GameLayer::HandleEvents): the scenery only.
            if (static_cast<int>(e.value + 0.5f) == static_cast<int>(BodyKind::World)) marks.AddBulletHole(e.a, e.normal), ++struck;
            else ++elsewhere;
        }
    });
    r.Min("rounds that struck the scenery", static_cast<float>(struck), 5.0f);
    r.Near("a hole for each", static_cast<float>(marks.Kept().size()), static_cast<float>(struck), 0.0f);
    float off = 0.0f, above = 0.0f, tilt = 1.0f;
    for (const Mark& m : marks.Kept()) {
        off   = std::max(off, glm::length(Flatten(m.pos - spot)));
        above = std::max(above, std::abs(m.pos.y - spot.y));
        tilt  = std::min(tilt, (m.rot * glm::vec3(0.0f, 0.0f, 1.0f)).y);
        r.True("it is a hole", m.kind == 0);
    }
    r.Max("holes: furthest from where the shots were aimed", off, 0.45f, "m");
    r.Max("holes: furthest off the floor", above, 0.03f, "m");
    r.Min("holes: facing up, as the floor does (least)", tilt, 0.95f);
    r.Info("rounds that struck something else", static_cast<float>(elsewhere));

    // Room for MarkLayer::kKept; the nearest two dozen are asked for, nearest first.
    for (int i = 0; i < MarkLayer::kKept + 500; ++i) marks.AddBulletHole(spot + glm::vec3(0.02f * static_cast<float>(i), 0.0f, 0.0f), kUp);
    r.Near("marks kept at most", static_cast<float>(marks.Kept().size()), static_cast<float>(MarkLayer::kKept), 0.0f);
    const glm::vec3   eye   = spot + glm::vec3(19.0f, 1.6f, 0.0f);
    std::vector<Mark> shown = marks.Nearest(sim.GetLevel(), eye, 24);
    r.Near("marks given to the renderer", static_cast<float>(shown.size()), 24.0f, 0.0f);
    bool  ordered = true;
    for (size_t i = 1; i < shown.size(); ++i) ordered = ordered && glm::distance(eye, shown[i].pos) >= glm::distance(eye, shown[i - 1].pos) - 1e-4f;
    r.True("... nearest the eye first", ordered);
    r.Max("... the nearest of them", shown.empty() ? 99.0f : glm::distance(eye, shown[0].pos), 1.7f, "m");
    r.Near("far from every mark: none given", static_cast<float>(marks.Nearest(Level{}, eye + glm::vec3(0.0f, 500.0f, 0.0f), 24).size()), 0.0f, 0.0f);
}

}  // namespace

std::vector<kit::Scenario> InteractionScenarios() {
    return {
        {"marks_from_shots", MarksFromShots},
        {"pick_by_crosshair", PickByCrosshair},
        {"shoot_up_close", ShootUpClose},
        {"shoot_precision", ShootPrecision},
        {"grenade_launcher", GrenadeLauncher},
        {"prop_gun", PropGun},
        {"god_mode", GodMode},
        {"endless_ammo", EndlessAmmo},
        {"pickup_heights", PickupHeights},
        {"pickup_kinds", PickupKinds},
        {"carry_crate", CarryCrate},
        {"weapons", WeaponsPickup},
        {"shoot_pistol_standing", [](Simulation& s, Report& r) { Shoot(s, r, WeaponKind::Pistol, 0); }},
        {"shoot_pistol_strafing", [](Simulation& s, Report& r) { Shoot(s, r, WeaponKind::Pistol, 1); }},
        {"shoot_pistol_crouched_with_can", [](Simulation& s, Report& r) { Shoot(s, r, WeaponKind::Pistol, 2); }},
        {"shoot_rifle_standing", [](Simulation& s, Report& r) { Shoot(s, r, WeaponKind::Rifle, 0); }},
        {"shoot_rifle_strafing", [](Simulation& s, Report& r) { Shoot(s, r, WeaponKind::Rifle, 1); }},
        {"shoot_rifle_crouched_with_can", [](Simulation& s, Report& r) { Shoot(s, r, WeaponKind::Rifle, 2); }},
        {"kill_shot_ragdoll", KillShot},
        {"throw_ball", ThrowBall},
        {"knock_down_and_get_up", KnockDown},
        {"player_ragdoll", PlayerRagdoll},
        {"bystanders", Bystanders},
    };
}
