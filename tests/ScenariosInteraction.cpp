// Scenarios for hands and physics: picking up, carrying, throwing, shooting (standing, moving,
// crouched, with an object in the other hand), ragdolls and how bystanders react.
#include "TestKit.h"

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
        hits += CountEvents(sim, SimEvent::Hit, 1);
        npcPoseSpeed = std::max(npcPoseSpeed, npc.Metrics().poseSpeed);
        if (downAfter == 0 && npc.State() == BodyState::Ragdoll && !npc.Staggering()) downAfter = std::max(hits, 1);
    });
    int shots = static_cast<int>(p.ShotsFired()) - shots0;
    r.Min("shots fired", static_cast<float>(shots), automatic ? 12.0f : 6.0f);
    r.Min("hit ratio", shots > 0 ? static_cast<float>(hits) / shots : 0.0f, mode == 0 ? 0.9f : 0.6f);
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

}  // namespace

std::vector<kit::Scenario> InteractionScenarios() {
    return {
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
