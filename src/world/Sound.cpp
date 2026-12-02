#include "world/Sound.h"

#include <algorithm>
#include <cmath>

#include "sim/Simulation.h"

namespace loco {

namespace {

// Which recordings, how loud a thing it is (m at full level), its level, how much its pitch varies.
// (The folders are filled by scripts/sounds.ps1 from the packs the recordings came in: which file
// went where, and why those, is said there and in the README.)
const CueInfo kInfo[static_cast<int>(Cue::Count)] = {
    {"step_walk", 1.6f, 0.50f, 0.05f},      // StepWalk
    {"step_run", 2.0f, 0.62f, 0.05f},       // StepRun
    {"step_strafe", 1.6f, 0.50f, 0.05f},    // StepStrafe
    {"step_back", 1.6f, 0.48f, 0.05f},      // StepBack
    {"step_run_back", 2.0f, 0.58f, 0.05f},  // StepRunBack
    {"scuff", 1.5f, 0.40f, 0.08f},          // Scuff
    {"pivot", 1.5f, 0.40f, 0.08f},          // Pivot
    {"jump", 1.8f, 0.55f, 0.05f},           // Jump
    {"land", 2.4f, 0.75f, 0.05f},           // Land
    {"hand", 1.5f, 0.50f, 0.06f},           // HandPlant
    {"body_fall", 2.6f, 0.80f, 0.06f},      // BodyFall
    {"cloth", 1.0f, 0.22f, 0.08f},          // Cloth
    {"shot_pistol", 26.0f, 1.00f, 0.03f},   // ShotPistol
    {"shot_rifle", 34.0f, 1.00f, 0.03f},    // ShotRifle
    {"shot_shotgun", 34.0f, 1.00f, 0.03f},  // ShotShotgun
    {"tail_pistol", 30.0f, 0.55f, 0.03f},   // TailPistol
    {"tail_rifle", 40.0f, 0.60f, 0.03f},    // TailRifle
    {"tail_shotgun", 40.0f, 0.60f, 0.03f},  // TailShotgun
    {"tail_far", 90.0f, 0.70f, 0.04f},      // TailFar
    {"mech_pistol", 1.5f, 0.35f, 0.04f},    // MechPistol
    {"mech_rifle", 1.5f, 0.35f, 0.04f},     // MechRifle
    {"mech_shotgun", 1.5f, 0.40f, 0.04f},   // MechShotgun
    {"launcher", 14.0f, 0.90f, 0.03f},      // LauncherThump
    {"dry_fire", 1.5f, 0.55f, 0.03f},       // DryFire
    {"clip_out", 1.5f, 0.55f, 0.03f},       // ClipOut
    {"clip_in", 1.5f, 0.60f, 0.03f},        // ClipIn
    {"slide", 1.5f, 0.60f, 0.03f},          // SlideRack
    {"draw", 1.3f, 0.35f, 0.06f},           // Draw
    {"impact_wall", 5.0f, 0.75f, 0.08f},    // ImpactWall
    {"impact_debris", 3.0f, 0.45f, 0.10f},  // ImpactDebris
    {"impact_glass", 6.0f, 0.80f, 0.06f},   // ImpactGlass
    {"glass_debris", 4.0f, 0.55f, 0.08f},   // GlassDebris
    {"impact_body", 3.5f, 0.70f, 0.08f},    // ImpactBody
    {"impact_head", 3.5f, 0.70f, 0.06f},    // ImpactHead
    {"impact_thud", 4.0f, 0.70f, 0.10f},    // ImpactThud
    {"whiz", 2.0f, 0.85f, 0.08f},           // Whiz
    {"whiz_far", 3.0f, 0.55f, 0.08f},       // WhizFar
    {"boom", 70.0f, 1.00f, 0.04f},          // Boom
    {"blast_noise", 60.0f, 0.85f, 0.04f},   // BlastNoise
    {"blast_body", 60.0f, 0.75f, 0.04f},    // BlastBody
    {"blast_far", 160.0f, 0.90f, 0.05f},    // BlastFar
    {"shrapnel", 5.0f, 0.45f, 0.12f},       // Shrapnel
    {"grenade_bounce", 4.0f, 0.60f, 0.06f}, // GrenadeBounce
    {"", 18.0f, 1.00f, 0.08f},              // CarCrash (made)
};

}  // namespace

const CueInfo& Info(Cue cue) { return kInfo[static_cast<int>(cue)]; }

Heard Hear(float dist, float ref) {
    Heard h;
    dist = std::max(dist, 0.0f);
    // Full within its own distance, then as one over the distance; and gone altogether a long way
    // out (thirty times that distance), so that nothing is played that nobody could hear.
    h.gain = dist <= ref ? 1.0f : ref / dist;
    const float out = ref * 30.0f;
    h.gain *= Saturate((out - dist) / (out * 0.3f));
    // The air takes the top of it: nothing lost near, a dull thump by a few hundred metres.
    h.cutoff = dist < 6.0f ? 0.0f : std::clamp(20000.0f / (1.0f + (dist - 6.0f) / 28.0f), 700.0f, 20000.0f);
    h.delay  = dist / 343.0f;
    return h;
}

float SoundDirector::Rand() {
    seed_ ^= seed_ << 13;
    seed_ ^= seed_ >> 17;
    seed_ ^= seed_ << 5;
    return static_cast<float>(seed_ & 0xffffffu) / 16777216.0f;
}

void SoundDirector::Reset() {
    bodies_.clear();
    crashSeen_.clear();
    tick_ = 0;
    steps = shots = impacts = whizzes = blasts = landings = falls = handling = 0;
}

void SoundDirector::Step(Simulation& sim, const glm::vec3& ear, float dt, std::vector<Sound>& out, std::vector<EngineSound>* engines) {
    ++tick_;
    const auto& people = sim.Characters();
    if (bodies_.size() != people.size()) bodies_.assign(people.size(), Body{});
    auto say = [&](Cue cue, const glm::vec3& at, float gain, int who, float pitch = 1.0f, float delay = 0.0f) {
        // (Nothing nobody could hear.)
        if (Hear(glm::distance(at, ear), Info(cue).ref).gain * gain < 0.004f) return;
        out.push_back({cue, at, gain, pitch, delay, who});
    };

    // ---- feet, hands, bodies --------------------------------------------------------------------
    for (size_t i = 0; i < people.size(); ++i) {
        const Character& c = *people[i];
        Body&            b = bodies_[i];
        const int        who = static_cast<int>(i);
        const BodyState  state = c.State();
        const glm::vec3  feet  = c.Position();
        const glm::vec3  vel   = Flatten(c.Velocity());
        const float      speed = glm::length(vel);
        b.since[0] += dt, b.since[1] += dt;
        b.scuffIn -= dt;
        if (state == BodyState::Locomotion || state == BodyState::Land) {
            // A foot coming down.
            const auto& db = c.Debug();
            for (int s = 0; s < 2; ++s) {
                const bool on = db.contact[s] > (b.down[s] ? 0.35f : 0.65f);
                if (on && !b.down[s] && b.since[s] > 0.16f && speed > 0.35f && state == BodyState::Locomotion) {
                    const float along = glm::dot(vel, c.Forward()) / std::max(speed, 0.01f);
                    const bool  fast  = speed > 3.6f;
                    Cue         cue   = fast ? Cue::StepRun : Cue::StepWalk;
                    if (along < -0.35f) cue = fast ? Cue::StepRunBack : Cue::StepBack;
                    else if (std::abs(along) < 0.6f) cue = Cue::StepStrafe;
                    const float level = std::clamp(0.42f + 0.11f * speed, 0.3f, 1.0f) * (c.Crouched() ? 0.55f : 1.0f);
                    say(cue, feet, level, who);
                    if (speed > 1.2f) say(Cue::Cloth, feet + kUp * 1.0f, 0.5f + 0.1f * speed, who);
                    b.since[s] = 0.0f;
                    ++steps;
                }
                b.down[s] = on;
            }
            // A hard stop, or a turn on the spot at speed: the shoe scrapes.
            if (state == BodyState::Locomotion && b.scuffIn <= 0.0f) {
                if (b.speedWas > 3.2f && speed < b.speedWas - 2.2f * std::max(dt * 6.0f, 0.1f)) say(Cue::Scuff, feet, Saturate(b.speedWas / 6.0f), who), b.scuffIn = 0.6f;
                else if (speed > 2.5f && std::abs(WrapAngle(YawOf(vel) - b.yawWas)) > 1.1f) say(Cue::Pivot, feet, 0.8f, who), b.scuffIn = 0.6f;
            }
        }
        if (speed > 0.5f && tick_ % 12 == 0) b.yawWas = YawOf(vel);
        if (tick_ % 12 == 0) b.speedWas = speed;
        // Off the ground, and back on it.
        const BodyState was = static_cast<BodyState>(b.state);
        if (state == BodyState::JumpStart && was != BodyState::JumpStart) say(Cue::Jump, feet, 0.9f, who);
        if (state == BodyState::Air) b.fallSpeed = std::max(b.fallSpeed, -c.Velocity().y);
        if (was == BodyState::Air && (state == BodyState::Land || state == BodyState::Locomotion)) {
            say(Cue::Land, feet, std::clamp(0.35f + b.fallSpeed / 9.0f, 0.4f, 1.3f), who);
            ++landings;
        }
        if (state != BodyState::Air) b.fallSpeed = 0.0f;
        // Hands on a ledge.
        const bool climbing = c.Traversal().active;
        if (climbing && !b.climbing) say(Cue::HandPlant, feet + kUp * 1.2f + c.Forward() * 0.4f, 0.9f, who);
        b.climbing = climbing;
        // Down: the body meets the ground.
        if (state == BodyState::Ragdoll || state == BodyState::Dead) {
            if (was != BodyState::Ragdoll && was != BodyState::Dead) b.landed = false;
            if (!b.landed) {
                const glm::vec3 hips = c.GetRagdoll().BoneWorld(Ragdoll::Pelvis).pos;
                RayHit          hit;
                if (sim.Physics().Raycast(hips, hips - kUp * 0.42f, hit, Layer::Static | Layer::Vehicle | Layer::Prop)) {
                    b.landed = true;
                    say(Cue::BodyFall, hips, 1.0f, who);
                    ++falls;
                }
            }
        } else {
            b.landed = true;
        }
        b.state = static_cast<int>(state);

        // ---- the weapon in its hands: handled ----------------------------------------------------
        const glm::vec3 hands = c.ChestWorld() + c.Forward() * 0.35f;
        if (c.Drawing() && !b.drawing) say(Cue::Draw, hands, 1.0f, who), ++handling;
        b.drawing = c.Drawing();
        if (c.DryFiring() && !b.dry) say(Cue::DryFire, hands, 1.0f, who), ++handling;
        b.dry = c.DryFiring();
        const bool reloading = c.Reloading();
        if (reloading) {
            if (c.ReloadOut() && !b.out) say(Cue::ClipOut, hands, 1.0f, who), ++handling;
            if (c.ReloadIn() && !b.in) say(Cue::ClipIn, hands, 1.0f, who), ++handling;
            if (c.ReloadLocked() && !b.locked) say(Cue::SlideRack, hands, 1.0f, who), ++handling;
            b.out = c.ReloadOut(), b.in = c.ReloadIn(), b.locked = c.ReloadLocked();
        } else {
            b.out = b.in = b.locked = false;
        }
        b.reloading = reloading;
    }

    // ---- what happened this step ------------------------------------------------------------------
    for (const SimEvent& e : sim.Events()) {
        switch (e.type) {
            case SimEvent::Shot: {
                // (A load of shot is one bang, however many pellets.)
                const int who = e.character;
                if (who >= 0 && who < static_cast<int>(bodies_.size())) {
                    if (bodies_[static_cast<size_t>(who)].shotTick == tick_) break;
                    bodies_[static_cast<size_t>(who)].shotTick = tick_;
                }
                WeaponModel model = WeaponModel::Rifle;
                if (const Character* c = who >= 0 ? sim.GetCharacter(who) : nullptr) {
                    const int prop = c->WeaponProp(c->Equipped());
                    if (prop >= 0) model = sim.Props()[static_cast<size_t>(prop)].def.weapon.model;
                }
                const float dist = glm::distance(e.a, ear);
                Cue         shot = Cue::ShotRifle, tail = Cue::TailRifle, mech = Cue::MechRifle;
                float       pitch = 1.0f;
                switch (model) {
                    case WeaponModel::Pistol: shot = Cue::ShotPistol, tail = Cue::TailPistol, mech = Cue::MechPistol; break;
                    case WeaponModel::HeavyPistol: shot = Cue::ShotPistol, tail = Cue::TailPistol, mech = Cue::MechPistol, pitch = 0.88f; break;
                    case WeaponModel::MachinePistol: shot = Cue::ShotPistol, tail = Cue::TailPistol, mech = Cue::MechPistol, pitch = 1.07f; break;
                    case WeaponModel::Smg: pitch = 1.14f; break;
                    case WeaponModel::Marksman: pitch = 0.86f; break;
                    case WeaponModel::Shotgun: shot = Cue::ShotShotgun, tail = Cue::TailShotgun, mech = Cue::MechShotgun; break;
                    default: break;
                }
                if (model == WeaponModel::GrenadeLauncher) {
                    say(Cue::LauncherThump, e.a, 1.0f, who);
                    say(Cue::MechShotgun, e.a, 0.8f, who, 1.0f, 0.12f);
                } else {
                    say(shot, e.a, 1.0f, who, pitch);
                    // (From far off the shot has no crack left: what is heard is its rumble.)
                    say(dist > 55.0f ? Cue::TailFar : tail, e.a, 1.0f, who, pitch);
                    say(mech, e.a, 1.0f, who, pitch, 0.03f);
                }
                ++shots;
                // A round that passes the listener close, fired by somebody else.
                if (who != 0) {
                    const glm::vec3 d   = e.b - e.a;
                    const float     len = glm::length(d);
                    if (len > 4.0f) {
                        const float t = glm::dot(ear - e.a, d) / (len * len);
                        if (t > 0.05f && t < 0.97f) {
                            const glm::vec3 at   = e.a + d * t;
                            const float     miss = glm::distance(at, ear);
                            if (miss < 3.0f) say(Cue::Whiz, at, 1.0f - 0.2f * miss, -1), ++whizzes;
                            else if (miss < 9.0f) say(Cue::WhizFar, at, 1.0f - 0.07f * miss, -1), ++whizzes;
                        }
                    }
                }
                break;
            }
            case SimEvent::Impact: {
                const auto kind = static_cast<BodyKind>(static_cast<int>(e.value + 0.5f));
                if (kind == BodyKind::Character || kind == BodyKind::RagdollBone) break;  // (the Hit says it)
                if (kind == BodyKind::Vehicle || kind == BodyKind::VehiclePart || kind == BodyKind::Debris) {
                    say(Cue::ImpactThud, e.a, 1.0f, -1, 1.25f);
                    if (Rand() < 0.35f) say(Cue::GlassDebris, e.a, 0.7f, -1, 1.0f, 0.05f);
                } else if (kind == BodyKind::Prop) {
                    say(Cue::ImpactThud, e.a, 0.9f, -1);
                } else {
                    say(Cue::ImpactWall, e.a, 1.0f, -1);
                    if (Rand() < 0.6f) say(Cue::ImpactDebris, e.a, 0.9f, -1, 1.0f, 0.06f);
                }
                ++impacts;
                break;
            }
            case SimEvent::Hit: {
                const Character* victim = e.character >= 0 ? sim.GetCharacter(e.character) : nullptr;
                const bool       head   = victim && glm::distance(e.a, victim->HeadWorld()) < 0.2f;
                say(head ? Cue::ImpactHead : Cue::ImpactBody, e.a, 1.0f, e.character);
                ++impacts;
                break;
            }
            case SimEvent::Thump: say(Cue::ImpactThud, e.a, std::clamp(e.value / 25.0f, 0.3f, 1.2f), e.character); break;
            case SimEvent::Bounce: say(Cue::GrenadeBounce, e.a, std::clamp(e.value / 12.0f, 0.4f, 1.0f), -1); break;
            case SimEvent::Crash: {
                const Car* car = sim.GetCar(e.character);
                if (car) say(Cue::CarCrash, car->vehicle.Origin().pos + kUp * 0.6f, std::clamp(e.value / 9.0f, 0.15f, 1.3f), -1);
                break;
            }
            case SimEvent::Explosion: {
                const float dist = glm::distance(e.a, ear);
                if (dist < 80.0f) {
                    say(Cue::Boom, e.a, 1.0f, -1);
                    say(Cue::BlastNoise, e.a, 1.0f, -1);
                    say(Cue::BlastBody, e.a, 1.0f, -1, 1.0f, 0.02f);
                    // Bits of it, a moment after, about the place.
                    for (int k = 0; k < 3; ++k) say(Cue::Shrapnel, e.a + glm::vec3(Rand() - 0.5f, 0.2f, Rand() - 0.5f) * 8.0f, 0.8f, -1, 1.0f, 0.15f + 0.35f * Rand());
                } else {
                    say(Cue::BlastFar, e.a, 1.0f, -1);
                }
                ++blasts;
                break;
            }
        }
    }

    // ---- engines and tyres ------------------------------------------------------------------------
    if (engines) {
        for (int k = 0; k < sim.CarCount(); ++k) {
            const Car* car = sim.GetCar(k);
            if (!car) continue;
            EngineSound      s;
            const auto&      t = car->vehicle.Telemetry();
            s.car      = k;
            s.pos      = car->vehicle.Origin().pos + kUp * 0.5f;
            s.rpm      = t.rpm;
            s.throttle = t.throttle;
            s.speed    = std::abs(t.speed);
            s.on       = car->vehicle.EngineOn() && car->occupant[0] >= 0;
            float slide = 0.0f;
            for (int w = 0; w < 4; ++w) {
                const WheelState& wheel = car->vehicle.Wheel(w);
                if (!wheel.grounded) continue;
                slide = std::max(slide, std::max(Saturate((std::abs(wheel.slipAngle) - 0.14f) / 0.25f), Saturate((std::abs(wheel.slipRatio) - 0.25f) / 0.5f)));
            }
            s.skid = slide * Saturate((glm::length(car->vehicle.Velocity()) - 2.0f) / 5.0f);
            engines->push_back(s);
        }
    }
}

}  // namespace loco
