#include "sim/Mind.h"

#include <algorithm>
#include <cmath>

#include "character/Character.h"
#include "core/Math.h"
#include "physics/PhysicsWorld.h"
#include "vehicle/Car.h"

namespace loco {

Persona Persona::From(float a, float b, float c, float d) {
    Persona p;
    p.nerve      = 0.2f + 0.7f * a;
    p.skill      = 0.3f + 0.6f * b;
    p.temper     = 0.15f + 0.75f * c;
    p.discipline = 0.2f + 0.7f * d;
    return p;
}

Persona::Kind Persona::Read() const {
    if (temper > 0.62f && discipline < 0.55f) return Kind::Hothead;
    if (nerve > 0.6f && discipline > 0.6f) return Kind::Veteran;
    if (nerve < 0.42f && discipline < 0.5f) return Kind::Rookie;
    if (nerve < 0.45f) return Kind::Cautious;
    return Kind::Steady;
}

const char* Persona::Name(Kind k) {
    switch (k) {
        case Kind::Steady: return "steady";
        case Kind::Rookie: return "rookie";
        case Kind::Veteran: return "veteran";
        case Kind::Hothead: return "hothead";
        case Kind::Cautious: return "cautious";
    }
    return "?";
}

const char* Name(Stimulus s) {
    switch (s) {
        case Stimulus::None: return "nothing";
        case Stimulus::NearMiss: return "a round past it";
        case Stimulus::Hit: return "hit";
        case Stimulus::AllyDown: return "a colleague down";
        case Stimulus::Blast: return "a blast";
        case Stimulus::Grenade: return "a grenade";
        case Stimulus::AimedAt: return "a weapon on it";
        case Stimulus::Charged: return "run at";
        case Stimulus::CarComing: return "a car coming";
        case Stimulus::Discovered: return "found";
        case Stimulus::Missing: return "missing its shots";
        case Stimulus::Count: break;
    }
    return "?";
}

Mood::Kind Mood::Read() const {
    if (startle > 0.5f) return Kind::Startled;
    // (Whichever of the two has it: someone afraid and angry at once is the one that is more.)
    if (fear >= anger) {
        if (fear > 0.72f) return Kind::Panicked;
        if (fear > 0.42f) return Kind::Afraid;
        if (fear > 0.18f) return Kind::Wary;
        return Kind::Calm;
    }
    if (anger > 0.72f) return Kind::Furious;
    if (anger > 0.42f) return Kind::Angry;
    if (anger > 0.18f) return Kind::Irritated;
    return Kind::Calm;
}

const char* Mood::Name(Kind k) {
    switch (k) {
        case Kind::Calm: return "calm";
        case Kind::Wary: return "wary";
        case Kind::Afraid: return "afraid";
        case Kind::Panicked: return "panicked";
        case Kind::Irritated: return "irritated";
        case Kind::Angry: return "angry";
        case Kind::Furious: return "furious";
        case Kind::Startled: return "startled";
    }
    return "?";
}

void Feel(const Persona& who, Mood& how, Stimulus what, float strength) {
    // What each is worth to someone of middling nerve and temper: fear, anger, start.
    float fear = 0.0f, anger = 0.0f, start = 0.0f;
    switch (what) {
        case Stimulus::NearMiss: fear = 0.16f, anger = 0.10f, start = 0.15f; break;
        case Stimulus::Hit: fear = 0.20f, anger = 0.24f, start = 0.30f; break;
        case Stimulus::AllyDown: fear = 0.24f, anger = 0.30f; break;
        case Stimulus::Blast: fear = 0.45f, anger = 0.05f, start = 0.50f; break;
        case Stimulus::Grenade: fear = 0.28f, start = 0.40f; break;
        case Stimulus::AimedAt: fear = 0.30f, anger = 0.14f; break;   // (by the second)
        case Stimulus::Charged: fear = 0.24f, anger = 0.26f; break;   // (by the second)
        case Stimulus::CarComing: fear = 0.35f, anger = 0.30f, start = 0.60f; break;
        case Stimulus::Discovered: fear = 0.30f, anger = 0.05f, start = 1.00f; break;
        case Stimulus::Missing: anger = 0.05f; break;
        case Stimulus::None:
        case Stimulus::Count: return;
    }
    // By who it happens to: the bold are frightened less, the hot-tempered angered more, the
    // drilled startled less. And anger takes the edge off fear in the hot-tempered: what would
    // have frightened them a little more makes them a little angrier instead.
    how.fear    = std::clamp(how.fear + fear * strength * (1.25f - who.nerve) * (1.0f - 0.35f * who.temper * how.anger), 0.0f, 1.0f);
    how.anger   = std::clamp(how.anger + anger * strength * (0.35f + 1.1f * who.temper), 0.0f, 1.0f);
    how.startle = std::clamp(how.startle + start * strength * (1.2f - 0.6f * who.discipline), 0.0f, 1.0f);
}

void Settle(const Persona& who, Mood& how, float rest, bool sheltered, float dt) {
    how.fear += (rest - how.fear) * (1.0f - std::exp(-(sheltered ? 0.16f : 0.07f) * dt));
    // (Anger is slower to go than fear, and the hot-tempered never quite lose all of it.)
    how.anger += (0.06f * who.temper - how.anger) * (1.0f - std::exp(-(0.05f + 0.05f * (1.0f - who.temper)) * dt));
    how.startle *= std::exp(-dt / 0.35f);
    if (how.startle < 1e-3f) how.startle = 0.0f;
}

float Drive(const Persona& who, const Mood& how) { return std::clamp(how.anger * (0.4f + 0.8f * who.temper) + 0.25f * (who.nerve - 0.5f) - how.fear, -1.0f, 1.0f); }

float Reaction(const Persona& who, const Mood& how) { return 0.15f + 0.45f * (1.0f - who.discipline) + 0.2f * how.fear; }

namespace percept {

float AimedAt(const Character& armed, const glm::vec3& eye, const glm::vec3& dir, const Character& who, const PhysicsWorld& world) {
    if (!armed.Alive() || !armed.Aiming() || armed.Equipped() == WeaponKind::None || armed.InVehicle()) return 0.0f;
    const glm::vec3 chest = who.ChestWorld(), to = chest - eye;
    const float     along = glm::dot(to, dir);
    if (along < 0.5f || along > 60.0f) return 0.0f;
    // (Within a body's width of the line, a little more the further off: a hand's tremor is not a miss.)
    const float off = glm::length(to - dir * along), most = 0.55f + 0.035f * along;
    if (off > most) return 0.0f;
    RayHit hit;
    if (world.Raycast(eye, chest, hit, Layer::Static | Layer::Vehicle | Layer::Prop) && glm::distance(eye, hit.point) < glm::length(to) - 0.3f) return 0.0f;
    return 1.0f - 0.6f * off / most;
}

float Charged(const Character& runner, const Character& who, float within) {
    if (!runner.Alive() || runner.InVehicle() || runner.State() != BodyState::Locomotion) return 0.0f;
    const glm::vec3 to   = Flatten(who.Position() - runner.Position());
    const float     dist = glm::length(to);
    if (dist < 0.3f || dist > within) return 0.0f;
    const glm::vec3 vel     = Flatten(runner.Velocity());
    const float     closing = glm::dot(vel, to / dist);
    // (At it, not past it: the way they are going is within some twenty degrees of the way to it.)
    if (closing < 3.0f || closing < 0.93f * glm::length(vel)) return 0.0f;
    return closing;
}

bool CarComing(const Car& car, const glm::vec3& at, const PhysicsWorld& world, float horizon, float& in, glm::vec3& aside) {
    const glm::vec3 vel   = Flatten(car.vehicle.Velocity());
    const float     speed = glm::length(vel);
    if (speed < 3.0f) return false;
    const glm::vec3 way  = vel / speed, pos = car.vehicle.Origin().pos;
    const glm::vec3 to   = Flatten(at - pos);
    const float     half = 0.5f * (car.model->boundsMax.x - car.model->boundsMin.x), nose = car.model->boundsMax.z;
    const float     along = glm::dot(to, way) - nose;
    if (along < -1.0f) return false;  // (it has gone by)
    const float t = std::max(along, 0.0f) / speed;
    if (t > horizon) return false;
    const glm::vec3 left = glm::cross(kUp, way);
    const float     off  = glm::dot(to, left);
    if (std::abs(off) > half + 0.75f) return false;  // (it passes clear)
    // (Not one on the other side of a wall.)
    RayHit hit;
    if (world.Raycast(pos + kUp * 0.8f, at + kUp * 0.8f, hit, Layer::Static) && glm::distance(pos, hit.point) < glm::length(at - pos) - 0.5f) return false;
    in    = t;
    aside = left * (off >= 0.0f ? 1.0f : -1.0f);
    return true;
}

}  // namespace percept

}  // namespace loco
