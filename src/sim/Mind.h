#pragma once
/**
 * Mind - Who someone is, how they are just now, and what is happening to them.
 *
 * Three things, kept apart:
 *
 *   Persona   who it is, given when it is made and never changed: its nerve (what it takes to
 *             frighten it), its temper (what it takes to anger it, and what anger does to it), its
 *             discipline (whether it does what it was taught or what it feels) and its skill.
 *
 *   Mood      how it is just now: fear, anger, and the start a surprise gives. Each rises with what
 *             happens and ebbs with time. What the two together push it to is one number, the drive:
 *             towards the danger (fight) or away from it (flight).
 *
 *   Stimulus  what happens to it: a round past its head, a round in it, a colleague down, a blast,
 *             a grenade at its feet, a weapon pointed at it, someone running at it, a car coming
 *             at it, being found where it thought itself hidden.
 *
 * The same thing happening to two people is not the same thing: Feel() is where a stimulus becomes
 * a change of mood, by who it happens to. A weapon pointed at a timid rookie frightens it; pointed
 * at a hot-tempered veteran, it angers it. What they then do about it is for whoever runs them
 * (sim/Police.cpp, and the people in the street in Simulation.cpp): this file holds no behaviour,
 * only the person.
 *
 * And the eyes for the things nobody tells them of (percept::): whether a weapon is on them,
 * whether someone is running at them, whether a car is about to be where they stand.
 */

#include "core/Math.h"

namespace loco {

class Character;
class PhysicsWorld;
class Car;

struct Persona {
    float nerve      = 0.5f;  // 0 timid .. 1 bold
    float temper     = 0.5f;  // 0 cool .. 1 hot
    float discipline = 0.5f;  // 0 does what it feels .. 1 does what it was taught
    float skill      = 0.5f;  // 0 a poor shot .. 1 a marksman
    // The name for the mix, for whoever reads it over its head.
    enum class Kind { Steady, Rookie, Veteran, Hothead, Cautious };
    Kind        Read() const;
    static const char* Name(Kind k);
    // From four numbers between nought and one (no two alike).
    static Persona From(float a, float b, float c, float d);
};

enum class Stimulus { None, NearMiss, Hit, AllyDown, Blast, Grenade, AimedAt, Charged, CarComing, Discovered, Missing, Count };
const char* Name(Stimulus s);

struct Mood {
    float fear    = 0.0f;  // 0 calm .. 1 beside itself
    float anger   = 0.0f;  // 0 cool .. 1 in a rage
    float startle = 0.0f;  // 1 at the moment of a surprise, gone in a second
    enum class Kind { Calm, Wary, Afraid, Panicked, Irritated, Angry, Furious, Startled };
    Kind        Read() const;
    static const char* Name(Kind k);
};

// What a stimulus of that strength does to the mood of that person. `strength`: 1 for a thing that
// happens once (a round past the head); for one that lasts (a weapon held on it), by the second.
void Feel(const Persona& who, Mood& how, Stimulus what, float strength = 1.0f);
// Time passing: fear towards what the moment warrants (`rest`), faster when `sheltered`; anger
// towards what its temper keeps simmering; the start of a surprise gone in a second.
void Settle(const Persona& who, Mood& how, float rest, bool sheltered, float dt);
// -1 away from the danger .. +1 at it: what anger adds (more, the hotter the temper), less the fear.
float Drive(const Persona& who, const Mood& how);
// How long before it does anything about a surprise, s: the drilled at once, the rest after a moment.
float Reaction(const Persona& who, const Mood& how);

namespace percept {

// A weapon up and on this body: 0 no .. 1 dead on. `eye`, `dir`: where the one with the weapon
// looks from and along. On it: the line passes within a body's width or so of its chest, with
// nothing solid between.
float AimedAt(const Character& armed, const glm::vec3& eye, const glm::vec3& dir, const Character& who, const PhysicsWorld& world);
// Someone on foot coming at it: how fast they close (m/s), heading for it and within `within` m; else 0.
float Charged(const Character& runner, const Character& who, float within = 16.0f);
// A car that will be where it stands if neither changes its mind: seconds until (`in`), and the
// way out of its path (`aside`, a unit vector on the ground). False: none within `horizon` s.
bool CarComing(const Car& car, const glm::vec3& at, const PhysicsWorld& world, float horizon, float& in, glm::vec3& aside);

}  // namespace percept

}  // namespace loco
