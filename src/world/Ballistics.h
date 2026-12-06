#pragma once
// Ballistics - What a round does to what it meets. A thin or soft thing (glass, a board, sheet
// metal, a car's side) lets it through: it loses energy on the way, as much as the matter it
// crosses takes for each millimetre of its way through, and comes out turned a little. A thick or
// hard thing stops it; one met too flat it skips off. The simulation asks (Simulation::Fire) and
// acts on the answer: holes on both sides, and the round going on to what is behind.

#include <cstdint>

#include "core/Math.h"
#include "world/Level.h"

namespace loco {

enum class Matter { Hard, Glass, Wood, Steel, Soft };

struct MatterInfo {
    const char* name;
    float       joulesPerMm;  // J a round loses for each mm of its way through it
    float       grazeDeg;     // met flatter than this (degrees off the surface), it skips off
    float       turnDeg;      // how far it is turned on the way out, at most, before the loss adds to it
    float       bend;         // how far it is drawn towards the surface's normal as it goes in (glass bends it most)
};
const MatterInfo& InfoOf(Matter m);

// The matter of a level box: glass, wood (and its grain finish), metal, cloth; anything else hard.
Matter MatterOf(const LevelBox& box);
// The matter of a breakable panel.
Matter MatterOf(PanelKind kind);
// J a round of this weapon carries out of the muzzle (each pellet of a shotgun's load).
float MuzzleEnergy(const WeaponDef& weapon);

// Where a line from `origin` along `dir` (unit) comes out of an oriented box, the outward normal of
// that face, and how much of the line lies inside the box (`through`, m; from where it went in, or
// from `origin` if that is inside). False if the line does not cross it. (Worked out here rather
// than from where the physics' ray met the box: that is only good to a few millimetres, and a
// board is 25 thick.)
bool ExitBox(const glm::vec3& center, const glm::quat& rot, const glm::vec3& half, const glm::vec3& origin, const glm::vec3& dir, glm::vec3& exit, glm::vec3& exitNormal,
             float* through = nullptr);

// m of steel a car's side puts in a round's way: the outer skin, the inner one, the window's works.
constexpr float kCarSkin = 0.0024f;
// A round left with less than this (J) after what it crossed stays in it.
constexpr float kSpentBelow = 25.0f;

struct Crossing {
    enum Result { Through, Stopped, Glanced } result = Stopped;
    float     path  = 0.0f;  // m of it on the round's way
    float     spent = 0.0f;  // J it took
    float     left  = 0.0f;  // J the round has after it (0 unless Through)
    glm::vec3 dir{0.0f};     // the round's way out
};
// A round with `energy` J going `dir` meets matter whose surface faces `normal` (towards where the
// round comes from), with `path` m of it on the round's line. `seed`: the same seed, the same turn.
Crossing Cross(Matter matter, const glm::vec3& normal, const glm::vec3& dir, float path, float energy, uint32_t seed);
// A round's damage and push after crossing things: by the share of its energy it still has.
float EnergyShare(float left, float muzzle);

}  // namespace loco
