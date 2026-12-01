#pragma once
/**
 * IK - Analytic solvers that edit a Pose in place and keep the globals array in sync.
 * All targets are in character space.
 */

#include <vector>

#include "anim/PoseOps.h"
#include "anim/Skeleton.h"

namespace loco {

struct TwoBoneResult {
    bool  reached = false;
    float stretch = 0.0f;  // target distance / chain length
};

// Places `end` at `target` by rotating `upper` and `mid`. The bend plane follows `poleDir`
// (a character-space direction the middle joint should point towards). `weight` blends between
// the incoming pose and the solved one. Optionally forces the end bone's global rotation.
TwoBoneResult SolveTwoBone(const Skeleton& sk, Pose& pose, std::vector<Xform>& globals, int upper, int mid, int end, const glm::vec3& target,
                           const glm::vec3& poleDir, float weight, const glm::quat* endRotation = nullptr, float maxStretch = 0.995f);

// Direction the middle joint currently points to, relative to the upper->end line. Using the
// animation's own bend direction as the pole keeps knees and elbows where the animator put them.
glm::vec3 CurrentPole(const std::vector<Xform>& globals, int upper, int mid, int end, const glm::vec3& fallback);
// The same for a limb that may be straight (a leg reaching down for a step). Where the middle
// joint lies off the line from end to end by a few centimetres, that says which way it bends;
// on a straight limb it says nothing (a tenth of a millimetre either side of the line, another
// way every tick), and the way the upper bone itself faces is used: its own front, as the bind
// pose has it (`front`, in the character's space there). Between the two, a blend.
glm::vec3 LimbPole(const Skeleton& sk, const std::vector<Xform>& globals, int upper, int mid, int end, const glm::vec3& front);

// Turns a chain (e.g. spine bones, or neck + head) so that `currentDir` ends up along
// `targetDir`. The rotation is spread over the chain with the given per-bone shares and clamped
// to `maxAngle` in total.
void AimChain(const Skeleton& sk, Pose& pose, std::vector<Xform>& globals, const std::vector<int>& chain, const std::vector<float>& shares,
              const glm::vec3& currentDir, const glm::vec3& targetDir, float weight, float maxAngle);

}  // namespace loco
