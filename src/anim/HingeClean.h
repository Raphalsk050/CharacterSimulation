#pragma once
/**
 * HingeClean - elbows and knees that fold like hinges.
 *
 * An elbow has one axis: the forearm folds in the plane the upper arm's own roll puts it in, and
 * turning that plane is the shoulder's work. Many hand-keyed clips do not respect this (the rig
 * lets the forearm bone bend any way, so the animator bends it sideways instead of rolling the
 * upper arm). The pose looks the same, but a physical body with a real elbow cannot take it: its
 * joint is either a loose ball (and flops sideways as a ragdoll) or it fights the clip.
 *
 * CleanHinges rewrites a clip so that no bone moves in space, but the fold of each elbow and knee
 * lies exactly on the limb's hinge axis: the upper bone is rolled about its own length until its
 * hinge axis meets the plane of the bend, the lower bone likewise, and the hand or foot keeps the
 * orientation it had. The hinge axes are measured (MeasureHinges) on the clips that were made for
 * this skeleton.
 */

#include <vector>

#include "anim/Clip.h"
#include "anim/Skeleton.h"

namespace loco {

struct HingeAxes {
    // [0 arm, 1 leg][side]: the fold axis in the upper bone's frame and in the lower bone's frame.
    glm::vec3 upper[2][2]{}, lower[2][2]{};
    int       samples[2][2]{};
    bool      valid[2][2]{};
};

HingeAxes MeasureHinges(const Skeleton& sk, const std::vector<const Clip*>& clips);

// Returns the largest roll (rad) it gave an upper arm or thigh.
float CleanHinges(Clip& clip, const Skeleton& sk, const HingeAxes& axes);

// The same for one limb (kind 0 arm, 1 leg) of one pose, e.g. after an IK solve: local rotations
// of the upper, lower and end bone are rewritten, nothing moves. The caller updates the globals.
void CleanHingePose(Pose& pose, const Skeleton& sk, const HingeAxes& axes, int kind, int side);

}  // namespace loco
