// CharacterSlope.cpp - walking and running up and down a ramp. The pack's ramp clips (a walk and a
// run each way, made on some 30 degrees) are laid over whatever gait plays: what they do that the
// level walk or run of the same take does not, at the same point of the step, so the lean into the
// hill, the knees and the arms come with the gait the matching or the blend picked. As much of it as
// the ground is steep, and only going ahead (a body backing or side-stepping up a ramp keeps its own).
#include "character/Character.h"

namespace loco {

namespace {

// Where in a looping gait clip the shared phase falls (0: the left foot plants).
float SlopeGaitTime(const Clip& c, float phase, int stride) {
    if (c.strideTime <= 0.0f) return 0.0f;
    const float cycles = c.duration / c.strideTime;
    const int   n      = std::max(1, static_cast<int>(std::lround(cycles)));
    const int   k      = ((stride % n) + n) % n;
    return (c.phaseOffset + (phase + static_cast<float>(k)) / cycles) * c.duration;
}

}  // namespace

void Character::BuildSlopeClips() {
    static const char* const kUp[2]   = {"slope_walk_up", "slope_run_up"};
    static const char* const kDown[2] = {"slope_walk_down", "slope_run_down"};
    static const char* const kRef[2]  = {"slope_walk_ref", "slope_run_ref"};
    for (int g = 0; g < 2; ++g) {
        // (A clip with no step found in it, or no climb, is no use: the phase cannot be put on it.)
        auto usable = [](const Clip* c) { return c && c->strideTime > 0.0f && std::abs(c->grade) > 0.05f ? c : nullptr; };
        slopeRef_[g]      = anims_->Get(kRef[g]);
        if (slopeRef_[g] && slopeRef_[g]->strideTime <= 0.0f) slopeRef_[g] = nullptr;
        slopeUp_[g]       = usable(anims_->Get(kUp[g]));
        slopeDown_[g]     = usable(anims_->Get(kDown[g]));
        slopeAngle_[g][0] = slopeUp_[g] ? std::atan(std::abs(slopeUp_[g]->grade)) : 0.0f;
        slopeAngle_[g][1] = slopeDown_[g] ? std::atan(std::abs(slopeDown_[g]->grade)) : 0.0f;
    }
}

void Character::ApplySlope(Pose& out) {
    debug_.slopeWeight = 0.0f;
    if (!tuning.slopeClips) return;
    const float speed = glm::length(gaitVel_);
    if (speed < 0.3f) return;
    // Going ahead (the free gait always does; aiming, the share of the way that is ahead of the body).
    const float ahead = Saturate(gaitVel_.y / speed);
    const int   way   = slopeGrade_ >= 0.0f ? 0 : 1;  // up, down
    const float steep = std::atan(std::abs(slopeGrade_));
    // Set off, upright, going ahead; nothing under 3 degrees (rough ground tilts as much).
    const float w = Saturate((speed - 0.3f) / 0.5f) * (1.0f - crouchAlpha_) * ahead * ahead;
    if (w <= 0.0f || steep < Radians(3.0f)) return;
    // Walk to run by the speed, as the gaits are placed.
    const float run   = Saturate((speed - tuning.walkSpeed) / std::max(tuning.jogSpeed - tuning.walkSpeed, 0.1f));
    const auto& m     = sk_->Map();
    float       total = 0.0f;
    // The trunk, the neck and the arms only: the legs are the gait's, put on the ground by the feet's
    // IK (laid over from the slope clip as well, they bent where the IK wanted them straight and the
    // feet were 0.2 m off the ramp). The pelvis' own tilt goes to the trunk, above it.
    thread_local std::vector<int> upper;
    upper = UpperBones();
    for (int g = 0; g < 2; ++g) {
        const Clip* clip = way == 0 ? slopeUp_[g] : slopeDown_[g];
        const Clip* ref  = slopeRef_[g];
        if (!clip || !ref) continue;
        const float made = slopeAngle_[g][way];
        const float wg   = w * (g == 0 ? 1.0f - run : run) * Saturate((steep - Radians(3.0f)) / std::max(made - Radians(3.0f), Radians(5.0f)));
        if (wg <= 1e-3f) continue;
        clip->Sample(SlopeGaitTime(*clip, phase_, stride_), slopeA_, *sk_);
        ref->Sample(SlopeGaitTime(*ref, phase_, stride_), slopeB_, *sk_);
        ComputeGlobals(*sk_, slopeA_, slopeGa_);
        ComputeGlobals(*sk_, slopeB_, slopeGb_);
        for (int b : upper) {
            const glm::quat delta = glm::normalize(slopeA_.local[b].rot * glm::conjugate(slopeB_.local[b].rot));
            out.local[b].rot      = glm::normalize(NLerp(kQuatIdentity, delta, wg) * out.local[b].rot);
        }
        // How much further ahead the slope clip tips its pelvis than the level one (about the body's
        // left-right axis), given to the trunk from its lowest joint.
        auto pitch = [&](const std::vector<Xform>& gl) {
            const glm::vec3 up = gl[static_cast<size_t>(m.hips)].rot * (glm::conjugate((*sk_)[m.hips].bindGlobal.rot) * kUp);
            return std::atan2(up.z, up.y);
        };
        if (!m.spineChain.empty()) {
            ComputeGlobals(*sk_, out, slopeGo_);
            RotateGlobal(*sk_, out, slopeGo_, m.spineChain.front(), glm::angleAxis((pitch(slopeGa_) - pitch(slopeGb_)) * wg, glm::vec3(1.0f, 0.0f, 0.0f)));
        }
        total += wg;
    }
    debug_.slopeWeight = total;
}

}  // namespace loco
