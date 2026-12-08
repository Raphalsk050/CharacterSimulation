#pragma once
/**
 * Clip - A baked animation clip, resampled at a fixed rate onto one Skeleton.
 *
 * What baking gives us:
 *   - O(1) sampling (no key search, no string lookups).
 *   - Root motion split from the pose: `motion` is the trajectory of the character on the
 *     ground (position XZ + yaw), and the pose is stored relative to it. Looping clips advance
 *     the root by a constant delta per cycle, so the capsule moves smoothly while the hips keep
 *     their natural sway.
 *   - Per-frame foot contacts and stride phase, used for foot locking and for keeping steps in
 *     sync when blending between gaits.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "anim/Skeleton.h"

namespace loco {

enum class RootMotionMode {
    Auto,    // Linear for looping clips, Smooth otherwise
    Linear,  // constant velocity from first to last frame (cyclic locomotion)
    Smooth,  // low-pass filtered hips trajectory and facing (starts, stops, turns, jumps)
    None     // character stays where it is; the hips keep all of their motion
};

struct ClipImportSettings {
    bool           loop       = true;
    RootMotionMode rootMotion = RootMotionMode::Auto;
    bool           rootYaw    = true;   // Smooth mode: extract facing changes into the root
    bool           mirror     = false;  // swap left/right
    float          trimStart  = 0.0f;   // seconds
    float          trimEnd    = 0.0f;   // seconds removed from the end
    float          speedHint  = 0.0f;   // m/s for in-place clips (0 = estimate from the feet)
    std::string    sourceRig;           // cross-rig clips: file holding the source rig's bind pose
    // Cross-rig clips whose file has no usable bind pose (raw motion capture: BVH files rest in
    // whatever pose the solver left them): look through the take for the frame where the actor
    // stands straight and still, and use that as the pose both rigs are compared in.
    bool           autoReference = false;
    // Cross-rig clips: besides copying each bone's motion, put the hands and the feet where the
    // source has them, snap the source's axes to the scene's, and let end bones ride on their
    // parents' alignment. Off by default: a clip set that was tuned without it keeps its look.
    bool           positionSpace = false;
    // Looping clips cut out of a longer take: spread the small difference between the last and
    // the first frame over the clip, so that the loop closes exactly.
    bool           closeLoop = false;
    // A take saved with the body under the floor (offset down as a whole, or lying a few centimetres
    // into it): raised until the lowest point of the skin is on the floor at its first frame (1), and
    // then (2) at every frame still under it (a take whose whole body sinks as it plays).
    int            liftToFloor = 0;
    // A take saved facing the other way (the body's front half round from the file's forward):
    // -1 let the importer judge from the hips at the first frame, 1 turn its root half round onto
    // it, 0 leave it as saved. A set whose hips turn away from the way the clip faces (strafing
    // with the hips across) needs one answer for every clip, not one guessed from each.
    int            turnAbout = -1;
    // A walk or run up or down a slope ("grade"): the climb the take makes in the pose (the hips
    // rise, the root stays level) is measured and taken out, so the body stays over its root as a
    // level gait's does; Clip::grade keeps how steep it was.
    bool           grade = false;
};

// Ground trajectory sample: position on the XZ plane and facing.
struct RootSample {
    glm::vec3 pos{0.0f};
    float     yaw = 0.0f;
};

class Clip {
   public:
    std::string name;
    std::string path;
    bool        loop       = true;
    float       sampleRate = 60.0f;
    float       duration   = 0.0f;  // seconds
    int         frames     = 0;     // duration * sampleRate + 1
    int         boneCount  = 0;

    // Local rotations, frames * boneCount. The parentless bone is stored relative to `motion`.
    std::vector<glm::quat> rot;
    // Local translations for the bones that actually translate (parentless bone and hips).
    std::vector<int>       posBones;
    std::vector<glm::vec3> pos;  // frames * posBones.size()

    // Per frame, how the weapon socket sits in the right hand (source bone "weapon_r", which no
    // mesh follows and the skeleton does not keep). Empty: the source has none.
    std::vector<glm::quat> socket;

    // Root motion, one sample per frame, motion[0] = origin facing +Z.
    std::vector<RootSample> motion;

    // --- Analysis (filled by AnalyzeClip) -------------------------------------------------
    std::vector<uint8_t> contact[2];     // foot planted per frame: the ankle itself is still (what a foot lock may hold)
    std::vector<uint8_t> stance[2];      // foot bearing weight per frame, heel-off roll included (where the steps fall)
    std::vector<float>   footHeight[2];  // lowest point of the foot above its standing height
    float                footFloor[2] = {0.0f, 0.0f};  // lowest footHeight in the clip (capture offset)
    bool                 inPlace   = false;
    float                speed     = 0.0f;       // average ground speed, m/s
    glm::vec3            velocity{0.0f};         // average local velocity (clip space), m/s
    float                turnRate  = 0.0f;       // average yaw rate, rad/s
    float                strideTime = 0.0f;      // seconds per full gait cycle (0 = not cyclic gait)
    float                phaseOffset = 0.0f;     // normalized time at which the left foot plants
    float                maxFootSlide = 0.0f;    // m/s of planted-foot drift inside the clip itself
    float                grade = 0.0f;           // "grade" clips: rise per metre along the way it goes, taken out of the pose

    bool  Valid() const { return frames > 1 && boneCount > 0; }
    float Normalized(float time) const { return duration > 0.0f ? time / duration : 0.0f; }

    // Samples the pose at `time` (wraps when looping, clamps otherwise).
    void Sample(float time, Pose& out, const Skeleton& sk) const;
    // Root trajectory at `time` (clamped to one cycle) and the motion between two times,
    // expressed in the root frame at t0. Handles any number of loop wraps.
    RootSample RootAt(float time) const;
    Xform      RootDelta(float t0, float t1) const;
    bool       ContactAt(Side s, float time) const;
    bool       SocketAt(float time, glm::quat& out) const;

   private:
    void FrameAt(float time, int& f0, int& f1, float& t) const;
};

}  // namespace loco
