#pragma once
/**
 * ClipImporter - Reads an animation file (FBX, glTF, BVH... anything assimp opens) and bakes
 * it onto a Skeleton: resampling, root motion extraction and gait analysis.
 *
 * Retargeting rule: rotations come from the file, bone lengths come from the skeleton. That
 * makes any clip authored for the same rig family (e.g. every Mixamo clip) usable on any
 * character of that family, whatever its proportions.
 *
 * A file may hold many takes (animation packs usually ship one file with 100+ takes); AnimFile
 * parses the file once and imports takes by name.
 */

#include <memory>
#include <string>
#include <vector>

#include "anim/Clip.h"

namespace loco {

struct ClipImportReport {
    bool        ok = false;
    std::string error;
    int         channels = 0, matchedBones = 0;
    float       sourceDuration = 0.0f;
    float       hipHeightRatio = 1.0f;  // clip hips height at frame 0 / skeleton bind hips height
    bool        loopClosed = false;  // a loop that stopped a frame short of its first pose: that pose was put again at the end
    float       hipHeightRatioEnd = 1.0f;  // ... at its last frame (a clip that begins on the ground ends standing)
    float       lifted = 0.0f;  // m the clip was raised by to bring its skin onto the floor ("floor": "lift")
    bool        turnedAbout = false;  // the take faced the other way at its first frame: its root was turned half round onto it
    bool        loopSnapped = false;  // a loop whose last frame was its first again, place and all: put one step on
    float       rootPulled  = 0.0f;   // m: the most a smoothed root was drawn towards the hips (a sharp change of way)
    std::string liftedBone;     // the bone whose skin was lowest at the first frame (what was under the floor)

    // Conversion audit (clips that come from another rig). The converted pose is compared with the
    // source pose, evaluated on the source rig itself, on every frame; these are the worst frames.
    bool  converted      = false;
    float hingeRoll      = 0.0f;  // rad: largest roll HingeClean gave an upper arm or thigh (0 = not cleaned)
    float limbDirError   = 0.0f;  // degrees: direction of an arm or leg segment
    float torsoDirError  = 0.0f;  // degrees: hips to chest and chest to head
    // ... each of the two lines apart: the least and the most it is off over the clip. (A line off
    // by the same angle in every frame is the two rigs standing differently, not a posture lost.)
    float torsoLow[2] = {1e9f, 0.0f}, torsoHigh[2] = {1e9f, 0.0f};
    float hipHeightError = 0.0f;  // m: hips above the ground against the source's, scaled to our legs (worst)
    float referenceTime  = -1.0f; // seconds: the frame of the take used as reference pose (auto reference)
    float referenceScore = 0.0f;  // how far from "standing straight and still" that frame is (degrees, summed)
    float handTwistError = 0.0f;  // degrees: where the hand points (towards the middle finger and the thumb)
    float footTwistError = 0.0f;  // degrees: where the foot points (towards the toes)
    float handShapeError = 0.0f;  // m: hand relative to its shoulder, with the source scaled to our arm length
    float footShapeError = 0.0f;  // m: foot relative to its hip joint, with the source scaled to our leg length
    float handGapSource  = 0.0f;  // m: mean distance between the two hands in the source
    float handGapError   = 0.0f;  // m: mean of |our hand-to-hand distance - the source's| (two-handed poses)
    float armAdjust      = 0.0f;  // degrees: the most an arm segment was turned to put the hand where the source has it
    float legAdjust      = 0.0f;  // degrees: same for the legs (foot at the source's height above the ground)
    float footHeightFix  = 0.0f;  // m: how far off the ground height of a foot was before that (worst)
};

struct TakeInfo {
    std::string name;
    float       duration = 0.0f;  // seconds
    int         channels = 0;
};

class AnimFile {
   public:
    // Parsed files are cached by path for the lifetime of the process.
    static std::shared_ptr<AnimFile> Open(const std::string& path, std::string* error = nullptr);
    static void                      ClearCache();

    const std::string&           Path() const { return path_; }
    const std::vector<TakeInfo>& Takes() const { return takes_; }
    // Scene-space bind transform of a node (all ancestors applied). False if the node is missing.
    bool NodeGlobalBind(const std::string& name, glm::mat4& out) const;
    // Where node `name` is, in node `base`'s frame and units, `seconds` into the longest take
    // (bones a skeleton does not keep, such as a weapon socket). False if either is missing.
    bool NodeRelative(const std::string& name, const std::string& base, float seconds, Xform& out) const;
    // Empty take name = the longest take in the file.
    std::shared_ptr<Clip> Import(const std::string& take, const Skeleton& sk, const ClipImportSettings& settings,
                                 ClipImportReport* report = nullptr) const;

   private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
    std::string           path_;
    std::vector<TakeInfo> takes_;
};

std::shared_ptr<Clip> ImportClip(const std::string& path, const Skeleton& sk, const ClipImportSettings& settings,
                                 ClipImportReport* report = nullptr, const std::string& take = "");

// Recomputes contacts, speed and stride data. Called on import; exposed for tests.
void AnalyzeClip(Clip& clip, const Skeleton& sk, const ClipImportSettings& settings);

// Puts `next` after `c`: a move its source split in two (climbing onto a ledge, then standing up
// on it). Next's frames follow c's last, its hips put on the ground where c's end and turned as
// they face, its root motion carried on from there. False (c untouched) if the two clips do not
// share a layout. `obstacle`: the top a climb was made against (m; 0 = unknown), which the second
// part is stood on (or the floor, when c ends with the hips come back down).
bool AppendClip(Clip& c, const Clip& next, const Skeleton& sk, const ClipImportSettings& settings, float obstacle = 0.0f);

}  // namespace loco
