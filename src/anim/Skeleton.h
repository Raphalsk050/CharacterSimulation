#pragma once
/**
 * Skeleton - The runtime skeleton, expressed in character space.
 *
 * Built from the engine's SkinnedModelData bind pose (bone offset matrices), so it does not
 * depend on how the FBX node hierarchy was imported. Character space is +Y up, +Z forward,
 * feet on y = 0, metres. Every bone keeps the same local frame orientation it has in the
 * source file, so local rotations from animation files apply unchanged.
 */

#include <string>
#include <vector>

#include "core/Math.h"

namespace se {
struct SkinnedModelData;
}

namespace loco {

enum Side : int { kLeft = 0, kRight = 1 };

// "mixamorig:LeftUpLeg" -> "leftupleg". Bone names are compared in this form everywhere.
std::string NormalizeBoneName(const std::string& name);

// Semantic joints resolved by name (Mixamo and UE mannequin naming both work).
struct HumanoidMap {
    int hips = -1, chest = -1, neck = -1, head = -1;
    int clavicle[2] = {-1, -1}, upperArm[2] = {-1, -1}, lowerArm[2] = {-1, -1}, hand[2] = {-1, -1};
    int thigh[2] = {-1, -1}, calf[2] = {-1, -1}, foot[2] = {-1, -1}, toe[2] = {-1, -1};
    int finger[2][5][3];          // [side][thumb,index,middle,ring,pinky][phalanx], -1 if missing
    std::vector<int> spineChain;  // hips (exclusive) .. chest (inclusive), bottom-up
    std::vector<int> neckChain;   // above chest .. head (inclusive)

    HumanoidMap() {
        for (auto& side : finger)
            for (auto& f : side)
                for (int& b : f) b = -1;
    }
};

// Resolves the semantic joints from bone names and parent indices. False if a limb is missing.
bool FindHumanoid(const std::vector<std::string>& names, const std::vector<int>& parents, HumanoidMap& out);

struct Bone {
    std::string name;
    int         parent = -1;
    Xform       bindLocal;   // relative to the parent (root: character space)
    Xform       bindGlobal;  // character space
};

// A point of the model's skin: where it is in the bind pose (character space) and the bones it
// follows.
struct SkinVertex {
    glm::vec3 bind{0.0f};
    int       bone[4]   = {-1, -1, -1, -1};
    float     weight[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

// A piece of the skin: its vertices and its triangles (three indices into them each).
struct SkinPatch {
    std::vector<SkinVertex> vertices;
    std::vector<uint32_t>   triangles;
};

// Lines along z through `count` points (x, y): for each, the largest z at which it crosses one of
// the triangles (points given in that frame), between zMin and zMax; -1e9 where it crosses none.
void FrontAlongZ(const std::vector<glm::vec3>& points, const std::vector<uint32_t>& triangles, const glm::vec2* at, int count, float zMin, float zMax, float* front);

class Skeleton {
   public:
    // targetHeight <= 0 keeps the model's own height (source units assumed to be centimetres
    // when the model is taller than 10 units).
    bool Build(const se::SkinnedModelData& data, float targetHeight);

    int                      Count() const { return static_cast<int>(bones_.size()); }
    const Bone&              operator[](int i) const { return bones_[i]; }
    const std::vector<Bone>& Bones() const { return bones_; }
    const std::vector<int>&  Order() const { return order_; }  // parent-first
    int                      Find(const std::string& name) const;
    int                      Root() const { return order_.empty() ? -1 : order_.front(); }  // parentless bone
    const HumanoidMap&       Map() const { return map_; }
    bool                     IsDescendant(int bone, int ancestor) const;

    float Height() const { return height_; }
    float HipHeight() const { return bones_[map_.hips].bindGlobal.pos.y; }
    float UnitScale() const { return unitScale_; }  // metres per source unit
    float BindScale() const { return bindScale_; }  // scale of (mesh bind -> character space)
    float LegLength(Side s) const { return legLen_[s]; }
    float AnkleHeight(Side s) const { return ankleHeight_[s]; }

    // The skin over the front of each shoulder and the top of the chest beside it, where a butt
    // plate is put.
    const SkinPatch& ShoulderSkin(Side s) const { return shoulderSkin_[s]; }
    // Some two thousand points spread over the whole skin (where the body touches the floor).
    const std::vector<SkinVertex>& BodySkin() const { return bodySkin_; }
    // Where a skin point is with the bones at `globals` (character space).
    glm::vec3 Skinned(const SkinVertex& v, const std::vector<Xform>& globals) const;

    // Scene space of the source file (all ancestor nodes of the parentless bone applied) ->
    // character space. Animation files are evaluated in scene space and mapped through this.
    const glm::mat4& SourceToChar() const { return sourceToChar_; }
    glm::quat        SourceToCharRot() const { return sourceToCharRot_; }
    glm::vec3        SourceRootPosToChar(const glm::vec3& p) const { return glm::vec3(sourceToChar_ * glm::vec4(p, 1.0f)); }
    // The parentless bone at rest in the source file's scene (what SourceToChar sends onto its bind).
    const glm::mat4& SourceRootBind() const { return sourceRootBind_; }
    const glm::mat4& GlobalInverse() const { return globalInverse_; }

   private:
    std::vector<Bone> bones_;
    std::vector<int>  order_;
    HumanoidMap       map_;
    float             height_ = 1.8f, unitScale_ = 0.01f, bindScale_ = 0.01f;
    float             legLen_[2] = {0.9f, 0.9f}, ankleHeight_[2] = {0.1f, 0.1f};
    SkinPatch               shoulderSkin_[2];
    std::vector<SkinVertex> bodySkin_;
    std::vector<Xform>      bindInverse_;  // per bone, character space
    glm::mat4         sourceToChar_{1.0f}, globalInverse_{1.0f}, sourceRootBind_{1.0f};
    glm::quat         sourceToCharRot_{1.0f, 0.0f, 0.0f, 0.0f};
};

// A pose: one local transform per bone (root bone local = character space).
struct Pose {
    std::vector<Xform> local;

    void Resize(int n) { local.resize(static_cast<size_t>(n)); }
    int  Count() const { return static_cast<int>(local.size()); }
    void SetBind(const Skeleton& sk) {
        Resize(sk.Count());
        for (int i = 0; i < sk.Count(); ++i) local[i] = sk[i].bindLocal;
    }
};

void ComputeGlobals(const Skeleton& sk, const Pose& pose, std::vector<Xform>& out);
void BlendPose(Pose& out, const Pose& a, const Pose& b, float t);

}  // namespace loco
