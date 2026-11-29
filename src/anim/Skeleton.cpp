#include "anim/Skeleton.h"

#include <cctype>
#include <cstdio>
#include <deque>
#include <limits>

#include "anim/ClipImporter.h"
#include "engine/resources/ModelData.h"

namespace loco {

std::string NormalizeBoneName(const std::string& name) {
    size_t      colon = name.find_last_of(':');
    std::string out   = colon == std::string::npos ? name : name.substr(colon + 1);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

namespace {

std::string Normalize(const std::string& name) { return NormalizeBoneName(name); }

void DecomposeSimilarity(const glm::mat4& m, Xform& x, float& scale) {
    glm::vec3 c0(m[0]), c1(m[1]), c2(m[2]);
    scale = (glm::length(c0) + glm::length(c1) + glm::length(c2)) / 3.0f;
    glm::mat3 r(glm::normalize(c0), glm::normalize(c1), glm::normalize(c2));
    x.rot = glm::normalize(glm::quat_cast(r));
    x.pos = glm::vec3(m[3]);
}

}  // namespace

bool FindHumanoid(const std::vector<std::string>& names, const std::vector<int>& parents, HumanoidMap& map) {
    const int                n = static_cast<int>(names.size());
    std::vector<std::string> norm(n);
    for (int i = 0; i < n; ++i) norm[i] = Normalize(names[i]);
    auto find = [&](std::initializer_list<std::string> candidates) {
        for (const auto& nm : candidates) {
            for (int i = 0; i < n; ++i) {
                if (norm[i] == nm) return i;
            }
        }
        return -1;
    };
    map      = HumanoidMap{};
    map.hips = find({"hips", "pelvis"});
    map.head = find({"head"});
    map.neck = find({"neck", "neck_01"});
    const std::string L[2]    = {"left", "right"};
    const std::string S[2]    = {"_l", "_r"};
    const char*       mixF[5] = {"thumb", "index", "middle", "ring", "pinky"};
    for (int s = 0; s < 2; ++s) {
        auto f2 = [&](const std::string& mixamo, const std::string& ue) { return find({L[s] + mixamo, ue + S[s]}); };
        map.clavicle[s] = f2("shoulder", "clavicle");
        map.upperArm[s] = f2("arm", "upperarm");
        map.lowerArm[s] = f2("forearm", "lowerarm");
        map.hand[s]     = f2("hand", "hand");
        map.thigh[s]    = f2("upleg", "thigh");
        map.calf[s]     = f2("leg", "calf");
        map.foot[s]     = f2("foot", "foot");
        map.toe[s]      = find({L[s] + "toebase", L[s] + "toe", "ball" + S[s]});
        if (map.upperArm[s] < 0 || map.lowerArm[s] < 0 || map.hand[s] < 0 || map.thigh[s] < 0 || map.calf[s] < 0 || map.foot[s] < 0) return false;
        if (map.clavicle[s] < 0) map.clavicle[s] = parents[map.upperArm[s]];
        for (int f = 0; f < 5; ++f) {
            for (int k = 0; k < 3; ++k) {
                std::string num = std::to_string(k + 1);
                map.finger[s][f][k] = find({L[s] + "hand" + mixF[f] + num, std::string(mixF[f]) + "_0" + num + S[s]});
            }
        }
    }
    if (map.hips < 0 || map.head < 0 || map.clavicle[kRight] < 0) return false;
    map.chest = parents[map.clavicle[kRight]];
    if (map.chest < 0) return false;
    for (int b = map.chest; b >= 0 && b != map.hips; b = parents[b]) map.spineChain.insert(map.spineChain.begin(), b);
    for (int b = map.head; b >= 0 && b != map.chest; b = parents[b]) map.neckChain.insert(map.neckChain.begin(), b);
    if (map.neck < 0 && !map.neckChain.empty()) map.neck = map.neckChain.front();
    return true;
}

int Skeleton::Find(const std::string& name) const {
    std::string n = Normalize(name);
    for (int i = 0; i < Count(); ++i) {
        if (Normalize(bones_[i].name) == n) return i;
    }
    return -1;
}

bool Skeleton::IsDescendant(int bone, int ancestor) const {
    while (bone >= 0) {
        if (bone == ancestor) return true;
        bone = bones_[bone].parent;
    }
    return false;
}

bool Skeleton::Build(const se::SkinnedModelData& data, float targetHeight) {
    const int n = static_cast<int>(data.Bones.size());
    if (n == 0) return false;
    bones_.assign(n, Bone{});
    std::vector<glm::mat4> meshBind(n);
    for (int i = 0; i < n; ++i) {
        bones_[i].name   = data.Bones[i].Name;
        bones_[i].parent = data.Bones[i].ParentIndex;
        meshBind[i]      = glm::inverse(data.Bones[i].OffsetMatrix);
    }
    globalInverse_ = data.GlobalInverseTransform;

    std::vector<std::string> names(n);
    std::vector<int>         parents(n);
    for (int i = 0; i < n; ++i) {
        names[i]   = bones_[i].name;
        parents[i] = bones_[i].parent;
    }
    if (!FindHumanoid(names, parents, map_)) {
        std::fprintf(stderr, "[Skeleton] '%s' is not a humanoid (missing limb bones)\n", data.Name.c_str());
        return false;
    }

    // --- Mesh space -> character space -----------------------------------------------------
    auto      mp    = [&](int b) { return glm::vec3(meshBind[b][3]); };
    glm::vec3 feet  = (mp(map_.foot[kLeft]) + mp(map_.foot[kRight])) * 0.5f;
    // Directions measured on the bind pose are a little off the file's axes: in an A-pose the head
    // is not straight above the ankles (1.1 deg on the UEFN skeleton). Every model file is laid out
    // along its own axes, so a direction within 10 deg of one is that axis. Left measured, the tilt
    // turns walking into climbing: 1.4 deg lifts the hips 20 cm over an 8 m walk clip.
    auto snap = [](glm::vec3 d) {
        int k = std::abs(d.x) > std::abs(d.y) ? (std::abs(d.x) > std::abs(d.z) ? 0 : 2) : (std::abs(d.y) > std::abs(d.z) ? 1 : 2);
        glm::vec3 axis(0.0f);
        axis[k] = d[k] > 0.0f ? 1.0f : -1.0f;
        return glm::dot(axis, d) > 0.985f ? axis : d;
    };
    glm::vec3 up    = snap(glm::normalize(mp(map_.head) - feet));
    glm::vec3 right = (mp(map_.upperArm[kRight]) - mp(map_.upperArm[kLeft])) + (mp(map_.thigh[kRight]) - mp(map_.thigh[kLeft]));
    right           = snap(glm::normalize(right - up * glm::dot(right, up)));
    right           = glm::normalize(right - up * glm::dot(right, up));
    glm::vec3 fwd   = glm::cross(up, right);

    float minUp = std::numeric_limits<float>::max(), maxUp = std::numeric_limits<float>::lowest();
    for (const auto& sub : data.SubMeshes) {
        for (const auto& v : sub.Vertices) {
            float h = glm::dot(v.Position - feet, up);
            minUp   = std::min(minUp, h);
            maxUp   = std::max(maxUp, h);
        }
    }
    if (maxUp <= minUp) {
        minUp = -0.06f * glm::dot(mp(map_.head) - feet, up);
        maxUp = glm::dot(mp(map_.head) - feet, up) * 1.1f;
    }
    float rawHeight  = maxUp - minUp;
    float scale      = targetHeight > 0.0f ? targetHeight / rawHeight : (rawHeight > 10.0f ? 0.01f : 1.0f);
    unitScale_       = scale;
    height_          = rawHeight * scale;
    glm::vec3 origin = mp(map_.hips) - up * (glm::dot(mp(map_.hips) - feet, up) - minUp);

    glm::mat3 rot    = glm::mat3(kRightDir, kUp, kFwd) * glm::transpose(glm::mat3(right, up, fwd));
    glm::mat4 toChar = glm::scale(glm::mat4(1.0f), glm::vec3(scale)) * glm::mat4(rot) * glm::translate(glm::mat4(1.0f), -origin);

    for (int i = 0; i < n; ++i) {
        float s;
        DecomposeSimilarity(toChar * meshBind[i], bones_[i].bindGlobal, s);
        if (i == 0) bindScale_ = s;
    }
    for (int i = 0; i < n; ++i) {
        Bone& b     = bones_[i];
        b.bindLocal = b.parent < 0 ? b.bindGlobal : bones_[b.parent].bindGlobal.Inverse() * b.bindGlobal;
    }

    order_.clear();
    std::vector<std::vector<int>> children(n);
    std::deque<int>               queue;
    for (int i = 0; i < n; ++i) {
        if (bones_[i].parent >= 0) children[bones_[i].parent].push_back(i);
        else queue.push_back(i);
    }
    while (!queue.empty()) {
        int b = queue.front();
        queue.pop_front();
        order_.push_back(b);
        for (int c : children[b]) queue.push_back(c);
    }

    // Animation files key the parentless bone in the source hierarchy space. Solve for the map
    // that sends the file's bind local transform of that bone onto our character-space bind.
    int       root = Root();
    glm::mat4 sceneBind = data.Bones[root].LocalTransform;
    if (auto file = AnimFile::Open(data.SourcePath)) file->NodeGlobalBind(bones_[root].name, sceneBind);
    glm::mat4 X = toChar * meshBind[root] * glm::inverse(sceneBind);
    sourceToChar_  = X;
    Xform tmp;
    float s;
    DecomposeSimilarity(X, tmp, s);
    sourceToCharRot_ = tmp.rot;

    for (int sd = 0; sd < 2; ++sd) {
        legLen_[sd] = glm::length(bones_[map_.calf[sd]].bindGlobal.pos - bones_[map_.thigh[sd]].bindGlobal.pos) +
                      glm::length(bones_[map_.foot[sd]].bindGlobal.pos - bones_[map_.calf[sd]].bindGlobal.pos);
        ankleHeight_[sd] = bones_[map_.foot[sd]].bindGlobal.pos.y;
    }
    return true;
}

void ComputeGlobals(const Skeleton& sk, const Pose& pose, std::vector<Xform>& out) {
    out.resize(static_cast<size_t>(sk.Count()));
    for (int b : sk.Order()) {
        int p  = sk[b].parent;
        out[b] = p < 0 ? pose.local[b] : out[p] * pose.local[b];
    }
}

void BlendPose(Pose& out, const Pose& a, const Pose& b, float t) {
    out.Resize(a.Count());
    for (int i = 0; i < a.Count(); ++i) out.local[i] = XformLerp(a.local[i], b.local[i], t);
}

}  // namespace loco
