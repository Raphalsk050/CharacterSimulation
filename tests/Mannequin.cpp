// loco_tests mannequin dump <fbx> [tracks]     node tree (and how far each channel moves) of a file
// loco_tests mannequin build <fbx> <out.glb>    segmented test mannequin on that file's skeleton
//
// The Epic animation packs ship skeleton-only FBX files: bones and keys, no mesh. `build` gives such
// a skeleton a body. Every node keeps its name and its rest transform exactly as the file has them
// (same units, same axes), so clips made on that skeleton copy across without any retargeting.
//
// The body is the classic physics test dummy: rigid rounded pieces, each bound to one bone with full
// weight, one piece (at least) for every bone the clips move, fingers and twist bones included.
// Nothing stretches, so what is seen is exactly what the skeleton does; a joint shows as two pieces
// turning about a shared centre. The eyes are a second mesh ("Eyes") so the renderer can colour
// them apart.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <glm.hpp>
#include <gtc/type_ptr.hpp>

#include "engine/animation/SkinnedModelLoader.h"
#include "engine/renderer/AutoLod.h"
#include "engine/renderer/MeshLod.h"
#include "engine/resources/ModelData.h"

namespace {

using glm::vec3;

void DumpNode(const aiNode* n, const aiMatrix4x4& parentGlobal, int depth) {
    aiMatrix4x4 g = parentGlobal * n->mTransformation;
    aiVector3D  s, p;
    aiQuaternion q;
    n->mTransformation.Decompose(s, q, p);
    std::printf("%*s%-28s local t(%.2f %.2f %.2f) s(%.3f %.3f %.3f) q(%.3f %.3f %.3f %.3f) | global (%.2f %.2f %.2f)\n", depth * 2, "",
                n->mName.C_Str(), p.x, p.y, p.z, s.x, s.y, s.z, q.w, q.x, q.y, q.z, g.a4, g.b4, g.c4);
    for (unsigned i = 0; i < n->mNumChildren; ++i) DumpNode(n->mChildren[i], g, depth + 1);
}

int Dump(const char* path, bool tracks) {
    Assimp::Importer im;
    im.SetPropertyBool(AI_CONFIG_IMPORT_FBX_PRESERVE_PIVOTS, false);
    const aiScene* sc = im.ReadFile(path, 0);
    if (!sc || !sc->mRootNode) {
        std::printf("## FAIL %s\n", im.GetErrorString());
        return 1;
    }
    std::printf("## meshes=%u anims=%u\n", sc->mNumMeshes, sc->mNumAnimations);
    DumpNode(sc->mRootNode, aiMatrix4x4(), 0);
    if (!tracks || sc->mNumAnimations == 0) return 0;
    // How far every channel moves away from the node's rest transform.
    const aiAnimation* a = sc->mAnimations[0];
    for (unsigned c = 0; c < a->mNumChannels; ++c) {
        const aiNodeAnim* ch   = a->mChannels[c];
        const aiNode*     node = sc->mRootNode->FindNode(ch->mNodeName);
        if (!node) continue;
        aiVector3D   s, p;
        aiQuaternion q;
        node->mTransformation.Decompose(s, q, p);
        float maxAng = 0.0f, maxPos = 0.0f;
        for (unsigned k = 0; k < ch->mNumRotationKeys; ++k) {
            const aiQuaternion& r   = ch->mRotationKeys[k].mValue;
            float               dot = std::abs(r.w * q.w + r.x * q.x + r.y * q.y + r.z * q.z);
            maxAng                  = std::max(maxAng, 2.0f * std::acos(std::min(dot, 1.0f)) * 57.2958f);
        }
        for (unsigned k = 0; k < ch->mNumPositionKeys; ++k) maxPos = std::max(maxPos, (ch->mPositionKeys[k].mValue - p).Length());
        std::printf("## track %-24s rot %6.1f deg  pos %7.2f  keys %u", ch->mNodeName.C_Str(), maxAng, maxPos, ch->mNumRotationKeys);
        if (ch->mNumPositionKeys > 1) {
            const aiVector3D& a0 = ch->mPositionKeys[0].mValue;
            const aiVector3D& a1 = ch->mPositionKeys[ch->mNumPositionKeys - 1].mValue;
            std::printf("  first (%.2f %.2f %.2f) last (%.2f %.2f %.2f)", a0.x, a0.y, a0.z, a1.x, a1.y, a1.z);
        }
        std::printf("\n");
    }
    return 0;
}

// ---- skeleton --------------------------------------------------------------------------------

struct RigNode {
    std::string name;
    int         parent = -1;
    glm::mat4   local{1.0f}, global{1.0f};
};

glm::mat4 ToGlm(const aiMatrix4x4& m) { return glm::transpose(glm::make_mat4(&m.a1)); }

void Collect(const aiNode* n, int parent, std::vector<RigNode>& out) {
    RigNode r;
    r.name   = n->mName.C_Str();
    r.parent = parent;
    r.local  = ToGlm(n->mTransformation);
    r.global = parent < 0 ? r.local : out[static_cast<size_t>(parent)].global * r.local;
    int me   = static_cast<int>(out.size());
    out.push_back(r);
    for (unsigned i = 0; i < n->mNumChildren; ++i) Collect(n->mChildren[i], me, out);
}

// ---- pieces ----------------------------------------------------------------------------------

// A rounded box around a core box: every surface point is the nearest core point pushed out by the
// rounding radius, which may change linearly along the local z axis (a tapered limb). A core of
// zero size is a sphere; with `scale` it becomes an ellipsoid; a core that is a line is a capsule.
struct Piece {
    glm::mat3 axes{1.0f};  // local x, y, z in scene space
    vec3      centre{0.0f};
    vec3      core{0.0f};  // half extents of the core box
    float     r0 = 1.0f, r1 = 1.0f;  // rounding at local z = -core.z and z = +core.z
    vec3      scale{1.0f};
    int       joint = 0;
    int       mesh  = 0;   // 0 body, 1 eyes
    int       n     = 10;  // subdivisions of each cube face
};

struct MeshOut {
    std::vector<vec3>     pos, nrm;
    std::vector<uint16_t> joint;
    std::vector<uint32_t> idx;
};

void Tessellate(const Piece& pc, int n, MeshOut& out) {
    // Six faces of a subdivided cube, spaced by tangent so a sphere comes out evenly. Points shared
    // by two faces are welded so that the normals are smooth across the cube's edges.
    std::map<std::tuple<long long, long long, long long>, uint32_t> weld;
    const size_t                                                    base = out.pos.size();
    std::vector<uint32_t>                                           faceIdx;
    auto vertex = [&](vec3 u) -> uint32_t {
        vec3  q   = u * (pc.core + vec3(std::max(pc.r0, pc.r1)));
        vec3  c   = glm::clamp(q, -pc.core, pc.core);
        vec3  dir = q - c;
        float len = glm::length(dir);
        vec3  nrm = len > 1e-6f ? dir / len : vec3(0.0f, 0.0f, 1.0f);
        float t   = pc.core.z > 1e-6f ? (c.z / pc.core.z) * 0.5f + 0.5f : 0.5f;
        vec3  p   = (c + nrm * (pc.r0 + (pc.r1 - pc.r0) * t)) * pc.scale;
        vec3  w   = pc.centre + pc.axes * p;
        auto  key = std::make_tuple(std::llround(w.x * 1e4), std::llround(w.y * 1e4), std::llround(w.z * 1e4));
        auto  it  = weld.find(key);
        if (it != weld.end()) return it->second;
        uint32_t id = static_cast<uint32_t>(out.pos.size());
        weld.emplace(key, id);
        out.pos.push_back(w);
        out.nrm.push_back(vec3(0.0f));
        out.joint.push_back(static_cast<uint16_t>(pc.joint));
        return id;
    };
    for (int axis = 0; axis < 3; ++axis) {
        for (int sign = -1; sign <= 1; sign += 2) {
            int    ua = (axis + 1) % 3, va = (axis + 2) % 3;
            std::vector<uint32_t> grid(static_cast<size_t>((n + 1) * (n + 1)));
            for (int j = 0; j <= n; ++j) {
                for (int i = 0; i <= n; ++i) {
                    vec3 u(0.0f);
                    u[axis] = static_cast<float>(sign);
                    // Exactly +-1 on the face borders, so neighbouring faces compute the same points.
                    u[ua] = i == 0 ? -1.0f : i == n ? 1.0f : std::tan((static_cast<float>(i) / n * 2.0f - 1.0f) * 0.7853982f);
                    u[va] = j == 0 ? -1.0f : j == n ? 1.0f : std::tan((static_cast<float>(j) / n * 2.0f - 1.0f) * 0.7853982f);
                    grid[static_cast<size_t>(j * (n + 1) + i)] = vertex(u);
                }
            }
            for (int j = 0; j < n; ++j) {
                for (int i = 0; i < n; ++i) {
                    uint32_t a = grid[static_cast<size_t>(j * (n + 1) + i)], b = grid[static_cast<size_t>(j * (n + 1) + i + 1)];
                    uint32_t c = grid[static_cast<size_t>((j + 1) * (n + 1) + i + 1)], d = grid[static_cast<size_t>((j + 1) * (n + 1) + i)];
                    // (ua, va, axis) is right-handed, so a-b-c-d runs counter-clockwise seen from +axis.
                    if (sign > 0) faceIdx.insert(faceIdx.end(), {a, b, c, a, c, d});
                    else faceIdx.insert(faceIdx.end(), {a, c, b, a, d, c});
                }
            }
        }
    }
    // The scale (ellipsoid) and the axes may mirror the piece; keep the winding outward.
    bool flip = glm::determinant(pc.axes) * pc.scale.x * pc.scale.y * pc.scale.z < 0.0f;
    for (size_t t = 0; t < faceIdx.size(); t += 3) {
        uint32_t a = faceIdx[t], b = faceIdx[t + 1], c = faceIdx[t + 2];
        if (a == b || b == c || a == c) continue;
        if (flip) std::swap(b, c);
        vec3 fn = glm::cross(out.pos[b] - out.pos[a], out.pos[c] - out.pos[a]);
        out.nrm[a] += fn, out.nrm[b] += fn, out.nrm[c] += fn;
        out.idx.insert(out.idx.end(), {a, b, c});
    }
    for (size_t v = base; v < out.pos.size(); ++v) out.nrm[v] = glm::normalize(out.nrm[v]);
}

// ---- glb -------------------------------------------------------------------------------------

struct Glb {
    std::string              bin;
    std::vector<std::string> views, accessors;

    int View(const void* data, size_t bytes, int target) {
        while (bin.size() % 4) bin.push_back('\0');
        size_t off = bin.size();
        bin.append(static_cast<const char*>(data), bytes);
        char buf[160];
        std::snprintf(buf, sizeof buf, "{\"buffer\":0,\"byteOffset\":%zu,\"byteLength\":%zu%s}", off, bytes,
                      target ? (target == 34962 ? ",\"target\":34962" : ",\"target\":34963") : "");
        views.push_back(buf);
        return static_cast<int>(views.size()) - 1;
    }
    int Accessor(int view, int comp, size_t count, const char* type, const std::string& extra = "") {
        char buf[200];
        std::snprintf(buf, sizeof buf, "{\"bufferView\":%d,\"componentType\":%d,\"count\":%zu,\"type\":\"%s\"%s}", view, comp, count, type, extra.c_str());
        accessors.push_back(buf);
        return static_cast<int>(accessors.size()) - 1;
    }
};

std::string Floats(const float* f, int n) {
    std::string s = "[";
    char        buf[32];
    for (int i = 0; i < n; ++i) {
        std::snprintf(buf, sizeof buf, "%s%.7g", i ? "," : "", f[i]);
        s += buf;
    }
    return s + "]";
}

std::string Escape(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') o.push_back('\\');
        o.push_back(c);
    }
    return o;
}

// A skinned mesh in rest-pose scene space (the space of the bones' globals), four joints a vertex.
struct SkinMesh {
    std::string           name;
    int                   material = 0;  // 0 body, 1 eyes
    std::vector<vec3>     pos, nrm;
    std::vector<uint16_t> joints;   // 4 per vertex, joint j is node j + 1
    std::vector<float>    weights;  // 4 per vertex
    std::vector<uint32_t> idx;
};

// Writes the file's node tree as it is, with every node below the scene root a joint of one skin.
int WriteGlb(const std::vector<RigNode>& nodes, const std::vector<SkinMesh>& meshList, const char* outPath) {
    Glb         g;
    const int   nj = static_cast<int>(nodes.size()) - 1;
    std::string meshes, meshNodes;
    for (size_t m = 0; m < meshList.size(); ++m) {
        const SkinMesh& o = meshList[m];
        vec3            lo(1e9f), hi(-1e9f);
        for (const auto& p : o.pos) lo = glm::min(lo, p), hi = glm::max(hi, p);
        int aPos = g.Accessor(g.View(o.pos.data(), o.pos.size() * 12, 34962), 5126, o.pos.size(), "VEC3",
                              ",\"min\":" + Floats(&lo.x, 3) + ",\"max\":" + Floats(&hi.x, 3));
        int aNrm = g.Accessor(g.View(o.nrm.data(), o.nrm.size() * 12, 34962), 5126, o.nrm.size(), "VEC3");
        int aJnt = g.Accessor(g.View(o.joints.data(), o.joints.size() * 2, 34962), 5123, o.pos.size(), "VEC4");
        int aWgt = g.Accessor(g.View(o.weights.data(), o.weights.size() * 4, 34962), 5126, o.pos.size(), "VEC4");
        int aIdx = g.Accessor(g.View(o.idx.data(), o.idx.size() * 4, 34963), 5125, o.idx.size(), "SCALAR");
        char buf[400];
        std::snprintf(buf, sizeof buf,
                      "%s{\"name\":\"%s\",\"primitives\":[{\"attributes\":{\"POSITION\":%d,\"NORMAL\":%d,\"JOINTS_0\":%d,\"WEIGHTS_0\":%d},"
                      "\"indices\":%d,\"material\":%d}]}",
                      m ? "," : "", Escape(o.name).c_str(), aPos, aNrm, aJnt, aWgt, aIdx, o.material);
        meshes += buf;
        std::snprintf(buf, sizeof buf, ",{\"name\":\"%s\",\"mesh\":%zu,\"skin\":0}", Escape(o.name).c_str(), m);
        meshNodes += buf;
        std::printf("## mesh %-12s %6zu vertices %6zu triangles  bounds (%.2f %.2f %.2f) .. (%.2f %.2f %.2f)\n", o.name.c_str(), o.pos.size(),
                    o.idx.size() / 3, lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
    }
    std::vector<float> ibm(static_cast<size_t>(nj) * 16);
    for (int j = 0; j < nj; ++j) {
        glm::mat4 inv = glm::inverse(nodes[static_cast<size_t>(j + 1)].global);
        std::memcpy(&ibm[static_cast<size_t>(j) * 16], glm::value_ptr(inv), 64);
    }
    int aIbm = g.Accessor(g.View(ibm.data(), ibm.size() * 4, 0), 5126, static_cast<size_t>(nj), "MAT4");

    // Nodes: the file's tree as it is, then one node per mesh under the scene root.
    std::string jsNodes;
    const int   meshNode0 = static_cast<int>(nodes.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
        std::string children;
        for (size_t c = 0; c < nodes.size(); ++c) {
            if (nodes[c].parent == static_cast<int>(i)) children += (children.empty() ? "" : ",") + std::to_string(c);
        }
        if (i == 0) {
            for (size_t m = 0; m < meshList.size(); ++m) children += (children.empty() ? "" : ",") + std::to_string(meshNode0 + static_cast<int>(m));
        }
        jsNodes += (i ? "," : "") + std::string("{\"name\":\"") + Escape(nodes[i].name) + "\",\"matrix\":" + Floats(glm::value_ptr(nodes[i].local), 16) +
                   (children.empty() ? "" : ",\"children\":[" + children + "]") + "}";
    }
    jsNodes += meshNodes;
    std::string jointList;
    for (int j = 0; j < nj; ++j) jointList += (j ? "," : "") + std::to_string(j + 1);

    std::string json = "{\"asset\":{\"version\":\"2.0\",\"generator\":\"loco_tests mannequin\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],";
    json += "\"nodes\":[" + jsNodes + "],";
    json += "\"meshes\":[" + meshes + "],";
    json += "\"materials\":[{\"name\":\"Body\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[0.8,0.79,0.76,1],\"metallicFactor\":0.04,\"roughnessFactor\":0.58}},"
            "{\"name\":\"Eyes\",\"pbrMetallicRoughness\":{\"baseColorFactor\":[0.05,0.05,0.06,1],\"metallicFactor\":0.0,\"roughnessFactor\":0.3}}],";
    json += "\"skins\":[{\"inverseBindMatrices\":" + std::to_string(aIbm) + ",\"skeleton\":1,\"joints\":[" + jointList + "]}],";
    std::string views, accs;
    for (size_t i = 0; i < g.views.size(); ++i) views += (i ? "," : "") + g.views[i];
    for (size_t i = 0; i < g.accessors.size(); ++i) accs += (i ? "," : "") + g.accessors[i];
    while (g.bin.size() % 4) g.bin.push_back('\0');
    json += "\"bufferViews\":[" + views + "],\"accessors\":[" + accs + "],\"buffers\":[{\"byteLength\":" + std::to_string(g.bin.size()) + "}]}";
    while (json.size() % 4) json.push_back(' ');

    std::ofstream f(outPath, std::ios::binary);
    if (!f) {
        std::printf("## FAIL cannot write %s\n", outPath);
        return 1;
    }
    auto u32 = [&](uint32_t v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    u32(0x46546C67u);
    u32(2u);
    u32(static_cast<uint32_t>(12 + 8 + json.size() + 8 + g.bin.size()));
    u32(static_cast<uint32_t>(json.size()));
    u32(0x4E4F534Au);
    f.write(json.data(), static_cast<std::streamsize>(json.size()));
    u32(static_cast<uint32_t>(g.bin.size()));
    u32(0x004E4942u);
    f.write(g.bin.data(), static_cast<std::streamsize>(g.bin.size()));
    std::printf("## wrote %s: %d joints, %zu bytes\n", outPath, nj, static_cast<size_t>(f.tellp()));
    return 0;
}

// A real skinned model (an FBX with its mesh) rewritten as a .glb that keeps every bone of the
// file. The engine's loader drops the bones no vertex follows (the root with the root motion, the
// IK and attach bones), so each of them gets one triangle of zero area, as in Build.
int Convert(const char* fbxPath, const char* outPath, const char* rest, const char* top) {
    Assimp::Importer im;
    im.SetPropertyBool(AI_CONFIG_IMPORT_FBX_PRESERVE_PIVOTS, false);
    const aiScene* sc = im.ReadFile(fbxPath, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices | aiProcess_GenSmoothNormals | aiProcess_LimitBoneWeights);
    if (!sc || !sc->mRootNode || sc->mNumMeshes == 0) {
        std::printf("## FAIL %s\n", sc ? "no mesh in the file" : im.GetErrorString());
        return 1;
    }
    std::vector<RigNode> all, nodes;
    Collect(sc->mRootNode, -1, all);
    // Only the scene root and the skeleton are written: the bone called `top` and everything below
    // it, hung straight on the scene root. An exporter puts the skeleton under a node named after
    // the asset and adds a node for the mesh; kept, they would be two more joints and the skeleton
    // would no longer start at the bone that carries the root motion.
    {
        int t = -1;
        for (size_t i = 0; i < all.size(); ++i) {
            if (all[i].name == top) t = static_cast<int>(i);
        }
        if (t < 1) {
            std::printf("## FAIL the file has no node called '%s' to start the skeleton at\n", top);
            return 1;
        }
        std::vector<int> map(all.size(), -1);
        nodes.push_back(all[0]);
        map[0] = 0;
        for (size_t i = static_cast<size_t>(t); i < all.size(); ++i) {
            const bool inside = static_cast<int>(i) == t || (all[i].parent >= 0 && map[static_cast<size_t>(all[i].parent)] > 0);
            if (!inside) continue;
            RigNode r = all[i];
            if (static_cast<int>(i) == t) {
                r.parent = 0;
                r.local  = glm::inverse(all[0].global) * all[i].global;
            } else {
                r.parent = map[static_cast<size_t>(all[i].parent)];
            }
            map[i] = static_cast<int>(nodes.size());
            nodes.push_back(r);
        }
    }
    auto find = [&](const std::string& name) {
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (nodes[i].name == name) return static_cast<int>(i);
        }
        return -1;
    };
    // The rest pose of the clips, when a clip file is given: every bone takes the place it has
    // there (and the scene root its orientation), and the mesh is skinned into that pose below. The
    // model then stands exactly as the clips expect, axes and fingers included, and they play on it
    // as authored. (This model stands y-up with its fingers some 5 deg from the clips' z-up rest.)
    if (rest && *rest) {
        Assimp::Importer ri;
        ri.SetPropertyBool(AI_CONFIG_IMPORT_FBX_PRESERVE_PIVOTS, false);
        const aiScene* rs = ri.ReadFile(rest, 0);
        if (!rs || !rs->mRootNode) {
            std::printf("## FAIL %s: %s\n", rest, ri.GetErrorString());
            return 1;
        }
        std::vector<RigNode> ref;
        Collect(rs->mRootNode, -1, ref);
        int taken = 0;
        nodes[0].local = ref[0].local;
        for (size_t i = 1; i < nodes.size(); ++i) {
            for (const RigNode& r : ref) {
                if (r.name != nodes[i].name) continue;
                nodes[i].local = r.local;
                ++taken;
                break;
            }
        }
        for (size_t i = 0; i < nodes.size(); ++i) nodes[i].global = nodes[i].parent < 0 ? nodes[i].local : nodes[static_cast<size_t>(nodes[i].parent)].global * nodes[i].local;
        std::printf("## rest pose from %s: %d of %zu bones\n", rest, taken, nodes.size() - 1);
    }
    std::vector<bool>     used(nodes.size(), false);
    std::vector<SkinMesh> out;
    for (unsigned mi = 0; mi < sc->mNumMeshes; ++mi) {
        const aiMesh* am = sc->mMeshes[mi];
        SkinMesh      o;
        o.name = mi == 0 ? "Body" : std::string("Body") + std::to_string(mi);
        const size_t nv = am->mNumVertices;
        std::vector<int>   count(nv, 0);
        std::vector<vec3>  pos(nv, vec3(0.0f)), nrm(nv, vec3(0.0f));
        std::vector<float> total(nv, 0.0f);
        o.joints.assign(nv * 4, 0);
        o.weights.assign(nv * 4, 0.0f);
        for (unsigned b = 0; b < am->mNumBones; ++b) {
            const aiBone* bone = am->mBones[b];
            int           n    = find(bone->mName.C_Str());
            if (n < 1) {
                std::printf("## FAIL the mesh follows a bone the tree does not have: %s\n", bone->mName.C_Str());
                return 1;
            }
            // Where this bone puts the vertex in the rest pose: its node, times the file's bind offset.
            const glm::mat4 M = nodes[static_cast<size_t>(n)].global * ToGlm(bone->mOffsetMatrix);
            for (unsigned w = 0; w < bone->mNumWeights; ++w) {
                const size_t v  = bone->mWeights[w].mVertexId;
                const float  wt = bone->mWeights[w].mWeight;
                if (wt <= 0.0f || count[v] >= 4) continue;
                const aiVector3D& p = am->mVertices[v];
                const aiVector3D& q = am->mNormals[v];
                pos[v] += wt * vec3(M * glm::vec4(p.x, p.y, p.z, 1.0f));
                nrm[v] += wt * (glm::mat3(M) * vec3(q.x, q.y, q.z));
                total[v] += wt;
                o.joints[v * 4 + static_cast<size_t>(count[v])]  = static_cast<uint16_t>(n - 1);
                o.weights[v * 4 + static_cast<size_t>(count[v])] = wt;
                ++count[v];
                used[static_cast<size_t>(n)] = true;
            }
        }
        size_t loose = 0;
        for (size_t v = 0; v < nv; ++v) {
            if (total[v] <= 0.0f) {
                ++loose;
                continue;
            }
            pos[v] /= total[v];
            for (int k = 0; k < 4; ++k) o.weights[v * 4 + static_cast<size_t>(k)] /= total[v];
            nrm[v] = glm::length(nrm[v]) > 1e-6f ? glm::normalize(nrm[v]) : vec3(0.0f, 1.0f, 0.0f);
        }
        if (loose) std::printf("## warning: %zu vertices of mesh %u follow no bone\n", loose, mi);
        o.pos = pos, o.nrm = nrm;
        for (unsigned f = 0; f < am->mNumFaces; ++f) {
            if (am->mFaces[f].mNumIndices != 3) continue;
            for (int k = 0; k < 3; ++k) o.idx.push_back(am->mFaces[f].mIndices[k]);
        }
        out.push_back(std::move(o));
    }
    std::string bare;
    for (size_t n = 1; n < nodes.size(); ++n) {
        if (used[n]) continue;
        bare += " " + nodes[n].name;
        SkinMesh& o = out[0];
        uint32_t  v = static_cast<uint32_t>(o.pos.size());
        for (int k = 0; k < 3; ++k) {
            o.pos.push_back(vec3(nodes[n].global[3]));
            o.nrm.push_back(vec3(0.0f, 1.0f, 0.0f));
            o.joints.insert(o.joints.end(), {static_cast<uint16_t>(n - 1), 0, 0, 0});
            o.weights.insert(o.weights.end(), {1.0f, 0.0f, 0.0f, 0.0f});
        }
        o.idx.insert(o.idx.end(), {v, v + 1, v + 2});
    }
    std::printf("## bones no vertex follows (kept with an empty triangle):%s\n", bare.c_str());
    return WriteGlb(nodes, out, outPath);
}

int Build(const char* fbxPath, const char* outPath) {
    Assimp::Importer im;
    im.SetPropertyBool(AI_CONFIG_IMPORT_FBX_PRESERVE_PIVOTS, false);
    const aiScene* sc = im.ReadFile(fbxPath, 0);
    if (!sc || !sc->mRootNode) {
        std::printf("## FAIL %s\n", im.GetErrorString());
        return 1;
    }
    std::vector<RigNode> nodes;
    Collect(sc->mRootNode, -1, nodes);
    // Skin joints: every node below the scene root, in file order (joint j is node j + 1).
    auto node = [&](const std::string& name) {
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (nodes[i].name == name) return static_cast<int>(i);
        }
        std::printf("## FAIL the skeleton has no bone '%s'\n", name.c_str());
        std::exit(1);
    };
    auto P     = [&](const std::string& name) { return vec3(nodes[static_cast<size_t>(node(name))].global[3]); };
    auto joint = [&](const std::string& name) { return node(name) - 1; };

    // Body directions from the rest pose: up from the feet to the head, left from the right limbs
    // to the left ones, forward along the feet towards the toes.
    // Each is snapped to the file's axis it is within 10 degrees of (an A-pose head is not exactly
    // above the ankles).
    auto snap = [](vec3 d) {
        int  k = std::abs(d.x) > std::abs(d.y) ? (std::abs(d.x) > std::abs(d.z) ? 0 : 2) : (std::abs(d.y) > std::abs(d.z) ? 1 : 2);
        vec3 axis(0.0f);
        axis[k] = d[k] > 0.0f ? 1.0f : -1.0f;
        return glm::dot(axis, d) > 0.985f ? axis : d;
    };
    vec3 feet = (P("foot_l") + P("foot_r")) * 0.5f;
    vec3 U    = snap(glm::normalize(P("head") - feet));
    vec3 L    = P("upperarm_l") - P("upperarm_r") + P("thigh_l") - P("thigh_r");
    L         = snap(glm::normalize(L - U * glm::dot(L, U)));
    L         = glm::normalize(L - U * glm::dot(L, U));
    vec3 F    = glm::cross(L, U);
    if (glm::dot(F, P("ball_l") - P("foot_l")) < 0.0f) F = -F;
    // Offsets are written as (left, forward, up) in centimetres of the rest pose.
    auto O    = [&](float l, float f, float u) { return L * l + F * f + U * u; };
    float unit = glm::length(P("head") - feet) > 10.0f ? 1.0f : 0.01f;  // the file's units per centimetre
    auto  cm   = [&](float v) { return v * unit; };
    auto  Ocm  = [&](float l, float f, float u) { return O(cm(l), cm(f), cm(u)); };
    const glm::mat3 world(L, F, U);

    std::vector<Piece> pieces;
    // Tapered capsule over the stretch [t0, t1] of the line a -> b (radii ra at a, rb at b), rounded
    // past both ends so that neighbours meet in a ball joint. `flat` squeezes the section along the
    // local y axis: a round piece would hide a bone turning about its own length (the twist bones);
    // an oval one shows it. `side` sets the local x axis (the wide side of the oval).
    auto seg = [&](vec3 a, vec3 b, float ra, float rb, const std::string& bone, float t0 = 0.0f, float t1 = 1.0f, float flat = 1.0f,
                   vec3 side = vec3(0.0f), int n = 10) {
        Piece p;
        vec3  z = glm::normalize(b - a);
        if (glm::length(side) < 1e-6f) side = glm::cross(std::abs(glm::dot(z, U)) < 0.9f ? U : F, z);
        vec3 x   = glm::normalize(side - z * glm::dot(side, z));
        vec3 a0  = a + (b - a) * t0, b0 = a + (b - a) * t1;
        p.axes   = glm::mat3(x, glm::cross(z, x), z);
        p.centre = (a0 + b0) * 0.5f;
        p.core   = vec3(0.0f, 0.0f, glm::length(b0 - a0) * 0.5f);
        p.r0     = cm(ra + (rb - ra) * t0);
        p.r1     = cm(ra + (rb - ra) * t1);
        p.scale  = vec3(1.0f, flat, 1.0f);
        p.joint  = joint(bone);
        p.n      = n;
        pieces.push_back(p);
    };
    auto ell = [&](vec3 c, float rl, float rf, float ru, const std::string& bone, int mesh = 0, int n = 10) {
        Piece p;
        p.axes   = world;
        p.centre = c;
        p.scale  = vec3(cm(rl), cm(rf), cm(ru));
        p.joint  = joint(bone);
        p.mesh   = mesh;
        p.n      = n;
        pieces.push_back(p);
    };
    auto box = [&](vec3 c, const glm::mat3& axes, vec3 half, float round, const std::string& bone, int n = 10) {
        Piece p;
        p.axes   = axes;
        p.centre = c;
        p.r0 = p.r1 = cm(round);
        p.core      = glm::max(half * unit - vec3(p.r0), vec3(0.0f));
        p.joint     = joint(bone);
        p.n         = n;
        pieces.push_back(p);
    };

    // Every bone the clips move has a piece of its own (the ik_*, weapon_* and attach sockets and
    // the root are not body parts): pelvis, five spine bones, two neck bones, head; per side the
    // clavicle, the upper arm and forearm in three pieces each (main bone and its two twist bones),
    // hand, four metacarpals, fifteen finger bones, thigh and shin in three pieces each, foot, toes.

    // Head (eyes and nose show where it faces) and neck.
    // (Sizes follow the stocky test dummy, not anatomy: thick neck and limbs, a big round head.)
    const vec3 skullR(9.8f, 11.0f, 12.0f);
    vec3       skull = P("head") + Ocm(0.0f, 2.0f, 6.6f);
    ell(skull, skullR.x, skullR.y, skullR.z, "head");
    for (float side : {-1.0f, 1.0f}) {
        float l = 3.4f, u = 1.6f;
        float f = skullR.y * std::sqrt(1.0f - (l / skullR.x) * (l / skullR.x) - (u / skullR.z) * (u / skullR.z)) - 0.4f;
        ell(skull + Ocm(side * l, f, u), 1.25f, 1.25f, 1.25f, "head", 1, 6);
    }
    ell(skull + Ocm(0.0f, skullR.y - 0.6f, -2.4f), 1.4f, 2.0f, 2.4f, "head", 0, 6);
    seg(P("neck_01"), P("neck_02"), 7.0f, 6.7f, "neck_01");
    seg(P("neck_02"), P("head") + Ocm(0.0f, 1.0f, 1.0f), 6.7f, 6.4f, "neck_02");

    // Torso: a yoke between the shoulders, the chest, three belly rings and the pelvis, each on its
    // own bone, so a bending spine opens and closes the gaps between them.
    ell(P("spine_05") + Ocm(0.0f, -0.6f, 2.6f), 17.5f, 10.8f, 8.6f, "spine_05");
    ell(P("spine_04") + Ocm(0.0f, 1.2f, 2.8f), 18.4f, 12.6f, 9.8f, "spine_04");
    ell(P("spine_03") + Ocm(0.0f, 0.7f, 2.4f), 16.2f, 11.8f, 6.6f, "spine_03");
    ell(P("spine_02") + Ocm(0.0f, 0.4f, 1.4f), 15.5f, 11.5f, 6.4f, "spine_02");
    ell(P("spine_01") + Ocm(0.0f, -0.1f, 1.6f), 15.3f, 11.4f, 6.4f, "spine_01");
    ell(P("pelvis") + Ocm(0.0f, -0.8f, -2.6f), 16.6f, 12.0f, 10.4f, "pelvis");

    const char* fingers[4] = {"index", "middle", "ring", "pinky"};
    const float fingerR[4] = {1.05f, 1.1f, 1.02f, 0.92f};
    const float metaR[4]   = {1.6f, 1.65f, 1.55f, 1.45f};
    for (int s = 0; s < 2; ++s) {
        const std::string x    = s == 0 ? "_l" : "_r";
        const float       side = s == 0 ? 1.0f : -1.0f;
        auto              B    = [&](const char* base) { return std::string(base) + x; };
        // Shoulder: the clavicle carries the top of the shoulder (a shrug moves it), the upper arm
        // a cap over the joint.
        seg(P(B("clavicle")) + Ocm(0.0f, 0.0f, 4.0f), P(B("upperarm")) + Ocm(0.0f, 0.0f, 2.0f), 5.6f, 6.0f, B("clavicle"), 0.1f, 1.0f, 0.85f);
        ell(P(B("upperarm")) + Ocm(side * 1.2f, 0.0f, 0.6f), 7.0f, 7.0f, 7.0f, B("upperarm"));
        // Upper arm and forearm: three oval pieces each, the middle and the outer ones on the twist
        // bones, which carry part of the arm's roll.
        vec3 sh = P(B("upperarm")), el = P(B("lowerarm")), wr = P(B("hand"));
        seg(sh, el, 6.0f, 5.2f, B("upperarm_twist_01"), 0.0f, 0.42f, 0.88f);
        seg(sh, el, 6.0f, 5.2f, B("upperarm_twist_02"), 0.42f, 0.78f, 0.88f);
        seg(sh, el, 6.0f, 5.2f, B("upperarm"), 0.78f, 1.0f, 0.88f);
        seg(el, wr, 5.2f, 4.0f, B("lowerarm"), 0.0f, 0.3f, 0.85f);
        seg(el, wr, 5.2f, 4.0f, B("lowerarm_twist_02"), 0.3f, 0.65f, 0.85f);
        seg(el, wr, 5.2f, 4.0f, B("lowerarm_twist_01"), 0.65f, 1.0f, 0.85f);
        // Hand: a wrist block, the palm as four metacarpal bars, three bones per finger and thumb.
        vec3      across = P(B("pinky_01")) - P(B("index_01"));
        vec3      hz     = glm::normalize(P(B("middle_01")) - wr);
        vec3      hx     = glm::normalize(across - hz * glm::dot(across, hz));
        glm::mat3 handAxes(hx, glm::cross(hz, hx), hz);
        box(wr + hz * cm(1.6f), handAxes, vec3(3.9f, 1.9f, 2.6f), 1.2f, B("hand"), 6);
        for (int f = 0; f < 4; ++f) {
            std::string fb = std::string(fingers[f]);
            vec3        m  = P(fb + "_metacarpal" + x), k1 = P(fb + "_01" + x), k2 = P(fb + "_02" + x), k3 = P(fb + "_03" + x);
            vec3        tip = k3 + (k3 - k2) * 0.9f;
            float       r   = fingerR[f];
            seg(m, k1, metaR[f], metaR[f] * 0.92f, fb + "_metacarpal" + x, 0.0f, 1.0f, 0.72f, across, 6);
            seg(k1, k2, r, r * 0.93f, fb + "_01" + x, 0.0f, 1.0f, 0.85f, across, 6);
            seg(k2, k3, r * 0.93f, r * 0.87f, fb + "_02" + x, 0.0f, 1.0f, 0.85f, across, 6);
            seg(k3, tip, r * 0.87f, r * 0.76f, fb + "_03" + x, 0.0f, 1.0f, 0.85f, across, 6);
        }
        {
            vec3 t1 = P(B("thumb_01")), t2 = P(B("thumb_02")), t3 = P(B("thumb_03"));
            vec3 tip = t3 + glm::normalize(t3 - t2) * cm(2.6f);
            seg(t1, t2, 1.8f, 1.35f, B("thumb_01"), 0.0f, 1.0f, 0.85f, across, 6);
            seg(t2, t3, 1.3f, 1.18f, B("thumb_02"), 0.0f, 1.0f, 0.85f, across, 6);
            seg(t3, tip, 1.18f, 0.98f, B("thumb_03"), 0.0f, 1.0f, 0.85f, across, 6);
        }
        // Leg: thigh and shin in three oval pieces each (main bone and twist bones), a box foot from
        // heel to ball and a toe box on the ball joint.
        vec3 hip = P(B("thigh")), knee = P(B("calf")), ank = P(B("foot"));
        seg(hip, knee, 9.6f, 7.6f, B("thigh"), 0.0f, 0.38f, 0.93f);
        seg(hip, knee, 9.6f, 7.6f, B("thigh_twist_01"), 0.38f, 0.8f, 0.93f);
        seg(hip, knee, 9.6f, 7.6f, B("thigh"), 0.8f, 1.0f, 0.93f);
        seg(knee, ank, 7.3f, 5.6f, B("calf"), 0.0f, 0.3f, 0.9f);
        seg(knee, ank, 7.3f, 5.6f, B("calf_twist_02"), 0.3f, 0.65f, 0.9f);
        seg(knee, ank, 7.3f, 5.6f, B("calf_twist_01"), 0.65f, 1.0f, 0.9f);
        {
            vec3  ankle = P("foot" + x), ball = P("ball" + x);
            float ground = glm::dot(P("root"), U);  // the root bone stands on the floor
            float reach  = glm::dot(ball - ankle, F);  // ankle to ball, forward
            vec3  base   = ankle - U * (glm::dot(ankle, U) - ground);  // ankle dropped onto the ground
            float heel = cm(7.0f), toe = reach + cm(1.0f);
            box(base + F * ((toe - heel) * 0.5f) + U * cm(4.5f), world, vec3(5.8f, (toe + heel) / unit * 0.5f, 4.5f), 1.7f, "foot" + x);
            vec3 tb = ball - U * (glm::dot(ball, U) - ground);
            box(tb + F * cm(3.2f) + U * cm(2.9f), world, vec3(5.6f, 4.3f, 2.9f), 1.4f, "ball" + x);
        }
    }

    // Tessellate. The pieces are in rest-pose scene space, the same space as the bones' globals.
    MeshOut mesh[2];
    for (const auto& p : pieces) Tessellate(p, p.n, mesh[p.mesh]);
    // The loader drops every joint that no vertex follows (assimp's LimitBoneWeights removes empty
    // bones), and with them the clavicles, the twist bones and the root. Each such joint gets one
    // triangle of zero area at its own position: nothing is drawn, the joint stays in the skeleton.
    std::vector<bool> used(nodes.size() - 1, false);
    for (const auto& p : pieces) used[static_cast<size_t>(p.joint)] = true;
    std::string bare;
    for (size_t j = 0; j < used.size(); ++j) {
        if (used[j]) continue;
        bare += " " + nodes[j + 1].name;
        uint32_t v = static_cast<uint32_t>(mesh[0].pos.size());
        for (int k = 0; k < 3; ++k) {
            mesh[0].pos.push_back(vec3(nodes[j + 1].global[3]));
            mesh[0].nrm.push_back(U);
            mesh[0].joint.push_back(static_cast<uint16_t>(j));
        }
        mesh[0].idx.insert(mesh[0].idx.end(), {v, v + 1, v + 2});
    }
    std::printf("## joints without a piece:%s\n", bare.c_str());

    std::vector<SkinMesh> out(2);
    const char*           names[2] = {"Body", "Eyes"};
    for (int m = 0; m < 2; ++m) {
        out[static_cast<size_t>(m)].name     = names[m];
        out[static_cast<size_t>(m)].material = m;
        out[static_cast<size_t>(m)].pos      = mesh[m].pos;
        out[static_cast<size_t>(m)].nrm      = mesh[m].nrm;
        out[static_cast<size_t>(m)].idx      = mesh[m].idx;
        for (uint16_t j : mesh[m].joint) {
            out[static_cast<size_t>(m)].joints.insert(out[static_cast<size_t>(m)].joints.end(), {j, 0, 0, 0});
            out[static_cast<size_t>(m)].weights.insert(out[static_cast<size_t>(m)].weights.end(), {1.0f, 0.0f, 0.0f, 0.0f});
        }
    }
    std::printf("## %zu pieces\n", pieces.size());
    return WriteGlb(nodes, out, outPath);
}

// The levels of detail the engine makes for a skinned model (as SkinnedMesh::Create does), each
// written as <prefix>_L<n>.obj in the model's bind pose, to be looked at outside the game. Prints,
// for each, its triangles, its error and the distance from which it stands in for the whole.
// `raw`: without the limits that keep a level sound (the error allowed, the volume kept), so
// every ratio gives a level, to see what the limits turn away.
int Lods(const char* modelPath, const char* prefix, bool raw) {
    const auto data = se::SkinnedModelLoader::Load(modelPath);
    if (!data) {
        std::puts("## FAIL could not load the model");
        return 1;
    }
    se::AutoLodOptions options;
    if (raw) {
        options.Lod.MaxError      = 1.0f;
        options.Lod.MaxVolumeLoss = 0.0f;
    }
    const glm::vec3          size  = data->Bounds.Max - data->Bounds.Min;
    const float              scale = 1.7f / std::max({size.x, size.y, size.z, 1e-6f});  // to metres: about 1.7 m tall
    const float              fov   = glm::radians(60.0f), height = 1080.0f;
    // Per mesh: level 0 and the coarser ones kept.
    std::vector<std::vector<std::vector<uint32_t>>> levels;
    std::vector<std::vector<float>>                 errors;
    size_t                                          most = 1;
    for (const se::SkinnedSubMeshData& mesh : data->SubMeshes) {
        levels.push_back({mesh.Indices});
        errors.push_back({0.0f});
        for (se::MeshLodLevel& level : se::AutoLod::SkinnedLevels(mesh, options)) {
            errors.back().push_back(level.Error);
            levels.back().push_back(std::move(level.Indices));
        }
        most = std::max(most, levels.back().size());
    }
    for (size_t n = 0; n < most; ++n) {
        const std::string path = std::string(prefix) + "_L" + std::to_string(n) + ".obj";
        std::ofstream     f(path);
        size_t            base = 1, tris = 0;
        float             error = 0.0f;
        for (size_t m = 0; m < data->SubMeshes.size(); ++m) {
            const se::SkinnedSubMeshData&  mesh = data->SubMeshes[m];
            const size_t                   k    = std::min(n, levels[m].size() - 1);
            const std::vector<uint32_t>&   idx  = levels[m][k];
            for (const se::SkinnedVertex& v : mesh.Vertices) f << "v " << v.Position.x * scale << ' ' << v.Position.y * scale << ' ' << v.Position.z * scale << '\n';
            for (size_t i = 0; i + 2 < idx.size(); i += 3) f << "f " << base + idx[i] << ' ' << base + idx[i + 1] << ' ' << base + idx[i + 2] << '\n';
            base += mesh.Vertices.size();
            tris += idx.size() / 3;
            error = std::max(error, errors[m][k]);
        }
        std::printf("## level %zu: %6zu triangles, error %.2f mm, drawn from %.1f m (1080 pixels tall, 60 deg) -> %s\n", n, tris, error * scale * 1000.0f,
                    n == 0 ? 0.0f : se::MeshLod::Distance(error * scale, fov, height), path.c_str());
    }
    return 0;
}

}  // namespace

int RunMannequin(int argc, char** argv) {
    if (argc > 3 && std::strcmp(argv[2], "dump") == 0) return Dump(argv[3], argc > 4 && std::strcmp(argv[4], "tracks") == 0);
    if (argc > 4 && std::strcmp(argv[2], "build") == 0) return Build(argv[3], argv[4]);
    if (argc > 4 && std::strcmp(argv[2], "lods") == 0) return Lods(argv[3], argv[4], argc > 5 && std::strcmp(argv[5], "raw") == 0);
    if (argc > 4 && std::strcmp(argv[2], "convert") == 0) return Convert(argv[3], argv[4], argc > 5 ? argv[5] : "", argc > 6 ? argv[6] : "root");
    std::puts("usage: loco_tests mannequin dump <fbx> [tracks] | build <fbx> <out.glb> | lods <model.glb> <out prefix> [raw] | convert <model.fbx> <out.glb> [clip.fbx whose rest pose to take] [top bone, default root]");
    return 0;
}
