// car_bake - turns a car model file into the game's car format (see vehicle/VehicleModel.h).
//
//   car_bake list <model file>            print the node tree: names, triangles, bounds
//   car_bake bake <recipe.json> <out dir> build car.json + car.bin (+ textures) from a recipe
//   car_bake bones <model file>    triangles per bone they follow, with their bounds
//   car_bake islands <model file> [top] [min triangles]
//       a model that comes as one mesh (a skinned car with a bone per wheel): the separate
//       shells it is made of, per material, with size, bounds and the bone they follow. This is
//       how the doors, the bonnet and the steering wheel of such a model are found.
//
// The recipe says which nodes are which part of the car, where the hinges are, how much to
// simplify and how finely to tessellate the panels that can be dented. Everything is converted to
// car space: origin on the ground between the axles, +Y up, +Z to the front, +X to the left.
//
// A model that is one mesh has no node per part. Its parts are picked out of the mesh instead, by
// rules that have no "nodes" (all in the model's own units and axes, as `islands` prints them):
//   "bone": "Wheel_Front_Left"   shells that follow that bone
//   "follows": ["door_front_left", "window_front_left"]
//                                triangles (not whole shells) that follow one of these bones: the
//                                parts of a body welded into one shell but skinned a bone per part
//   "material": "*Glass*"        shells of that material
//   "box": [x0,y0,z0, x1,y1,z1]  shells that lie inside the box
//   "minSize" / "maxSize"        shells whose longest side is in that range
//   "offAxis": 4                 shells whose middle is that far from their bone's axle (a brake
//                                caliper, which must not spin with the wheel)
//   "prism": {"axes": "xy", "points": [[x,y],...], "range": [z0, z1]}
//                                everything inside a convex outline, cut out of whatever it
//                                crosses (a door of a body that was modelled in one piece)
//   "as": "tyre"                 the material these triangles get (see "materials")
//   "hull": false                not part of the collision shape (a mirror)
// The first rule that takes a triangle keeps it.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include "core/Json.h"
#include "meshoptimizer.h"
#include "vehicle/VehicleModel.h"

using namespace loco;

namespace {

glm::mat4 ToGlm(const aiMatrix4x4& m) {
    return glm::mat4(m.a1, m.b1, m.c1, m.d1, m.a2, m.b2, m.c2, m.d2, m.a3, m.b3, m.c3, m.d3, m.a4, m.b4, m.c4, m.d4);
}

bool Wild(const std::string& pattern, const std::string& text) {
    // '*' matches any run of characters; case-insensitive.
    size_t p = 0, t = 0, star = std::string::npos, mark = 0;
    auto   eq = [](char a, char b) { return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b)); };
    while (t < text.size()) {
        if (p < pattern.size() && pattern[p] != '*' && eq(pattern[p], text[t])) {
            ++p, ++t;
        } else if (p < pattern.size() && pattern[p] == '*') {
            star = p++;
            mark = t;
        } else if (star != std::string::npos) {
            p = star + 1;
            t = ++mark;
        } else {
            return false;
        }
    }
    while (p < pattern.size() && pattern[p] == '*') ++p;
    return p == pattern.size();
}

struct Bounds {
    glm::vec3 lo{1e9f}, hi{-1e9f};
    void      Add(const glm::vec3& p) {
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
    }
    bool      Valid() const { return lo.x <= hi.x; }
    glm::vec3 Centre() const { return (lo + hi) * 0.5f; }
    glm::vec3 Half() const { return (hi - lo) * 0.5f; }
};

void ListNode(const aiScene* scene, const aiNode* node, const glm::mat4& parent, int depth) {
    glm::mat4 world = parent * ToGlm(node->mTransformation);
    Bounds    b;
    size_t    tris = 0;
    std::string mats;
    for (unsigned i = 0; i < node->mNumMeshes; ++i) {
        const aiMesh* m = scene->mMeshes[node->mMeshes[i]];
        tris += m->mNumFaces;
        for (unsigned v = 0; v < m->mNumVertices; ++v) b.Add(glm::vec3(world * glm::vec4(m->mVertices[v].x, m->mVertices[v].y, m->mVertices[v].z, 1.0f)));
        aiString name;
        scene->mMaterials[m->mMaterialIndex]->Get(AI_MATKEY_NAME, name);
        if (!mats.empty()) mats += ",";
        mats += name.C_Str();
    }
    glm::vec3 o = glm::vec3(world[3]);
    std::printf("%*s%s o(%.2f %.2f %.2f)", depth, "", node->mName.C_Str(), o.x, o.y, o.z);
    if (tris) std::printf(" |%zu [%s] x%.2f..%.2f y%.2f..%.2f z%.2f..%.2f", tris, mats.c_str(), b.lo.x, b.hi.x, b.lo.y, b.hi.y, b.lo.z, b.hi.z);
    std::printf("\n");
    for (unsigned i = 0; i < node->mNumChildren; ++i) ListNode(scene, node->mChildren[i], world, depth + 1);
}

const aiScene* LoadScene(Assimp::Importer& importer, const std::string& path) {
    importer.SetPropertyBool(AI_CONFIG_IMPORT_FBX_PRESERVE_PIVOTS, false);
    importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_USE_COLLADA_NAMES, true);
    const aiScene* scene = importer.ReadFile(path, aiProcess_Triangulate | aiProcess_JoinIdenticalVertices | aiProcess_GenSmoothNormals | aiProcess_SortByPType);
    if (!scene || !scene->mRootNode) std::printf("cannot read %s: %s\n", path.c_str(), importer.GetErrorString());
    return scene;
}

// ---- one mesh, many shells --------------------------------------------------------------------

// The shells of a mesh: triangles joined through shared corners (corners are the same when they
// are at the same place, whatever their normal or texture coordinate).
struct Shells {
    std::vector<int> ofFace;  // shell number of each face, 0..count-1
    int              count = 0;
};

Shells FindShells(const aiMesh* m, float weld) {
    std::unordered_map<uint64_t, uint32_t> at;
    std::vector<uint32_t>                  id(m->mNumVertices), up;
    for (unsigned v = 0; v < m->mNumVertices; ++v) {
        auto     q   = [&](float f) { return static_cast<uint64_t>(std::llround(f / weld) + (1 << 20)) & 0x1FFFFF; };
        uint64_t key = q(m->mVertices[v].x) | (q(m->mVertices[v].y) << 21) | (q(m->mVertices[v].z) << 42);
        auto     it  = at.find(key);
        if (it == at.end()) {
            it = at.emplace(key, static_cast<uint32_t>(up.size())).first;
            up.push_back(it->second);
        }
        id[v] = it->second;
    }
    auto root = [&](uint32_t a) {
        while (up[a] != a) a = up[a] = up[up[a]];
        return a;
    };
    for (unsigned f = 0; f < m->mNumFaces; ++f) {
        const aiFace& face = m->mFaces[f];
        for (unsigned k = 1; k < face.mNumIndices; ++k) up[root(id[face.mIndices[k]])] = root(id[face.mIndices[0]]);
    }
    Shells                            s;
    std::unordered_map<uint32_t, int> number;
    s.ofFace.resize(m->mNumFaces);
    for (unsigned f = 0; f < m->mNumFaces; ++f) {
        uint32_t r  = root(id[m->mFaces[f].mIndices[0]]);
        auto     it = number.find(r);
        if (it == number.end()) it = number.emplace(r, s.count++).first;
        s.ofFace[f] = it->second;
    }
    return s;
}

// The bone each vertex follows most (-1: none).
std::vector<int> MainBone(const aiMesh* m) {
    std::vector<int>   bone(m->mNumVertices, -1);
    std::vector<float> weight(m->mNumVertices, 0.0f);
    for (unsigned b = 0; b < m->mNumBones; ++b) {
        for (unsigned k = 0; k < m->mBones[b]->mNumWeights; ++k) {
            const aiVertexWeight& w = m->mBones[b]->mWeights[k];
            if (w.mWeight > weight[w.mVertexId]) weight[w.mVertexId] = w.mWeight, bone[w.mVertexId] = static_cast<int>(b);
        }
    }
    return bone;
}

struct ShellRow {
    std::string material, bone;
    int         number = 0;
    size_t      tris   = 0;
    Bounds      b;
};

void ListShells(const aiScene* scene, const aiNode* node, const glm::mat4& parent, std::vector<ShellRow>& rows) {
    glm::mat4 world = parent * ToGlm(node->mTransformation);
    for (unsigned i = 0; i < node->mNumMeshes; ++i) {
        const aiMesh* m = scene->mMeshes[node->mMeshes[i]];
        aiString      name;
        scene->mMaterials[m->mMaterialIndex]->Get(AI_MATKEY_NAME, name);
        Shells           s    = FindShells(m, 0.02f);
        std::vector<int> bone = MainBone(m);
        std::vector<ShellRow>             mine(static_cast<size_t>(s.count));
        std::vector<std::map<int, int>>   votes(static_cast<size_t>(s.count));
        for (unsigned f = 0; f < m->mNumFaces; ++f) {
            ShellRow& r = mine[static_cast<size_t>(s.ofFace[f])];
            ++r.tris;
            for (unsigned k = 0; k < m->mFaces[f].mNumIndices; ++k) {
                unsigned v = m->mFaces[f].mIndices[k];
                r.b.Add(glm::vec3(world * glm::vec4(m->mVertices[v].x, m->mVertices[v].y, m->mVertices[v].z, 1.0f)));
                ++votes[static_cast<size_t>(s.ofFace[f])][bone[v]];
            }
        }
        for (int k = 0; k < s.count; ++k) {
            ShellRow& r = mine[static_cast<size_t>(k)];
            r.material  = name.C_Str();
            r.number    = k;
            int best = -1, n = 0;
            for (auto& v : votes[static_cast<size_t>(k)]) {
                if (v.second > n) n = v.second, best = v.first;
            }
            r.bone = best >= 0 ? m->mBones[best]->mName.C_Str() : "-";
            rows.push_back(r);
        }
    }
    for (unsigned i = 0; i < node->mNumChildren; ++i) ListShells(scene, node->mChildren[i], world, rows);
}

int Islands(const std::string& path, size_t top, size_t least) {
    Assimp::Importer importer;
    const aiScene*   scene = LoadScene(importer, path);
    if (!scene) return 1;
    std::vector<ShellRow> rows;
    ListShells(scene, scene->mRootNode, glm::mat4(1.0f), rows);
    std::sort(rows.begin(), rows.end(), [](const ShellRow& a, const ShellRow& b) { return a.tris > b.tris; });
    size_t total = 0, shown = 0, small = 0;
    for (const auto& r : rows) total += r.tris;
    std::printf("%zu shells, %zu triangles (source units, source axes)\n", rows.size(), total);
    for (const auto& r : rows) {
        if (shown >= top || r.tris < least) {
            small += r.tris;
            continue;
        }
        ++shown;
        std::printf("%-22s #%-4d %6zu  %-18s x %7.1f..%7.1f  y %6.1f..%6.1f  z %7.1f..%7.1f\n", r.material.c_str(), r.number, r.tris, r.bone.c_str(), r.b.lo.x, r.b.hi.x, r.b.lo.y,
                    r.b.hi.y, r.b.lo.z, r.b.hi.z);
    }
    std::printf("(%zu triangles in the %zu shells not listed)\n", small, rows.size() - shown);
    return 0;
}

// Triangles per bone they follow (two corners' bone), with bounds and materials: how a skinned car
// whose body is one welded shell is cut into its parts.
void ListBones(const aiScene* scene, const aiNode* node, const glm::mat4& parent, std::map<std::string, ShellRow>& rows) {
    glm::mat4 world = parent * ToGlm(node->mTransformation);
    for (unsigned i = 0; i < node->mNumMeshes; ++i) {
        const aiMesh*    m    = scene->mMeshes[node->mMeshes[i]];
        std::vector<int> bone = MainBone(m);
        aiString         name;
        scene->mMaterials[m->mMaterialIndex]->Get(AI_MATKEY_NAME, name);
        for (unsigned f = 0; f < m->mNumFaces; ++f) {
            const aiFace& face = m->mFaces[f];
            if (face.mNumIndices != 3) continue;
            int         b0 = bone[face.mIndices[0]], b1 = bone[face.mIndices[1]], b2 = bone[face.mIndices[2]];
            int         b  = (b1 == b2) ? b1 : b0;
            std::string bn = b >= 0 ? m->mBones[b]->mName.C_Str() : "-";
            ShellRow&   r  = rows[bn];
            r.bone         = bn;
            ++r.tris;
            if (r.material.find(name.C_Str()) == std::string::npos) r.material += std::string(r.material.empty() ? "" : ",") + name.C_Str();
            for (int k = 0; k < 3; ++k) {
                unsigned v = face.mIndices[k];
                r.b.Add(glm::vec3(world * glm::vec4(m->mVertices[v].x, m->mVertices[v].y, m->mVertices[v].z, 1.0f)));
            }
        }
    }
    for (unsigned i = 0; i < node->mNumChildren; ++i) ListBones(scene, node->mChildren[i], world, rows);
}

int Bones(const std::string& path) {
    Assimp::Importer importer;
    const aiScene*   scene = LoadScene(importer, path);
    if (!scene) return 1;
    std::map<std::string, ShellRow> rows;
    ListBones(scene, scene->mRootNode, glm::mat4(1.0f), rows);
    for (const auto& [n, r] : rows) {
        std::printf("%-26s %6zu  x %7.1f..%7.1f  y %6.1f..%6.1f  z %7.1f..%7.1f  %s\n", n.c_str(), r.tris, r.b.lo.x, r.b.hi.x, r.b.lo.y, r.b.hi.y, r.b.lo.z, r.b.hi.z,
                    r.material.c_str());
    }
    return 0;
}

// ---- the recipe -------------------------------------------------------------------------------

struct Rule {
    std::vector<std::string> nodes;
    std::string              part;        // body, drop, door_fl.., hood, trunk, wheel_fl.., hub_fl.., steering
    std::string              pivot;       // "node": the node's origin; "front" / "rear" / "top": that edge of the part
    glm::vec3                axis{0.0f};  // zero: chosen from the kind of part
    float                    open     = 0.0f;  // degrees
    float                    ratio    = -1.0f; // simplification override
    float                    maxEdge  = -1.0f;
    float                    mass     = -1.0f;
    std::string              axisNode;    // "x" / "y" / "z": the hinge axis is that local axis of the node
    glm::vec3                pivotAt{0.0f};  // car space, when the bounds give the wrong place (a mirror sticks out)
    bool                     hasPivotAt = false;
    // Picking triangles out of one mesh (source units and axes).
    std::string            bone, material, as;
    std::vector<std::string> follows;  // per triangle: the bone it follows is one of these
    bool                   hasBox = false, hasPrism = false, hull = true;
    glm::vec3              boxLo{0.0f}, boxHi{0.0f};
    float                  minSize = -1.0f, maxSize = -1.0f, offAxis = -1.0f;
    int                    pa = 0, pb = 1, pc = 2;  // prism: the outline's two axes, and the one it runs along
    std::vector<glm::vec2> outline;
    float                  prismLo = 0.0f, prismHi = 0.0f;
    bool Picks() const { return !bone.empty() || !follows.empty() || !material.empty() || hasBox || hasPrism || minSize > 0.0f || maxSize > 0.0f || offAxis >= 0.0f; }
};

// One shell of a mesh, as the picking rules see it.
struct ShellInfo {
    Bounds      b;
    std::string bone;
    float       size = 0.0f, off = -1.0f;
};

struct Bucket {
    const Rule* rule = nullptr;  // the picking rule, or null: the node's own part
    CarMesh     mesh;            // source space
};

// Splits a convex polygon by the plane dot(n, p) = d; `in` gets the side where dot(n, p) >= d.
void SplitPoly(const std::vector<CarVertex>& poly, const glm::vec3& n, float d, std::vector<CarVertex>* in, std::vector<CarVertex>* out) {
    const size_t count = poly.size();
    for (size_t i = 0; i < count; ++i) {
        const CarVertex &a = poly[i], &b = poly[(i + 1) % count];
        float sa = glm::dot(n, a.pos) - d, sb = glm::dot(n, b.pos) - d;
        if (std::abs(sa) < 1e-4f) sa = 0.0f;
        if (std::abs(sb) < 1e-4f) sb = 0.0f;
        if (sa >= 0.0f && in) in->push_back(a);
        if (sa <= 0.0f && out) out->push_back(a);
        if ((sa > 0.0f && sb < 0.0f) || (sa < 0.0f && sb > 0.0f)) {
            // The same point whichever way round the edge is met, so that the two triangles
            // that share it get the same new corner.
            bool             swap = std::tie(b.pos.x, b.pos.y, b.pos.z) < std::tie(a.pos.x, a.pos.y, a.pos.z);
            const CarVertex &p = swap ? b : a, &q = swap ? a : b;
            float            sp = swap ? sb : sa, sq = swap ? sa : sb, t = sp / (sp - sq);
            CarVertex        x;
            x.pos    = p.pos + (q.pos - p.pos) * t;
            x.normal = SafeNormalize(p.normal + (q.normal - p.normal) * t, p.normal);
            x.uv     = p.uv + (q.uv - p.uv) * t;
            if (in) in->push_back(x);
            if (out) out->push_back(x);
        }
    }
}

struct Plane {
    glm::vec3 n{0.0f};
    float     d = 0.0f;
};

std::vector<Plane> PrismPlanes(const Rule& r) {
    std::vector<Plane> planes;
    float              area = 0.0f;
    const size_t       n    = r.outline.size();
    for (size_t i = 0; i < n; ++i) {
        const glm::vec2 &p = r.outline[i], &q = r.outline[(i + 1) % n];
        area += p.x * q.y - q.x * p.y;
    }
    const float turn = area >= 0.0f ? 1.0f : -1.0f;
    for (size_t i = 0; i < n; ++i) {
        const glm::vec2 &p = r.outline[i], &q = r.outline[(i + 1) % n];
        Plane pl;
        pl.n[r.pa] = -(q.y - p.y) * turn;
        pl.n[r.pb] = (q.x - p.x) * turn;
        pl.n       = glm::normalize(pl.n);
        pl.d       = pl.n[r.pa] * p.x + pl.n[r.pb] * p.y;
        planes.push_back(pl);
    }
    Plane lo, hi;
    lo.n[r.pc] = 1.0f, lo.d = r.prismLo;
    hi.n[r.pc] = -1.0f, hi.d = -r.prismHi;
    planes.push_back(lo);
    planes.push_back(hi);
    return planes;
}

struct NodeMaterial {
    std::vector<std::string> nodes;
    std::string              material;
};

struct MaterialRule {
    std::string match;
    Json        set;
};

struct Group {
    // One part being assembled.
    CarPart   part;
    glm::vec3 nodeOrigin{0.0f};
    bool      hasOrigin = false;
    const Rule* rule    = nullptr;
    bool      spins     = true;
    glm::vec3 nodeAxis{0.0f};
};

glm::vec3 JsonV3(const Json& j, const glm::vec3& fallback) {
    if (!j.IsArray() || j.Items().size() < 3) return fallback;
    return {j.Items()[0].Float(), j.Items()[1].Float(), j.Items()[2].Float()};
}

struct PartId {
    PartKind kind;
    int      index;
    bool     drop  = false;
    bool     spins = true;
};

bool ParsePart(const std::string& s, PartId& out) {
    static const char* corners[] = {"fl", "fr", "rl", "rr"};
    out = {PartKind::Body, 0, false, true};
    if (s == "body") return true;
    if (s == "drop") {
        out.drop = true;
        return true;
    }
    if (s == "hood") {
        out.kind = PartKind::Hood;
        return true;
    }
    if (s == "trunk") {
        out.kind = PartKind::Trunk;
        return true;
    }
    if (s == "steering") {
        out.kind = PartKind::SteeringWheel;
        return true;
    }
    for (int c = 0; c < 4; ++c) {
        if (s == std::string("door_") + corners[c]) {
            out = {PartKind::Door, c, false, true};
            return true;
        }
        if (s == std::string("wheel_") + corners[c]) {
            out = {PartKind::Wheel, c, false, true};
            return true;
        }
        if (s == std::string("hub_") + corners[c]) {
            out = {PartKind::Wheel, c, false, false};
            return true;
        }
    }
    return false;
}

// Splits every edge longer than maxEdge at its middle, until none is left: a dent needs vertices
// to move, and a door made of two triangles has none.
void Tessellate(CarMesh& mesh, float maxEdge) {
    for (int pass = 0; pass < 8; ++pass) {
        std::map<std::pair<uint32_t, uint32_t>, uint32_t> mid;
        auto split = [&](uint32_t a, uint32_t b) -> int {
            if (glm::distance(mesh.vertices[a].pos, mesh.vertices[b].pos) <= maxEdge) return -1;
            auto key = std::make_pair(std::min(a, b), std::max(a, b));
            auto it  = mid.find(key);
            if (it != mid.end()) return static_cast<int>(it->second);
            CarVertex v;
            v.pos    = (mesh.vertices[a].pos + mesh.vertices[b].pos) * 0.5f;
            v.normal = SafeNormalize(mesh.vertices[a].normal + mesh.vertices[b].normal, mesh.vertices[a].normal);
            v.uv     = (mesh.vertices[a].uv + mesh.vertices[b].uv) * 0.5f;
            mesh.vertices.push_back(v);
            uint32_t id = static_cast<uint32_t>(mesh.vertices.size() - 1);
            mid[key]    = id;
            return static_cast<int>(id);
        };
        std::vector<uint32_t> out;
        out.reserve(mesh.indices.size() * 2);
        bool any = false;
        for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
            uint32_t a = mesh.indices[t], b = mesh.indices[t + 1], c = mesh.indices[t + 2];
            int      ab = split(a, b), bc = split(b, c), ca = split(c, a);
            int      n = (ab >= 0) + (bc >= 0) + (ca >= 0);
            auto     tri = [&](uint32_t x, uint32_t y, uint32_t z) {
                out.push_back(x);
                out.push_back(y);
                out.push_back(z);
            };
            if (n == 0) {
                tri(a, b, c);
                continue;
            }
            any = true;
            if (n == 3) {
                tri(a, ab, ca), tri(ab, b, bc), tri(ca, bc, c), tri(ab, bc, ca);
            } else if (n == 2) {
                // Rotate so the unsplit edge is a-b... handled case by case.
                if (ab < 0) tri(a, b, bc), tri(a, bc, ca), tri(ca, bc, c);
                else if (bc < 0) tri(b, c, ca), tri(b, ca, ab), tri(ab, ca, a);
                else tri(c, a, ab), tri(c, ab, bc), tri(bc, ab, b);
            } else {
                if (ab >= 0) tri(a, ab, c), tri(ab, b, c);
                else if (bc >= 0) tri(b, bc, a), tri(bc, c, a);
                else tri(c, ca, b), tri(ca, a, b);
            }
        }
        mesh.indices.swap(out);
        if (!any) break;
    }
}

void Simplify(CarMesh& mesh, float ratio, float error) {
    if (ratio >= 0.999f || mesh.indices.size() < 300) return;
    size_t                target = std::max<size_t>(static_cast<size_t>(mesh.indices.size() * ratio) / 3 * 3, 36);
    std::vector<uint32_t> out(mesh.indices.size());
    float                 got = 0.0f;
    size_t n = meshopt_simplify(out.data(), mesh.indices.data(), mesh.indices.size(), &mesh.vertices[0].pos.x, mesh.vertices.size(), sizeof(CarVertex), target, error, 0, &got);
    out.resize(n);
    mesh.indices.swap(out);
}

void Compact(CarMesh& mesh) {
    // Drop vertices nothing uses, then order for the GPU's caches.
    std::vector<uint32_t> remap(mesh.vertices.size());
    size_t n = meshopt_optimizeVertexFetchRemap(remap.data(), mesh.indices.data(), mesh.indices.size(), mesh.vertices.size());
    std::vector<CarVertex> verts(n);
    meshopt_remapVertexBuffer(verts.data(), mesh.vertices.data(), mesh.vertices.size(), sizeof(CarVertex), remap.data());
    meshopt_remapIndexBuffer(mesh.indices.data(), mesh.indices.data(), mesh.indices.size(), remap.data());
    mesh.vertices.swap(verts);
    std::vector<uint32_t> ordered(mesh.indices.size());
    meshopt_optimizeVertexCache(ordered.data(), mesh.indices.data(), mesh.indices.size(), mesh.vertices.size());
    mesh.indices.swap(ordered);
}

struct Baker {
    const aiScene*            scene = nullptr;
    std::vector<Rule>         rules;
    std::vector<MaterialRule> materialRules;
    std::vector<NodeMaterial> nodeMaterials;   // models that come with one material for everything
    std::vector<std::string>  report;          // node names whose car-space bounds are printed
    std::vector<std::pair<std::string, Bounds>> reported;
    std::map<std::string, int> namedMaterials;
    float                     ratio = 1.0f, error = 0.002f;
    std::vector<glm::vec3>    hullPoints;      // body vertices the collision hull may use
    std::vector<Group>        groups;
    glm::mat4                 fix{1.0f};  // source space -> car space, before recentring
    VehicleModel              model;
    std::string               outDir;
    std::map<unsigned, int>   materialMap;
    int                       sourceTris = 0;
    glm::vec3                 srcLeft{1.0f, 0.0f, 0.0f};  // the car's left, in source axes

    glm::mat4 NodeWorld(const aiNode* n) const {
        glm::mat4 m(1.0f);
        for (; n; n = n->mParent) m = ToGlm(n->mTransformation) * m;
        return m;
    }

    // The triangles of one source mesh, shared out among the picking rules (source space).
    std::vector<Bucket> Split(const aiMesh* src, const glm::mat4& world) {
        std::vector<const Rule*> pick;
        for (const auto& r : rules) {
            if (r.Picks()) pick.push_back(&r);
        }
        glm::mat3 normal = glm::transpose(glm::inverse(glm::mat3(world)));
        std::vector<CarVertex> verts(src->mNumVertices);
        for (unsigned v = 0; v < src->mNumVertices; ++v) {
            CarVertex& cv = verts[v];
            cv.pos        = glm::vec3(world * glm::vec4(src->mVertices[v].x, src->mVertices[v].y, src->mVertices[v].z, 1.0f));
            cv.normal     = src->mNormals ? SafeNormalize(normal * glm::vec3(src->mNormals[v].x, src->mNormals[v].y, src->mNormals[v].z), kUp) : kUp;
            if (src->mTextureCoords[0]) cv.uv = {src->mTextureCoords[0][v].x, src->mTextureCoords[0][v].y};
        }
        std::vector<Bucket> buckets(pick.size() + 1);
        for (size_t k = 0; k < pick.size(); ++k) buckets[k].rule = pick[k];
        auto emit = [&](size_t bucket, const std::vector<CarVertex>& poly) {
            CarMesh& m = buckets[bucket].mesh;
            for (size_t k = 1; k + 1 < poly.size(); ++k) {
                if (glm::length(glm::cross(poly[k].pos - poly[0].pos, poly[k + 1].pos - poly[0].pos)) < 1e-7f) continue;
                for (const CarVertex* v : {&poly[0], &poly[k], &poly[k + 1]}) {
                    m.indices.push_back(static_cast<uint32_t>(m.vertices.size()));
                    m.vertices.push_back(*v);
                }
            }
        };
        if (pick.empty()) {
            buckets[0].mesh.vertices = verts;
            for (unsigned f = 0; f < src->mNumFaces; ++f) {
                if (src->mFaces[f].mNumIndices != 3) continue;
                for (int k = 0; k < 3; ++k) buckets[0].mesh.indices.push_back(src->mFaces[f].mIndices[k]);
                ++sourceTris;
            }
            return buckets;
        }
        aiString matName;
        scene->mMaterials[src->mMaterialIndex]->Get(AI_MATKEY_NAME, matName);
        Shells                 shells = FindShells(src, 0.02f);
        std::vector<int>       bone   = MainBone(src);
        std::vector<ShellInfo> info(static_cast<size_t>(shells.count));
        {
            std::vector<std::map<int, int>> votes(info.size());
            for (unsigned f = 0; f < src->mNumFaces; ++f) {
                for (unsigned k = 0; k < src->mFaces[f].mNumIndices; ++k) {
                    unsigned v = src->mFaces[f].mIndices[k];
                    info[static_cast<size_t>(shells.ofFace[f])].b.Add(verts[v].pos);
                    ++votes[static_cast<size_t>(shells.ofFace[f])][bone[v]];
                }
            }
            for (size_t s = 0; s < info.size(); ++s) {
                int best = -1, n = 0;
                for (auto& v : votes[s]) {
                    if (v.second > n) n = v.second, best = v.first;
                }
                glm::vec3 half = info[s].b.Half();
                info[s].size   = 2.0f * std::max(half.x, std::max(half.y, half.z));
                if (best < 0) continue;
                info[s].bone = src->mBones[best]->mName.C_Str();
                if (const aiNode* bn = scene->mRootNode->FindNode(src->mBones[best]->mName)) {
                    glm::vec3 d = info[s].b.Centre() - glm::vec3(NodeWorld(bn)[3]);
                    info[s].off = glm::length(d - srcLeft * glm::dot(d, srcLeft));
                }
            }
        }
        // Which rules can take anything of each shell.
        auto fits = [&](const Rule& r, const ShellInfo& s) {
            if (!r.material.empty() && !Wild(r.material, matName.C_Str())) return false;
            if (!r.bone.empty() && !Wild(r.bone, s.bone)) return false;
            if (r.minSize > 0.0f && s.size < r.minSize) return false;
            if (r.maxSize > 0.0f && s.size > r.maxSize) return false;
            if (r.offAxis >= 0.0f && s.off < r.offAxis) return false;
            if (r.hasBox) {
                const glm::vec3 e(0.5f);
                if (glm::any(glm::lessThan(s.b.lo, r.boxLo - e)) || glm::any(glm::greaterThan(s.b.hi, r.boxHi + e))) return false;
            }
            return true;
        };
        std::vector<std::vector<Plane>> planes(pick.size());
        for (size_t k = 0; k < pick.size(); ++k) {
            if (pick[k]->hasPrism) planes[k] = PrismPlanes(*pick[k]);
        }
        // The bone a triangle follows: the one two of its corners follow (else its first corner's).
        auto faceBone = [&](const aiFace& face) -> std::string {
            int b0 = bone[face.mIndices[0]], b1 = bone[face.mIndices[1]], b2 = bone[face.mIndices[2]];
            int b  = (b1 == b2) ? b1 : b0;
            return b >= 0 ? src->mBones[b]->mName.C_Str() : "";
        };
        auto followed = [&](const Rule& r, const std::string& b) {
            if (r.follows.empty()) return true;
            for (const auto& pat : r.follows) {
                if (Wild(pat, b)) return true;
            }
            return false;
        };
        for (unsigned f = 0; f < src->mNumFaces; ++f) {
            const aiFace& face = src->mFaces[f];
            if (face.mNumIndices != 3) continue;
            ++sourceTris;
            const ShellInfo& s = info[static_cast<size_t>(shells.ofFace[f])];
            const std::string fb = faceBone(face);
            std::vector<std::vector<CarVertex>> rest{{verts[face.mIndices[0]], verts[face.mIndices[1]], verts[face.mIndices[2]]}};
            for (size_t k = 0; k < pick.size() && !rest.empty(); ++k) {
                if (!fits(*pick[k], s) || !followed(*pick[k], fb)) continue;
                if (!pick[k]->hasPrism) {
                    for (const auto& poly : rest) emit(k, poly);
                    rest.clear();
                    break;
                }
                std::vector<std::vector<CarVertex>> next;
                for (const auto& poly : rest) {
                    // Is any of it inside? (Most triangles are nowhere near: they stay whole.)
                    std::vector<CarVertex> in = poly, tmp;
                    for (const Plane& pl : planes[k]) {
                        tmp.clear();
                        SplitPoly(in, pl.n, pl.d, &tmp, nullptr);
                        in.swap(tmp);
                        if (in.size() < 3) break;
                    }
                    if (in.size() < 3) {
                        next.push_back(poly);
                        continue;
                    }
                    emit(k, in);
                    std::vector<CarVertex> left = poly, out;
                    for (const Plane& pl : planes[k]) {
                        tmp.clear(), out.clear();
                        SplitPoly(left, pl.n, pl.d, &tmp, &out);
                        if (out.size() >= 3) next.push_back(out);
                        left.swap(tmp);
                        if (left.size() < 3) break;
                    }
                }
                rest.swap(next);
            }
            for (const auto& poly : rest) emit(pick.size(), poly);
        }
        // Corners at the same place with the same normal are one vertex again.
        for (auto& bk : buckets) {
            CarMesh& m = bk.mesh;
            if (m.indices.empty()) continue;
            std::vector<uint32_t> remap(m.vertices.size());
            size_t n = meshopt_generateVertexRemap(remap.data(), m.indices.data(), m.indices.size(), m.vertices.data(), m.vertices.size(), sizeof(CarVertex));
            std::vector<CarVertex> out(n);
            meshopt_remapVertexBuffer(out.data(), m.vertices.data(), m.vertices.size(), sizeof(CarVertex), remap.data());
            meshopt_remapIndexBuffer(m.indices.data(), m.indices.data(), m.indices.size(), remap.data());
            m.vertices.swap(out);
        }
        return buckets;
    }

    int NamedMaterial(const std::string& name) {
        auto it = namedMaterials.find(name);
        if (it != namedMaterials.end()) return it->second;
        CarMaterial c;
        c.name = name;
        for (const auto& r : materialRules) {
            if (Wild(r.match, c.name)) Apply(r.set, c);
        }
        model.materials.push_back(c);
        return namedMaterials[name] = static_cast<int>(model.materials.size()) - 1;
    }

    static void Apply(const Json& set, CarMaterial& c) {
        if (set.Has("glass")) c.glass = set["glass"].Bool();
        if (set.Has("paint")) c.paint = set["paint"].Bool();
        if (set.Has("paint2")) c.paint2 = set["paint2"].Bool();
        if (set.Has("color")) c.color = JsonV3(set["color"], c.color);
        if (set.Has("metallic")) c.metallic = set["metallic"].Float();
        if (set.Has("roughness")) c.roughness = set["roughness"].Float();
        if (set.Has("emissive")) c.emissive = JsonV3(set["emissive"], c.emissive);
        if (set.Has("albedo")) c.albedo = set["albedo"].Str();
    }

    Group& GroupFor(const PartId& id, const std::string& name) {
        for (auto& g : groups) {
            if (g.part.kind == id.kind && g.part.index == id.index && g.spins == id.spins) return g;
        }
        groups.push_back({});
        Group& g      = groups.back();
        g.part.kind   = id.kind;
        g.part.index  = id.index;
        g.part.name   = name;
        g.spins       = id.spins;
        return g;
    }

    int MaterialFor(unsigned index) {
        auto it = materialMap.find(index);
        if (it != materialMap.end()) return it->second;
        const aiMaterial* m = scene->mMaterials[index];
        CarMaterial       c;
        aiString          name;
        m->Get(AI_MATKEY_NAME, name);
        c.name = name.C_Str();
        aiColor4D col(0.8f, 0.8f, 0.8f, 1.0f);
        if (m->Get(AI_MATKEY_BASE_COLOR, col) != AI_SUCCESS) m->Get(AI_MATKEY_COLOR_DIFFUSE, col);
        c.color = {col.r, col.g, col.b};
        float f = 0.0f;
        if (m->Get(AI_MATKEY_METALLIC_FACTOR, f) == AI_SUCCESS) c.metallic = f;
        if (m->Get(AI_MATKEY_ROUGHNESS_FACTOR, f) == AI_SUCCESS) c.roughness = f;
        aiColor3D em(0.0f, 0.0f, 0.0f);
        if (m->Get(AI_MATKEY_COLOR_EMISSIVE, em) == AI_SUCCESS) c.emissive = {em.r, em.g, em.b};
        aiString tex;
        if (m->GetTexture(aiTextureType_BASE_COLOR, 0, &tex) == AI_SUCCESS || m->GetTexture(aiTextureType_DIFFUSE, 0, &tex) == AI_SUCCESS) {
            if (const aiTexture* t = scene->GetEmbeddedTexture(tex.C_Str())) {
                if (t->mHeight == 0) {
                    std::string ext  = t->achFormatHint[0] ? t->achFormatHint : "png";
                    std::string file = "tex_" + std::to_string(model.materials.size()) + "." + ext;
                    std::ofstream out(outDir + "/" + file, std::ios::binary);
                    out.write(reinterpret_cast<const char*>(t->pcData), t->mWidth);
                    c.albedo = file;
                }
            }
        }
        for (const auto& r : materialRules) {
            if (Wild(r.match, c.name)) Apply(r.set, c);
        }
        model.materials.push_back(c);
        return materialMap[index] = static_cast<int>(model.materials.size()) - 1;
    }

    void Walk(const aiNode* node, const glm::mat4& parent, const Rule* inherited, const std::string& inheritedMaterial = "", bool hullOk = true) {
        glm::mat4   world  = parent * ToGlm(node->mTransformation);
        // Mirrors, wipers and aerials stick out of the body: the collision hull must not.
        for (const char* skip : {"*mirror*", "*wiper*", "*antenna*"}) hullOk = hullOk && !Wild(skip, node->mName.C_Str());
        std::string forced = inheritedMaterial;
        for (const auto& nm : nodeMaterials) {
            bool hit = false;
            for (const auto& pat : nm.nodes) hit = hit || Wild(pat, node->mName.C_Str());
            if (hit) {
                forced = nm.material;
                break;
            }
        }
        for (const auto& pat : report) {
            if (!Wild(pat, node->mName.C_Str())) continue;
            Bounds rb;
            for (unsigned i = 0; i < node->mNumMeshes; ++i) {
                const aiMesh* src = scene->mMeshes[node->mMeshes[i]];
                for (unsigned v = 0; v < src->mNumVertices; ++v) rb.Add(glm::vec3(fix * world * glm::vec4(src->mVertices[v].x, src->mVertices[v].y, src->mVertices[v].z, 1.0f)));
            }
            if (rb.Valid()) reported.push_back({node->mName.C_Str(), rb});
        }
        const Rule* rule  = inherited;
        bool        own   = false;
        for (const auto& r : rules) {
            bool hit = false;
            for (const auto& pat : r.nodes) hit = hit || Wild(pat, node->mName.C_Str());
            if (hit) {
                rule = &r;
                own  = true;
                break;
            }
        }
        PartId id{PartKind::Body, 0, false, true};
        if (rule) ParsePart(rule->part, id);
        if (node->mNumMeshes > 0) {
            if (!id.drop) {
                Group& g = GroupFor(id, rule ? rule->part : "body");
                if (rule && !g.rule) g.rule = rule;
                if (own && !g.hasOrigin) {
                    g.nodeOrigin = glm::vec3(fix * world[3]);
                    g.hasOrigin  = true;
                    if (!rule->axisNode.empty()) g.nodeAxis = SafeNormalize(glm::vec3(fix * world[rule->axisNode[0] - 'x']), kUp);
                }
            }
            glm::mat3 normal = glm::transpose(glm::inverse(glm::mat3(fix)));
            bool      flip   = glm::determinant(glm::mat3(fix * world)) < 0.0f;
            for (unsigned i = 0; i < node->mNumMeshes; ++i) {
                const aiMesh* src = scene->mMeshes[node->mMeshes[i]];
                if (!(src->mPrimitiveTypes & aiPrimitiveType_TRIANGLE)) continue;
                for (Bucket& bk : Split(src, world)) {
                    const Rule* r = bk.rule ? bk.rule : rule;
                    PartId      pid{PartKind::Body, 0, false, true};
                    if (r) ParsePart(r->part, pid);
                    if (pid.drop || bk.mesh.indices.empty()) continue;
                    int material = bk.rule && !bk.rule->as.empty() ? NamedMaterial(bk.rule->as) : forced.empty() ? MaterialFor(src->mMaterialIndex) : NamedMaterial(forced);
                    CarMesh piece;
                    piece.vertices = std::move(bk.mesh.vertices);
                    piece.indices  = std::move(bk.mesh.indices);
                    for (auto& v : piece.vertices) {
                        v.pos    = glm::vec3(fix * glm::vec4(v.pos, 1.0f));
                        v.normal = SafeNormalize(normal * v.normal, kUp);
                    }
                    if (flip) {
                        for (size_t t = 0; t + 2 < piece.indices.size(); t += 3) std::swap(piece.indices[t + 1], piece.indices[t + 2]);
                    }
                    // Glass laid exactly on the panel behind it flickers: lift it a few millimetres.
                    if (model.materials[static_cast<size_t>(material)].glass) {
                        for (auto& v : piece.vertices) v.pos += v.normal * 0.006f;
                    }
                    // Each source mesh is simplified on its own, before it is merged with the others
                    // of its part: a wiper can lose nine tenths of its triangles, a wing cannot.
                    Simplify(piece, r && r->ratio > 0.0f ? r->ratio : ratio, error);
                    Group& g = GroupFor(pid, r ? r->part : "body");
                    if (r && !g.rule) g.rule = r;
                    CarMesh* dst = nullptr;
                    for (auto& mm : g.part.meshes) {
                        if (mm.material == material) dst = &mm;
                    }
                    if (!dst) {
                        g.part.meshes.push_back({});
                        dst           = &g.part.meshes.back();
                        dst->material = material;
                    }
                    if (hullOk && (!bk.rule || bk.rule->hull) && pid.kind != PartKind::Wheel && pid.kind != PartKind::SteeringWheel) {
                        for (const auto& v : piece.vertices) hullPoints.push_back(v.pos);
                    }
                    uint32_t base = static_cast<uint32_t>(dst->vertices.size());
                    dst->vertices.insert(dst->vertices.end(), piece.vertices.begin(), piece.vertices.end());
                    for (uint32_t ix : piece.indices) dst->indices.push_back(base + ix);
                }
            }
        } else if (own && !id.drop) {
            // A parent node with no mesh of its own still gives the part its pivot.
            Group& g = GroupFor(id, rule->part);
            if (!g.rule) g.rule = rule;
            if (!g.hasOrigin) {
                g.nodeOrigin = glm::vec3(fix * world[3]);
                g.hasOrigin  = true;
                if (!rule->axisNode.empty()) g.nodeAxis = SafeNormalize(glm::vec3(fix * world[rule->axisNode[0] - 'x']), kUp);
            }
        }
        for (unsigned i = 0; i < node->mNumChildren; ++i) Walk(node->mChildren[i], world, rule, forced, hullOk);
    }
};

Bounds PartBounds(const CarPart& p) {
    Bounds b;
    for (const auto& m : p.meshes) {
        for (const auto& v : m.vertices) b.Add(v.pos);
    }
    return b;
}

int Bake(const std::string& recipePath, const std::string& outDir) {
    Json        recipe;
    std::string err;
    if (!Json::ParseFile(recipePath, recipe, &err)) {
        std::printf("recipe: %s\n", err.c_str());
        return 1;
    }
    std::filesystem::create_directories(outDir);
    std::string source = recipe["source"].Str();
    if (!std::filesystem::path(source).is_absolute()) source = (std::filesystem::path(recipePath).parent_path() / source).string();
    Assimp::Importer importer;
    const aiScene*   scene = LoadScene(importer, source);
    if (!scene) return 1;

    Baker b;
    b.scene  = scene;
    b.outDir = outDir;
    b.model.name   = recipe["name"].Str("car");
    b.model.credit = recipe["credit"].Str();
    for (const auto& j : recipe["parts"].Items()) {
        Rule r;
        for (const auto& n : j["nodes"].Items()) r.nodes.push_back(n.Str());
        r.part    = j["part"].Str("body");
        r.pivot   = j["pivot"].Str();
        r.axis    = JsonV3(j["axis"], glm::vec3(0.0f));
        r.open    = j["open"].Float();
        r.ratio   = j["ratio"].Float(-1.0f);
        r.maxEdge = j["maxEdge"].Float(-1.0f);
        r.mass    = j["mass"].Float(-1.0f);
        r.axisNode = j["axisNode"].Str();
        r.hasPivotAt = j["pivotAt"].IsArray();
        r.pivotAt    = JsonV3(j["pivotAt"], glm::vec3(0.0f));
        r.bone       = j["bone"].Str();
        if (j["follows"].IsArray()) {
            for (const auto& n : j["follows"].Items()) r.follows.push_back(n.Str());
        } else if (j.Has("follows")) {
            r.follows.push_back(j["follows"].Str());
        }
        r.material   = j["material"].Str();
        r.as         = j["as"].Str();
        r.hull       = j["hull"].Bool(true);
        r.minSize    = j["minSize"].Float(-1.0f);
        r.maxSize    = j["maxSize"].Float(-1.0f);
        r.offAxis    = j["offAxis"].Float(-1.0f);
        if (j["box"].IsArray() && j["box"].Items().size() == 6) {
            const auto& it = j["box"].Items();
            r.hasBox = true;
            r.boxLo  = glm::min(glm::vec3(it[0].Float(), it[1].Float(), it[2].Float()), glm::vec3(it[3].Float(), it[4].Float(), it[5].Float()));
            r.boxHi  = glm::max(glm::vec3(it[0].Float(), it[1].Float(), it[2].Float()), glm::vec3(it[3].Float(), it[4].Float(), it[5].Float()));
        }
        if (j.Has("prism")) {
            const Json& pj = j["prism"];
            std::string ax = pj["axes"].Str("xy");
            if (ax.size() != 2 || ax[0] == ax[1] || ax[0] < 'x' || ax[0] > 'z' || ax[1] < 'x' || ax[1] > 'z' || pj["points"].Items().size() < 3 || pj["range"].Items().size() != 2) {
                std::printf("recipe: prism of '%s' needs \"axes\" (two of x, y, z), three \"points\" or more and a \"range\"\n", r.part.c_str());
                return 1;
            }
            r.hasPrism = true;
            r.pa = ax[0] - 'x', r.pb = ax[1] - 'x', r.pc = 3 - r.pa - r.pb;
            for (const auto& p : pj["points"].Items()) r.outline.push_back({p.Items()[0].Float(), p.Items()[1].Float()});
            r.prismLo = std::min(pj["range"].Items()[0].Float(), pj["range"].Items()[1].Float());
            r.prismHi = std::max(pj["range"].Items()[0].Float(), pj["range"].Items()[1].Float());
        }
        PartId id;
        if (!ParsePart(r.part, id)) {
            std::printf("recipe: unknown part '%s'\n", r.part.c_str());
            return 1;
        }
        b.rules.push_back(r);
    }
    for (const auto& j : recipe["materials"].Items()) b.materialRules.push_back({j["match"].Str(), j});
    for (const auto& j : recipe["nodeMaterials"].Items()) {
        NodeMaterial nm;
        for (const auto& n : j["nodes"].Items()) nm.nodes.push_back(n.Str());
        nm.material = j["material"].Str();
        b.nodeMaterials.push_back(nm);
    }
    for (const auto& j : recipe["report"].Items()) b.report.push_back(j.Str());
    b.ratio = recipe["simplify"]["ratio"].Float(1.0f);
    b.error = recipe["simplify"]["error"].Float(0.002f);

    // Source axes -> car axes. "forward" and "up" name the source axis that is the car's nose
    // and roof; scale converts to metres.
    {
        auto axis = [](const std::string& s, const glm::vec3& fallback) {
            if (s.size() != 2) return fallback;
            glm::vec3 v(0.0f);
            v[s[1] - 'x'] = s[0] == '-' ? -1.0f : 1.0f;
            return v;
        };
        glm::vec3 f = axis(recipe["forward"].Str("+z"), kFwd), u = axis(recipe["up"].Str("+y"), kUp);
        glm::vec3 l = glm::cross(u, f);  // left = up x forward
        b.srcLeft   = l;
        glm::mat3 basis(l, u, f);        // columns: where car X, Y, Z are in the source
        b.fix = glm::mat4(glm::transpose(basis)) * glm::scale(glm::mat4(1.0f), glm::vec3(1.0f));
        float s = recipe["scale"].Float(1.0f);
        b.fix   = glm::scale(glm::mat4(1.0f), glm::vec3(s)) * b.fix;
    }
    b.Walk(scene->mRootNode, glm::mat4(1.0f), nullptr);

    // Recentre: the wheels give the ground and the middle of the car.
    Bounds wheelBox[4], all;
    for (auto& g : b.groups) {
        Bounds pb = PartBounds(g.part);
        if (g.part.kind == PartKind::Wheel && g.spins) wheelBox[g.part.index] = pb;
        if (pb.Valid()) {
            all.Add(pb.lo);
            all.Add(pb.hi);
        }
    }
    for (int i = 0; i < 4; ++i) {
        if (!wheelBox[i].Valid()) {
            std::printf("recipe: wheel %d has no mesh (parts wheel_fl, wheel_fr, wheel_rl, wheel_rr are required)\n", i);
            return 1;
        }
    }
    glm::vec3 shift(0.0f);
    shift.x = -(wheelBox[0].Centre().x + wheelBox[1].Centre().x + wheelBox[2].Centre().x + wheelBox[3].Centre().x) * 0.25f;
    shift.z = -(wheelBox[0].Centre().z + wheelBox[1].Centre().z + wheelBox[2].Centre().z + wheelBox[3].Centre().z) * 0.25f;
    shift.y = -std::min(std::min(wheelBox[0].lo.y, wheelBox[1].lo.y), std::min(wheelBox[2].lo.y, wheelBox[3].lo.y));
    for (auto& g : b.groups) {
        for (auto& m : g.part.meshes) {
            for (auto& v : m.vertices) v.pos += shift;
        }
        g.nodeOrigin += shift;
    }
    all.lo += shift, all.hi += shift;
    b.model.boundsMin = all.lo;
    b.model.boundsMax = all.hi;
    if (wheelBox[0].Centre().x < wheelBox[1].Centre().x) std::printf("WARNING: wheel_fl is to the right of wheel_fr: check 'forward'/'up' in the recipe\n");
    if (wheelBox[0].Centre().z < wheelBox[2].Centre().z) std::printf("WARNING: the front wheels are behind the rear ones: check 'forward' in the recipe\n");

    const float maxEdge = recipe["maxEdge"].Float(0.10f);

    for (auto& g : b.groups) {
        CarPart&    p    = g.part;
        const Rule* rule = g.rule;
        Bounds      pb   = PartBounds(p);
        if (!pb.Valid()) continue;
        p.centre = pb.Centre();
        p.half   = pb.Half();
        if (rule && rule->mass > 0.0f) p.mass = rule->mass;

        if (p.kind == PartKind::Wheel) {
            // Wheel meshes are stored around their hub.
            Bounds hub = wheelBox[p.index];
            hub.lo += shift, hub.hi += shift;
            glm::vec3 c = hub.Centre();
            if (g.spins) {
                int a = p.index / 2;
                b.model.wheelCentre[p.index] = c;
                b.model.wheelRadius[a]       = std::max(hub.Half().y, hub.Half().z);
                b.model.wheelWidth[a]        = hub.Half().x * 2.0f;
            }
            p.pivot = c;
            p.axis  = {1.0f, 0.0f, 0.0f};
            p.name  = g.spins ? p.name : p.name + "_fixed";
            p.spins = g.spins;
            p.deformable = false;
            for (auto& m : p.meshes) {
                for (auto& v : m.vertices) v.pos -= c;
            }
        } else if (p.kind == PartKind::SteeringWheel) {
            p.pivot = pb.Centre();
            p.axis  = rule && glm::length(rule->axis) > 0.0f ? glm::normalize(rule->axis) : glm::normalize(glm::vec3(0.0f, 0.35f, 1.0f));
            if (glm::length(g.nodeAxis) > 0.0f) p.axis = g.nodeAxis;
            if (rule && rule->Picks() && glm::length(rule->axis) == 0.0f) {
                // No node to say where the column points: it is the direction the wheel is thin
                // in, somewhere in the car's fore-and-aft plane.
                double yy = 0.0, zz = 0.0, yz = 0.0, n = 0.0;
                for (const auto& m : p.meshes) {
                    for (const auto& v : m.vertices) {
                        glm::vec3 d = v.pos - p.pivot;
                        yy += d.y * d.y, zz += d.z * d.z, yz += d.y * d.z, n += 1.0;
                    }
                }
                if (n > 0.0) {
                    double wide = 0.5 * std::atan2(2.0 * yz, zz - yy);  // angle from +Z of the direction it is widest in
                    p.axis      = {0.0f, static_cast<float>(std::cos(wide)), static_cast<float>(-std::sin(wide))};
                }
            }
            if (p.axis.z < 0.0f) p.axis = -p.axis;  // pointing away from the driver
            b.model.steeringCentre = p.pivot;
            b.model.steeringRadius = std::max(pb.Half().x, pb.Half().y);
            p.deformable = false;
            for (auto& m : p.meshes) {
                for (auto& v : m.vertices) v.pos -= p.pivot;
            }
        } else if (p.kind == PartKind::Door || p.kind == PartKind::Hood || p.kind == PartKind::Trunk) {
            std::string where = rule ? rule->pivot : "";
            glm::vec3   axis  = rule ? rule->axis : glm::vec3(0.0f);
            if (p.kind == PartKind::Door) {
                bool left = p.centre.x > 0.0f;
                if (where.empty()) where = "front";
                if (glm::length(axis) == 0.0f) axis = kUp;
                // The hinge line runs up the door's leading edge, on its outer skin.
                p.pivot = {left ? pb.hi.x - 0.03f : pb.lo.x + 0.03f, p.centre.y, where == "rear" ? pb.lo.z : pb.hi.z};
                if (where == "node" && g.hasOrigin) p.pivot = g.nodeOrigin;
            } else {
                if (where.empty()) where = p.kind == PartKind::Hood ? "rear" : "front";
                if (glm::length(axis) == 0.0f) axis = {1.0f, 0.0f, 0.0f};
                p.pivot = {0.0f, pb.hi.y - 0.02f, where == "rear" ? pb.lo.z : pb.hi.z};
                if (where == "node" && g.hasOrigin) p.pivot = g.nodeOrigin;
            }
            if (rule && rule->hasPivotAt) p.pivot = rule->pivotAt;
            axis        = glm::normalize(axis);
            float open  = Radians(rule && rule->open != 0.0f ? std::abs(rule->open) : (p.kind == PartKind::Door ? 68.0f : 55.0f));
            // The sign that opens: a door's middle has to move away from the car, a lid's has to rise.
            glm::vec3 moved = p.pivot + glm::angleAxis(0.4f, axis) * (p.centre - p.pivot);
            bool      good  = p.kind == PartKind::Door ? std::abs(moved.x) > std::abs(p.centre.x) : moved.y > p.centre.y;
            p.axis      = good ? axis : -axis;
            p.openAngle = open;
        }

        float e = rule && rule->maxEdge > 0.0f ? rule->maxEdge : maxEdge;
        bool  dent = p.kind != PartKind::Wheel && p.kind != PartKind::SteeringWheel;
        for (auto& m : p.meshes) {
            if (dent && e > 0.0f) Tessellate(m, e);
            Compact(m);
        }
        b.model.parts.push_back(p);
    }
    b.model.sourceTriangles = b.sourceTris;
    if (recipe["wheelWidth"].IsArray() && recipe["wheelWidth"].Items().size() == 2) {
        b.model.wheelWidth[0] = recipe["wheelWidth"].Items()[0].Float();
        b.model.wheelWidth[1] = recipe["wheelWidth"].Items()[1].Float();
    }

    // Doors, seats and handles.
    for (int d = 0; d < 4; ++d) {
        int part = b.model.FindPart(PartKind::Door, d);
        if (part < 0) continue;
        b.model.doorCount = std::max(b.model.doorCount, d + 1);
    }
    for (int d = 0; d < b.model.doorCount; ++d) {
        CarDoorInfo& info = b.model.doors[d];
        info.part         = b.model.FindPart(PartKind::Door, d);
        if (info.part < 0) continue;
        const CarPart& p    = b.model.parts[static_cast<size_t>(info.part)];
        float          side = p.centre.x > 0.0f ? 1.0f : -1.0f;
        // Defaults: the handle sits at the trailing end of the door, a little above its middle.
        float trailing = p.pivot.z > p.centre.z ? p.centre.z - p.half.z * 0.72f : p.centre.z + p.half.z * 0.72f;
        info.handleOut = {p.centre.x + side * p.half.x, p.centre.y + p.half.y * 0.15f, trailing};
        info.handleIn  = {p.centre.x - side * p.half.x * 0.6f, p.centre.y, p.centre.z};
        info.stand     = {side * (std::abs(info.handleOut.x) + 0.55f), 0.0f, trailing - 0.10f};
    }
    // A point given by a node of the model (a bone at the handle, a seat's bone at the hips), car
    // space, moved by "<key>Offset" (car space, metres).
    auto nodePoint = [&](const Json& j, const char* key, glm::vec3& out) {
        const std::string name = j[key].Str();
        if (name.empty()) return;
        const aiNode* n = scene->mRootNode->FindNode(name.c_str());
        if (!n) {
            std::printf("WARNING: recipe names node '%s', which the model does not have\n", name.c_str());
            return;
        }
        out = glm::vec3(b.fix * b.NodeWorld(n)[3]) + shift + JsonV3(j[(std::string(key) + "Offset").c_str()], glm::vec3(0.0f));
    };
    const Json& doorsJ = recipe["doors"];
    for (size_t d = 0; d < doorsJ.Items().size() && d < 4; ++d) {
        const Json& j = doorsJ.Items()[d];
        nodePoint(j, "handleNode", b.model.doors[d].handleOut);
        b.model.doors[d].handleOut = JsonV3(j["handleOut"], b.model.doors[d].handleOut);
        b.model.doors[d].handleIn  = JsonV3(j["handleIn"], b.model.doors[d].handleIn);
        glm::vec3 h = b.model.doors[d].handleOut;
        b.model.doors[d].stand = JsonV3(j["stand"], {(h.x > 0.0f ? 1.0f : -1.0f) * (std::abs(h.x) + 0.55f), 0.0f, h.z - 0.10f});
    }
    for (const auto& j : recipe["seats"].Items()) {
        CarSeat s;
        nodePoint(j, "hipNode", s.hip);
        s.hip    = JsonV3(j["hip"], s.hip);
        s.door   = j["door"].Int(-1);
        s.driver = j["driver"].Bool();
        s.recline = j["recline"].Float(0.0f);
        s.feet    = JsonV3(j["feet"], glm::vec3(0.0f));
        b.model.seats.push_back(s);
    }

    // Collision hull: the outermost body points in a spread of directions.
    {
        // "hullHalfWidth": points further out than that are left out (mirrors of a one-mesh model).
        // "hullFloor": so are points lower than that (mud flaps, which bend).
        const float            widest = recipe["hullHalfWidth"].Float(1e9f), lowest = recipe["hullFloor"].Float(-1e9f);
        std::vector<glm::vec3> pts;
        Bounds                 hb;
        for (glm::vec3 p : b.hullPoints) {
            p += shift;
            if (std::abs(p.x) > widest || p.y < lowest) continue;
            pts.push_back(p);
            hb.Add(p);
        }
        all = hb;  // spread the directions over the body, not over its mirrors
        const int              count = recipe["hullPoints"].Int(72);
        std::vector<glm::vec3> hull;
        for (int i = 0; i < count; ++i) {
            // Fibonacci sphere.
            float     y = 1.0f - 2.0f * (static_cast<float>(i) + 0.5f) / count, r = std::sqrt(1.0f - y * y), a = 2.39996323f * i;
            glm::vec3 d{std::cos(a) * r, y, std::sin(a) * r};
            // Stretch the directions so a long, low shape gets points all along it.
            d = glm::normalize(d / (all.Half() + glm::vec3(0.01f)));
            float     best = -1e9f;
            glm::vec3 pick(0.0f);
            for (const auto& p : pts) {
                float s = glm::dot(p, d);
                if (s > best) best = s, pick = p;
            }
            bool dup = false;
            for (const auto& h : hull) dup = dup || glm::distance(h, pick) < 0.04f;
            if (!dup) hull.push_back(pick);
        }
        // A car is the same on both sides, and its collision shape has to be too: with a point
        // on one front corner and none on the other, a square hit on a wall spins the car round.
        if (recipe["hullSymmetric"].Bool(true)) {
            const size_t picked = hull.size();
            for (size_t i = 0; i < picked; ++i) {
                glm::vec3 m{-hull[i].x, hull[i].y, hull[i].z};
                bool      dup = false;
                for (const auto& h : hull) dup = dup || glm::distance(h, m) < 0.04f;
                if (!dup) hull.push_back(m);
            }
        }
        b.model.hull = hull;
    }

    for (const auto& m : b.model.materials) {
        if (m.albedo.empty() || std::filesystem::exists(outDir + "/" + m.albedo)) continue;
        std::filesystem::path from = std::filesystem::path(recipePath).parent_path() / m.albedo;
        std::error_code       ec;
        std::filesystem::copy_file(from, outDir + "/" + m.albedo, std::filesystem::copy_options::overwrite_existing, ec);
        if (ec) std::printf("WARNING: texture %s not found next to the recipe\n", m.albedo.c_str());
    }
    if (!b.model.Save(outDir, &err)) {
        std::printf("save: %s\n", err.c_str());
        return 1;
    }
    std::printf("baked %s: %d -> %d triangles, %zu parts, %zu materials, %zu hull points\n", b.model.name.c_str(), b.model.sourceTriangles, b.model.TriangleCount(),
                b.model.parts.size(), b.model.materials.size(), b.model.hull.size());
    std::printf("  bounds x %.2f..%.2f  y %.2f..%.2f  z %.2f..%.2f\n", all.lo.x, all.hi.x, all.lo.y, all.hi.y, all.lo.z, all.hi.z);
    for (int i = 0; i < 4; ++i) {
        std::printf("  wheel %d centre (%.3f %.3f %.3f) radius %.3f width %.3f\n", i, b.model.wheelCentre[i].x, b.model.wheelCentre[i].y, b.model.wheelCentre[i].z,
                    b.model.wheelRadius[i / 2], b.model.wheelWidth[i / 2]);
    }
    for (const auto& p : b.model.parts) {
        size_t tris = 0, verts = 0;
        for (const auto& m : p.meshes) tris += m.indices.size() / 3, verts += m.vertices.size();
        std::printf("  part %-14s kind %d idx %d: %6zu tris %6zu verts  centre (%.2f %.2f %.2f) half (%.2f %.2f %.2f) pivot (%.2f %.2f %.2f) axis (%.1f %.1f %.1f)\n", p.name.c_str(),
                    static_cast<int>(p.kind), p.index, tris, verts, p.centre.x, p.centre.y, p.centre.z, p.half.x, p.half.y, p.half.z, p.pivot.x, p.pivot.y, p.pivot.z, p.axis.x,
                    p.axis.y, p.axis.z);
    }
    for (const auto& r : b.reported) {
        Bounds rb = r.second;
        rb.lo += shift, rb.hi += shift;
        std::printf("  node %-26s x %.2f..%.2f  y %.2f..%.2f  z %.2f..%.2f\n", r.first.c_str(), rb.lo.x, rb.hi.x, rb.lo.y, rb.hi.y, rb.lo.z, rb.hi.z);
    }
    for (int d = 0; d < b.model.doorCount; ++d) {
        const auto& i = b.model.doors[d];
        std::printf("  door %d handle (%.2f %.2f %.2f) stand (%.2f %.2f %.2f)\n", d, i.handleOut.x, i.handleOut.y, i.handleOut.z, i.stand.x, i.stand.y, i.stand.z);
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc >= 3 && std::string(argv[1]) == "list") {
        Assimp::Importer importer;
        const aiScene*   scene = LoadScene(importer, argv[2]);
        if (!scene) return 1;
        std::printf("%u meshes, %u materials, %u embedded textures\n", scene->mNumMeshes, scene->mNumMaterials, scene->mNumTextures);
        ListNode(scene, scene->mRootNode, glm::mat4(1.0f), 0);
        return 0;
    }
    if (argc >= 4 && std::string(argv[1]) == "bake") return Bake(argv[2], argv[3]);
    if (argc >= 3 && std::string(argv[1]) == "bones") return Bones(argv[2]);
    if (argc >= 3 && std::string(argv[1]) == "islands") {
        return Islands(argv[2], argc > 3 ? static_cast<size_t>(std::atoi(argv[3])) : 60, argc > 4 ? static_cast<size_t>(std::atoi(argv[4])) : 40);
    }
    std::printf("usage: car_bake list <model> | car_bake bones <model> | car_bake islands <model> [top] [min triangles] | car_bake bake <recipe.json> <out dir>\n");
    return 1;
}
