#include "app/NatureRender.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/Json.h"
#include "core/Math.h"
#include "engine/core/LoadProfile.h"
#include "engine/renderer/ClusterRenderer.h"
#include "engine/renderer/Frustum.h"
#include "engine/renderer/GroundCover.h"
#include "engine/renderer/Impostor.h"
#include "engine/renderer/LodModel.h"
#include "engine/renderer/SceneRenderer.h"
#include "engine/renderer/Texture.h"
#include "engine/resources/ModelData.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/resources/MaterialManager.h"
#include "world/Level.h"
#include "world/NatureModels.h"

namespace loco {

namespace {

namespace fs = std::filesystem;

// A glTF file and its one buffer.
struct Gltf {
    Json                 j;
    std::vector<uint8_t> bin;
    fs::path             dir;
};

bool Load(const std::string& file, Gltf& g) {
    SE_LOAD_SCOPE("nature: glTF read");
    if (!Json::ParseFile(file, g.j)) return false;
    g.dir                  = fs::path(file).parent_path();
    const std::string uri  = g.j["buffers"].Items().empty() ? "" : g.j["buffers"].Items()[0]["uri"].Str();
    std::ifstream     in(g.dir / uri, std::ios::binary | std::ios::ate);
    if (uri.empty() || !in) return false;
    // In one read (a character at a time, through a stream iterator, took 3 s for the forest's 27).
    const std::streamoff size = in.tellg();
    if (size <= 0) return false;
    g.bin.resize(static_cast<size_t>(size));
    in.seekg(0);
    return static_cast<bool>(in.read(reinterpret_cast<char*>(g.bin.data()), static_cast<std::streamsize>(size)));
}

// An accessor's data: where its first element is, how far apart they are, how many.
struct View {
    const uint8_t* at     = nullptr;
    size_t         stride = 0, count = 0;
    int            type   = 0;  // componentType
};

View Access(const Gltf& g, int accessor) {
    View        v;
    const Json& a = g.j["accessors"].Items()[static_cast<size_t>(accessor)];
    if (!a.Has("bufferView")) return v;
    const Json& bv    = g.j["bufferViews"].Items()[static_cast<size_t>(a["bufferView"].Int())];
    const size_t off  = static_cast<size_t>(bv["byteOffset"].Int()) + static_cast<size_t>(a["byteOffset"].Int());
    const std::string t = a["type"].Str();
    const size_t comps = t == "SCALAR" ? 1 : t == "VEC2" ? 2 : t == "VEC3" ? 3 : 4;
    v.type             = a["componentType"].Int();
    const size_t size  = v.type == 5126 || v.type == 5125 ? 4 : v.type == 5123 || v.type == 5122 ? 2 : 1;
    v.stride           = bv.Has("byteStride") ? static_cast<size_t>(bv["byteStride"].Int()) : comps * size;
    v.count            = static_cast<size_t>(a["count"].Int());
    if (off + (v.count ? (v.count - 1) * v.stride + comps * size : 0) > g.bin.size()) return View{};
    v.at = g.bin.data() + off;
    return v;
}

uint32_t Index(const View& v, size_t i) {
    const uint8_t* p = v.at + i * v.stride;
    if (v.type == 5125) {
        uint32_t x;
        std::memcpy(&x, p, 4);
        return x;
    }
    if (v.type == 5123) {
        uint16_t x;
        std::memcpy(&x, p, 2);
        return x;
    }
    return *p;
}

glm::vec3 Vec3(const View& v, size_t i) {
    float f[3];
    std::memcpy(f, v.at + i * v.stride, sizeof(f));
    return {f[0], f[1], f[2]};
}
glm::vec2 Vec2(const View& v, size_t i) {
    float f[2];
    std::memcpy(f, v.at + i * v.stride, sizeof(f));
    return {f[0], f[1]};
}

std::string ImageOf(const Gltf& g, const Json& textureRef) {
    if (!textureRef.Has("index")) return "";
    const Json& tex = g.j["textures"].Items()[static_cast<size_t>(textureRef["index"].Int())];
    const Json& img = g.j["images"].Items()[static_cast<size_t>(tex["source"].Int())];
    return (g.dir / img["uri"].Str()).string();
}

std::string Replace(std::string s, const std::string& from, const std::string& to) {
    const size_t at = s.rfind(from);
    return at == std::string::npos ? std::string() : s.replace(at, from.size(), to);
}

bool Has(const std::string& s, const char* word) { return s.find(word) != std::string::npos; }

}  // namespace

struct NatureRender::Impl {
    std::shared_ptr<se::Material>                         material;
    std::map<std::string, std::shared_ptr<se::Texture>>   textures;
    std::map<std::string, std::shared_ptr<se::LodModel>>  models;  // "role#variant"
    // The solid models (no leaves) as cluster geometry (se::ClusterRenderer), where the level asks
    // for it (Level::clusterLod; LOCO_CLUSTER_LOD=0 or 1 over it): their levels chosen cluster by
    // cluster on the GPU, in place of the LodModel's whole levels. Handed to the renderer at the
    // first frame (id), their vertices then let go.
    struct ClusterModel {
        se::ClusterMesh                                   mesh;
        std::vector<se::ModelVertex>                      vertices;
        std::vector<std::shared_ptr<se::TextureMaterial>> looks;  // one a material of the mesh
        int                                               id = -1;
    };
    std::map<std::string, ClusterModel> clusterModels;  // "role#variant"
    bool                                clustersAdded = false;
    struct Plant {
        const se::LodModel* model = nullptr;
        ClusterModel*       cluster = nullptr;  // drawn as cluster geometry
        const std::string*  key   = nullptr;  // its model's, "role#variant"
        glm::mat4           transform{1.0f};
        glm::vec3           centre{0.0f};
        float               radius = 1.0f, scale = 1.0f;
        bool                shadows = true;
    };
    std::vector<Plant> plants;
    se::LodBatch       batch;
    se::GroundCover    cover;  // Level::cover
    Counts             last;
    uint64_t           frames = 0;
    float              time   = -1.0f;  // the scene's time at the last frame (the hand-overs' clock)
    uint64_t           handed = 0;      // Counts::handing summed over every frame so far

    std::shared_ptr<se::Texture> Tex(const std::string& path) {
        if (path.empty() || !fs::exists(path)) return nullptr;
        auto it = textures.find(path);
        if (it == textures.end()) it = textures.emplace(path, se::Texture::Create(path)).first;
        return it->second;
    }

    // The look of a file's material, and whether it is made of leaves or blades.
    std::shared_ptr<se::TextureMaterial> Look(const Gltf& g, int index, bool& leafy) {
        auto        look = std::make_shared<se::TextureMaterial>();
        const Json& m    = g.j["materials"].Items()[static_cast<size_t>(index)];
        const Json& pbr  = m["pbrMetallicRoughness"];
        const std::string name = m["name"].Str(), colour = ImageOf(g, pbr["baseColorTexture"]);
        const std::string alpha = Replace(colour, "_diff_", "_alpha_");
        const bool        cut   = !alpha.empty() && fs::exists(alpha);
        leafy = cut || m["alphaMode"].Str("OPAQUE") != "OPAQUE" || Has(name, "leaves") || Has(name, "twigs");
        look->Albedo = cut ? se::Texture::CreateCutout(colour, alpha, 0.5f) : Tex(colour);
        look->Normal = Tex(ImageOf(g, m["normalTexture"]));
        const std::string mr = ImageOf(g, pbr["metallicRoughnessTexture"]);
        if (Has(mr, "_arm_")) look->Packed = Tex(mr);          // AO, roughness, metal
        else if (Has(mr, "rough")) look->Roughness = Tex(mr);  // roughness alone
        look->RoughnessFactor = 1.0f;
        look->MetallicFactor  = 0.0f;
        if (cut) look->AlphaCutoff = 0.5f;
        if (leafy) look->TwoSided = true, look->Translucency = 0.35f;
        return look;
    }

    // One variant of a model file as a LodModel.
    // (cover: drawn as ground cover only, se::GroundCover, which thins its copies far off and grows
    // the rest itself: its blades grow less.)
    std::shared_ptr<se::LodModel> Build(const Gltf& g, const NatureVariant& v, const std::string& label, bool cover, ClusterModel* cluster = nullptr) {
        std::optional<se::LoadProfile::Scope> timed(std::in_place, "nature: vertices from the glTF");
        std::map<int, se::LodPartDesc> parts;  // by material
        std::map<int, std::shared_ptr<se::TextureMaterial>> looks;
        std::map<int, bool>                                  leafy;
        const Json& meshes = g.j["meshes"];
        for (size_t n = 0; n < v.nodes.size(); ++n) {
            const Json&     node  = g.j["nodes"].Items()[static_cast<size_t>(v.nodes[n])];
            const glm::mat3 basis = v.basis[n];
            const glm::mat3 normalBasis = glm::transpose(glm::inverse(basis));
            for (const Json& prim : meshes.Items()[static_cast<size_t>(node["mesh"].Int())]["primitives"].Items()) {
                const Json& attr = prim["attributes"];
                if (!attr.Has("POSITION") || !prim.Has("indices")) continue;
                const int mat = prim["material"].Int(-1);
                if (mat >= 0 && !looks.count(mat)) {
                    bool l      = false;
                    looks[mat]  = Look(g, mat, l);
                    leafy[mat]  = l;
                }
                const View pos = Access(g, attr["POSITION"].Int()), idx = Access(g, prim["indices"].Int());
                const View nor = attr.Has("NORMAL") ? Access(g, attr["NORMAL"].Int()) : View{};
                const View uv  = attr.Has("TEXCOORD_0") ? Access(g, attr["TEXCOORD_0"].Int()) : View{};
                if (!pos.at || !idx.at) continue;
                // The texture's own transform (KHR_texture_transform: offset, turn, scale), as the
                // colour map has it.
                glm::vec2 offset(0.0f), scale(1.0f);
                float     turn = 0.0f;
                if (mat >= 0) {
                    const Json& t = g.j["materials"].Items()[static_cast<size_t>(mat)]["pbrMetallicRoughness"]["baseColorTexture"]["extensions"]["KHR_texture_transform"];
                    if (t.IsObject()) {
                        if (t["offset"].Items().size() == 2) offset = {t["offset"].Items()[0].Float(), t["offset"].Items()[1].Float()};
                        if (t["scale"].Items().size() == 2) scale = {t["scale"].Items()[0].Float(), t["scale"].Items()[1].Float(1.0f)};
                        turn = t["rotation"].Float(0.0f);
                    }
                }
                const float      cs = std::cos(turn), sn = std::sin(turn);
                se::LodPartDesc& d  = parts[mat];
                const uint32_t   base = static_cast<uint32_t>(d.vertices.size() / 8);
                d.vertices.reserve(d.vertices.size() + pos.count * 8);
                for (size_t i = 0; i < pos.count; ++i) {
                    const glm::vec3 p = basis * Vec3(pos, i);
                    const glm::vec3 nn = nor.at ? glm::normalize(normalBasis * Vec3(nor, i)) : glm::vec3(0.0f, 1.0f, 0.0f);
                    glm::vec2       t  = uv.at ? Vec2(uv, i) : glm::vec2(0.0f);
                    t                  = offset + glm::vec2(cs * scale.x * t.x + sn * scale.y * t.y, -sn * scale.x * t.x + cs * scale.y * t.y);
                    // (The engine's images are loaded bottom row first: glTF's v runs down.)
                    d.vertices.insert(d.vertices.end(), {p.x, p.y, p.z, nn.x, nn.y, nn.z, t.x, 1.0f - t.y});
                }
                d.indices.reserve(d.indices.size() + idx.count);
                for (size_t i = 0; i < idx.count; ++i) d.indices.push_back(base + Index(idx, i));
            }
        }
        // As cluster geometry too, if asked and nothing of it is leaves: a material for each part,
        // with vertices of its own (the parts have them), and tangents (LOCO_CLUSTER_TANGENTS=0:
        // none, as the LodModel has none; model.frag then works them out from the pixels' steps,
        // which change with the triangles: a coarser cluster's normal map shaded differently).
        bool solid = cluster != nullptr;
        for (const auto& [mat, d] : parts) solid = solid && !(mat >= 0 && leafy[mat]);
        if (solid) {
            std::vector<uint32_t> indices, materials;
            for (const auto& [mat, d] : parts) {
                const uint32_t base = static_cast<uint32_t>(cluster->vertices.size()), m = static_cast<uint32_t>(cluster->looks.size());
                for (size_t i = 0; i + 7 < d.vertices.size(); i += 8) {
                    se::ModelVertex x;
                    x.Position  = {d.vertices[i], d.vertices[i + 1], d.vertices[i + 2]};
                    x.Normal    = {d.vertices[i + 3], d.vertices[i + 4], d.vertices[i + 5]};
                    x.TexCoord  = {d.vertices[i + 6], d.vertices[i + 7]};
                    x.Tangent   = glm::vec3(0.0f);
                    x.Bitangent = glm::vec3(0.0f);
                    cluster->vertices.push_back(x);
                }
                for (uint32_t i : d.indices) indices.push_back(base + i);
                materials.insert(materials.end(), d.indices.size() / 3, m);
                cluster->looks.push_back(mat >= 0 ? looks[mat] : nullptr);
            }
            static const bool tangents = [] {
                const char* v = std::getenv("LOCO_CLUSTER_TANGENTS");
                return !(v && v[0] == '0');
            }();
            if (tangents) {
                std::vector<glm::vec3> tu(cluster->vertices.size(), glm::vec3(0.0f)), tv(cluster->vertices.size(), glm::vec3(0.0f));
                for (size_t t = 0; t + 2 < indices.size(); t += 3) {
                    const se::ModelVertex &a = cluster->vertices[indices[t]], &b = cluster->vertices[indices[t + 1]], &c = cluster->vertices[indices[t + 2]];
                    const glm::vec3 e1 = b.Position - a.Position, e2 = c.Position - a.Position;
                    const glm::vec2 d1 = b.TexCoord - a.TexCoord, d2 = c.TexCoord - a.TexCoord;
                    const float     det = d1.x * d2.y - d2.x * d1.y;
                    if (std::abs(det) < 1e-12f) continue;
                    const glm::vec3 u = (e1 * d2.y - e2 * d1.y) / det, w = (e2 * d1.x - e1 * d2.x) / det;
                    for (int k = 0; k < 3; ++k) tu[indices[t + k]] += u, tv[indices[t + k]] += w;
                }
                for (size_t i = 0; i < cluster->vertices.size(); ++i) {
                    se::ModelVertex& x = cluster->vertices[i];
                    const glm::vec3  t = tu[i] - x.Normal * glm::dot(x.Normal, tu[i]);
                    if (glm::dot(t, t) < 1e-20f) continue;
                    x.Tangent   = glm::normalize(t);
                    x.Bitangent = glm::cross(x.Normal, x.Tangent) * (glm::dot(glm::cross(x.Normal, x.Tangent), tv[i]) < 0.0f ? -1.0f : 1.0f);
                }
            }
            se::ClusterMeshInput in;
            in.Positions      = &cluster->vertices[0].Position.x;
            in.VertexCount    = cluster->vertices.size();
            in.PositionStride = sizeof(se::ModelVertex);
            in.Normals        = &cluster->vertices[0].Normal.x;
            in.NormalStride   = sizeof(se::ModelVertex);
            in.UVs            = &cluster->vertices[0].TexCoord.x;
            in.UVStride       = sizeof(se::ModelVertex);
            in.Indices        = indices.data();
            in.IndexCount     = indices.size();
            in.Materials      = materials.data();
            cluster->mesh     = se::ClusterMesh::Build(in);
        }
        std::vector<se::LodPartDesc> list;
        for (auto& [mat, d] : parts) {
            d.name   = label + (mat >= 0 ? "/" + g.j["materials"].Items()[static_cast<size_t>(mat)]["name"].Str() : "");
            d.look   = mat >= 0 ? looks[mat] : nullptr;
            d.pieces = mat >= 0 && leafy[mat];
            if (d.pieces && cover) {
                // Blades of grass: a blade grown four times over stands out of its tuft as a spike;
                // thinned down to a few blades a tuft (a wide tuft is 6 000 triangles).
                d.growth = 1.6f, d.minCover = 0.25f;
            } else if (d.pieces) {
                // Leaves: far off fewer and bigger, up to four times as big, but never sparse
                // (a crown's cover kept; past that, an impostor).
                d.growth = 4.0f, d.minCover = 0.85f;
            } else if (Has(d.name, "branches")) {
                // A crown's branches: hundreds of small separate twigs that no simplifying joins
                // (stuck at a tenth, 50 000 triangles a tree): thinned instead, the small ones going
                // first by chance, the rest a little thicker; under the leaves the gaps are not seen.
                d.pieces = true, d.growth = 1.4f, d.minCover = 0.0f;
            }
            list.push_back(std::move(d));
        }
        se::LodModelOptions o;
        // Coarser sooner than the engine's default (under the mist, at these sizes, unseen): a
        // trunk's levels once they stray by 3 pixels, leaves once their growth covers 8, and down
        // to 2% of a trunk (the island trees' branches are half a million triangles).
        o.ratios            = {0.5f, 0.25f, 0.1f, 0.04f, 0.015f};
        o.keeps             = {0.5f, 0.25f, 0.12f, 0.06f, 0.03f};
        o.maxError          = 0.25f;
        o.pixels            = 3.0f;
        o.piecePixels       = 8.0f;
        o.maxPieceTriangles = 250000;  // a tree's million leaves: a quarter of them, each grown, even nearest
        if (cover) o.pixels = 6.0f, o.piecePixels = 14.0f;  // (blades a pixel or two wide: coarser sooner, unseen)
        timed.reset();
        return se::LodModel::Build(std::move(list), o);
    }
};

NatureRender::NatureRender() : impl_(std::make_unique<Impl>()) {}
NatureRender::~NatureRender() = default;

bool NatureRender::Empty() const { return impl_->plants.empty() && impl_->cover.Copies() == 0; }
NatureRender::Counts NatureRender::LastFrame() const { return impl_->last; }

void NatureRender::Init(const Level& level, const std::shared_ptr<se::Material>& material) {
    Impl& s     = *impl_;
    // The scene's model shader (what reads the looks' maps), as the water and its ground use.
    {
        const fs::path dir    = fs::current_path() / "assets" / "shaders" / "core";
        auto           shader = se::MaterialManager::GetShader("ModelShader", dir / "model.vert", dir / "model.frag");
        s.material            = shader ? se::MaterialManager::CreateMaterial(shader) : material;
    }
    const auto t0 = std::chrono::steady_clock::now();
    // The models each plant needs, file by file (each file read once).
    std::map<std::string, std::vector<int>> wanted;
    std::map<std::string, bool>             plantKey;  // "role#variant": a plant's (not ground cover only)
    for (const auto* list : {&level.plants, &level.cover})
        for (const LevelPlant& p : *list) {
            std::vector<int>& v = wanted[p.role];
            if (std::find(v.begin(), v.end(), p.variant) == v.end()) v.push_back(p.variant);
            if (list == &level.plants) plantKey[p.role + "#" + std::to_string(p.variant)] = true;
        }
    // (Not with the engine's cluster geometry off, SE_CLUSTERS=0: the LodModel then.)
    const bool clusterLod = se::ClusterRenderer::Enabled() && [&] {
        const char* v = std::getenv("LOCO_CLUSTER_LOD");
        return v && v[0] ? v[0] == '1' : level.clusterLod;
    }();
    // LOCO_CLUSTER_PIXELS: how many pixels a cluster's error may cover (1; a tenth: nearly whole).
    if (const char* v = std::getenv("LOCO_CLUSTER_PIXELS"); v && v[0]) se::ClusterRenderer::Pixels() = static_cast<float>(std::atof(v));
    s.clusterModels.clear();
    s.clustersAdded = false;
    for (const auto& [role, vars] : wanted) {
        const NatureModel& m = NatureModelFor(role);
        Gltf               g;
        if (m.Empty() || !Load(m.file, g)) {
            std::printf("## nature: %s not loaded (%s)\n", role.c_str(), m.file.c_str());
            continue;
        }
        for (int var : vars) {
            if (var < 0 || var >= static_cast<int>(m.variants.size())) continue;
            const std::string key = role + "#" + std::to_string(var);
            Impl::ClusterModel cm;
            const bool         asked = clusterLod && plantKey.count(key);
            s.models[key] = s.Build(g, m.variants[static_cast<size_t>(var)], m.variants[static_cast<size_t>(var)].name, !plantKey.count(key), asked ? &cm : nullptr);
            if (!cm.mesh.Empty()) s.clusterModels[key] = std::move(cm);
        }
    }
    // The trees' impostors: from where a texel of their pictures is a pixel and a half or less, a
    // picture of the tree on a card in its place (LOCO_IMPOSTORS=0: none, to compare).
    {
        const char* off  = std::getenv("LOCO_IMPOSTORS");
        int         made = 0;
        se::ImpostorOptions io;
        io.cellWidth = 384;  // (sharp enough to stand in from some 20 m, under the mist)
        // And not nearer than so many times the crown's half width (LOCO_IMPOSTOR_DEPTH: other):
        // nearer, the flat card shows (near boughs drawn as far as the trunk, the light flat).
        float depth = 4.0f;
        if (const char* v = std::getenv("LOCO_IMPOSTOR_DEPTH"); v && v[0]) depth = static_cast<float>(std::atof(v));
        if (!(off && std::string(off) == "0"))
            for (auto& [key, m] : s.models)
                if (m && key.rfind("model.tree.", 0) == 0)
                    if (auto imp = se::Impostor::Bake(*m, io)) {
                        m->SetImpostor(imp, 2.5f, depth), ++made;
                        std::printf("nature: %s impostor from %.1f m (at its own size, 1080 lines)\n", key.c_str(), m->ImpostorFrom(1.047f, 1080.0f));
                    }
        std::printf("nature: %d impostors\n", made);
    }
    // The ground cover's, if asked (LOCO_COVER_IMPOSTORS=1): se::GroundCover then hands its tufts
    // over to them a few metres off. Not by default: measured in the clearing (GPU, scene pass)
    // the cards cost 1.2 ms, the tufts thinned 2.1, both handing over 2.1, and the cards come out
    // a tenth darker than the tufts.
    {
        const char*         on   = std::getenv("LOCO_COVER_IMPOSTORS");
        int                 made = 0;
        se::ImpostorOptions io;
        io.cellWidth = 128;
        // (From where a texel of its pictures is a pixel: some 5 m off for a tuft; nearer, the
        // picture's flat shading shows. LOCO_COVER_IMPOSTOR_PX: other.)
        float impPixels = 1.0f;
        if (const char* v = std::getenv("LOCO_COVER_IMPOSTOR_PX")) impPixels = static_cast<float>(std::atof(v));
        if (on && std::string(on) == "1")
            for (auto& [key, m] : s.models)
                if (m && !plantKey.count(key) && !m->GetImpostor())
                    if (auto imp = se::Impostor::Bake(*m, io)) m->SetImpostor(imp, impPixels), ++made;
        std::printf("nature: %d ground cover impostors\n", made);
    }
    for (const LevelPlant& p : level.plants) {
        auto it = s.models.find(p.role + "#" + std::to_string(p.variant));
        if (it == s.models.end() || !it->second) continue;
        Impl::Plant d;
        d.model     = it->second.get();
        d.key       = &it->first;
        d.transform = glm::translate(glm::mat4(1.0f), p.pos) * glm::rotate(glm::mat4(1.0f), p.yaw, glm::vec3(0.0f, 1.0f, 0.0f)) * glm::scale(glm::mat4(1.0f), glm::vec3(p.scale));
        d.centre    = glm::vec3(d.transform * glm::vec4(d.model->Centre(), 1.0f));
        d.radius    = d.model->Radius() * p.scale;
        d.scale     = p.scale;
        d.shadows   = p.shadows;
        if (auto c = s.clusterModels.find(it->first); c != s.clusterModels.end()) d.cluster = &c->second;
        s.plants.push_back(d);
    }
    // The ground cover: a kind for each model it uses, its copies sorted into cells.
    // (LOCO_COVER=0: none, to measure what it costs; LOCO_COVER_FULL / LOCO_COVER_REACH: its
    // distances, m; LOCO_COVER_GROW: most a kept copy grows; LOCO_COVER_LOD: its levels chosen as
    // if this many times as far.)
    s.cover.Clear();
    if (!(std::getenv("LOCO_COVER") && std::string(std::getenv("LOCO_COVER")) == "0")) {
        std::map<std::string, int> kinds;
        for (const LevelPlant& p : level.cover) {
            const std::string key = p.role + "#" + std::to_string(p.variant);
            auto              it  = kinds.find(key);
            if (it == kinds.end()) {
                auto m = s.models.find(key);
                it     = kinds.emplace(key, m != s.models.end() && m->second ? s.cover.AddKind(m->second) : -1).first;
            }
            if (it->second >= 0) s.cover.Add(it->second, p.pos, p.yaw, p.scale);
        }
        se::GroundCoverOptions co;
        co.full = 7.0f, co.reach = 25.0f, co.grow = 1.8f;  // (past 25 m the mist has the grass)
        if (const char* v = std::getenv("LOCO_COVER_FULL")) co.full = static_cast<float>(std::atof(v));
        if (const char* v = std::getenv("LOCO_COVER_GROW")) co.grow = static_cast<float>(std::atof(v));
        co.lodBias = 2.5f;
        if (const char* v = std::getenv("LOCO_COVER_LOD")) co.lodBias = static_cast<float>(std::atof(v));
        if (const char* v = std::getenv("LOCO_COVER_REACH")) co.reach = static_cast<float>(std::atof(v));
        s.cover.Build(co);
        std::printf("nature: ground cover %zu copies of %zu kinds in %zu cells%c", s.cover.Copies(), kinds.size(), s.cover.Cells(), 10);
    }
    uint64_t tris = 0;
    for (const auto& [k, m] : s.models)
        if (m) tris += m->Triangles(0);
    // LOCO_STATS: each model's parts, level by level: triangles @ the distance (m, at scale 1, 1080
    // lines, 60 degrees) from which it is drawn alone. (LOCO_STATS=2: the small ones too.)
    if (const char* st = std::getenv("LOCO_STATS"))
        for (const auto& [k, m] : s.models) {
            if (!m || (m->Triangles(0) < 20000 && std::atoi(st) < 2)) continue;
            for (const se::LodModel::Part& part : m->Parts()) {
                std::string line;
                for (size_t i = 0; i < part.levels.size(); ++i) {
                    char b[48];
                    std::snprintf(b, sizeof b, " %uk@%.0f", part.levels[i].triangles / 1000, m->From(part, static_cast<int>(i), 1.047f, 1080.0f));
                    line += b;
                }
                std::printf("## nature lod: %s %s%s:%s\n", k.c_str(), part.name.c_str(), part.pieces ? " (pieces)" : "", line.c_str());
            }
        }
    if (clusterLod) std::printf("nature: %zu models as cluster geometry\n", s.clusterModels.size());
    std::printf("nature: %zu plants, %zu models (%llu triangles at their finest), %zu textures, %.1f s\n", s.plants.size(), s.models.size(),
                static_cast<unsigned long long>(tris), s.textures.size(), std::chrono::duration<float>(std::chrono::steady_clock::now() - t0).count());
}

void NatureRender::Shutdown() {
    impl_->cover = se::GroundCover{};
    impl_->clusterModels.clear();
    impl_->plants.clear(), impl_->models.clear(), impl_->textures.clear(), impl_->material.reset();
}

void NatureRender::Frame(se::SceneRenderer& r) {
    Impl&      s     = *impl_;
    const bool stats = ++s.frames % 240 == 0 && std::getenv("LOCO_STATS");
    if (stats && s.last.drawn > 0)
        std::printf("## nature: drawn %d of %d, %.2f M triangles (%.2f M casting), %zu batches, %zu impostors, %zu handing over (%llu so far)\n",
                    s.last.drawn, s.last.plants, static_cast<double>(s.last.triangles) * 1e-6, static_cast<double>(s.last.casting) * 1e-6,
                    s.last.batches, s.last.impostors, s.last.handing, static_cast<unsigned long long>(s.handed));
    if (stats && s.last.cover > 0)
        std::printf("## nature: cover drawn %zu of %zu (%zu as impostors), %.2f M triangles, %zu batches, %zu cells seen\n", s.last.coverDrawn,
                    s.last.cover, s.last.coverImpostors, static_cast<double>(s.last.coverTriangles) * 1e-6, s.last.coverBatches, s.last.coverCells);
    s.last        = Counts{};
    s.last.plants = static_cast<int>(s.plants.size());
    se::Frustum view;
    view.ExtractPlanes(r.GetViewProjection());
    const glm::vec3 eye = r.GetCameraPosition();
    // LOCO_NATURE_BATCH=0: each plant's parts drawn one by one (as before the batches; to compare).
    static const bool single = [] {
        const char* v = std::getenv("LOCO_NATURE_BATCH");
        return v && std::string(v) == "0";
    }();
    std::map<std::string, uint64_t> byModel;  // (LOCO_STATS: the triangles each model costs)
    // Each plant changes level, or to its impostor, in time (LodBatch::Add with an id), on the
    // scene's clock (a recording's steps, a pause), not the wall's. LOCO_LOD_TIMED=0: over a band
    // of distance, as before (to compare).
    static const bool timed = [] {
        const char* v = std::getenv("LOCO_LOD_TIMED");
        return !(v && v[0] == '0');
    }();
    const float now = r.GetShadingTime();
    const float dt  = s.time >= 0.0f ? std::clamp(now - s.time, 0.0f, 0.1f) : 0.0f;
    s.time          = now;
    s.batch.Begin(r, dt);
    // LOCO_SHADOW_LOD: how much coarser the level casting the shadow is (1: the level drawn).
    static const float shadowLod = [] {
        const char* v = std::getenv("LOCO_SHADOW_LOD");
        return v ? static_cast<float>(std::atof(v)) : -1.0f;
    }();
    if (shadowLod > 0.0f) s.batch.SetShadowLod(shadowLod);
    // From 8 m a tree casts its impostor card's shadow instead of its leaves' (forest_clearing: the
    // sun's shadow maps 12.1 ms -> 3.5 ms, the light on the ground as bright and as dappled). Nearer, the
    // leaves cast it: the player stands in their shadow. LOCO_SHADOW_CARD: other metres (0: never).
    static const float shadowCard = [] {
        const char* v = std::getenv("LOCO_SHADOW_CARD");
        return v && *v ? static_cast<float>(std::atof(v)) : 8.0f;
    }();
    s.batch.SetShadowCardFrom(shadowCard);
    // The cluster models handed to the renderer (it keeps them from then on).
    if (!s.clustersAdded && !s.clusterModels.empty()) {
        s.clustersAdded = true;
        se::ClusterRenderer& cr = r.Clusters();
        cr.Clear();
        for (auto& [key, cm] : s.clusterModels) {
            cm.id = cr.Add(cm.vertices.data(), cm.vertices.size(), cm.mesh, {s.material}, cm.looks);
            cm.vertices = {}, cm.mesh = se::ClusterMesh{};
        }
    }
    // LOCO_STATS or LOCO_CLUSTER_STATS: what the GPU chose, every 120 frames, and what the CPU
    // works out it should have (the camera's list).
    if (!s.clusterModels.empty() && (std::getenv("LOCO_STATS") || std::getenv("LOCO_CLUSTER_STATS"))) {
        se::ClusterRenderer::Stats c;
        if (r.Clusters().TakeReport(c))
            std::printf("## clusters: copies %u, drawn %u clusters %llu triangles of %llu, shadows %u clusters %llu triangles, cpu %u clusters %llu triangles%s\n", c.Copies,
                        c.Clusters, static_cast<unsigned long long>(c.Triangles), static_cast<unsigned long long>(c.FullTriangles), c.ShadowClusters,
                        static_cast<unsigned long long>(c.ShadowTriangles), c.CpuClusters, static_cast<unsigned long long>(c.CpuTriangles), c.Overflow ? ", OVERFLOW" : "");
        if (s.frames % 120 == 0 || s.frames == 30) r.Clusters().RequestReport();  // (early too: a slow frame rate)
    }
    for (size_t index = 0; index < s.plants.size(); ++index) {
        const Impl::Plant& p = s.plants[index];
        // What casts no shadow is not needed out of sight; what does may shade what is in it (the
        // renderer leaves each copy out of each view it is not in).
        if (!p.shadows && !view.IsSphereInside(p.centre, p.radius)) continue;
        // Shadows from near enough only: past 40 m the mist hides them (and they cost the most).
        const float distance = std::max(glm::length(p.centre - eye) - 0.5f * p.radius, 0.1f);
        const bool  cast     = p.shadows && distance < 40.0f;
        if (p.cluster && p.cluster->id >= 0) {
            r.Clusters().Place(p.cluster->id, p.transform, cast);
            ++s.last.drawn;
            continue;
        }
        const uint64_t before = s.batch.Triangles();
        if (single) p.model->Submit(r, s.material, p.transform, cast);
        else if (timed) s.batch.Add(*p.model, p.transform, cast, static_cast<uint32_t>(index));
        else s.batch.Add(*p.model, p.transform, cast);
        if (stats && !single) byModel[*p.key] += s.batch.Triangles() - before;
        ++s.last.drawn;
    }
    if (s.cover.Copies() > 0) {
        s.cover.Submit(r, s.material);
        const auto& c    = s.cover.LastFrame();
        s.last.cover     = s.cover.Copies();
        s.last.coverDrawn = c.drawn, s.last.coverBatches = c.batches, s.last.coverCells = c.cellsSeen, s.last.coverTriangles = c.triangles;
        s.last.coverImpostors = c.impostors;
    }
    if (!single) {
        s.batch.Submit(r, s.material);
        s.last.triangles = s.batch.Triangles();
        s.last.casting   = s.batch.ShadowTriangles();
        s.last.batches   = s.batch.Batches();
        s.last.impostors = s.batch.Impostors();
        s.last.handing   = s.batch.HandingOver();
        s.handed += s.last.handing;
    }
    if (stats && !byModel.empty()) {
        std::vector<std::pair<uint64_t, std::string>> heavy;
        for (const auto& [k, t] : byModel) heavy.emplace_back(t, k);
        std::sort(heavy.rbegin(), heavy.rend());
        std::string line;
        for (size_t i = 0; i < std::min<size_t>(heavy.size(), 6); ++i) {
            char b[96];
            std::snprintf(b, sizeof b, "%s%s %.2f M", i ? ", " : "", heavy[i].second.c_str(), static_cast<double>(heavy[i].first) * 1e-6);
            line += b;
        }
        std::printf("## nature: heaviest %s\n", line.c_str());
    }
}

}  // namespace loco
