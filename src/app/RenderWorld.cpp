// TextureMaterial is the per-object PBR path the engine's RenderSystem consumes for meshes built in code.
#pragma warning(disable : 4996)

#include "app/RenderWorld.h"

#include <filesystem>

#include <gtx/matrix_decompose.hpp>

#include <cstdlib>

#include "app/MeshBuilder.h"
#include "engine/Application.h"
#include "engine/Log.h"
#include "engine/Renderer.h"
#include "engine/animation/SkinnedModel.h"
#include "engine/animation/SkinnedModelManager.h"
#include "engine/ecs/AnimatorComponent.h"
#include "engine/ecs/Scene.h"
#include "engine/ecs/SimpleComponents.h"
#include "engine/ecs/SkinnedModelComponent.h"
#include "engine/renderer/IBLProcessor.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/Material.h"
#include "engine/renderer/VertexArray.h"
#include "engine/renderer/SceneRenderer.h"
#include "engine/renderer/Texture.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/resources/MaterialManager.h"

namespace loco {

namespace {

constexpr const char* kSkyHdr = "assets/textures/ibl/lilienstein_4k.hdr";

uint8_t Encode(float linear) { return static_cast<uint8_t>(std::round(std::pow(std::clamp(linear, 0.0f, 1.0f), 1.0f / 2.2f) * 255.0f)); }

// loco pose (character space, metres) -> engine pose (source hierarchy space).
void ToEnginePose(const Skeleton& sk, const Pose& pose, se::anim::Pose& out) {
    const int   n     = sk.Count();
    const float sigma = sk.BindScale();
    out.Resize(static_cast<size_t>(n));
    const glm::mat4 invGlobalInverse = glm::inverse(sk.GlobalInverse());
    for (int b = 0; b < n; ++b) {
        const Xform&            x = pose.local[b];
        se::anim::BoneTransform t;
        if (sk[b].parent < 0) {
            glm::mat4 m = invGlobalInverse * (x.ToMat4() * glm::scale(glm::mat4(1.0f), glm::vec3(sigma)));
            glm::vec3 skew;
            glm::vec4 persp;
            glm::decompose(m, t.scale, t.rotation, t.position, skew, persp);
        } else {
            t.position = x.pos / sigma;
            t.rotation = x.rot;
            t.scale    = glm::vec3(1.0f);
        }
        out[static_cast<size_t>(b)] = t;
    }
}

void SetWorld(se::Entity e, const glm::mat4& m) {
    if (e.IsValid()) e.GetComponent<se::TransformComponent>().WorldMatrix = m;
}

}  // namespace

std::shared_ptr<se::Texture> RenderWorld::Grid(const glm::vec3& color, float line, float checker) {
    uint64_t key = (static_cast<uint64_t>(Encode(color.r)) << 40) | (static_cast<uint64_t>(Encode(color.g)) << 32) | (static_cast<uint64_t>(Encode(color.b)) << 24) |
                   (static_cast<uint64_t>(line * 255.0f) << 8) | static_cast<uint64_t>(checker * 255.0f);
    auto it = textures_.find(key);
    if (it != textures_.end()) return it->second;
    // One texture tile = 2 x 2 metres: a 1 m checker with thin joint lines, so the eye can read
    // speed and stride length off the ground.
    const int            size = (line > 0.0f || checker > 0.0f) ? 256 : 1;
    std::vector<uint8_t> px(static_cast<size_t>(size) * size * 4);
    for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
            float k = 1.0f;
            if (size > 1) {
                int  half  = size / 2;
                bool dark  = ((x / half) + (y / half)) % 2 == 1;
                int  lx = x % half, ly = y % half;
                bool joint = lx < 2 || ly < 2 || lx >= half - 1 || ly >= half - 1;
                k          = (dark ? 1.0f - checker : 1.0f) * (joint ? 1.0f - line : 1.0f);
            }
            uint8_t* p = &px[(static_cast<size_t>(y) * size + x) * 4];
            p[0] = Encode(color.r * k), p[1] = Encode(color.g * k), p[2] = Encode(color.b * k), p[3] = 255;
        }
    }
    auto tex       = se::Texture::CreateFromMemory(px.data(), static_cast<uint32_t>(size), static_cast<uint32_t>(size), 4, "loco_surface");
    textures_[key] = tex;
    return tex;
}

std::shared_ptr<se::TextureMaterial> RenderWorld::Material(const glm::vec3& color, float metallic, float roughness, float gridLine, float checker,
                                                           const glm::vec3& emissive) {
    auto tm             = std::make_shared<se::TextureMaterial>();
    tm->Albedo          = Grid(color, gridLine, checker);
    tm->BaseColor       = glm::vec4(color, 1.0f);
    tm->MetallicFactor  = metallic;
    tm->RoughnessFactor = roughness;
    tm->EmissiveColor   = emissive;
    return tm;
}

se::Entity RenderWorld::Spawn(const std::string& name, const std::shared_ptr<se::VertexArray>& mesh, const std::shared_ptr<se::TextureMaterial>& material,
                              bool castShadows) {
    se::Entity e                 = scene_->CreateEntity(name);
    auto&      render            = e.AddComponent<se::MeshRenderComponent>(mesh, material_);
    render.customTextureMaterial = material;
    render.Color                 = material->BaseColor;
    render.CastShadows           = castShadows;
    render.Metallic              = material->MetallicFactor;
    render.Roughness             = material->RoughnessFactor;
    render.EmissiveColor         = material->EmissiveColor;
    render.EmissiveFactor        = glm::length(material->EmissiveColor) > 0.0f ? 1.0f : 0.0f;
    render.UseCustomPBR          = true;
    return e;
}

std::shared_ptr<se::VertexArray> RenderWorld::PropMesh(const PropDef& def) {
    MeshBuilder mb;
    for (const WeaponPart& part : PropLibrary::Parts(def.weapon.kind)) {
        const size_t from = mb.VertexCount();
        mb.Box({0.0f, 0.0f, 0.0f}, part.half);
        mb.Transform({part.centre, glm::angleAxis(Radians(part.tiltDeg), glm::vec3(1, 0, 0))}, from);
    }
    if (def.weapon.kind == WeaponKind::Pistol) {
        mb.Box({0.0f, -0.009f, -0.0065f}, {0.004f, 0.0015f, 0.0205f});          // trigger guard, back to the grip
        mb.Box({0.0f, -0.004f, 0.013f}, {0.004f, 0.006f, 0.0015f});
        mb.Box({0.0f, -0.004f, -0.006f}, {0.002f, 0.005f, 0.0015f});            // trigger
        mb.Box({0.0f, 0.068f, -0.085f}, {0.004f, 0.004f, 0.006f});              // rear sight
        mb.Box({0.0f, 0.068f, 0.085f}, {0.002f, 0.004f, 0.004f});               // front sight
    } else if (def.weapon.kind == WeaponKind::Rifle) {
        const size_t from = mb.VertexCount();
        mb.Cylinder({0.0f, 0.0f, 0.0f}, 0.010f, 0.085f, 12);                    // barrel
        mb.Transform({{0.0f, 0.022f, 0.34f}, glm::angleAxis(Radians(90.0f), glm::vec3(1, 0, 0))}, from);
        mb.Box({0.0f, -0.040f, -0.086f}, {0.004f, 0.002f, 0.026f});             // trigger guard, back to the grip
        mb.Box({0.0f, -0.027f, -0.060f}, {0.004f, 0.015f, 0.002f});
        mb.Box({0.0f, -0.027f, -0.086f}, {0.0025f, 0.012f, 0.0015f});           // trigger
        mb.Box({0.0f, 0.066f, -0.06f}, {0.008f, 0.012f, 0.05f});                // sight rail
    } else if (def.name == "ram") {
        // The test ram: an arrow along +Z (the way it flies), as long as its box.
        const float len = def.shape.half.z, rad = def.shape.half.x;
        mb.Cylinder({0.0f, -0.3f * len, 0.0f}, rad * 0.6f, 0.7f * len, 20);
        const int rings = 8;
        for (int i = 0; i < rings; ++i) {
            float u = (static_cast<float>(i) + 0.5f) / rings;
            mb.Cylinder({0.0f, (0.4f + 0.6f * u) * len, 0.0f}, rad * 1.5f * (1.0f - u) + 0.006f, 0.3f * len / rings, 20);
        }
        mb.Transform({glm::vec3(0.0f), glm::angleAxis(Radians(90.0f), glm::vec3(1, 0, 0))}, 0);
    } else {
        switch (def.shape.type) {
            case ShapeDesc::Sphere: mb.Sphere(glm::vec3(0.0f), def.shape.radius, 24, 14); break;
            case ShapeDesc::Cylinder: mb.Cylinder(glm::vec3(0.0f), def.shape.half.x, def.shape.half.y, 22); break;
            case ShapeDesc::Capsule: mb.Cylinder(glm::vec3(0.0f), def.shape.radius, def.shape.height * 0.5f + def.shape.radius, 16); break;
            default: mb.Box(glm::vec3(0.0f), def.shape.half, def.carry == CarryKind::None || def.carry == CarryKind::TwoHand ? 1.0f : 0.0f); break;
        }
    }
    return mb.Build();
}

void RenderWorld::BuildLevel(Simulation& sim) {
    int i = 0;
    for (const auto& box : sim.GetLevel().boxes) {
        MeshBuilder mb;
        mb.Box(glm::vec3(0.0f), box.half, 0.5f);
        mb.Transform({box.center, box.rot});
        float line = 0.0f, checker = 0.0f, metallic = 0.0f, roughness = 0.75f;
        switch (box.surface) {
            case Surface::Floor: line = 0.22f, checker = 0.07f, roughness = 0.82f; break;
            case Surface::Concrete: line = 0.14f, checker = 0.04f, roughness = 0.78f; break;
            case Surface::Paint: roughness = 0.55f; break;
            case Surface::Metal: metallic = 0.85f, roughness = 0.38f; break;
            case Surface::Wood: line = 0.10f, roughness = 0.65f; break;
            case Surface::Rubber: roughness = 0.9f; break;
        }
        glm::vec3  color = box.walkway ? glm::vec3(0.1f, 0.8f, 0.9f) : box.color;
        se::Entity e     = Spawn("level_" + std::to_string(i++), mb.Build(), Material(color, metallic, roughness, line, checker), box.collide && !box.walkway);
        if (box.walkway) {
            e.GetComponent<se::MeshRenderComponent>().IsVisible = settings.showWalkways;
            walkwayEntities_.push_back(e);
        } else {
            levelEntities_.push_back(e);
        }
    }
}

void RenderWorld::SetupLighting() {
    auto& renderer = se::Application::Get().GetRenderer().GetSceneRenderer();
    se::IBLData ibl;
    ibl.SetDefaultOutdoor();
    if (std::filesystem::exists(kSkyHdr)) {
        auto result = se::IBLProcessor::ProcessHDR(kSkyHdr, 1024);
        if (result.Valid) {
            ibl.EnvironmentCubemap     = result.EnvironmentCubemap;
            ibl.EnvironmentCubemapSize = result.CubemapSize;
            ibl.IrradianceCubemap      = result.IrradianceCubemap;
            ibl.PrefilteredCubemap     = result.PrefilteredCubemap;
            ibl.DfgLut                 = result.DfgLut;
            ibl.PrefilteredMipLevels   = result.PrefilteredMipLevels;
        }
    } else {
        SE_LOG_WARN("[loco] sky HDR not found at '{}': using the default ambient", kSkyHdr);
    }
    ibl.Intensity = settings.iblIntensity;
    renderer.SetEnvironmentLighting(ibl);
    renderer.SetCSMEnabled(true);
    renderer.SetCSMSplitLambda(0.88f);
    renderer.SetShadowMapSize(4096, 4096);
    renderer.SetShadowDistance(70.0f);
    renderer.SetAOStrength(1.15f);
    renderer.SetAORadius(0.6f);
    // The engine culls with a unit-cube bound at the entity origin; level meshes are built in
    // world coordinates, so their origin says nothing about where they are. The level is small.
    renderer.SetFrustumCullingEnabled(false);
    renderer.SetOcclusionCullingEnabled(false);

    sun_        = scene_->CreateEntity("Sun");
    auto& light = sun_.AddComponent<se::DirectionalLightComponent>();
    light.CastShadows = true;
    light.Enabled     = true;
    lightingReady_    = true;
    ApplySettings();
}

void RenderWorld::ApplySettings() {
    if (!lightingReady_) return;
    auto& renderer = se::Application::Get().GetRenderer().GetSceneRenderer();
    renderer.SetPostProcessEnabled(settings.postProcess);
    renderer.SetExposure(settings.exposure);
    renderer.SetSSGIEnabled(settings.ssgi);
    // Diagnosis switches for unattended captures. LOCO_RENDER_DEBUG: 1 AO, 2 normals, 3 roughness,
    // 4 metallic. LOCO_CSM / LOCO_SSGI / LOCO_POST: 0 or 1.
    auto env = [](const char* name) -> int {
        char*  value = nullptr;
        size_t len   = 0;
        if (_dupenv_s(&value, &len, name) != 0 || !value) return -1;
        int out = value[0] ? std::atoi(value) : -1;  // set but empty counts as not set
        std::free(value);
        return out;
    };
    if (int v = env("LOCO_RENDER_DEBUG"); v >= 0) renderer.SetDebugMode(v);
    if (int v = env("LOCO_CSM"); v >= 0) renderer.SetCSMEnabled(v != 0);
    if (int v = env("LOCO_SSGI"); v >= 0) renderer.SetSSGIEnabled(v != 0);
    if (int v = env("LOCO_POST"); v >= 0) renderer.SetPostProcessEnabled(v != 0);
    auto& t = sun_.GetComponent<se::TransformComponent>();
    t.SetPosition({12.0f, 30.0f, 10.0f});
    t.SetRotation(settings.sunAngles);
    auto& light       = sun_.GetComponent<se::DirectionalLightComponent>();
    light.Color       = settings.sunColor;
    light.Intensity   = settings.sunIntensity;
    light.CastShadows = settings.shadows;
    for (auto& e : walkwayEntities_) {
        if (e.IsValid()) e.GetComponent<se::MeshRenderComponent>().IsVisible = settings.showWalkways;
    }
}

bool RenderWorld::Init(se::Scene& scene, Simulation& sim) {
    scene_    = &scene;
    material_ = se::MaterialManager::GetDefaultMaterial();
    BuildLevel(sim);
    SetupLighting();
    Rebuild(sim);
    return true;
}

void RenderWorld::Rebuild(Simulation& sim) {
    for (auto& e : propEntities_) {
        if (e.IsValid()) scene_->DestroyEntity(e);
    }
    propEntities_.clear();
    for (auto& c : characters_) {
        if (c.entity.IsValid()) scene_->DestroyEntity(c.entity);
    }
    characters_.clear();

    std::unordered_map<std::string, std::shared_ptr<se::VertexArray>> meshes;
    int i = 0;
    for (const auto& p : sim.Props()) {
        auto& mesh = meshes[p.def.name];
        if (!mesh) mesh = PropMesh(p.def);
        bool grid = p.def.carry == CarryKind::None || p.def.carry == CarryKind::TwoHand;
        propEntities_.push_back(Spawn("prop_" + p.def.name + "_" + std::to_string(i++), mesh, Material(p.def.color, p.def.metallic, p.def.roughness, grid ? 0.25f : 0.0f)));
    }

    const std::string stem = std::filesystem::path(sim.ModelPath()).stem().string();
    for (size_t c = 0; c < sim.Characters().size(); ++c) {
        // Dropping the cache entry makes each load a fresh model, so every character owns
        // materials it can tint.
        auto model = se::SkinnedModelManager::Load(sim.ModelPath());
        se::SkinnedModelManager::Unload(stem);
        if (!model) {
            SE_LOG_ERROR("[loco] could not load the character model for rendering");
            break;
        }
        glm::vec3 body = c == 0 ? glm::vec3(0.80f, 0.79f, 0.76f) : sim.Brains()[c - 1].tint;
        glm::vec3 trim = c == 0 ? glm::vec3(0.92f, 0.44f, 0.08f) : body * 0.45f;
        int       index = 0;
        for (auto& mesh : model->GetMeshes()) {
            mesh.SetMaterialInstance(nullptr);
            auto tm = mesh.GetMaterial();
            if (!tm) {
                tm = std::make_shared<se::TextureMaterial>();
                mesh.SetMaterial(tm);
            }
            // The test mannequin (loco_tests mannequin) keeps its eyes dark on every character.
            bool eyes           = mesh.GetName().find("Eyes") != std::string::npos;
            tm->BaseColor       = glm::vec4(eyes ? glm::vec3(0.03f) : index == 0 ? body : trim, 1.0f);
            tm->RoughnessFactor = eyes ? 0.25f : 0.58f;
            tm->MetallicFactor  = 0.04f;
            ++index;
        }
        CharacterVisual v;
        v.model  = model;
        v.entity = scene_->CreateEntity(c == 0 ? "Player" : "Npc_" + std::to_string(c));
        v.entity.AddComponent<se::SkinnedModelComponent>(model);
        v.entity.AddComponent<se::AnimatorComponent>().Init(model->GetModelData());
        characters_.push_back(v);
    }
}

void RenderWorld::ShowArrow(const glm::vec3& from, const glm::vec3& to, bool visible) {
    // Kept until Sync: world matrices are written after the scene has updated.
    arrowFrom_ = from, arrowTo_ = to, arrowOn_ = visible;
}

void RenderWorld::SyncArrow() {
    const glm::vec3 from = arrowFrom_, to = arrowTo_;
    const bool      visible = arrowOn_;
    if (!scene_) return;
    if (!arrow_.IsValid()) {
        if (!visible) return;
        // One metre long along +Y: a shaft and a head of narrowing rings.
        MeshBuilder mb;
        mb.Cylinder({0.0f, 0.34f, 0.0f}, 0.035f, 0.34f, 20);
        const int rings = 8;
        for (int i = 0; i < rings; ++i) {
            float u = (static_cast<float>(i) + 0.5f) / rings;
            mb.Cylinder({0.0f, 0.68f + 0.32f * u, 0.0f}, 0.115f * (1.0f - u) + 0.006f, 0.16f / rings, 20);
        }
        arrow_ = Spawn("shove_arrow", mb.Build(), Material({1.0f, 0.12f, 0.05f}, 0.0f, 0.5f, 0.0f, 0.0f, {2.2f, 0.25f, 0.08f}), false);
    }
    arrow_.GetComponent<se::MeshRenderComponent>().IsVisible = visible;
    if (!visible) return;
    glm::vec3 d   = to - from;
    float     len = glm::length(d);
    if (len < 1e-4f) return;
    glm::mat4 m = glm::translate(glm::mat4(1.0f), from) * glm::toMat4(FromTo(kUp, d / len)) * glm::scale(glm::mat4(1.0f), glm::vec3(1.0f, len, 1.0f));
    SetWorld(arrow_, m);
}

void RenderWorld::Shutdown() {
    arrow_ = se::Entity{};
    characters_.clear();
    propEntities_.clear();
    levelEntities_.clear();
    walkwayEntities_.clear();
    textures_.clear();
    material_.reset();
    scene_ = nullptr;
}

void RenderWorld::UploadCarMesh(Car& car, CarMeshVisual& v, bool indices) {
    LiveMesh&      live = car.body.Parts()[static_cast<size_t>(v.part)].meshes[static_cast<size_t>(v.mesh)];
    const CarMesh& src  = car.model->parts[static_cast<size_t>(v.part)].meshes[static_cast<size_t>(v.mesh)];
    scratch_.resize(live.positions.size() * 8);
    for (size_t i = 0; i < live.positions.size(); ++i) {
        float* f = &scratch_[i * 8];
        f[0] = live.positions[i].x, f[1] = live.positions[i].y, f[2] = live.positions[i].z;
        f[3] = live.normals[i].x, f[4] = live.normals[i].y, f[5] = live.normals[i].z;
        f[6] = src.vertices[i].uv.x, f[7] = src.vertices[i].uv.y;
    }
    v.vertices->SetData(scratch_.data(), static_cast<uint32_t>(scratch_.size() * sizeof(float)));
    if (indices) {
        bool any = !live.indices.empty();
        if (any) v.array->SetIndexBuffer(std::make_shared<se::IndexBuffer>(live.indices.data(), static_cast<uint32_t>(live.indices.size())));
        v.entity.GetComponent<se::MeshRenderComponent>().IsVisible = any;
    }
    live.verticesDirty = live.indicesDirty = false;
    ++carUploads_;
}

void RenderWorld::BuildCars(Simulation& sim) {
    for (auto& c : cars_) {
        for (auto& m : c.meshes) {
            if (m.entity.IsValid()) scene_->DestroyEntity(m.entity);
        }
    }
    cars_.clear();
    carTriangles_ = 0;
    std::unordered_map<std::string, std::shared_ptr<se::Texture>> files;
    int index = 0;
    for (auto& carPtr : sim.Cars()) {
        Car&      car = *carPtr;
        CarVisual vis;
        vis.model = car.model.get();
        const std::string folder = AssetPath("vehicles/" + car.def.model) + "/";
        for (size_t pi = 0; pi < car.model->parts.size(); ++pi) {
            const CarPart& part = car.model->parts[pi];
            for (size_t mi = 0; mi < part.meshes.size(); ++mi) {
                const CarMesh&     mesh = part.meshes[mi];
                const CarMaterial& cm   = car.model->materials[static_cast<size_t>(mesh.material)];
                if (mesh.vertices.empty() || mesh.indices.empty()) continue;
                CarMeshVisual v;
                v.part     = static_cast<int>(pi);
                v.mesh     = static_cast<int>(mi);
                v.vertices = std::make_shared<se::VertexBuffer>(static_cast<uint32_t>(mesh.vertices.size() * 8 * sizeof(float)));
                v.vertices->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
                v.array = std::make_shared<se::VertexArray>();
                v.array->AddVertexBuffer(v.vertices);
                v.array->SetIndexBuffer(std::make_shared<se::IndexBuffer>(mesh.indices.data(), static_cast<uint32_t>(mesh.indices.size())));
                // Paint takes the car's colours; the clear coat shows as a smooth, slightly metallic surface.
                glm::vec3 color = cm.paint ? car.def.paint : cm.paint2 ? car.def.paint2 : cm.color;
                float     metal = cm.paint || cm.paint2 ? std::max(cm.metallic, 0.45f) : cm.metallic;
                float     rough = cm.paint || cm.paint2 ? std::min(cm.roughness, 0.30f) : cm.roughness;
                auto      tm    = Material(color, metal, rough, 0.0f, 0.0f, cm.emissive);
                if (!cm.albedo.empty() && !cm.paint && !cm.paint2) {
                    auto& tex = files[folder + cm.albedo];
                    if (!tex && std::filesystem::exists(folder + cm.albedo)) tex = se::Texture::Create(folder + cm.albedo);
                    if (tex) tm->Albedo = tex;
                }
                v.entity = Spawn("car" + std::to_string(index) + "_" + part.name + "_" + std::to_string(mi), v.array, tm);
                carTriangles_ += static_cast<int>(mesh.indices.size() / 3);
                vis.meshes.push_back(v);
                UploadCarMesh(car, vis.meshes.back(), true);
            }
        }
        cars_.push_back(std::move(vis));
        ++index;
    }
}

void RenderWorld::Sync(Simulation& sim) {
    SyncArrow();
    if (propEntities_.size() != sim.Props().size() || characters_.size() != sim.Characters().size()) Rebuild(sim);
    bool carsChanged = cars_.size() != sim.Cars().size();
    for (size_t i = 0; i < cars_.size() && !carsChanged; ++i) carsChanged = cars_[i].model != sim.Cars()[i]->model.get();
    if (carsChanged) BuildCars(sim);
    for (size_t i = 0; i < cars_.size(); ++i) {
        Car& car = *sim.Cars()[i];
        for (auto& v : cars_[i].meshes) {
            LiveMesh& live = car.body.Parts()[static_cast<size_t>(v.part)].meshes[static_cast<size_t>(v.mesh)];
            if (live.verticesDirty || live.indicesDirty) UploadCarMesh(car, v, live.indicesDirty);
            SetWorld(v.entity, car.PartMatrix(v.part));
        }
    }
    auto& phys = sim.Physics();
    for (size_t i = 0; i < propEntities_.size() && i < sim.Props().size(); ++i) SetWorld(propEntities_[i], phys.GetPose(sim.Props()[i].body).ToMat4());

    se::anim::Pose enginePose;
    for (size_t i = 0; i < characters_.size(); ++i) {
        Character& c = *sim.Characters()[i];
        SetWorld(characters_[i].entity, c.World().ToMat4());
        auto& anim = characters_[i].entity.GetComponent<se::AnimatorComponent>();
        if (!anim.animator) continue;
        ToEnginePose(sim.Skel(), c.FinalPose(), enginePose);
        anim.animator->ApplyPose(enginePose);
    }
}

}  // namespace loco
