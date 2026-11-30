// TextureMaterial is the per-object PBR path the engine's RenderSystem consumes for meshes built in code.
#pragma warning(disable : 4996)

#include "app/RenderWorld.h"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <map>

#include <gtx/matrix_decompose.hpp>

#include <cstdlib>

#include "app/MeshBuilder.h"
#include "app/Surfaces.h"
#include "world/WeaponBake.h"
#include "engine/Application.h"
#include "engine/Log.h"
#include "engine/Renderer.h"
#include "engine/animation/SkinnedModel.h"
#include "engine/animation/SkinnedModelManager.h"
#include "engine/ecs/AnimatorComponent.h"
#include "engine/ecs/Scene.h"
#include "engine/ecs/SimpleComponents.h"
#include "engine/ecs/SkinnedModelComponent.h"
#include "engine/renderer/ColorGradingPass.h"
#include "engine/renderer/IBLProcessor.h"
#include "engine/renderer/PostProcessPipeline.h"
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

// A finish with maps drawn in code (app/Surfaces.h): its colour map in this colour, and the relief
// and roughness maps every colour of the finish shares.
std::shared_ptr<se::TextureMaterial> RenderWorld::Finish(Surface surface, const glm::vec3& color, const glm::vec3& emissive) {
    Relief&        relief = relief_[static_cast<int>(surface)];
    const uint64_t key    = (static_cast<uint64_t>(static_cast<int>(surface) + 1) << 56) | (static_cast<uint64_t>(Encode(color.r)) << 40) | (static_cast<uint64_t>(Encode(color.g)) << 32) |
                            (static_cast<uint64_t>(Encode(color.b)) << 24);
    auto           it     = textures_.find(key);
    if (it == textures_.end() || !relief.normal) {
        const SurfaceMaps maps = MakeSurface(surface, color, !relief.normal);
        const uint32_t    n    = static_cast<uint32_t>(maps.size);
        if (!relief.normal && !maps.normal.empty()) {
            relief.normal = se::Texture::CreateFromMemory(maps.normal.data(), n, n, 4, "loco_relief");
            relief.rough  = se::Texture::CreateFromMemory(maps.rough.data(), n, n, 4, "loco_roughness");
        }
        if (it == textures_.end()) it = textures_.emplace(key, se::Texture::CreateFromMemory(maps.albedo.data(), n, n, 4, "loco_finish")).first;
    }
    auto tm             = std::make_shared<se::TextureMaterial>();
    tm->Albedo          = it->second;
    tm->Normal          = relief.normal;
    tm->Roughness       = relief.rough;
    tm->BaseColor       = glm::vec4(color, 1.0f);
    tm->MetallicFactor  = 0.0f;
    tm->RoughnessFactor = 1.0f;  // the map holds the roughness itself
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

std::shared_ptr<se::TextureMaterial> RenderWorld::WeaponMaterial(WeaponMat mat) {
    if (weaponMaterials_.empty()) {
        struct Finish {
            glm::vec3 color;
            float     metallic, roughness;
            glm::vec3 emissive;
        };
        const Finish finishes[] = {
            {{0.055f, 0.058f, 0.062f}, 0.85f, 0.38f, {0, 0, 0}},  // Steel
            {{0.035f, 0.036f, 0.038f}, 0.00f, 0.62f, {0, 0, 0}},  // Polymer
            {{0.30f, 0.155f, 0.07f}, 0.00f, 0.50f, {0, 0, 0}},    // Wood
            {{0.62f, 0.63f, 0.65f}, 0.95f, 0.25f, {0, 0, 0}},     // Bright
            {{0.50f, 0.41f, 0.27f}, 0.00f, 0.70f, {0, 0, 0}},     // Tan
            {{0.04f, 0.07f, 0.11f}, 0.30f, 0.05f, {0.0f, 0.012f, 0.03f}},  // Glass
            {{0.80f, 0.58f, 0.24f}, 0.95f, 0.30f, {0, 0, 0}},     // Brass
            {{0.025f, 0.025f, 0.025f}, 0.00f, 0.90f, {0, 0, 0}},  // Rubber
            {{0.005f, 0.005f, 0.005f}, 0.00f, 1.00f, {0, 0, 0}},  // Bore
            {{0.55f, 0.06f, 0.05f}, 0.00f, 0.45f, {0, 0, 0}},     // ShellRed
        };
        for (const Finish& f : finishes) weaponMaterials_.push_back(Material(f.color, f.metallic, f.roughness, 0.0f, 0.0f, f.emissive));
    }
    return weaponMaterials_[std::min(static_cast<size_t>(mat), weaponMaterials_.size() - 1)];
}

const std::vector<RenderWorld::WeaponMesh>& RenderWorld::WeaponMeshes(WeaponModel model) {
    if (weaponMeshes_.empty()) weaponMeshes_.resize(static_cast<size_t>(WeaponModel::Count));
    auto& out = weaponMeshes_[static_cast<size_t>(model)];
    if (!out.empty()) return out;
    // The Blender bake when it was made from these shapes; else the shapes as they are, no holes.
    const WeaponBake bake = WeaponBakes::Load(model);
    if (bake.status == WeaponBake::Fresh) {
        for (const WeaponBakeChunk& c : bake.chunks) {
            MeshBuilder mb;
            mb.Append(c.vertices.data(), c.vertices.size() / 6, c.indices.data(), c.indices.size());
            if (!mb.Empty()) out.push_back({c.piece, c.mat, mb.Build()});
        }
        SE_LOG_INFO("[weapons] {}: Blender bake, {} triangles", Weapons::Id(model), bake.Triangles());
        return out;
    }
    SE_LOG_WARN("[weapons] {}: bake {} ({}), drawing the code mesh; run scripts\\bake-weapons.ps1", Weapons::Id(model), WeaponBakes::StatusName(bake.status), WeaponBakes::Path(model));
    const WeaponLook& look = Weapons::Look(model);
    for (int piece = 0; piece < static_cast<int>(WeaponPiece::Count); ++piece) {
        for (int mat = 0; mat < static_cast<int>(WeaponMat::Count); ++mat) {
            MeshBuilder mb;
            for (const WeaponShape& s : look.shapes) {
                if (s.cut || static_cast<int>(s.piece) != piece || static_cast<int>(s.mat) != mat) continue;
                if (s.kind == WeaponShape::Block) mb.Extrude(s.outline, s.x, s.halfWidth, s.chamfer);
                else mb.TubeZ(s.axis.x, s.axis.y, s.z0, s.z1, s.r0, s.r1, s.segments, s.chamfer);
            }
            if (!mb.Empty()) out.push_back({static_cast<WeaponPiece>(piece), static_cast<WeaponMat>(mat), mb.Build()});
        }
    }
    return out;
}

std::shared_ptr<se::VertexArray> RenderWorld::PropMesh(const PropDef& def) {
    MeshBuilder mb;
    if (def.name == "ram") {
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
    // Boxes of one look (colour, surface, glow, shadow) are drawn as one mesh: the interiors are
    // made of many small parts (slats, ribs, shelves), and one draw call each made the frame slow.
    struct Group {
        MeshBuilder mesh;
        LevelBox    look;
        bool        shadows = true;
    };
    std::map<std::string, Group> groups;
    for (const auto& box : sim.GetLevel().boxes) {
        if (!box.visible) continue;  // glass and other colliders that are not drawn
        const bool shadows = (box.collide || box.shade) && !box.walkway && glm::length(box.glow) <= 0.0f;
        char       key[160];
        std::snprintf(key, sizeof key, "%d|%d|%d|%.3f,%.3f,%.3f|%.3f,%.3f,%.3f", static_cast<int>(box.surface), box.walkway ? 1 : 0, shadows ? 1 : 0, box.color.r, box.color.g,
                      box.color.b, box.glow.r, box.glow.g, box.glow.b);
        Group& g = groups[key];
        g.look    = box;
        g.shadows = shadows;
        const size_t from = g.mesh.VertexCount();
        const float uv = SurfaceUvPerMetre(box.surface);  // the pattern keeps its real size whatever the box's
        switch (box.shape) {
            case BoxShape::Cylinder: g.mesh.Cylinder(glm::vec3(0.0f), box.half.x, box.half.y, box.half.x > 0.2f ? 40 : 24, box.surface >= Surface::Stone ? uv : 0.0f); break;
            case BoxShape::Sphere: g.mesh.Sphere(glm::vec3(0.0f), box.half.x, 28, 16); break;
            default: g.mesh.Box(glm::vec3(0.0f), box.half, uv, box.bevel); break;
        }
        g.mesh.Transform({box.center, box.rot}, from);
    }
    int i = 0;
    for (auto& [key, g] : groups) {
        const LevelBox& box  = g.look;
        float           line = 0.0f, checker = 0.0f, metallic = 0.0f, roughness = 0.75f;
        switch (box.surface) {
            case Surface::Floor: line = 0.22f, checker = 0.07f, roughness = 0.82f; break;
            case Surface::Concrete: line = 0.14f, checker = 0.04f, roughness = 0.78f; break;
            case Surface::Paint: roughness = 0.55f; break;
            case Surface::Metal: metallic = 0.85f, roughness = 0.38f; break;
            case Surface::Wood: line = 0.10f, roughness = 0.65f; break;
            case Surface::Rubber: roughness = 0.9f; break;
            case Surface::Water: roughness = 0.08f; break;
            default: break;  // the finishes with maps of their own (Finish, below)
        }
        glm::vec3  color = box.walkway ? glm::vec3(0.1f, 0.8f, 0.9f) : box.color;
        auto       look  = box.surface >= Surface::Stone && !box.walkway ? Finish(box.surface, color, box.glow) : Material(color, metallic, roughness, line, checker, box.glow);
        se::Entity e     = Spawn("level_" + std::to_string(i++), g.mesh.Build(), look, g.shadows);
        if (box.walkway) {
            e.GetComponent<se::MeshRenderComponent>().IsVisible = settings.showWalkways;
            walkwayEntities_.push_back(e);
        } else {
            levelEntities_.push_back(e);
        }
    }
    // Fixtures: each moving part its own mesh, placed every frame.
    fixtureEntities_.clear();
    for (const LevelFixture& fx : sim.GetLevel().fixtures) {
        std::vector<se::Entity> parts;
        for (const FixturePart& part : fx.parts) {
            MeshBuilder mesh;
            mesh.Box(glm::vec3(0.0f), part.half, SurfaceUvPerMetre(part.surface), part.bevel);
            auto look = part.surface >= Surface::Stone ? Finish(part.surface, part.color, part.glow)
                                                       : Material(part.color, part.surface == Surface::Metal ? 0.85f : 0.0f, part.surface == Surface::Metal ? 0.38f : 0.55f, 0.0f, 0.0f, part.glow);
            parts.push_back(Spawn("fixture_" + fx.name + "_" + std::to_string(parts.size()), mesh.Build(), look, glm::length(part.glow) <= 0.0f));
        }
        fixtureEntities_.push_back(parts);
    }
    SE_LOG_INFO("[loco] level: {} boxes drawn as {} meshes", sim.GetLevel().boxes.size(), groups.size());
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
    dayIbl_       = std::make_shared<se::IBLData>(ibl);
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
    renderer.SetExposure(zoneExposure_ > 0.0f ? zoneExposure_ : night_ ? settings.nightExposure : settings.exposure);
    renderer.SetSSGIEnabled(settings.ssgi);
    if (dayIbl_) {
        // The shaders also add light from the sky's first SH term and colour that the intensity
        // does not scale (a fill for deep shadows, a rim): at night those go down with it.
        se::IBLData ibl = *dayIbl_;
        ibl.Intensity   = settings.iblIntensity * zoneAmbient_;
        // Only light that is there: none of the shaders' fills (a floor under the ambient, an
        // all-round ambient, a rim light), and a shadow is a shadow.
        ibl.AmbientFloorCut = settings.fills ? 0.0f : 1.0f;
        ibl.SkyOpen         = zoneOpenSky_ ? 1.0f : 0.0f;
        if (night_) {
            const float k = settings.nightIbl / std::max(settings.iblIntensity, 1e-3f);
            for (auto& sh : ibl.SphericalHarmonics) sh *= k;
            ibl.SkyColor *= k;
            ibl.GroundColor *= k;
            ibl.Intensity       = settings.nightIbl;
            ibl.SkyIntensity    = settings.nightSky;
            ibl.AmbientFloorCut = 1.0f;
        }
        renderer.SetEnvironmentLighting(ibl);
    }
    renderer.SetShadowStrength(settings.shadowStrength);
    if (auto* post = renderer.GetPostProcessPipeline()) {
        if (auto* grade = post->GetPass<se::ColorGradingPass>()) {
            grade->NightVision()     = nightVision_ ? 1.0f : 0.0f;
            grade->NightVisionGain() = settings.nightVisionGain;
        }
    }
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
    light.Color       = night_ ? settings.moonColor : settings.sunColor;
    light.Intensity   = night_ ? settings.moonIntensity : settings.sunIntensity;
    light.CastShadows = settings.shadows;
    for (auto& e : walkwayEntities_) {
        if (e.IsValid()) e.GetComponent<se::MeshRenderComponent>().IsVisible = settings.showWalkways;
    }
}

void RenderWorld::BakeLight(Simulation& sim) {
    const Level& level = sim.GetLevel();
    probes_.assign(level.zones.size(), ProbeVolume{});
    char*  off = nullptr;
    size_t len = 0;
    if (_dupenv_s(&off, &len, "LOCO_BAKE") == 0 && off) {  // LOCO_BAKE=0: no baked light (to compare with and without)
        const bool skip = off[0] == '0';
        std::free(off);
        if (skip) return;
    }
    // The way to the sun, as the engine takes it from the light's transform.
    const glm::vec3 toSun = sun_.GetComponent<se::TransformComponent>().GetForward();
    for (size_t i = 0; i < level.zones.size(); ++i) {
        const LevelZone& z = level.zones[i];
        if (z.probeSpacing.x <= 0.0f || z.probeSpacing.y <= 0.0f || z.probeSpacing.z <= 0.0f) continue;
        BakeSun sun;
        sun.toSun     = toSun;
        sun.color     = z.night ? settings.moonColor : settings.sunColor;
        sun.intensity = z.night ? settings.moonIntensity : settings.sunIntensity;
        BakeSky sky;  // the colours the skybox draws for an open sky (se::IBLData's own)
        sky.scale = z.skyLight;
        BakeOptions options;
        options.spacing = z.probeSpacing;
        options.rays    = z.probeSpacing.x > 1.0f ? 64 : 128;
        probes_[i]      = BakeProbes(level, z.probeMin, z.probeMax, sun, sky, options);
        const ProbeVolume& v = probes_[i];
        SE_LOG_INFO("[loco] light probes '{}': {} x {} x {}, {} in the open, {} buried, {}k rays in {:.3f} s", z.name, v.nx, v.ny, v.nz, v.open, v.buried, v.rays / 1000, v.seconds);
        std::printf("## bake %s: %dx%dx%d probes, %d open, %d buried, %zuk rays, %.3f s, sky ref %.3f\n", z.name.c_str(), v.nx, v.ny, v.nz, v.open, v.buried, v.rays / 1000, v.seconds,
                    v.skyRef);
    }
    std::fflush(stdout);
}

bool RenderWorld::Init(se::Scene& scene, Simulation& sim) {
    scene_    = &scene;
    material_ = se::MaterialManager::GetDefaultMaterial();
    BuildLevel(sim);
    SetupLighting();
    BakeLight(sim);
    Rebuild(sim);
    return true;
}

void RenderWorld::RebuildProps(Simulation& sim) {
    for (auto& v : props_) {
        for (auto& piece : v.pieces) {
            if (piece.entity.IsValid()) scene_->DestroyEntity(piece.entity);
        }
    }
    props_.clear();
    std::unordered_map<std::string, std::shared_ptr<se::VertexArray>> meshes;
    int i = 0;
    for (const auto& p : sim.Props()) {
        PropVisual      v;
        v.name                 = p.def.name;
        const std::string name = "prop_" + p.def.name + "_" + std::to_string(i++);
        if (p.def.carry == CarryKind::Weapon && p.def.weapon.model != WeaponModel::None) {
            for (const WeaponMesh& wm : WeaponMeshes(p.def.weapon.model)) v.pieces.push_back({Spawn(name, wm.mesh, WeaponMaterial(wm.mat)), wm.piece});
        } else {
            auto& mesh = meshes[p.def.name];
            if (!mesh) mesh = PropMesh(p.def);
            bool grid = p.def.carry == CarryKind::None || p.def.carry == CarryKind::TwoHand;
            v.pieces.push_back({Spawn(name, mesh, Material(p.def.color, p.def.metallic, p.def.roughness, grid ? 0.25f : 0.0f)), WeaponPiece::Body});
        }
        props_.push_back(std::move(v));
    }
}

void RenderWorld::Rebuild(Simulation& sim) {
    for (auto& c : characters_) {
        if (c.entity.IsValid()) scene_->DestroyEntity(c.entity);
    }
    characters_.clear();
    RebuildProps(sim);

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
    props_.clear();
    debris_.clear();
    weaponMeshes_.clear();
    weaponMaterials_.clear();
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

void RenderWorld::SyncDebris(Simulation& sim) {
    const auto& list = sim.DebrisList();
    // Gone from the simulation: gone from the scene.
    for (size_t i = 0; i < debris_.size();) {
        bool alive = false;
        for (const auto& d : list) alive = alive || d.serial == debris_[i].serial;
        if (alive) {
            ++i;
            continue;
        }
        for (auto& e : debris_[i].entities) {
            if (e.IsValid()) scene_->DestroyEntity(e);
        }
        debris_.erase(debris_.begin() + static_cast<long>(i));
    }
    auto& phys = sim.Physics();
    for (const auto& d : list) {
        DebrisVisual* v = nullptr;
        for (auto& dv : debris_) v = dv.serial == d.serial ? &dv : v;
        if (!v) {
            debris_.push_back({d.serial, {}});
            v = &debris_.back();
            if (d.casing) {
                // A case along +z: brass, or a shell's red hull on a brass head.
                const bool shell = Weapons::Look(d.model).shell;
                const auto len   = d.half.z, r = d.half.x;
                MeshBuilder brass, hull;
                if (shell) {
                    brass.TubeZ(0.0f, 0.0f, -len, -len + 0.012f, r, r, 14, 0.0008f);
                    hull.TubeZ(0.0f, 0.0f, -len + 0.012f, len, r * 0.97f, r * 0.97f, 14, 0.0008f);
                    v->entities.push_back(Spawn("shell_hull", hull.Build(), WeaponMaterial(WeaponMat::ShellRed), false));
                } else {
                    brass.TubeZ(0.0f, 0.0f, -len, len, r, r * 0.92f, 12, 0.0006f);
                }
                v->entities.push_back(Spawn("case", brass.Build(), WeaponMaterial(WeaponMat::Brass), false));
            } else {
                for (const WeaponMesh& wm : WeaponMeshes(d.model)) {
                    if (wm.piece == WeaponPiece::Magazine) v->entities.push_back(Spawn("dropped_magazine", wm.mesh, WeaponMaterial(wm.mat)));
                }
            }
        }
        // The body is the magazine's box; the meshes are in the weapon's frame.
        const Xform body = phys.GetPose(d.body);
        const Xform pose = d.casing ? body : body * d.meshInBody;
        for (auto& e : v->entities) SetWorld(e, pose.ToMat4());
    }
}

void RenderWorld::SyncLights(Simulation& sim) {
    // Day or night by where the player stands; night vision comes on with the night and goes with it.
    const LevelZone* zone  = sim.GetLevel().ZoneAt(sim.Player().Position());
    const bool       night = zone && zone->night;
    if (night != night_ || !nightKnown_) {
        if (nightKnown_ || night) nightVision_ = night;
        night_      = night;
        nightKnown_ = true;
    }
    int zoneIndex = -1;
    for (size_t i = 0; i < sim.GetLevel().zones.size(); ++i) {
        if (&sim.GetLevel().zones[i] == zone) zoneIndex = static_cast<int>(i);
    }
    zoneOpenSky_  = zone && zone->openSky;
    zoneAmbient_  = zone ? zone->ambient : 1.0f;
    zoneExposure_ = zone ? zone->exposure : 0.0f;
    zoneHaze_     = zone ? zone->haze : 0.0f;
    if (zoneIndex != probeZone_) {
        probeZone_ = zoneIndex;
        auto& sceneRenderer = se::Application::Get().GetRenderer().GetSceneRenderer();
        if (zoneIndex >= 0 && static_cast<size_t>(zoneIndex) < probes_.size() && !probes_[static_cast<size_t>(zoneIndex)].Empty()) {
            const ProbeVolume&                  v = probes_[static_cast<size_t>(zoneIndex)];
            se::SceneRenderer::LightProbeVolume out;
            out.Min    = v.min;
            out.Max    = v.max;
            out.CountX = v.nx, out.CountY = v.ny, out.CountZ = v.nz;
            out.NormalOffset = 0.3f;
            out.SkyRef       = v.skyRef;
            out.Red = v.r, out.Green = v.g, out.Blue = v.b;
            sceneRenderer.SetLightProbes(out);
        } else {
            sceneRenderer.ClearLightProbes();
        }
    }
    if (const int look = (zoneIndex + 1) * 4 + (night_ ? 2 : 0) + (nightVision_ ? 1 : 0); look != appliedLook_) {
        appliedLook_ = look;
        ApplySettings();
    }

    // The lamps nearest the camera (the shaders take 32), the goggles' infrared lamp first.
    auto& renderer = se::Application::Get().GetRenderer().GetSceneRenderer();
    std::vector<se::SceneRenderer::PointLightData> lights;
    if (nightVision_ && settings.irLamp > 0.0f) {
        se::SceneRenderer::PointLightData ir;
        ir.Position  = sim.Player().Position() + glm::vec3(0.0f, 1.75f, 0.0f);
        ir.Range     = 12.0f;
        ir.Color     = glm::vec3(1.0f);
        ir.Intensity = settings.irLamp;
        lights.push_back(ir);
    }
    const glm::vec3                                    eye = sim.Camera().Position();
    std::vector<std::pair<float, const LevelLight*>>   nearby;
    for (const auto& l : sim.GetLevel().lights) {
        const float d = glm::length(l.pos - eye) - l.range;
        if (d < 40.0f) nearby.emplace_back(d, &l);
    }
    std::sort(nearby.begin(), nearby.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& [d, l] : nearby) {
        if (static_cast<int>(lights.size()) >= se::SceneRenderer::kMaxPointLights) break;
        se::SceneRenderer::PointLightData p;
        p.Position  = l->pos;
        p.Range     = l->range;
        p.Color     = l->color;
        p.Intensity = l->intensity;
        if (l->cone > 0.0f) {
            p.Direction = l->dir;
            p.ConeCos   = std::cos(Radians(l->cone));
        }
        p.Volumetric = l->haze;
        lights.push_back(p);
    }
    renderer.SetPointLights(lights);
    lampsLit_ = static_cast<int>(lights.size());
    // Night vision, every frame: the post-process passes do not exist yet when the first frame's
    // settings are applied.
    if (auto* post = renderer.GetPostProcessPipeline()) {
        if (auto* grade = post->GetPass<se::ColorGradingPass>()) {
            grade->NightVision()     = nightVision_ ? 1.0f : 0.0f;
            grade->NightVisionGain() = settings.nightVisionGain;
        }
    }
    // The air of the place: what it scatters of the sun and the lamps (mist round a street lamp).
    renderer.SetVolumetric(settings.volumetric ? zoneHaze_ : 0.0f, night_ ? glm::vec3(0.002f, 0.003f, 0.005f) : glm::vec3(0.35f, 0.42f, 0.55f));
}

void RenderWorld::Sync(Simulation& sim) {
    SyncArrow();
    SyncLights(sim);
    for (size_t f = 0; f < fixtureEntities_.size() && f < sim.Fixtures().size(); ++f) {
        for (size_t p = 0; p < fixtureEntities_[f].size(); ++p) SetWorld(fixtureEntities_[f][p], sim.FixturePartPose(static_cast<int>(f), static_cast<int>(p)).ToMat4());
    }
    if (characters_.size() != sim.Characters().size()) Rebuild(sim);
    bool propsChanged = props_.size() != sim.Props().size();
    for (size_t i = 0; i < props_.size() && !propsChanged; ++i) propsChanged = props_[i].name != sim.Props()[i].def.name;
    if (propsChanged) RebuildProps(sim);
    SyncDebris(sim);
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
    for (size_t i = 0; i < props_.size() && i < sim.Props().size(); ++i) {
        const Prop&      p    = sim.Props()[i];
        const glm::mat4  base = phys.GetPose(p.body).ToMat4();
        const WeaponLook* look = p.def.carry == CarryKind::Weapon && p.def.weapon.model != WeaponModel::None ? &Weapons::Look(p.def.weapon.model) : nullptr;
        for (auto& piece : props_[i].pieces) {
            glm::mat4 m       = base;
            bool      visible = true;
            if (look) {
                const WeaponAnim& a = p.anim;
                switch (piece.piece) {
                    case WeaponPiece::Slide: m = base * glm::translate(glm::mat4(1.0f), {0.0f, 0.0f, -look->slideTravel * a.slide}); break;
                    case WeaponPiece::Charger: m = base * glm::translate(glm::mat4(1.0f), {0.0f, 0.0f, -look->chargerTravel * a.charger}); break;
                    case WeaponPiece::Trigger: m = base * glm::translate(glm::mat4(1.0f), {0.0f, 0.0f, -0.0035f * a.trigger}); break;
                    case WeaponPiece::Magazine:
                        if (a.magInHand) m = a.magWorld.ToMat4();
                        else visible = a.magInWeapon;
                        break;
                    default: break;
                }
            }
            SetWorld(piece.entity, m);
            if (piece.entity.IsValid()) piece.entity.GetComponent<se::MeshRenderComponent>().IsVisible = visible;
        }
    }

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
