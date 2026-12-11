// TextureMaterial is the per-object PBR path the engine's RenderSystem consumes for meshes built in code.
#pragma warning(disable : 4996)

#include "engine/renderer/MeshLod.h"
#include "app/RenderWorld.h"

#include <algorithm>
#include <chrono>
#include <future>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <thread>

#include <gtx/matrix_decompose.hpp>

#include <cstdlib>

#include "app/IslandsRender.h"
#include "app/NatureRender.h"
#include "app/WaterRender.h"
#include "app/MeshBuilder.h"
#include "app/Surfaces.h"
#include "world/Islands.h"
#include "world/Nature.h"
#include "world/BagWear.h"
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
#include "engine/renderer/AtmosphereModel.h"
#include "engine/renderer/IBLProcessor.h"
#include "engine/renderer/PostProcessPipeline.h"
#include "engine/renderer/TonemappingPass.h"
#include "engine/renderer/VolumetricPass.h"
#include "engine/renderer/AutoClusters.h"
#include "engine/renderer/Buffer.h"
#include "engine/renderer/Material.h"
#include "engine/renderer/VertexArray.h"
#include "engine/renderer/SceneRenderer.h"
#include "engine/renderer/Texture.h"
#include "engine/renderer/TextureMaterial.h"
#include "engine/resources/MaterialManager.h"

// (The engine's image reader, for the sky's picture as numbers.)
extern "C" {
float* stbi_loadf(char const* filename, int* x, int* y, int* channels_in_file, int desired_channels);
void   stbi_image_free(void* retval_from_stbi_load);
void   stbi_set_flip_vertically_on_load(int flag_true_if_should_flip);
}

namespace loco {

namespace {
// --- The bake, kept on disk ------------------------------------------------------------------
// Baking takes seconds and its answer only changes when the level, the sun or the program does:
// it is written under cache\ (beside the program) and read back the next time. The file's name
// carries a number worked out from everything the bake reads and from the program's own date.
uint64_t Mix(uint64_t h, const void* data, size_t size) {
    const auto* bytes = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < size; ++i) h = (h ^ bytes[i]) * 1099511628211ULL;
    return h;
}
template <typename T>
uint64_t Mix(uint64_t h, const T& value) {
    return Mix(h, &value, sizeof value);
}
// Lightmap texels split k x k round detail (a shadow's edge, a thing standing on the face): a
// quarter of the texel there for about half again the time (docs/lab_pbr.md). Draft: none.
// LOCO_LIGHTMAP_REFINE=k: that, at every quality (1: none, to compare).
int LightmapRefine(int quality) {
    if (const char* v = std::getenv("LOCO_LIGHTMAP_REFINE"); v && v[0]) return std::clamp(std::atoi(v), 1, 8);
    return quality <= 0 ? 1 : 4;
}
uint64_t BakeKey(const Level& level, const glm::vec3& toSun, const RenderSettings& s) {
    uint64_t h = 1469598103934665603ULL;
    for (const LevelBox& b : level.boxes) {
        h = Mix(h, b.center), h = Mix(h, b.half), h = Mix(h, b.rot), h = Mix(h, b.color), h = Mix(h, b.glow);
        const int flags = (b.visible ? 1 : 0) | (b.walkway ? 2 : 0) | (b.collide ? 4 : 0) | (static_cast<int>(b.shape) << 4) | (static_cast<int>(b.surface) << 8);
        h = Mix(h, flags);
        if (b.porosity > 0.0f) h = Mix(h, b.porosity);
    }
    // The ground from height maps (one height in 61 is enough to tell one ground from another).
    for (const LevelHeightfield& f : level.fields) {
        h = Mix(h, f.corner), h = Mix(h, f.columns), h = Mix(h, f.rows), h = Mix(h, f.spacing);
        h = Mix(h, f.look.data(), f.look.size());
        if (f.heights)
            for (size_t i = 0; i < f.heights->size(); i += 61) h = Mix(h, (*f.heights)[i]);
    }
    for (const LevelLight& l : level.lights) h = Mix(h, l.pos), h = Mix(h, l.color), h = Mix(h, l.intensity), h = Mix(h, l.range), h = Mix(h, l.dir), h = Mix(h, l.cone);
    for (const LevelZone& z : level.zones) {
        h = Mix(h, z.probeMin), h = Mix(h, z.probeMax), h = Mix(h, z.probeSpacing), h = Mix(h, z.lightTexel), h = Mix(h, z.skyLight), h = Mix(h, z.sun);
        h = Mix(h, z.skyZenith), h = Mix(h, z.skyHorizon), h = Mix(h, z.skyBelow);
        const int physical = z.skyPhysical ? 1 : 0;
        h = Mix(h, physical);
        const int night = z.night ? 1 : 0;
        h = Mix(h, night);
        for (const LevelReflection& r : z.reflections) h = Mix(h, r.min), h = Mix(h, r.max), h = Mix(h, r.pos);
        for (const LevelOpening& o : z.openings) h = Mix(h, o.min), h = Mix(h, o.max);
    }
    h = Mix(h, toSun), h = Mix(h, s.sunColor), h = Mix(h, s.sunIntensity), h = Mix(h, s.moonColor), h = Mix(h, s.moonIntensity);
    // The world volumes are lit by the game's own sky at its own strength.
    h = Mix(h, s.iblIntensity);
    for (const LevelZone& z : level.zones) h = Mix(h, z.ambient), h = Mix(h, z.min), h = Mix(h, z.max);
    // The bake's own version (LightBake.h), not the program's date: the light is baked once and the
    // file is used again by every build, until the level, the sun or the bake's code changes.
    h = Mix(h, kBakeVersion);
    h = Mix(h, s.bakeQuality);
    h = Mix(h, LightmapRefine(s.bakeQuality));
    return h;
}
template <typename T>
void Put(std::FILE* f, const T& value) {
    std::fwrite(&value, sizeof value, 1, f);
}
template <typename T>
void PutAll(std::FILE* f, const std::vector<T>& values) {
    const uint64_t n = values.size();
    Put(f, n);
    if (n) std::fwrite(values.data(), sizeof(T), n, f);
}
template <typename T>
bool Get(std::FILE* f, T& value) {
    return std::fread(&value, sizeof value, 1, f) == 1;
}
template <typename T>
bool GetAll(std::FILE* f, std::vector<T>& values) {
    uint64_t n = 0;
    if (!Get(f, n) || n > (1ULL << 28)) return false;
    values.resize(n);
    return n == 0 || std::fread(values.data(), sizeof(T), n, f) == n;
}
bool SaveBake(const std::filesystem::path& file, const std::vector<ProbeVolume>& probes, const Lightmap& lm) {
    std::error_code ec;
    std::filesystem::create_directories(file.parent_path(), ec);
    // (Every bake is kept, each under its own key: one quality's file is not thrown away when
    // another is made. It used to keep the last only, and a draft made to look at a change took
    // the ultra that had cost a minute and a half with it.)
    std::FILE* f = nullptr;
    if (fopen_s(&f, file.string().c_str(), "wb") != 0 || !f) return false;
    const uint64_t count = probes.size();
    Put(f, count);
    for (const ProbeVolume& v : probes) {
        Put(f, v.min), Put(f, v.max), Put(f, v.nx), Put(f, v.ny), Put(f, v.nz), Put(f, v.skyRef), Put(f, v.reachTile), Put(f, v.reachMax), Put(f, v.open), Put(f, v.buried);
        PutAll(f, v.r), PutAll(f, v.g), PutAll(f, v.b), PutAll(f, v.reach);
        PutAll(f, v.sky), Put(f, v.skyOpen);
        Put(f, v.brickSide), PutAll(f, v.cells), PutAll(f, v.brickCell);
    }
    Put(f, lm.width), Put(f, lm.height), Put(f, lm.texels), Put(f, lm.unseen);
    PutAll(f, lm.rgb), PutAll(f, lm.charts);
    const bool ok = std::ferror(f) == 0;
    std::fclose(f);
    return ok;
}
// The rooms' pictures of themselves (what their reflections are made from), kept beside the bake:
// how many, then each one's floats.
bool SaveRooms(const std::filesystem::path& file, const std::vector<std::vector<float>>& rooms) {
    std::FILE* f = nullptr;
    if (fopen_s(&f, file.string().c_str(), "wb") != 0 || !f) return false;
    const uint64_t count = rooms.size();
    Put(f, count);
    for (const auto& r : rooms) PutAll(f, r);
    const bool ok = std::ferror(f) == 0;
    std::fclose(f);
    return ok;
}
bool LoadRooms(const std::filesystem::path& file, size_t expected, size_t floatsEach, std::vector<std::vector<float>>& rooms) {
    std::FILE* f = nullptr;
    if (fopen_s(&f, file.string().c_str(), "rb") != 0 || !f) return false;
    uint64_t count = 0;
    bool     ok    = Get(f, count) && count == expected;
    rooms.assign(ok ? static_cast<size_t>(count) : 0, {});
    for (size_t i = 0; ok && i < rooms.size(); ++i) ok = GetAll(f, rooms[i]) && rooms[i].size() == floatsEach;
    std::fclose(f);
    if (!ok) rooms.clear();
    return ok;
}
bool LoadBake(const std::filesystem::path& file, size_t zones, std::vector<ProbeVolume>& probes, Lightmap& lm) {
    std::FILE* f = nullptr;
    if (fopen_s(&f, file.string().c_str(), "rb") != 0 || !f) return false;
    uint64_t count = 0;
    bool     ok    = Get(f, count) && count == zones;
    std::vector<ProbeVolume> read(ok ? zones : 0);
    for (ProbeVolume& v : read) {
        ok = ok && Get(f, v.min) && Get(f, v.max) && Get(f, v.nx) && Get(f, v.ny) && Get(f, v.nz) && Get(f, v.skyRef) && Get(f, v.reachTile) && Get(f, v.reachMax) && Get(f, v.open) && Get(f, v.buried);
        ok = ok && GetAll(f, v.r) && GetAll(f, v.g) && GetAll(f, v.b) && GetAll(f, v.reach);
        ok = ok && GetAll(f, v.sky) && Get(f, v.skyOpen);
        ok = ok && Get(f, v.brickSide) && GetAll(f, v.cells) && GetAll(f, v.brickCell);
        ok = ok && (v.cells.empty() || v.cells.size() == static_cast<size_t>(std::max(v.nx - 1, 0)) * static_cast<size_t>(std::max(v.ny - 1, 0)) * static_cast<size_t>(std::max(v.nz - 1, 0)));
        ok = ok && v.r.size() == v.Total() * 4 && v.g.size() == v.r.size() && v.b.size() == v.r.size() && (v.sky.empty() || v.sky.size() == v.r.size());
        ok = ok && (v.reach.empty() || v.reach.size() == v.Total() * static_cast<size_t>(v.reachTile * v.reachTile) * 2);
    }
    Lightmap map;
    ok = ok && Get(f, map.width) && Get(f, map.height) && Get(f, map.texels) && Get(f, map.unseen) && GetAll(f, map.rgb) && GetAll(f, map.charts);
    ok = ok && map.rgb.size() == static_cast<size_t>(std::max(map.width, 0)) * static_cast<size_t>(std::max(map.height, 0)) * 3;
    std::fclose(f);
    if (!ok) return false;
    probes = std::move(read);
    lm     = std::move(map);
    return true;
}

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

// The way to the level's own sun (noon's, with the day's clock on), worked out as the engine
// turns its light from the angles (TransformComponent::GetForward): what the bake is made under
// and kept by, whatever the hour.
glm::vec3 ReferenceToSun(const RenderSettings& s) {
    return glm::rotate(glm::quat(glm::radians(s.sunAngles)), glm::vec3(0.0f, 0.0f, -1.0f));
}

float EnvFloat(const char* name, float fallback) {
    const char* v = std::getenv(name);
    return v && v[0] ? static_cast<float>(std::atof(v)) : fallback;
}

// The baked light itself, worked out (no drawing: it runs on any thread): the probes of each zone
// that asks for them, then the light on the surfaces. How finely is RenderSettings::bakeQuality.
void ComputeBake(const Level& level, const glm::vec3& toSun, const RenderSettings& settings, std::vector<ProbeVolume>& probes, Lightmap& lightmap) {
    const int   quality       = std::clamp(settings.bakeQuality, 0, 3);
    const float kProbeRays[4] = {0.5f, 1.0f, 2.0f, 4.0f}, kTexel[4] = {1.5f, 1.0f, 1.0f, 0.75f};
    const int   kMapRays[4]   = {16, 48, 160, 512};
    probes.assign(level.zones.size(), ProbeVolume{});
    std::vector<BakeSky> zoneSky;
    for (const LevelZone& z : level.zones) zoneSky.push_back(SkyOfZone(z, toSun, z.skyLight));
    const auto sunOf = [&](const LevelZone& z) {
        BakeSun sun;
        sun.toSun     = toSun;
        sun.color     = z.night ? settings.moonColor : settings.sunColor;
        sun.intensity = (z.night ? settings.moonIntensity : settings.sunIntensity) * z.sun;
        return sun;
    };
    for (size_t i = 0; i < level.zones.size(); ++i) {
        const LevelZone& z = level.zones[i];
        if (z.probeSpacing.x <= 0.0f || z.probeSpacing.y <= 0.0f || z.probeSpacing.z <= 0.0f) continue;
        BakeOptions options;
        options.spacing = z.probeSpacing;
        options.rays    = std::max(8, static_cast<int>(static_cast<float>(z.probeSpacing.x > 1.0f ? 64 : 128) * kProbeRays[quality]));
        probes[i]       = BakeProbes(level, z.probeMin, z.probeMax, sunOf(z), zoneSky[i], options);
        const ProbeVolume& v = probes[i];
        std::printf("## bake %s: %dx%dx%d probes, %d open, %d buried, %zuk rays, %.3f s, sky ref %.3f\n", z.name.c_str(), v.nx, v.ny, v.nz, v.open, v.buried, v.rays / 1000, v.seconds,
                    v.skyRef);
    }
    // The open places: a coarse world volume over each zone that has no probes of its own and over
    // all that lies outside the zones (the last of `probes`): how much of the sky each point sees
    // and the light the ground and the walls round it send, under the game's own sky.
    probes.emplace_back();
    {
        const std::vector<WorldPlace> worlds = WorldPlaces(level);
        BakeSky                       daySky;
        bool                          dayRead = false;
        const int                     kWorldRays[4] = {32, 64, 128, 256};
        for (const WorldPlace& place : worlds) {
            const LevelZone* z = place.zone >= 0 ? &level.zones[static_cast<size_t>(place.zone)] : nullptr;
            if (!(z && z->openSky && !z->night) && !dayRead) daySky = PanoramaSky(kSkyHdr, 1.0f), dayRead = true;
            BakeSun sun;
            sun.toSun     = toSun;
            sun.color     = settings.sunColor;
            sun.intensity = settings.sunIntensity * (z ? z->sun : 1.0f);
            BakeOptions options;
            options.spacing   = place.spacing;
            options.rays      = kWorldRays[quality];
            options.bounces   = 3;
            const size_t slot = place.zone >= 0 ? static_cast<size_t>(place.zone) : level.zones.size();
            probes[slot]      = BakeWorldProbes(level, place.lo, place.hi, sun, WorldSkyOf(level, place.zone, toSun, settings.iblIntensity, daySky), options);
            const ProbeVolume& v = probes[slot];
            std::printf("## bake world %s: %dx%dx%d probes %.1f m apart + %zu bricks of %d^3 (of %zu tried, %zu wanted), %d open, %d buried, %zuk rays, %.3f s\n",
                        z ? z->name.c_str() : "outside", v.nx, v.ny, v.nz, place.spacing.x, v.Bricks(), v.brickSide, v.bricksTried, v.bricksWanted, v.open, v.buried, v.rays / 1000,
                        v.seconds);
        }
    }
    // Baked light on the surfaces themselves, in the places that ask for it.
    std::vector<LightmapPlace> places;
    for (size_t i = 0; i < level.zones.size(); ++i) {
        const LevelZone& z = level.zones[i];
        if (z.lightTexel <= 0.0f || probes[i].Empty() || probes[i].World()) continue;
        LightmapPlace place;
        place.lo = z.probeMin, place.hi = z.probeMax;
        place.texel  = z.lightTexel * kTexel[quality];
        place.refine = LightmapRefine(quality);
        place.sun    = sunOf(z);
        place.sky    = zoneSky[i];
        place.probes = &probes[i];
        for (const LevelReflection& r : z.reflections) place.rooms.push_back({r.min, r.max});
        places.push_back(place);
    }
    lightmap = BakeLightmap(level, places, kMapRays[quality]);
    std::fflush(stdout);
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
    tm->MetallicFactor  = SurfaceMetallic(surface);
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

std::shared_ptr<se::Texture> RenderWorld::WeaponTexture(const std::string& path) {
    if (path.empty()) return nullptr;
    auto it = weaponTextures_.find(path);
    if (it != weaponTextures_.end()) return it->second;
    std::shared_ptr<se::Texture> tex;
    if (std::filesystem::exists(path)) tex = se::Texture::Create(path);
    else SE_LOG_WARN("[weapons] no texture {}", path);
    return weaponTextures_.emplace(path, tex).first->second;
}

std::vector<RenderWorld::WeaponMesh> RenderWorld::BakedMeshes(const WeaponBake& bake, std::string (*texture)(const std::string&)) {
    std::vector<WeaponMesh>                           out;
    std::vector<std::shared_ptr<se::TextureMaterial>> looks;
    for (const WeaponBakeMaterial& m : bake.materials) {
        auto look             = std::make_shared<se::TextureMaterial>();
        look->Albedo          = WeaponTexture(texture(m.albedo));
        look->Normal          = WeaponTexture(texture(m.normal));
        look->Packed          = WeaponTexture(texture(m.arm));
        look->BaseColor       = m.color;
        look->MetallicFactor  = m.metallic;
        look->RoughnessFactor = m.roughness;
        look->AlphaCutoff     = m.cutoff;
        looks.push_back(look);
    }
    for (const WeaponBakeChunk& c : bake.chunks) {
        MeshBuilder mb;
        mb.AppendTextured(c.vertices.data(), c.vertices.size() / 8, c.indices.data(), c.indices.size());
        if (!mb.Empty()) out.push_back({c.piece, looks[static_cast<size_t>(c.material)], mb.Build()});
    }
    return out;
}

const std::vector<RenderWorld::WeaponMesh>& RenderWorld::PropModelMeshes(const std::string& model) {
    auto it = propModelMeshes_.find(model);
    if (it != propModelMeshes_.end()) return it->second;
    const WeaponBake& bake = PropBakes::Get(model);
    if (bake.status == WeaponBake::Fresh) {
        SE_LOG_INFO("[props] {}: {}, {} triangles, {} materials", model, bake.source, bake.Triangles(), bake.materials.size());
        return propModelMeshes_.emplace(model, BakedMeshes(bake, PropBakes::Texture)).first->second;
    }
    // (Drawn as its shape by the caller, plain to see as not what it should be.)
    SE_LOG_WARN("[props] {}: bake {} ({}): drawn as its shape; run scripts\\bake-props.ps1", model, WeaponBakes::StatusName(bake.status), PropBakes::Path(model));
    return propModelMeshes_.emplace(model, std::vector<WeaponMesh>{}).first->second;
}

const std::vector<RenderWorld::WeaponMesh>& RenderWorld::WeaponMeshes(WeaponModel model) {
    if (weaponMeshes_.empty()) weaponMeshes_.resize(static_cast<size_t>(WeaponModel::Count));
    auto& out = weaponMeshes_[static_cast<size_t>(model)];
    if (!out.empty()) return out;
    const WeaponBake& bake = WeaponBakes::Get(model);
    if (bake.status == WeaponBake::Fresh || bake.status == WeaponBake::Stale) {
        out = BakedMeshes(bake, WeaponBakes::Texture);
        SE_LOG_INFO("[weapons] {}: {} ({}), {} triangles, {} materials", Weapons::Id(model), bake.source, WeaponBakes::StatusName(bake.status), bake.Triangles(), bake.materials.size());
        return out;
    }
    // No model: a grey box where it would be, so that it is plain something is missing.
    SE_LOG_WARN("[weapons] {}: bake {} ({}): drawn as a box; run scripts\\bake-weapons.ps1", Weapons::Id(model), WeaponBakes::StatusName(bake.status), WeaponBakes::Path(model));
    const ShapeDesc& shape = PropLibrary::Weapon(model).shape;
    MeshBuilder      mb;
    mb.Box(glm::vec3(0.0f), shape.half, 0.0f, 0.0f);
    out.push_back({WeaponPiece::Body, Material({0.3f, 0.3f, 0.3f}, 0.0f, 0.8f), mb.Build()});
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
    // (A street is seen further along than a room: the city's shadows reach twice as far.)
    // (The archipelago's palms throw their shadows across a beach seen from a bridge: further still.)
    se::Application::Get().GetRenderer().GetSceneRenderer().SetShadowDistance(sim.GetLevel().islands ? 220.0f : sim.GetLevel().finished ? 140.0f : 70.0f);
    // (The sun's cascades stay at 100 m everywhere: the last one's sphere, round the view from 25 to
    // 100 m, already reaches some 180 m down the middle of the screen. At 140 m and 220 m with the
    // first cascade kept as fine, city_street_long and the islands' views were the same picture,
    // and the last cascade's texel a third to twice as wide: SceneRenderer::SetCascadeDistance.)
    // Light as it is in the finished places: the picture leaves in sRGB's own encoding and no
    // specular peak is cut (SceneRenderer::SetPhysicalShading). The test level keeps the look it
    // was tuned with. LOCO_PHYSICAL=0 or 1 forces either, to compare.
    {
        const char* v = std::getenv("LOCO_PHYSICAL");
        physical_     = v && v[0] ? v[0] != '0' : sim.GetLevel().finished;
        se::Application::Get().GetRenderer().GetSceneRenderer().SetPhysicalShading(physical_);
    }
    // Boxes of one look (colour, surface, glow, shadow) are drawn as one mesh: the interiors are
    // made of many small parts (slats, ribs, shelves), and one draw call each made the frame slow.
    struct Group {
        MeshBuilder mesh;
        LevelBox    look;
        bool        shadows = true;
    };
    std::map<std::string, Group> groups;
    for (size_t bi = 0; bi < sim.GetLevel().boxes.size(); ++bi) {
        const LevelBox& box = sim.GetLevel().boxes[bi];
        if (!box.visible) continue;  // glass and other colliders that are not drawn
        const bool shadows = (box.collide || box.shade) && !box.walkway && glm::length(box.glow) <= 0.0f;
        char       key[288];
        std::snprintf(key, sizeof key, "%d|%d|%d|%.3f,%.3f,%.3f|%.3f,%.3f,%.3f|%.3f,%.3f,%.2f,%.2f,%.2f|%.2f,%.2f,%.2f", static_cast<int>(box.surface), box.walkway ? 1 : 0,
                      shadows ? 1 : 0, box.color.r, box.color.g, box.color.b, box.glow.r, box.glow.g, box.glow.b, box.metallic, box.roughness, box.clearCoat, box.clearCoatRoughness,
                      box.anisotropy, box.sheen.r, box.sheen.g, box.sheen.b);
        // On a map kilometres across, one mesh of a look for each square of 512 m: what is out of
        // view is then not drawn.
        if (sim.GetLevel().islands) {
            const size_t len = std::strlen(key);
            std::snprintf(key + len, sizeof key - len, "|%d,%d", static_cast<int>(std::floor(box.center.x / 512.0f)), static_cast<int>(std::floor(box.center.z / 512.0f)));
        }
        Group& g = groups[key];
        g.look    = box;
        g.shadows = shadows;
        const size_t from = g.mesh.VertexCount(), fromIndex = g.mesh.IndexCount();
        // (The test level's plain surfaces keep their 2 m checker; a finished level draws every finish with its maps.)
        const bool  mapped = SurfaceHasMaps(box.surface) && (sim.GetLevel().finished || box.surface >= Surface::Stone);
        const float uv     = mapped ? SurfaceUvPerMetre(box.surface) : 0.5f;  // the pattern keeps its real size whatever the box's
        switch (box.shape) {
            case BoxShape::Cylinder: g.mesh.Cylinder(glm::vec3(0.0f), box.half.x, box.half.y, box.half.x > 0.2f ? 40 : 24, mapped ? uv : 0.0f); break;
            case BoxShape::Sphere: g.mesh.Sphere(glm::vec3(0.0f), box.half.x, box.half.x > 0.15f ? 56 : 28, box.half.x > 0.15f ? 28 : 16); break;
            default:
                g.mesh.Box(glm::vec3(0.0f), box.half, uv, box.bevel);
                // Its place in the baked light, where it has one (in the box's own frame still).
                if (!lightmap_.Empty()) {
                    bool any = false;
                    for (int face = 0; face < 6; ++face) any = any || lightmap_.charts[bi * 6 + static_cast<size_t>(face)].w > 0;
                    if (any) {
                        g.mesh.LightUv(from, fromIndex, [&](const glm::vec3& p, const glm::vec3& normal, const glm::vec3& middle) {
                            return lightmap_.Uv(bi, lightmap_.FaceFor(bi, normal, middle, box.half), p, box.half);
                        });
                    }
                }
                break;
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
        // The box's own material where it names one (the validation lab's spheres).
        if (box.metallic >= 0.0f) metallic = box.metallic;
        if (box.roughness >= 0.0f) roughness = box.roughness;
        glm::vec3  color = box.walkway ? glm::vec3(0.1f, 0.8f, 0.9f) : box.color;
        // Every finish has maps of its own (Surfaces.h). Left plain: what names its own metal and
        // roughness (the validation lab's samples), balls, what glows, and the unseen ramps.
        const bool finished = sim.GetLevel().finished;
        const bool own      = box.metallic >= 0.0f || box.roughness >= 0.0f || box.shape == BoxShape::Sphere || glm::length(box.glow) > 0.0f;
        const bool maps     = !box.walkway && SurfaceHasMaps(box.surface) && (finished ? !own : box.surface >= Surface::Stone);
        if (finished) line = checker = 0.0f;
        auto       look     = maps ? Finish(box.surface, color, box.glow) : Material(color, metallic, roughness, line, checker, box.glow);
        look->ClearCoat          = box.clearCoat;
        look->ClearCoatRoughness = box.clearCoatRoughness;
        look->Anisotropy         = box.anisotropy;
        look->SheenColor         = box.sheen;
        look->SheenRoughness     = glm::length(box.sheen) > 0.0f ? 0.5f : 0.0f;
        if (g.mesh.HasLightUv() && lightmapTexture_ != 0) {  // a material of its own: the same look on a prop has no baked light
            look           = std::make_shared<se::TextureMaterial>(*look);
            look->Lightmap = lightmapTexture_;
        }
        se::Entity e     = Spawn("level_" + std::to_string(i++), g.mesh.Build(), look, g.shadows);
        if (box.walkway) {
            e.GetComponent<se::MeshRenderComponent>().IsVisible = settings.showWalkways;
            walkwayEntities_.push_back(e);
        } else {
            levelEntities_.push_back(e);
        }
    }
    // Glass: all of it one mesh, drawn clear after everything else (SceneRenderer's glass pass:
    // what it mirrors over what is behind it, 90% of that let through), no shadow. LOCO_GLASS=0:
    // not drawn (as before the panes were: to compare).
    if (const char* v = std::getenv("LOCO_GLASS"); !(v && v[0] == '0')) {
        MeshBuilder glass;
        for (const LevelBox& box : sim.GetLevel().boxes) {
            if (!box.glass) continue;
            // Drawn as thick as a pane is (8 mm), whatever its collider: a 5 cm edge seen at a slant
            // is a dark band where the glass ends, mirroring the room at a grazing angle.
            glm::vec3 half = box.half;
            const int thin = half.x <= half.y && half.x <= half.z ? 0 : (half.y <= half.z ? 1 : 2);
            half[thin]     = std::min(half[thin], 0.004f);
            const size_t from = glass.VertexCount();
            glass.Box(glm::vec3(0.0f), half);
            glass.Transform({box.center, box.rot}, from);
        }
        if (glass.VertexCount() > 0) {
            auto look   = Material(glm::vec3(0.02f), 0.0f, 0.02f, 0.0f, 0.0f, glm::vec3(0.0f));
            look->Glass = 0.9f;
            look->GlassDirt = 0.5f;  // lived-in: dust and the cloth's streaks, seen where the light catches them
            levelEntities_.push_back(Spawn("level_glass", glass.Build(), look, false));
        }
    }
    // Fixtures: each moving part its own mesh, placed every frame.
    fixtureEntities_.clear();
    for (const LevelFixture& fx : sim.GetLevel().fixtures) {
        std::vector<se::Entity> parts;
        for (const FixturePart& part : fx.parts) {
            MeshBuilder mesh;
            mesh.Box(glm::vec3(0.0f), part.half, SurfaceUvPerMetre(part.surface), part.bevel);
            auto look = SurfaceHasMaps(part.surface) && (sim.GetLevel().finished || part.surface >= Surface::Stone) ? Finish(part.surface, part.color, part.glow)
                                                       : Material(part.color, part.surface == Surface::Metal ? 0.85f : 0.0f, part.surface == Surface::Metal ? 0.38f : 0.55f, 0.0f, 0.0f, part.glow);
            parts.push_back(Spawn("fixture_" + fx.name + "_" + std::to_string(parts.size()), mesh.Build(), look, glm::length(part.glow) <= 0.0f));
        }
        fixtureEntities_.push_back(parts);
    }
    SE_LOG_INFO("[loco] level: {} boxes drawn as {} meshes", sim.GetLevel().boxes.size(), groups.size());

    // The lamps' shadows of the level where their shadow maps cannot tell (a thin wall's foot, a
    // corner, a shadow's edge): followed as rays to the lamp through the boxes that cast one (the
    // same as are drawn into the maps), each a little inside what is drawn of it (a bevel cuts its
    // edges). LOCO_TRACED_SHADOWS=0: the maps alone, as before.
    std::vector<se::SceneRenderer::Occluder> shapes;
    const char* traced = std::getenv("LOCO_TRACED_SHADOWS");
    if ((!traced || std::string(traced) != "0") && !sim.GetLevel().islands) {  // (the archipelago has no lamps by day)
        for (const LevelBox& box : sim.GetLevel().boxes) {
            const bool shadows = box.visible && (box.collide || box.shade) && !box.walkway && glm::length(box.glow) <= 0.0f;
            if (!shadows) continue;
            se::SceneRenderer::Occluder o;
            o.Center   = box.center;
            o.Rotation = box.rot;
            o.Half     = glm::max(box.half - glm::vec3(box.bevel), glm::vec3(0.0005f));
            o.Kind     = box.shape == BoxShape::Sphere ? 1 : box.shape == BoxShape::Cylinder ? 2 : 0;
            if (o.Kind != 0) o.Half.x *= 0.995f;  // a ball's or a cylinder's facets lie up to 0.3% inside its round
            o.Color    = BoxAlbedo(box);           // (what the torch's light finds there, sent on by the probes)
            shapes.push_back(o);
        }
        if (const LevelScene* sc = sim.GetLevel().scene.get()) {
            for (const SceneOccluder& occ : sc->occluders) {
                if (occ.isMesh) continue;
                se::SceneRenderer::Occluder o;
                o.Center   = occ.center;
                o.Rotation = occ.rot;
                o.Half     = glm::max(occ.half, glm::vec3(0.0005f));
                o.Kind     = 0;
                o.Color    = glm::vec3(0.3f);  // (other ground, as the torch's rays take it)
                shapes.push_back(o);
            }
        }
    }
    se::Application::Get().GetRenderer().GetSceneRenderer().SetStaticOccluders(shapes);
    BuildScene(sim);

    // The archipelago: its ground, sea, plants and boats, drawn each frame from where the eye is
    // (made by BuildPlants, or here when it was not).
    auto& scene = se::Application::Get().GetRenderer().GetSceneRenderer();
    if (sim.GetLevel().islands && !islands_) {
        islands_ = std::make_shared<IslandsRender>();
        islands_->Init(sim.GetLevel().islands, material_, sim.GetLevel().playerSpawn + glm::vec3(0.0f, 1.7f, 0.0f));
    } else if (!sim.GetLevel().islands && islands_) {
        islands_->Shutdown();
        islands_.reset();
    }
    // Water and height-map ground (the water lab): any level that has them.
    if (waterDraw_) waterDraw_->Shutdown(), waterDraw_.reset();
    if (!sim.GetLevel().fields.empty() || !sim.GetLevel().water.empty()) {
        waterDraw_ = std::make_shared<WaterRender>();
        waterDraw_->Init(sim.GetLevel());
        if (waterDraw_->Empty()) waterDraw_.reset();
    }
    // The nature set's plants, rocks and dead wood (the forest): any level that has them. Kept as
    // BuildPlants made them just before; made again after a new bake (PollBake).
    if (!plantsMade_) {
        if (nature_) nature_->Shutdown(), nature_.reset();
        if (!sim.GetLevel().plants.empty() || !sim.GetLevel().cover.empty()) {
            nature_ = std::make_shared<NatureRender>();
            nature_->Init(sim.GetLevel(), material_);
            if (nature_->Empty()) nature_.reset();
        }
    }
    plantsMade_ = false;
    IslandsRender* isl = islands_.get();
    WaterRender*   wat = waterDraw_.get();
    NatureRender*  nat = nature_.get();
    if (isl || wat || nat) {
        scene.SetSubmitHook([isl, wat, nat](se::SceneRenderer& r) {
            if (isl) isl->Frame(r);
            if (wat) wat->Frame(r);
            if (nat) nat->Frame(r);
        });
    } else {
        scene.SetSubmitHook(nullptr);
    }
}

void RenderWorld::SetupLighting() {
    auto& renderer = se::Application::Get().GetRenderer().GetSceneRenderer();
    const char* ssr = std::getenv("LOCO_SSR");  // 0: no reflections of what is on the screen (to compare)
    renderer.SetScreenReflections(!ssr || std::string(ssr) != "0");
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
        // What the same sky gives the characters (their shader has no maps: it adds up nine numbers,
        // IBLData::SphericalHarmonics). Those were the engine's sample values, for a sky whose "up"
        // is z: here z lies level, and a body got three times the sky's light facing one way along
        // it and next to none facing the other (a back turned north went black). Worked out from
        // this sky's own picture now, as the level's surfaces have it.
        stbi_set_flip_vertically_on_load(1);
        int    w = 0, h = 0, channels = 0;
        float* sky = stbi_loadf(kSkyHdr, &w, &h, &channels, 0);
        if (sky && w > 8 && h > 4 && channels >= 3) {
            glm::vec3 nine[9];
            SkyIrradiance(sky, w, h, channels, std::max(w / 512, 1), 8.0f, nine);
            for (int i = 0; i < 9; ++i) ibl.SphericalHarmonics[i] = nine[i];
            std::printf("## sky light on a body: up %.2f, level %.2f, down %.2f\n", SkyIrradianceAt(nine, {0.0f, 1.0f, 0.0f}).g, SkyIrradianceAt(nine, {1.0f, 0.0f, 0.0f}).g,
                        SkyIrradianceAt(nine, {0.0f, -1.0f, 0.0f}).g);
            // What the air's sky is matched to (the physical sky, the day's clock): this one's light
            // on level ground at noon, and the ground it shows under the horizon (rows from the lowest).
            const glm::vec3 up = SkyIrradianceAt(nine, {0.0f, 1.0f, 0.0f});
            dayGroundLight_    = 0.2126f * up.r + 0.7152f * up.g + 0.0722f * up.b;
            glm::dvec3 under(0.0);
            size_t     n = 0;
            for (int y = 0; y < h / 2; y += 4) {
                for (int x = 0; x < w; x += 4, ++n) {
                    const float* c = sky + (static_cast<size_t>(y) * w + x) * static_cast<size_t>(channels);
                    under += glm::dvec3(std::min(c[0], 8.0f), std::min(c[1], 8.0f), std::min(c[2], 8.0f));
                }
            }
            if (n > 0) dayBelow_ = glm::vec3(under / static_cast<double>(n));
        }
        if (sky) stbi_image_free(sky);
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
    // What is off the screen is not drawn in the scene pass: each mesh by the sphere round its own
    // box (SceneRenderer's BoundByMesh), a mesh without one always drawn. LOCO_FRUSTUM=0: all of
    // it drawn, to compare.
    {
        const char* frustum = std::getenv("LOCO_FRUSTUM");
        renderer.SetFrustumCullingEnabled(!frustum || std::atoi(frustum) != 0);
    }
    renderer.SetOcclusionCullingEnabled(false);
    // LOCO_DEPTH_REUSE=0: the scene pass lays its own depth again (the cut-out pre-pass) instead
    // of copying the G-buffer's, to measure what the copy saves.
    if (const char* reuse = std::getenv("LOCO_DEPTH_REUSE")) renderer.SetDepthFromGBuffer(std::atoi(reuse) != 0);
    // LOCO_CASTER_REACH=0: every caster in the sun's column drawn into each cascade again (to
    // measure what drawing only those near enough up the sun's rays saves).
    if (const char* reach = std::getenv("LOCO_CASTER_REACH")) renderer.SetCasterReachCulling(std::atoi(reach) != 0);
    // LOCO_PREPASS=0: cut-out foliage shaded layer by layer again, to measure what the depth pre-pass saves.
    if (const char* pre = std::getenv("LOCO_PREPASS")) renderer.SetCutoutDepthPrepass(std::atoi(pre) != 0);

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
    renderer.SetExposure((zoneExposure_ > 0.0f ? zoneExposure_ : night_ ? settings.nightExposure : settings.exposure) * std::exp2(settings.exposureEv));
    renderer.SetSSGIEnabled(settings.ssgi);
    if (dayIbl_) {
        // The shaders also add light from the sky's first SH term and colour that the intensity
        // does not scale (a fill for deep shadows, a rim): at night those go down with it.
        // A zone with an open sky is lit by that sky (made in code, and its light worked out from
        // it), not by the test level's panorama.
        // With the sky worked out from the sun (physicalSky, the day's clock) that sky is the one,
        // in every zone but one marked night: it holds the hour's light itself.
        const bool  live = PhysicalSkyOn() && liveSky_ && !night_;
        const bool  own  = !live && zoneIndex_ >= 0 && static_cast<size_t>(zoneIndex_) < zoneIbl_.size() && zoneIbl_[static_cast<size_t>(zoneIndex_)];
        se::IBLData ibl  = live ? *liveSky_ : own ? *zoneIbl_[static_cast<size_t>(zoneIndex_)] : *dayIbl_;
        ibl.Intensity    = (own ? zoneSkyLight_ : settings.iblIntensity) * zoneAmbient_;
        // Only light that is there: none of the shaders' fills (a floor under the ambient, an
        // all-round ambient, a rim light), and a shadow is a shadow.
        ibl.AmbientFloorCut = settings.fills ? 0.0f : 1.0f;
        ibl.SkyOpen         = live ? 2.0f : zoneOpenSky_ ? (own && ibl.SkyOpen > 1.5f ? 2.0f : 1.0f) : 0.0f;
        // (The clock running before its first sky is made: the photographed one dimmed by the hour.)
        if (!live && settings.day.on && !night_) {
            const float k = std::max(dayLight_.skyLight, 0.01f);
            for (auto& sh : ibl.SphericalHarmonics) sh *= k;
            ibl.Intensity *= k;
            ibl.SkyIntensity = k;
        }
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
    if (int v = env("LOCO_AO"); v >= 0) renderer.SetAOStrength(static_cast<float>(v) * 0.01f);  // LOCO_AO=0: no ambient occlusion (percent)
    if (int v = env("LOCO_AO_BILATERAL"); v >= 0) renderer.SetAOBilateral(v != 0);  // 0: the occlusion's blur as a plain box (the halo)
    if (int v = env("LOCO_AO_BLUR"); v >= 0) renderer.SetAOBlur(v);  // the blur's square, 2 v + 1 pixels a side
    if (int v = env("LOCO_CSM"); v >= 0) renderer.SetCSMEnabled(v != 0);
    // LOCO_SUN_MAP=1: the sun's single wide shadow map drawn even with the cascades (it is not read
    // then); LOCO_CASCADE_CULL=0: every caster into every cascade. Both only to compare.
    if (int v = env("LOCO_SUN_MAP"); v >= 0) renderer.SetSunMapAlways(v != 0);
    if (int v = env("LOCO_CASCADE_CULL"); v >= 0) renderer.SetCascadeCulling(v != 0);
    if (int v = env("LOCO_SSGI"); v >= 0) renderer.SetSSGIEnabled(v != 0);
    if (int v = env("LOCO_POST"); v >= 0) renderer.SetPostProcessEnabled(v != 0);
    ApplySun();
    for (auto& e : walkwayEntities_) {
        if (e.IsValid()) e.GetComponent<se::MeshRenderComponent>().IsVisible = settings.showWalkways;
    }
}

void RenderWorld::ApplySun() {
    if (!sun_.IsValid()) return;
    auto& t           = sun_.GetComponent<se::TransformComponent>();
    auto& light       = sun_.GetComponent<se::DirectionalLightComponent>();
    light.CastShadows = settings.shadows;
    t.SetPosition({12.0f, 30.0f, 10.0f});
    // A part of the level marked night has the moon where the sun would be; with no clock the
    // sun stands where it was put, as it is.
    if (night_ || !settings.day.on) {
        t.SetRotation(settings.sunAngles);
        light.Color     = night_ ? settings.moonColor : settings.sunColor;
        light.Intensity = (night_ ? settings.moonIntensity : settings.sunIntensity) * zoneSun_;
        return;
    }
    const glm::vec2 a = AnglesFromToSun(dayLight_.toLight);
    t.SetRotation({a.x, a.y, 0.0f});
    light.Color     = (dayLight_.moon ? settings.moonColor : settings.sunColor) * dayLight_.light;
    light.Intensity = (dayLight_.moon ? settings.moonIntensity : settings.sunIntensity) * zoneSun_;
    // With the air on the GPU, the sun's colour on the ground is that air's: the light above it
    // times what comes through, against noon's (the level's sun is its light at noon).
    if (AtmosphereOn() && !dayLight_.moon) {
        const se::AtmosphereSettings air = Air();
        const glm::vec3 noon = se::AtmosphereTransmittance(air, 0.002f, ToSunFromAngles(glm::vec2(settings.sunAngles)));
        const glm::vec3 now  = se::AtmosphereTransmittance(air, 0.002f, dayLight_.toSun);
        light.Color          = settings.sunColor * now / glm::max(noon, glm::vec3(1e-4f)) * dayLight_.sunUp;
    }
}

se::AtmosphereSettings RenderWorld::Air() const {
    se::AtmosphereSettings air;
    // Haze by its Angstrom turbidity: extinction beta / H * lambda^-1.3 at 680, 550 and 440 nm
    // (H its 1.2 km), nine tenths of it scattered.
    const float     beta = settings.haze;
    const glm::vec3 ext  = beta / air.MieHeightKm * glm::vec3(std::pow(0.68f, -1.3f), std::pow(0.55f, -1.3f), std::pow(0.44f, -1.3f));
    air.MieExtinct = ext;
    air.MieScatter = ext * 0.9f;
    air.MieG       = 0.76f;
    return air;
}

se::AtmosphereSettings RenderWorld::AirNow() const {
    se::AtmosphereSettings air = Air();
    air.Enabled                = AtmosphereOn();
    if (air.Enabled) {
        // The light above the air: the level's noon sun divided by what the air lets through at
        // noon. The moon's the same way, from its own light.
        const glm::vec3 noon = glm::max(se::AtmosphereTransmittance(air, 0.002f, ToSunFromAngles(glm::vec2(settings.sunAngles))), glm::vec3(1e-4f));
        air.ToSun            = dayLight_.toSun;
        air.SunLight         = settings.sunColor * settings.sunIntensity / noon;
        air.ToMoon           = dayLight_.toMoon;
        air.MoonLight        = settings.moonColor * settings.moonIntensity / noon * dayLight_.moonUp;
        // Its sky as bright against the sun as the photographed one the level was lit and tuned
        // by (the same match the sky made on the CPU has, DaySkyGain): that sky's light on level
        // ground at noon.
        air.MatchSkyLight = dayGroundLight_;
        air.MatchToSun    = ToSunFromAngles(glm::vec2(settings.sunAngles));
    }
    return air;
}

void RenderWorld::SyncAtmosphere() { se::Application::Get().GetRenderer().GetSceneRenderer().SetAtmosphere(AirNow()); }

namespace {
// The sky the GPU's air draws (its sky table, worked out on the CPU; the sun's disc left out: the
// sun is a light of its own) as MakeDaySky's panorama, to light with and to see in a mirror: the
// sun's and the moon's light as AtmospherePass has them (`gain`: its match to the level's sky).
// Under the horizon the level's ground `below`, by the light MakeDaySky gives it.
DaySkyPicture MakeAirSky(const se::AtmosphereModel& model, const se::AtmosphereSettings& air, const DayLight& day, float gain, float moonShare,
                         const glm::vec3& below, int width, int height, int threads) {
    const auto    started = std::chrono::steady_clock::now();
    DaySkyPicture out;
    out.width = std::max(width, 8), out.height = std::max(height, 4);
    out.rgb.assign(static_cast<size_t>(out.width) * out.height * 3, 0.0f);
    const se::AtmosphereModel::Sky sky = model.MakeSky(0.002f, day.toSun, air.SunLight * gain, day.toMoon, air.MoonLight * gain, threads);
    glm::vec3                      ground(0.0f);
    if (day.sunElevation > -18.0f) ground += below * day.skyLight;
    if (day.moonUp > 0.0f && moonShare > 0.0f) ground += below * (moonShare * day.moonUp);
    for (int y = 0; y < out.height; ++y) {
        for (int x = 0; x < out.width; ++x) {
            const glm::vec3 dir = PanoramaDirection(x, y, out.width, out.height);
            glm::vec3       c   = sky.Radiance({dir.x, std::max(dir.y, 0.0f), dir.z});
            if (dir.y < 0.0f) c = glm::mix(c, ground, std::clamp(-dir.y * 8.0f, 0.0f, 1.0f));
            float* o = &out.rgb[(static_cast<size_t>(y) * out.width + x) * 3];
            o[0] = c.r, o[1] = c.g, o[2] = c.b;
        }
    }
    SkyIrradiance(out.rgb.data(), out.width, out.height, 3, 2, 8.0f, out.nine);
    out.zenith  = glm::dot(sky.Radiance({0.0f, 1.0f, 0.0f}), glm::vec3(0.2126f, 0.7152f, 0.0722f));
    out.seconds = std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count();
    return out;
}
}  // namespace

void RenderWorld::SyncDay(Simulation& sim) {
    // The clock runs by the simulation's time: a paused game holds the hour.
    const double now = sim.Time();
    if (settings.day.on && dayClock_ >= 0.0) {
        const double dt   = std::clamp(now - dayClock_, 0.0, 0.25);
        settings.day.hour = AdvanceHour(settings.day.hour, static_cast<float>(dt), settings.day.dayMinutes);
    }
    dayClock_ = now;
    dayLight_ = settings.day.on ? DayAt(settings.day.hour, glm::vec2(settings.sunAngles)) : StillDay(glm::vec2(settings.sunAngles));
    ApplySun();
    SyncAtmosphere();
    SyncSky();
}

void RenderWorld::FreeLiveSky() {
    if (skyBusy_) {
        skyJob_.wait();
        (void)skyJob_.get();
        skyBusy_ = false;
    }
    skyBuilding_ = false;
    skyMaps_.Release();
    liveSky_.reset();
    skyMade_ = false;
}

void RenderWorld::SyncSky() {
    if (!PhysicalSkyOn()) {
        if (liveSky_ || skyBusy_) FreeLiveSky(), appliedLook_ = -1;
        return;
    }
    {
        const auto now = std::chrono::steady_clock::now();
        if (skyLastFrame_.time_since_epoch().count() != 0) {
            const float ms = std::chrono::duration<float, std::milli>(now - skyLastFrame_).count();
            (skySinceSwap_ < 3 ? skySwapFrameMs_ : skyOtherFrameMs_).push_back(ms);
        }
        skyLastFrame_ = now;
        ++skySinceSwap_;
    }
    // A sky made on its thread: its maps drawn here (the graphics card's) a piece a frame, into
    // textures kept from sky to sky (IBLRefresher: no frame waits on them), then used.
    if (skyBusy_ && skyJob_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        skyPending_ = skyJob_.get();
        skyBusy_    = false;
        skyGain_    = skyPending_.gain;
        skyAir_     = skyPending_.air;
        const auto           started = std::chrono::steady_clock::now();
        const DaySkyPicture& p       = skyPending_.picture;
        skyBuilding_                 = skyMaps_.Begin(p.rgb.data(), p.width, p.height, 256);
        skyGpuMs_                    = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - started).count();
        skyWorstMapsMs_              = std::max(skyWorstMapsMs_, skyGpuMs_);
    } else if (skyBuilding_) {
        const auto  started = std::chrono::steady_clock::now();
        const bool  done    = skyMaps_.Step();
        const float ms      = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - started).count();
        skyGpuMs_ += ms;
        skyWorstMapsMs_ = std::max(skyWorstMapsMs_, ms);
        if (done) {
            skyBuilding_                = false;
            const se::IBLResult& made   = skyMaps_.Current();
            const DaySkyPicture& p      = skyPending_.picture;
            auto ibl                    = std::make_shared<se::IBLData>(*dayIbl_);  // (its DFG table: the same for every sky)
            ibl->EnvironmentCubemap     = made.EnvironmentCubemap;
            ibl->EnvironmentCubemapSize = made.CubemapSize;
            ibl->IrradianceCubemap      = made.IrradianceCubemap;
            ibl->PrefilteredCubemap     = made.PrefilteredCubemap;
            ibl->PrefilteredMipLevels   = made.PrefilteredMipLevels;
            for (int k = 0; k < 9; ++k) ibl->SphericalHarmonics[k] = p.nine[k];
            ibl->SkyOpen      = 2.0f;
            ibl->SkyIntensity = 1.0f;
            liveSky_          = ibl;
            skyZenith_        = p.zenith;
            skyCpuMs_         = p.seconds * 1000.0f;
            skySinceSwap_     = 0;
            appliedLook_      = -1;  // (drawn with it from this frame)
            // LOCO_SKY_DUMP=<folder>: the first sky lit with, as a float picture (PFM, its rows as
            // made: the lowest first), and what it was made for; checks set it against the sky drawn.
            if (const char* dump = std::getenv("LOCO_SKY_DUMP"); dump && dump[0] && skiesMade_ == 0) {
                const std::string dir(dump);
                if (FILE* f = std::fopen((dir + "/sky_ibl.pfm").c_str(), "wb")) {
                    std::fprintf(f, "PF\n%d %d\n-1.0\n", p.width, p.height);
                    std::fwrite(p.rgb.data(), sizeof(float), p.rgb.size(), f);
                    std::fclose(f);
                }
                if (FILE* f = std::fopen((dir + "/sky_ibl.txt").c_str(), "w")) {
                    std::fprintf(f, "toSun %.6f %.6f %.6f\ngain %.6f\nmodel %s\n", dayLight_.toSun.x, dayLight_.toSun.y, dayLight_.toSun.z, skyGain_,
                                 skyAir_ ? "air" : "single");
                    std::fclose(f);
                }
            }
            if (++skiesMade_ <= 3 || skiesMade_ % 50 == 0)
                std::printf("## sky: made for the sun at %.1f deg (%s, %s, gain %.3f), %.1f ms on its thread, %.2f ms for the maps on this one, zenith %.4f\n",
                            dayLight_.sunElevation, dayLight_.moon ? "moonlit" : "sunlit", skyAir_ ? "the GPU's air" : "single scattering", skyGain_, skyCpuMs_,
                            skyGpuMs_, skyZenith_);
        }
    }
    if (skyBusy_ || skyBuilding_) return;
    // Another when the sun or the moon has gone a third of a degree (about a second and a half of
    // a day that takes 24 minutes), or the noon it is matched to changed.
    const DayLight& d     = dayLight_;
    const glm::vec2 noon  = glm::vec2(settings.sunAngles);
    // Under the GPU's air the sky is read from the same air (made again when the haze changes).
    const bool      airOn = AtmosphereOn() && settings.iblAir;
    const bool      newAir = airOn && (!skyAir_ || settings.haze != skyHazeFor_);
    const bool      moved = !skyMade_ || glm::dot(d.toSun, skyFor_.toSun) < std::cos(Radians(0.33f)) || std::abs(d.moonUp - skyFor_.moonUp) > 0.02f ||
                       std::abs(d.skyLight - skyFor_.skyLight) > 0.02f * std::max(skyFor_.skyLight, 0.05f) || noon != skyGainFor_ || newAir ||
                       airOn != (skyAir_ != nullptr);
    if (!moved) return;
    const bool  newGain = noon != skyGainFor_ || newAir || airOn != (skyAir_ != nullptr);
    const float gain = skyGain_, ground = dayGroundLight_ > 0.0f ? dayGroundLight_ : 1.0f;
    const float moonShare = settings.nightIbl / std::max(settings.iblIntensity, 1e-3f);
    const glm::vec3 below = dayBelow_;
    const int threads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()) / 2, 1, 8);
    skyFor_     = d;
    skyGainFor_ = noon;
    skyMade_    = true;
    skyBusy_    = true;
    if (airOn) {
        // (The air's two still tables once per haze; its gain once per noon, as AtmospherePass's.)
        const se::AtmosphereSettings                 air  = AirNow();
        const std::shared_ptr<const se::AtmosphereModel> kept = newAir ? nullptr : skyAir_;
        skyHazeFor_                                           = settings.haze;
        skyJob_ = std::async(std::launch::async, [d, air, kept, newGain, gain, moonShare, below, threads] {
            SkyResult r;
            const auto model = kept ? kept : std::make_shared<const se::AtmosphereModel>(air, threads);
            r.air            = model;
            r.gain    = newGain ? model->SkyGain(0.002f, threads) : gain;
            r.picture = MakeAirSky(*model, air, d, r.gain, moonShare, below, 512, 256, threads);
            return r;
        });
        return;
    }
    skyJob_ = std::async(std::launch::async, [d, noon, newGain, gain, ground, moonShare, below, threads] {
        SkyResult r;
        r.gain    = newGain ? DaySkyGain(noon, ground, threads) : gain;
        r.picture = MakeDaySky(d, r.gain, moonShare, below, 512, 256, threads);
        return r;
    });
}

void RenderWorld::BakeLight(Simulation& sim) {
    const Level& level = sim.GetLevel();
    probes_.assign(level.zones.size() + 1, ProbeVolume{});
    const glm::vec3 toSun = ReferenceToSun(settings);
    // The light of each open sky: a small panorama of it drawn here, turned by the engine into
    // the maps its shaders light with (what a surface under it receives, what a mirror shows).
    zoneIbl_.assign(level.zones.size(), nullptr);
    // Each zone's sky once (the air's is a table that takes a moment to fill): every use below is a
    // copy of it at its own scale.
    std::vector<BakeSky> zoneSky;
    zoneSky.reserve(level.zones.size());
    for (const LevelZone& z : level.zones) zoneSky.push_back(SkyOfZone(z, toSun, 1.0f));
    const auto skyOf = [&](const LevelZone& z, float scale) {
        BakeSky sky = zoneSky[static_cast<size_t>(&z - level.zones.data())];
        sky.scale   = scale;
        return sky;
    };
    reflections_.assign(level.zones.size(), {});
    for (size_t i = 0; i < level.zones.size(); ++i) {
        const LevelZone& z = level.zones[i];
        if (!z.openSky || z.night || !dayIbl_) continue;
        BakeSky sky = skyOf(z, 1.0f);
        const int          w = 512, h = 256;
        std::vector<float> rgb(static_cast<size_t>(w) * h * 3);
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const glm::vec3 c = sky.Radiance(PanoramaDirection(x, y, w, h));
                rgb[(static_cast<size_t>(y) * w + x) * 3] = c.r, rgb[(static_cast<size_t>(y) * w + x) * 3 + 1] = c.g, rgb[(static_cast<size_t>(y) * w + x) * 3 + 2] = c.b;
            }
        }
        const auto made = se::IBLProcessor::ProcessEquirect(rgb.data(), w, h, 256);
        if (!made.Valid) continue;
        auto ibl = std::make_shared<se::IBLData>(*dayIbl_);
        ibl->EnvironmentCubemap     = made.EnvironmentCubemap;
        ibl->EnvironmentCubemapSize = made.CubemapSize;
        ibl->IrradianceCubemap      = made.IrradianceCubemap;
        ibl->PrefilteredCubemap     = made.PrefilteredCubemap;
        ibl->DfgLut                 = made.DfgLut;
        ibl->PrefilteredMipLevels   = made.PrefilteredMipLevels;
        ibl->SkyZenith              = z.skyZenith;
        ibl->SkyHorizon             = z.skyHorizon;
        ibl->SkyBelow               = z.skyBelow;
        // For what is lit without the maps (the characters' shader): the sky's mean, evenly.
        glm::vec3 mean = (z.skyZenith + z.skyHorizon * 2.0f + z.skyBelow) * 0.25f * 3.14159265f;
        if (sky.table) {
            // The air's sky: its mean over the sphere (the panorama's rows weighed by their share of it).
            glm::dvec3 sum(0.0);
            double     weight = 0.0;
            for (int y = 0; y < h; ++y) {
                const double ring = std::sin((static_cast<double>(y) + 0.5) / h * 3.14159265358979);
                for (int x = 0; x < w; ++x) sum += glm::dvec3(rgb[(static_cast<size_t>(y) * w + x) * 3], rgb[(static_cast<size_t>(y) * w + x) * 3 + 1], rgb[(static_cast<size_t>(y) * w + x) * 3 + 2]) * ring;
                weight += ring * w;
            }
            mean = glm::vec3(sum / weight) * 3.14159265f;
            ibl->SkyOpen = 2.0f;  // the skybox draws the panorama made here, not the three colours
        }
        // (The nine numbers of this sky's light, from the panorama just made of it.)
        {
            glm::vec3 nine[9];
            SkyIrradiance(rgb.data(), w, h, 3, 2, 8.0f, nine);
            for (int k = 0; k < 9; ++k) ibl->SphericalHarmonics[k] = nine[k];
        }
        (void)mean;
        ibl->SkyColor              = z.skyHorizon;
        ibl->GroundColor           = z.skyBelow;
        zoneIbl_[i]                = ibl;
    }
    char*  off = nullptr;
    size_t len = 0;
    if (_dupenv_s(&off, &len, "LOCO_BAKE") == 0 && off) {  // LOCO_BAKE=0: no baked light (to compare with and without)
        const bool skip = off[0] == '0';
        std::free(off);
        if (skip) return;
    }
    // The way to the sun, as the engine takes it from the light's transform.
    std::printf("## sun: towards %.3f %.3f %.3f\n", toSun.x, toSun.y, toSun.z);
    // The bake kept from the last run, where nothing it reads has changed (LOCO_BAKE_CACHE=0: bake anyway).
    char buffer[32];
    // How finely (RenderSettings::bakeQuality): rays from each probe, rays from each texel, texel size.
    {
        const char* q = std::getenv("LOCO_BAKE_QUALITY");
        if (q && q[0]) {
            const std::string name(q);
            settings.bakeQuality = name == "draft" || name == "0" ? 0 : name == "high" || name == "2" ? 2 : name == "ultra" || name == "3" ? 3 : 1;
        } else if (!bakeChosen_) {
            // Not said: the finest bake that is kept (scripts\bake.ps1 -Quality ultra made one: the game
            // then starts from it without being told), else normal.
            RenderSettings probe = settings;
            for (int best = 3; best > settings.bakeQuality; --best) {
                probe.bakeQuality = best;
                char name[32];
                std::snprintf(name, sizeof name, "light_%016llx.bin", static_cast<unsigned long long>(BakeKey(level, toSun, probe)));
                if (std::filesystem::exists(std::filesystem::path("cache") / name)) {
                    settings.bakeQuality = best;
                    break;
                }
            }
        }
    }
    const int   quality       = std::clamp(settings.bakeQuality, 0, 3);
    std::printf("## bake quality: %s\n", quality == 0 ? "draft" : quality == 1 ? "normal" : quality == 2 ? "high" : "ultra");
    std::snprintf(buffer, sizeof buffer, "light_%016llx.bin", static_cast<unsigned long long>(BakeKey(level, toSun, settings)));
    const std::filesystem::path kept = std::filesystem::path("cache") / buffer;
    bool                        read = false;
    {
        char*  cache = nullptr;
        size_t n     = 0;
        const bool off = _dupenv_s(&cache, &n, "LOCO_BAKE_CACHE") == 0 && cache && cache[0] == '0';
        std::free(cache);
        const auto started = std::chrono::steady_clock::now();
        read = !off && LoadBake(kept, level.zones.size() + 1, probes_, lightmap_);
        if (read) std::printf("## bake: read from %s in %.3f s\n", kept.string().c_str(), std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count());
    }
    if (!read) {
        ComputeBake(level, toSun, settings, probes_, lightmap_);
        const bool saved = SaveBake(kept, probes_, lightmap_);
        std::printf("## bake: %s %s\n", saved ? "kept in" : "could not be written to", kept.string().c_str());
    }
    bakeFile_ = kept.string();
    if (!lightmap_.Empty()) {
        lightmapTexture_ = se::SceneRenderer::CreateLightmapTexture(lightmap_.rgb.data(), lightmap_.width, lightmap_.height);
        std::printf("## lightmap: %dx%d, %d texels (%d unseen), %zuk rays, %.3f s\n", lightmap_.width, lightmap_.height, lightmap_.texels, lightmap_.unseen, lightmap_.rays / 1000,
                    lightmap_.seconds);
        if (!read) {
            std::printf("## lightmap time over its threads: lighters %.2f s, glow %.2f s, sky %.2f s, bounce %.2f s, rest %.2f s\n", lightmap_.lightersSeconds, lightmap_.glowSeconds,
                        lightmap_.skySeconds, lightmap_.bounceSeconds, lightmap_.restSeconds);
            std::printf("## lightmap finer: %d faces split, %d small texels\n", lightmap_.fineFaces, lightmap_.fineTexels);
            std::printf("## lightmap baked on: %s\n", lightmap_.device.c_str());
        }
    }
    // Each room's reflection of itself: a panorama traced from a point of it (lit by the sun, the
    // lamps, what glows and the probes just baked), blurred by the engine into a cubemap.
    // (Kept in a file beside the bake's: tracing them again took half a second at every start, and
    // ten with the machine busy.)
    const int roomW = 384, roomH = 192;
    size_t    roomCount = 0;
    for (const LevelZone& z : level.zones) roomCount += std::min(z.reflections.size(), static_cast<size_t>(se::SceneRenderer::kMaxReflectionProbes));
    std::filesystem::path roomsFile = kept;
    roomsFile.replace_filename("rooms_" + kept.filename().string().substr(6));
    std::vector<std::vector<float>> roomPictures;
    const bool roomsRead = read && LoadRooms(roomsFile, roomCount, static_cast<size_t>(roomW) * roomH * 3, roomPictures);
    if (!roomsRead) roomPictures.clear();
    size_t roomIndex = 0;
    for (size_t i = 0; i < level.zones.size(); ++i) {
        const LevelZone& z = level.zones[i];
        for (const LevelReflection& room : z.reflections) {
            if (reflections_[i].size() >= static_cast<size_t>(se::SceneRenderer::kMaxReflectionProbes)) break;
            BakeSun sun;
            sun.toSun     = toSun;
            sun.color     = z.night ? settings.moonColor : settings.sunColor;
            sun.intensity = (z.night ? settings.moonIntensity : settings.sunIntensity) * z.sun;
            BakeSky sky = skyOf(z, z.skyLight);
            const auto               started = std::chrono::steady_clock::now();
            const int                w = roomW, h = roomH;
            if (!roomsRead) roomPictures.push_back(BakePanorama(level, room.pos, sun, sky, probes_[i].Empty() || probes_[i].World() ? nullptr : &probes_[i], w, h));
            const std::vector<float>& rgb = roomPictures[roomIndex++];
            auto                     made = se::IBLProcessor::ProcessEquirect(rgb.data(), w, h, 128);
            if (!made.Valid) continue;
            RoomReflection out;
            out.min = room.min, out.max = room.max, out.pos = room.pos;
            out.cubemap = made.PrefilteredCubemap;
            out.mips    = made.PrefilteredMipLevels;
            if (!probes_[i].World() && probes_[i].Covers(room.pos)) {
                const glm::vec3 a = probes_[i].Ambient(room.pos);
                out.ambient       = glm::dot(a, glm::vec3(0.2126f, 0.7152f, 0.0722f));
            }
            made.PrefilteredCubemap = 0;  // kept; the rest of what the engine made is not needed
            se::IBLProcessor::Cleanup(made);
            reflections_[i].push_back(out);
            double mean = 0.0;
            for (float c : rgb) mean += c;
            std::printf("## reflection %s #%zu: %dx%d rays in %.3f s, mean %.3f, ambient there %.3f\n", z.name.c_str(), reflections_[i].size(), w, h,
                        std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count(), mean / static_cast<double>(rgb.size()), out.ambient);
        }
    }
    if (!roomsRead && roomPictures.size() == roomCount) SaveRooms(roomsFile, roomPictures);
    std::fflush(stdout);
}

// The light baked again while the game runs (the bake window): worked out on a thread of its own
// and kept in its file; then, on this one, the level is drawn again from that file.
void RenderWorld::StartBake(Simulation& sim, int quality) {
    if (bakeBusy_) return;
    settings.bakeQuality = std::clamp(quality, 0, 3);
    bakeChosen_          = true;
    const Level*          level = &sim.GetLevel();
    const glm::vec3       toSun = ReferenceToSun(settings);
    const RenderSettings  now   = settings;
    char                  name[32];
    std::snprintf(name, sizeof name, "light_%016llx.bin", static_cast<unsigned long long>(BakeKey(*level, toSun, now)));
    const std::filesystem::path kept = std::filesystem::path("cache") / name;
    bakeStarted_ = std::chrono::steady_clock::now();
    bakeBusy_    = true;
    bakeJob_     = std::async(std::launch::async, [level, toSun, now, kept] {
        std::vector<ProbeVolume> probes;
        Lightmap                 lightmap;
        ComputeBake(*level, toSun, now, probes, lightmap);
        return SaveBake(kept, probes, lightmap);
    });
}

float RenderWorld::BakeElapsed() const { return bakeBusy_ ? std::chrono::duration<float>(std::chrono::steady_clock::now() - bakeStarted_).count() : bakeLastSeconds_; }

void RenderWorld::PollBake(Simulation& sim) {
    if (!bakeBusy_ || bakeJob_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    const bool saved = bakeJob_.get();
    bakeLastSeconds_ = std::chrono::duration<float>(std::chrono::steady_clock::now() - bakeStarted_).count();
    bakeBusy_        = false;
    std::printf("## bake: again in %.1f s, %s\n", bakeLastSeconds_, saved ? "kept" : "could not be written");
    if (!saved) return;
    // What was drawn from the old bake goes; the level is made again from the new file. (The old
    // textures of light and of the rooms' reflections are left to the end of the program: a few
    // megabytes each time, in a tool.)
    for (auto& e : levelEntities_) {
        if (e.IsValid()) scene_->DestroyEntity(e);
    }
    for (auto& e : walkwayEntities_) {
        if (e.IsValid()) scene_->DestroyEntity(e);
    }
    for (auto& parts : fixtureEntities_) {
        for (auto& e : parts) {
            if (e.IsValid()) scene_->DestroyEntity(e);
        }
    }
    ClearScene();
    sceneMeshCache_.clear();
    levelEntities_.clear();
    walkwayEntities_.clear();
    fixtureEntities_.clear();
    lightmapTexture_ = 0;
    BakeLight(sim);
    BuildLevel(sim);
    appliedLook_ = -1;  // the zone's light is given to the renderer again
}

bool RenderWorld::Init(se::Scene& scene, Simulation& sim) {
    for (int step = 0; step < kInitSteps; ++step) InitStep(scene, sim, step);
    return true;
}

// The same in four steps, for a caller that draws a frame between them (the loading screen).
const char* RenderWorld::InitStepName(int step) {
    switch (step) {
        case 0: return "the sky";
        case 1: return "the plants";
        case 2: return "the baked light";
        case 3: return "the level";
        default: return "people, props and cars";
    }
}

// The level's plants and the archipelago's ground, from the level's layout alone (its plants,
// ground cover, islands and where the player starts: all as laid out): GameLayer has them made
// while the simulation still loads its animations. BuildLevel then keeps them.
void RenderWorld::BuildPlants(Simulation& sim) {
    const Level& level = sim.GetLevel();
    if (level.islands && !islands_) {
        islands_ = std::make_shared<IslandsRender>();
        islands_->Init(level.islands, material_, level.playerSpawn + glm::vec3(0.0f, 1.7f, 0.0f));
    }
    if (nature_) nature_->Shutdown(), nature_.reset();
    if (!level.plants.empty() || !level.cover.empty()) {
        nature_ = std::make_shared<NatureRender>();
        nature_->Init(level, material_);
        if (nature_->Empty()) nature_.reset();
    }
    plantsMade_ = true;
}

void RenderWorld::ApplyLevelSky(const Level& level, bool onlyChanged) {
    const bool all = !onlyChanged || !levelSky_.taken;
    if ((all || level.sunAngles != levelSky_.sunAngles) && level.sunAngles.x > 0.0f) settings.sunAngles = {level.sunAngles.x, level.sunAngles.y, 0.0f};
    if ((all || level.sunIntensity != levelSky_.sunIntensity) && level.sunIntensity > 0.0f) settings.sunIntensity = level.sunIntensity;
    if (all || level.physicalSky != levelSky_.physicalSky) settings.physicalSky = level.physicalSky;
    if (all || level.day.on != levelSky_.day.on) settings.day.on = level.day.on;
    if (all || level.day.hour != levelSky_.day.hour) settings.day.hour = std::clamp(level.day.hour, 0.0f, 24.0f);
    if (all || level.day.dayMinutes != levelSky_.day.dayMinutes) settings.day.dayMinutes = std::max(level.day.dayMinutes, 0.01f);
    levelSky_.sunAngles    = level.sunAngles;
    levelSky_.sunIntensity = level.sunIntensity;
    levelSky_.physicalSky  = level.physicalSky;
    levelSky_.day          = level.day;
    levelSky_.taken        = true;
}

void RenderWorld::InitStep(se::Scene& scene, Simulation& sim, int step) {
    const auto started = std::chrono::steady_clock::now();
    switch (step) {
        case 0:
            scene_    = &scene;
            material_ = se::MaterialManager::GetDefaultMaterial();
            ApplyLevelSky(sim.GetLevel(), false);
            {
                const char* sky = std::getenv("LOCO_PHYSICAL_SKY");
                if (sky && sky[0]) settings.physicalSky = sky[0] != '0';
                const char* cycle = std::getenv("LOCO_DAY_CYCLE");
                if (cycle && cycle[0]) settings.day.on = cycle[0] != '0';
                settings.day.hour       = std::clamp(EnvFloat("LOCO_HOUR", settings.day.hour), 0.0f, 24.0f);
                settings.day.dayMinutes = std::max(EnvFloat("LOCO_DAY_MINUTES", settings.day.dayMinutes), 0.01f);
                settings.exposureEv     = EnvFloat("LOCO_EXPOSURE_EV", settings.exposureEv);
                const char* air = std::getenv("LOCO_ATMOSPHERE");
                if (air && air[0]) settings.atmosphere = air[0] != '0';
                const char* iblAir = std::getenv("LOCO_IBL_AIR");
                if (iblAir && iblAir[0]) settings.iblAir = iblAir[0] != '0';
                settings.haze = std::max(EnvFloat("LOCO_HAZE", settings.haze), 0.0f);
            }
            SetupLighting();
            break;
        case 1: BuildPlants(sim); break;
        case 2: BakeLight(sim); break;   // before the level's meshes: they carry their places in the baked light
        case 3: BuildLevel(sim); break;
        default: Rebuild(sim); break;
    }
    std::printf("## start:   %-26s %6.2f s%c", InitStepName(step), std::chrono::duration<float>(std::chrono::steady_clock::now() - started).count(), 10);
    std::fflush(stdout);
}

void RenderWorld::RebuildProps(Simulation& sim) {
    for (auto& v : props_) {
        for (auto& piece : v.pieces) {
            if (piece.entity.IsValid()) scene_->DestroyEntity(piece.entity);
        }
        for (auto& soft : v.soft) {
            if (soft.entity.IsValid()) scene_->DestroyEntity(soft.entity);
        }
        if (v.strap.entity.IsValid()) scene_->DestroyEntity(v.strap.entity);
    }
    props_.clear();
    std::unordered_map<std::string, std::shared_ptr<se::VertexArray>> meshes;
    int i = 0;
    for (const auto& p : sim.Props()) {
        PropVisual      v;
        v.name                 = p.def.name;
        const std::string name = "prop_" + p.def.name + "_" + std::to_string(i++);
        const std::vector<WeaponMesh>* model = p.def.model.empty() ? nullptr : &PropModelMeshes(p.def.model);
        if (p.def.carry == CarryKind::Weapon && p.def.weapon.model != WeaponModel::None) {
            for (const WeaponMesh& wm : WeaponMeshes(p.def.weapon.model)) v.pieces.push_back({Spawn(name, wm.mesh, wm.look), wm.piece});
        } else if (model && !model->empty() && p.soft) {
            // A soft bag: its body drawn through its lattice (its own strap left out: the rope is drawn).
            const WeaponBake& bake = PropBakes::Get(p.def.model);
            size_t            k    = 0;
            for (const WeaponBakeChunk& c : bake.chunks) {
                const WeaponMesh& wm = (*model)[std::min(k++, model->size() - 1)];
                if (c.piece != WeaponPiece::Body || c.vertices.empty()) continue;
                SoftVisual sv;
                sv.rest  = c.vertices;
                sv.verts = c.vertices;
                sv.vb    = std::make_shared<se::VertexBuffer>(static_cast<uint32_t>(sv.verts.size() * sizeof(float)));
                sv.vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
                sv.vb->SetData(sv.verts.data(), static_cast<uint32_t>(sv.verts.size() * sizeof(float)));
                auto ib = std::make_shared<se::IndexBuffer>(c.indices.data(), static_cast<uint32_t>(c.indices.size()));
                auto va = std::make_shared<se::VertexArray>();
                va->AddVertexBuffer(sv.vb);
                va->SetIndexBuffer(ib);
                // (Culled by its rest box, a hand wider: it sags and swings past it.)
                glm::vec3 lo(1e9f), hi(-1e9f);
                for (size_t i = 0; i + 2 < c.vertices.size(); i += 8) {
                    const glm::vec3 q(c.vertices[i], c.vertices[i + 1], c.vertices[i + 2]);
                    lo = glm::min(lo, q), hi = glm::max(hi, q);
                }
                va->SetLocalBounds(lo - glm::vec3(0.1f), hi + glm::vec3(0.1f));
                sv.entity = Spawn(name, va, wm.look);
                v.soft.push_back(std::move(sv));
            }
        } else if (model && !model->empty()) {
            for (const WeaponMesh& wm : *model) v.pieces.push_back({Spawn(name, wm.mesh, wm.look), WeaponPiece::Body});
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
        if (c.strap.entity.IsValid()) scene_->DestroyEntity(c.strap.entity);
    }
    characters_.clear();
    RebuildProps(sim);
    for (size_t c = 0; c < sim.Characters().size(); ++c) {
        if (!AddCharacter(sim, c)) break;
    }
}

void RenderWorld::SetCharacterModel(Simulation& sim, const std::string& path) {
    characterModel_ = path == sim.ModelPath() ? std::string() : path;
    Rebuild(sim);
}

// The look of character `c` (the next one: there is one for each before it).
bool RenderWorld::AddCharacter(Simulation& sim, size_t c) {
    const std::string& path = CharacterModel(sim);
    const std::string  stem = std::filesystem::path(path).stem().string();
    {
        // Dropping the cache entry makes each load a fresh model, so every character owns
        // materials it can tint.
        auto model = se::SkinnedModelManager::Load(path);
        se::SkinnedModelManager::Unload(stem);
        if (!model) {
            SE_LOG_ERROR("[loco] could not load the character model for rendering");
            return false;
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
            // The body: light goes a little way into it (a warm red under the surface, as under
            // skin), thin at the fingers and ears. The trim is cloth: a soft glow at grazing angles.
            // LOCO_SKIN=0: neither.
            static const bool skinOff = [] {
                const char* v = std::getenv("LOCO_SKIN");
                return v && v[0] == '0';
            }();
            tm->SubsurfaceColor = !skinOff && !eyes && index == 0 ? glm::vec3(0.95f, 0.42f, 0.30f) : glm::vec3(0.0f);
            tm->SubsurfaceThin  = 0.5f;
            tm->SheenColor      = !skinOff && !eyes && index != 0 ? glm::vec3(0.10f) : glm::vec3(0.0f);
            tm->SheenRoughness  = 0.5f;
            ++index;
        }
        CharacterVisual v;
        v.model  = model;
        v.entity = scene_->CreateEntity(c == 0 ? "Player" : "Npc_" + std::to_string(c));
        v.entity.AddComponent<se::SkinnedModelComponent>(model);
        v.entity.AddComponent<se::AnimatorComponent>().Init(model->GetModelData());
        characters_.push_back(v);
    }
    return true;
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

namespace {
// 0..1 from a number, the same every time (where a burst's smoke goes).
float BlastHash(uint32_t x) {
    x ^= x >> 16, x *= 0x7feb352du, x ^= x >> 15, x *= 0x846ca68bu, x ^= x >> 16;
    return static_cast<float>(x & 0xFFFFFFu) / 16777215.0f;
}
}  // namespace

void RenderWorld::AddScorch(const glm::vec3& point, float radius) {
    // Soot on the ground under it, and pits where its pieces dug in.
    marks_.AddScorch(point, kUp, std::clamp(radius * 0.33f, 0.6f, 2.6f));
    const float r = std::min(radius * 0.12f, 0.9f);
    for (int i = 0; i < 5; ++i) {
        const float a = kTwoPi * static_cast<float>(i) / 5.0f, d = r * (0.45f + 0.55f * BlastHash(static_cast<uint32_t>(i) * 7u + 3u));
        AddBulletHole(point + glm::vec3(std::cos(a) * d, 0.0f, std::sin(a) * d), kUp);
    }
}

void RenderWorld::SyncBlasts(Simulation& sim) {
    if (!scene_) return;
    constexpr size_t kGrenades = 8, kFire = 4, kSmoke = 5;
    if (grenadeBalls_.empty()) {
        MeshBuilder ball;
        ball.Sphere(glm::vec3(0.0f), 1.0f, 16, 10);
        const auto mesh = ball.Build();
        for (size_t i = 0; i < kGrenades; ++i) grenadeBalls_.push_back(Spawn("grenade", mesh, Material({0.20f, 0.22f, 0.14f}, 0.6f, 0.45f), true));
        // (Brighter than anything a lamp lights: the bloom takes it for what it is.)
        for (size_t i = 0; i < kFire; ++i) fireBalls_.push_back(Spawn("fireball", mesh, Material({1.0f, 0.55f, 0.15f}, 0.0f, 1.0f, 0.0f, 0.0f, {26.0f, 9.0f, 1.6f}), false));
        for (size_t i = 0; i < kFire * kSmoke; ++i) smokeBalls_.push_back(Spawn("smoke", mesh, Material({0.07f, 0.065f, 0.06f}, 0.0f, 1.0f), false));
    }
    const auto place = [&](se::Entity& e, bool on, const glm::vec3& at, float size) {
        e.GetComponent<se::MeshRenderComponent>().IsVisible = on && size > 1e-3f;
        if (on && size > 1e-3f) SetWorld(e, glm::translate(glm::mat4(1.0f), at) * glm::scale(glm::mat4(1.0f), glm::vec3(size)));
    };
    const auto& grenades = sim.Grenades();
    for (size_t i = 0; i < grenadeBalls_.size(); ++i) place(grenadeBalls_[i], i < grenades.size(), i < grenades.size() ? grenades[i].pos : glm::vec3(0.0f), 0.022f);
    const auto& blasts = sim.Blasts();
    for (size_t i = 0; i < kFire; ++i) {
        // The newest ones, when there are more than can be drawn.
        // (The fire and the smoke are particles now, Particles::Explosion: these stay hidden.)
        const bool   on = false && i < blasts.size();
        const Blast* b  = on ? &blasts[blasts.size() - 1 - i] : nullptr;
        // The fire: out to a third of the burst's reach in a twentieth of a second, gone in a third.
        const float t    = on ? b->age : 0.0f;
        const float fire = on ? b->radius * 0.34f * glm::smoothstep(0.0f, 0.05f, t) * (1.0f - glm::smoothstep(0.10f, 0.34f, t)) : 0.0f;
        place(fireBalls_[i], on, on ? b->pos + kUp * (0.2f + 1.5f * t) : glm::vec3(0.0f), fire);
        // The smoke: puffs that come out of where the fire was, rise, spread and thin away.
        for (size_t k = 0; k < kSmoke; ++k) {
            se::Entity& puff = smokeBalls_[i * kSmoke + k];
            if (!on) {
                place(puff, false, glm::vec3(0.0f), 0.0f);
                continue;
            }
            const uint32_t  seed = static_cast<uint32_t>(b->serial) * 31u + static_cast<uint32_t>(k) * 7u;
            const float     a    = kTwoPi * BlastHash(seed), out = 0.25f + 0.5f * BlastHash(seed + 1u), up = 0.9f + 0.9f * BlastHash(seed + 2u);
            const float     u    = Saturate((t - 0.06f) / (kBlastShown - 0.06f));
            const float     size = b->radius * 0.20f * (0.55f + 0.45f * BlastHash(seed + 3u)) * glm::smoothstep(0.0f, 0.12f, u) * (1.0f - glm::smoothstep(0.45f, 1.0f, u));
            const glm::vec3 at   = b->pos + glm::vec3(std::cos(a) * out, 0.0f, std::sin(a) * out) * (b->radius * 0.22f * std::sqrt(u)) + kUp * (0.3f + up * 2.4f * u);
            place(puff, true, at, size);
        }
    }
}

void RenderWorld::Shutdown() {
    if (skiesMade_ > 0) std::printf("## sky: %d made in all, the last %.1f ms on its thread\n", skiesMade_, skyCpuMs_);
    if (skiesMade_ > 0 && !skySwapFrameMs_.empty() && skyOtherFrameMs_.size() > 10) {
        // (The first seconds left out of both: the level still settling.)
        std::vector<float> other = skyOtherFrameMs_, swap = skySwapFrameMs_;
        std::sort(other.begin(), other.end());
        std::sort(swap.begin(), swap.end());
        const auto at = [](const std::vector<float>& v, float q) { return v[static_cast<size_t>(q * static_cast<float>(v.size() - 1))]; };
        std::printf("## sky frames: round a new sky median %.2f ms, p90 %.2f, worst %.2f | other frames median %.2f ms, p90 %.2f, worst %.2f | maps worst %.2f ms a frame on this thread, settings %.2f ms\n",
                    at(swap, 0.5f), at(swap, 0.9f), swap.back(), at(other, 0.5f), at(other, 0.9f), other.back(), skyWorstMapsMs_, skyWorstApplyMs_);
    }
    FreeLiveSky();
    if (islands_ || waterDraw_ || nature_) se::Application::Get().GetRenderer().GetSceneRenderer().SetSubmitHook(nullptr);
    if (nature_) nature_->Shutdown(), nature_.reset();
    if (islands_) {
        islands_->Shutdown();
        islands_.reset();
    }
    if (waterDraw_) waterDraw_->Shutdown(), waterDraw_.reset();
    se::SceneRenderer::DeleteTexture(rippleTex_);
    rippleTex_ = 0, rippleCells_ = 0;
    arrow_ = se::Entity{};
    grenadeBalls_.clear(), fireBalls_.clear(), smokeBalls_.clear();
    characters_.clear();
    extras_.clear(), extraModels_.clear(), extraPoses_.clear(), extraAnimator_.reset(), extrasOf_ = nullptr, extrasCount_ = 0;
    props_.clear();
    debris_.clear();
    shards_.clear(), shardsVersion_ = -1, shardGlass_.reset();
    weaponMeshes_.clear();
    weaponMaterials_.clear();
    ClearScene();
    sceneMeshCache_.clear();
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
    // The box it lies in now (a dented panel moves): what the renderer culls it by, at every level.
    if (!live.positions.empty()) {
        glm::vec3 lo = live.positions[0], hi = lo;
        for (const glm::vec3& q : live.positions) lo = glm::min(lo, q), hi = glm::max(hi, q);
        v.array->SetLocalBounds(lo, hi);
        for (auto& level : v.lods) level->SetLocalBounds(lo, hi);
    }
    if (indices) {
        bool any = !live.indices.empty();
        if (any) v.array->SetIndexBuffer(std::make_shared<se::IndexBuffer>(live.indices.data(), static_cast<uint32_t>(live.indices.size())));
        v.entity.GetComponent<se::MeshRenderComponent>().IsVisible = any;
        BuildCarLods(v, live);  // (its triangles changed: the levels are of the old list)
    }
    live.verticesDirty = live.indicesDirty = false;
    ++carUploads_;
}

// The levels of detail of one mesh of a car. Glass has none (its panes break one by one), nor
// has anything too small to gain from it.
void RenderWorld::BuildCarLods(CarMeshVisual& v, const LiveMesh& live) {
    v.lods.assign(1, v.array);
    v.errors.assign(1, 0.0f);
    v.triangles.assign(1, static_cast<int>(live.indices.size() / 3));
    v.level = 0;
    if (v.entity.IsValid()) v.entity.GetComponent<se::MeshRenderComponent>().vertex_array = v.array;
    static const bool off = [] {
        const char* e = std::getenv("LOCO_LOD");
        return e && e[0] == '0';
    }();
    if (off || live.glass || live.indices.size() < 900 || live.positions.empty()) return;
    se::MeshLodOptions options;
    options.Normals      = &live.normals[0].x;
    options.NormalStride = sizeof(glm::vec3);
    for (se::MeshLodLevel& level : se::MeshLod::Build(&live.positions[0].x, live.positions.size(), sizeof(glm::vec3), live.indices.data(), live.indices.size(), options)) {
        auto array = std::make_shared<se::VertexArray>();
        array->AddVertexBuffer(v.vertices);
        if (v.array->HasLocalBounds()) array->SetLocalBounds(v.array->LocalBoundsMin(), v.array->LocalBoundsMax());
        array->SetIndexBuffer(std::make_shared<se::IndexBuffer>(level.Indices.data(), static_cast<uint32_t>(level.Indices.size())));
        v.lods.push_back(array);
        v.errors.push_back(level.Error);
        v.triangles.push_back(static_cast<int>(level.Indices.size() / 3));
    }
}

// Each car's meshes at the coarsest level whose error is under a pixel from where the eye is: a
// car far down the street is a few hundred triangles, and no one can tell.
void RenderWorld::SelectCarLods(Simulation& sim) {
    GLint viewport[4] = {0, 0, 1920, 1080};
    glGetIntegerv(GL_VIEWPORT, viewport);
    const float     height = static_cast<float>(std::max(viewport[3], 240));
    const float     fov    = Radians(sim.Camera().Fov());
    const glm::vec3 eye    = sim.Camera().Position();
    carDrawn_ = carFull_ = 0;
    for (size_t i = 0; i < cars_.size() && i < sim.Cars().size(); ++i) {
        const Car&  car  = *sim.Cars()[i];
        // (From the nearest point of the car, not its middle: a car one stands beside is near.)
        const float dist = std::max(glm::distance(eye, car.vehicle.BodyPose().pos) - 0.5f * glm::length(car.def.spec.size), 0.5f);
        for (CarMeshVisual& v : cars_[i].meshes) {
            if (v.lods.empty()) continue;
            const int level = se::MeshLod::Select(v.errors, dist, fov, height, 0.75f, v.level);
            if (level != v.level && v.entity.IsValid()) {
                v.level = level;
                v.entity.GetComponent<se::MeshRenderComponent>().vertex_array = v.lods[static_cast<size_t>(level)];
            }
            carDrawn_ += v.triangles[static_cast<size_t>(v.level)];
            carFull_  += v.triangles[0];
        }
    }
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
                // What each thing on a car is made of. (The models came without textures: one colour a
                // material, so what tells paint from rubber from glass is how each takes the light.)
                const bool      painted = cm.paint || cm.paint2;
                const glm::vec3 color   = cm.paint ? car.def.paint : cm.paint2 ? car.def.paint2 : cm.color;
                float           metal = cm.metallic, rough = cm.roughness, coat = 0.0f, coatRough = 0.0f, reflect = 0.5f, glass = 0.0f;
                if (painted) {
                    // Car paint is two layers: the colour, matt-ish by itself, under a clear lacquer
                    // that gives the sharp reflections. (As one smooth half-metal layer, as it was, a
                    // car looked like anodised foil.) A grey or a silver is a metallic paint, flakes of
                    // aluminium in it; a strong colour is a solid or a pearl, hardly metallic at all.
                    const float high = std::max(color.r, std::max(color.g, color.b)), low = std::min(color.r, std::min(color.g, color.b));
                    const float vivid = high > 1e-3f ? (high - low) / high : 0.0f;
                    metal     = glm::mix(0.70f, 0.20f, glm::smoothstep(0.15f, 0.55f, vivid));
                    rough     = glm::mix(0.38f, 0.46f, glm::smoothstep(0.15f, 0.55f, vivid));
                    coat      = 1.0f;
                    coatRough = 0.045f;
                } else if (cm.glass) {
                    // Tinted glass: what is inside the car shows through, darkened.
                    glass = 0.45f, rough = 0.03f;
                } else if (cm.name == "rim") {
                    // Polished alloy under lacquer.
                    metal = 1.0f, rough = 0.22f, coat = 0.6f, coatRough = 0.08f;
                } else if (cm.name == "tyre") {
                    // Rubber: matt, and it mirrors less than most things.
                    rough = 0.93f, reflect = 0.30f;
                } else if (cm.name == "caliper") {
                    rough = 0.40f, coat = 0.5f, coatRough = 0.1f;
                } else if (cm.name == "headlight") {
                    // A lamp: the mirror of its reflector behind a clear lens.
                    metal = 0.92f, rough = 0.10f, coat = 1.0f, coatRough = 0.02f;
                } else if (cm.name == "taillight") {
                    // Red plastic, smooth as glass on the outside.
                    rough = 0.30f, coat = 1.0f, coatRough = 0.03f;
                } else if (cm.name == "chrome") {
                    metal = 1.0f, rough = 0.07f;
                } else if (cm.name == "grille") {
                    metal = 0.6f, rough = 0.36f;
                } else if (cm.name == "trim") {
                    rough = 0.55f, reflect = 0.40f;  // black plastic, grained
                } else if (cm.name.find("Under") != std::string::npos || cm.name.find("Chassis") != std::string::npos) {
                    rough = 0.85f, reflect = 0.35f;  // dirty steel and black plastic under the car
                } else if (cm.name.find("Interior") != std::string::npos) {
                    rough = 0.90f, reflect = 0.40f;  // cloth and grained plastic
                }
                auto tm = Material(color, metal, rough, 0.0f, 0.0f, cm.emissive);
                tm->ClearCoat          = coat;
                tm->ClearCoatRoughness = coatRough;
                tm->Reflectance        = reflect;
                tm->Glass              = glass;
                if (!cm.albedo.empty() && !cm.paint && !cm.paint2) {
                    auto& tex = files[folder + cm.albedo];
                    if (!tex && std::filesystem::exists(folder + cm.albedo)) tex = se::Texture::Create(folder + cm.albedo);
                    if (tex) tm->Albedo = tex;
                }
                v.entity = Spawn("car" + std::to_string(index) + "_" + part.name + "_" + std::to_string(mi), v.array, tm);
                BuildCarLods(v, car.body.Parts()[pi].meshes[mi]);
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
                    if (wm.piece == WeaponPiece::Magazine) v->entities.push_back(Spawn("dropped_magazine", wm.mesh, wm.look));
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
        // LOCO_NIGHT_VISION=0: the night as it is, for looking at its light (scripts\scene.ps1 -NoNightVision).
        char*  off = nullptr;
        size_t len = 0;
        const bool never = _dupenv_s(&off, &len, "LOCO_NIGHT_VISION") == 0 && off && off[0] == '0';
        std::free(off);
        if (nightKnown_ || night) nightVision_ = night && !never;
        night_      = night;
        nightKnown_ = true;
    }
    int zoneIndex = -1;
    for (size_t i = 0; i < sim.GetLevel().zones.size(); ++i) {
        if (&sim.GetLevel().zones[i] == zone) zoneIndex = static_cast<int>(i);
    }
    zoneIndex_    = zoneIndex;
    zoneSkyLight_ = zone ? zone->skyLight : 1.0f;
    zoneSun_      = zone ? zone->sun : 1.0f;
    zoneOpenSky_  = zone && zone->openSky;
    zoneAmbient_  = zone ? zone->ambient : 1.0f;
    zoneExposure_ = zone ? zone->exposure : 0.0f;
    zoneHaze_     = zone ? zone->haze : 0.0f;
    zoneAirLight_ = zone ? zone->airLight : glm::vec3(-1.0f);
    zoneFog_[0]   = zone ? zone->fogDensity : settings.outdoorFog;
    zoneFog_[1]   = zone ? zone->fogFalloff : settings.outdoorFogFalloff;
    zoneFog_[2]   = zone ? zone->fogBase : 0.0f;
    zoneFogFar_   = zone ? zone->fogFar : 600.0f;
    zoneDust_     = zone ? zone->dust : 0.0f;
    SyncDay(sim);
    if (zoneIndex != probeZone_) {
        probeZone_ = zoneIndex;
        auto& sceneRenderer = se::Application::Get().GetRenderer().GetSceneRenderer();
        // The zone's probes; outside every zone, the world volume of what lies outside them (the
        // last). World GI off (SetWorldGi, LOCO_WORLD_GI=0): no world volumes, the sky as if
        // nothing stood round, to compare.
        const bool worldOff = !worldGi_;
        const size_t slot = zoneIndex >= 0 ? static_cast<size_t>(zoneIndex) : sim.GetLevel().zones.size();
        if (slot < probes_.size() && !probes_[slot].Empty() && !(worldOff && probes_[slot].World())) {
            const ProbeVolume&                  v = probes_[slot];
            se::SceneRenderer::LightProbeVolume out;
            out.Min    = v.min;
            out.Max    = v.max;
            out.CountX = v.nx, out.CountY = v.ny, out.CountZ = v.nz;
            out.NormalOffset = kProbeSurfaceOffset;
            out.SkyRef       = v.skyRef;
            out.Red = v.r, out.Green = v.g, out.Blue = v.b;
            out.Sky = v.sky, out.SkyOpen = v.skyOpen;
            out.BrickSide = v.Bricks() > 0 ? v.brickSide : 0, out.Cells = v.cells;
            // How far each probe sees, tile by tile, into one picture.
            if (!v.reach.empty()) {
                const int    T = v.reachTile, perRow = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(v.Total()))));
                const int    rows = static_cast<int>((v.Total() + static_cast<size_t>(perRow) - 1) / static_cast<size_t>(perRow));
                out.ReachTile = T, out.ReachPerRow = perRow, out.ReachWidth = perRow * T, out.ReachHeight = rows * T;
                out.ReachMax  = v.reachMax;
                out.Reach.assign(static_cast<size_t>(out.ReachWidth) * static_cast<size_t>(out.ReachHeight) * 2, -1.0f);
                for (size_t probe = 0; probe < v.Total(); ++probe) {
                    const size_t ox = (probe % static_cast<size_t>(perRow)) * static_cast<size_t>(T), oy = (probe / static_cast<size_t>(perRow)) * static_cast<size_t>(T);
                    for (int ty = 0; ty < T; ++ty) {
                        const float* from = &v.reach[(probe * static_cast<size_t>(T * T) + static_cast<size_t>(ty * T)) * 2];
                        std::copy(from, from + T * 2, out.Reach.begin() + static_cast<std::ptrdiff_t>(((oy + static_cast<size_t>(ty)) * static_cast<size_t>(out.ReachWidth) + ox) * 2));
                    }
                }
            }
            sceneRenderer.SetLightProbes(out);
        } else {
            sceneRenderer.ClearLightProbes();
        }
        std::vector<se::SceneRenderer::ReflectionProbe> rooms;
        if (zoneIndex >= 0 && static_cast<size_t>(zoneIndex) < reflections_.size()) {
            for (const RoomReflection& r : reflections_[static_cast<size_t>(zoneIndex)]) {
                se::SceneRenderer::ReflectionProbe p;
                p.Min = r.min, p.Max = r.max, p.Position = r.pos;
                p.Cubemap   = r.cubemap;
                p.MipLevels = r.mips;
                p.Ambient   = r.ambient;
                rooms.push_back(p);
            }
        }
        sceneRenderer.SetReflectionProbes(rooms);
    }
    // (The clock running before its first sky: the photographed one dimmed frame by frame.)
    if (settings.day.on && !liveSky_) appliedLook_ = -1;
    if (const int look = (zoneIndex + 1) * 4 + (night_ ? 2 : 0) + (nightVision_ ? 1 : 0); look != appliedLook_) {
        appliedLook_ = look;
        const auto started = std::chrono::steady_clock::now();
        ApplySettings();
        if (skySinceSwap_ == 0 && skiesMade_ > 1)
            skyWorstApplyMs_ = std::max(skyWorstApplyMs_, std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - started).count());
    }

    // The lamps nearest the camera (the shaders take 96): the torch first (the first spot asking
    // for a shadow map gets one), the goggles' infrared lamp, then what the torch lights sends on.
    auto& renderer = se::Application::Get().GetRenderer().GetSceneRenderer();
    std::vector<se::SceneRenderer::PointLightData> lights;
    {
        const double now = sim.Time();
        const float  dt  = flashlightTime_ < 0.0 ? 0.0f : static_cast<float>(std::clamp(now - flashlightTime_, 0.0, 0.1));
        flashlightTime_  = now;
        const Character& me = sim.Player();
        const bool       on = flashlightOn_ && !me.InVehicle();
        // On the chest by the left shoulder, a hand's breadth out: the rifle's stock and the right
        // hand are on the other side, the left arm below it.
        const glm::vec3 facing = DirFromYaw(me.Yaw());
        const glm::vec3 right  = glm::cross(facing, kUp);
        const glm::vec3 at     = me.ChestWorld() + kUp * 0.16f - right * 0.15f + facing * 0.16f;
        // Where the crosshair is, but no further round than 75 degrees from where the body faces
        // (past that the body stands in the beam).
        glm::vec3 aim = sim.AimPoint() - at;
        if (glm::length(aim) < 1.0f || glm::dot(aim, sim.Camera().Forward()) <= 0.0f) aim = sim.Camera().Forward();
        aim                 = glm::normalize(aim);
        const glm::vec3 flat(aim.x, 0.0f, aim.z);
        const float     across = glm::length(flat);
        const float     maxCos = std::cos(Radians(75.0f));
        if (across > 1e-3f && glm::dot(flat / across, facing) < maxCos) {
            const float side = glm::dot(flat, right) >= 0.0f ? 1.0f : -1.0f;
            aim              = (facing * maxCos + right * (side * std::sin(Radians(75.0f)))) * across + kUp * aim.y;
        }
        // The hand follows the aim a few hundredths of a second late, and does not shake with it.
        torchDir_ = glm::dot(torchDir_, torchDir_) < 0.5f ? aim : glm::normalize(glm::mix(torchDir_, aim, 1.0f - std::exp(-dt / 0.04f)));
        if (boxOfBody_.empty() || boxOfBodyFor_ != sim.GetLevel().boxes.size()) {
            boxOfBody_    = BoxesByBody(sim.GetLevel());
            boxOfBodyFor_ = sim.GetLevel().boxes.size();
        }
        // (LOCO_TORCH_FIX=x,y,z,dx,dy,dz: the torch held at a point of the world, pointing one way,
        // whatever the player and the camera do: for checks.)
        // (LOCO_TORCH_SWING=deg_per_s,from,to: the torch held still turned about the vertical at
        // that rate, from `from` to `to` s of the clock the pictures are taken by (LOCO_CAPTURE_TIMES),
        // held at where it got to after: the game's own time falls behind it while shaders build.)
        static float swing[3] = {0.0f, 0.0f, 0.0f};
        static const bool fixRead = [this] {
            float v[6];
            const char* fix = std::getenv("LOCO_TORCH_FIX");
            if (fix && std::sscanf(fix, "%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
                torchFixed_  = true;
                torchFixAt_  = glm::vec3(v[0], v[1], v[2]);
                torchFixDir_ = glm::normalize(glm::vec3(v[3], v[4], v[5]));
            }
            const char* turn = std::getenv("LOCO_TORCH_SWING");
            if (turn && std::sscanf(turn, "%f,%f,%f", &swing[0], &swing[1], &swing[2]) != 3) swing[0] = 0.0f;
            return true;
        }();
        (void)fixRead;
        glm::vec3 from = at;
        bool      lit  = on;
        if (torchFixed_) {
            from = torchFixAt_, torchDir_ = torchFixDir_, lit = true;
            if (swing[0] != 0.0f) {
                const float turned = Radians(swing[0]) * std::clamp(static_cast<float>(torchClock_) - swing[1], 0.0f, std::max(swing[2] - swing[1], 0.0f));
                torchDir_          = glm::angleAxis(turned, kUp) * torchFixDir_;
            }
        }
        flashlight_.Update(from, torchDir_, lit && torchBounce_, LevelFlashlightCast(sim.Physics(), sim.GetLevel(), boxOfBody_, torchFixed_ ? -1 : me.Id()));
        // What it lights, sent on: into the probes round the player (the engine's LocalGiPass).
        {
            // With the probes following the light on themselves (torchFeedback_), the beam's first
            // bounce alone: the second and third are still worked out, for the checks.
            std::vector<se::LocalGiPatch> patches;
            patches.reserve(flashlight_.Patches().size());
            renderer.SetLocalGiFeedback(torchFeedback_);
            for (const BouncePatch& b : flashlight_.Patches()) {
                if (torchFeedback_ && b.bounce != 1) continue;
                se::LocalGiPatch p;
                p.Position  = b.pos;
                p.Radius2   = b.radius2;
                p.Normal    = b.face;
                p.Range     = b.range;
                p.Intensity = b.intensity;
                patches.push_back(p);
            }
            // The probes are placed by where one stands (a torch held still is taken as held at
            // the chest, 1.4 m over the floor), moved along the ground up to 3 m towards where the
            // beam's light falls: the fine probes reach 5.75 m each way, and down a corridor the
            // light lands 4 to 8 m ahead, where the coarse ones (2 m apart) could not hold it.
            glm::vec3 feet = torchFixed_ ? torchFixAt_ - kUp * 1.4f : me.Position();
            {
                glm::vec3 lit(0.0f);
                float     sum = 0.0f;
                for (const BouncePatch& b : flashlight_.Patches()) {
                    if (b.bounce != 1) continue;
                    const float w = b.intensity.x + b.intensity.y + b.intensity.z;
                    lit += b.pos * w, sum += w;
                }
                if (sum > 0.0f) {
                    glm::vec3 toward = lit / sum - feet;
                    toward.y         = 0.0f;
                    const float reach = glm::length(toward);
                    if (reach > 3.0f) toward *= 3.0f / reach;
                    feet += toward;
                }
            }
            renderer.SetLocalGi(patches, feet, dt);
            // (What the beam lights on what stands still is bounced by those probes: the screen's
            // own bounce, a few rays to the pixel, must not take it again and grain it.)
            const FlashlightSettings& t = flashlight_.Settings();
            renderer.SetLocalGiLight(from, torchDir_, std::cos(Radians(t.spillAngle)), lit && torchBounce_ ? t.range : 0.0f);
            // Bodies within 12 m, as the physics has them: each limb a capsule that shades the first
            // bounce (LOCO_TORCH_FIRST=0: the first bounce left to the probes, no such shade).
            static const bool firstOn = [] {
                const char* v = std::getenv("LOCO_TORCH_FIRST");
                return !(v && v[0] == '0');
            }();
            std::vector<se::LocalGiPass::Blocker> blockers;
            if (firstOn && torchFeedback_ && !patches.empty()) {
                const PhysicsWorld& physics = sim.Physics();
                const glm::vec3     round   = me.Position();
                physics.ForEachBody([&](int id) {
                    if (physics.Tag(id).kind != BodyKind::RagdollBone || static_cast<int>(blockers.size()) >= se::LocalGiPass::kMaxBlockers) return;
                    const Xform pose = physics.GetPose(id);
                    if (glm::distance(pose.pos, round) > 12.0f) return;
                    const ShapeDesc&      s = physics.Shape(id);
                    se::LocalGiPass::Blocker b;
                    b.A = b.B = pose.pos;
                    if (s.type == ShapeDesc::Capsule) {
                        const glm::vec3 half = pose.rot * glm::vec3(0.0f, 0.5f * s.height, 0.0f);
                        b.A = pose.pos - half, b.B = pose.pos + half, b.Radius = s.radius;
                    } else if (s.type == ShapeDesc::Sphere) {
                        b.Radius = s.radius;
                    } else if (s.type == ShapeDesc::Box) {
                        // (A box as the capsule along its longest side, as thick as the other two.)
                        int along = 0;
                        for (int a = 1; a < 3; ++a)
                            if (s.half[a] > s.half[along]) along = a;
                        const float thick = 0.5f * (s.half[(along + 1) % 3] + s.half[(along + 2) % 3]);
                        glm::vec3   axis(0.0f);
                        axis[along]       = std::max(s.half[along] - thick, 0.0f);
                        const glm::vec3 h = pose.rot * axis;
                        b.A = pose.pos - h, b.B = pose.pos + h, b.Radius = thick;
                    } else {
                        return;
                    }
                    blockers.push_back(b);
                });
            }
            renderer.SetLocalGiBlockers(blockers, firstOn && torchFeedback_);
        }
        if (lit) {
            const FlashlightSettings& t = flashlight_.Settings();
            se::SceneRenderer::PointLightData beam;
            beam.Position   = from;
            beam.Direction  = torchDir_;
            beam.Range      = t.range;
            beam.Color      = t.color;
            beam.Intensity  = t.intensity;
            beam.ConeCos    = std::cos(Radians(t.spillAngle));
            beam.CoreCos    = std::cos(Radians(t.coreAngle));
            beam.Spill      = t.spill;
            beam.Volumetric = 0.5f;
            lights.push_back(beam);
        }
    }
    if (nightVision_ && settings.irLamp > 0.0f) {
        se::SceneRenderer::PointLightData ir;
        ir.Position  = sim.Player().Position() + glm::vec3(0.0f, 1.75f, 0.0f);
        ir.Range     = 12.0f;
        ir.Color     = glm::vec3(1.0f);
        ir.Intensity = settings.irLamp;
        lights.push_back(ir);
    }
    // A burst's flash: a lamp where it went off, bright for a few hundredths of a second.
    for (const Blast& b : sim.Blasts()) {
        if (b.age > 0.30f || static_cast<int>(lights.size()) >= 6) continue;
        se::SceneRenderer::PointLightData flash;
        flash.Position  = b.pos + glm::vec3(0.0f, 0.6f, 0.0f);
        flash.Range     = b.radius * 3.0f;
        flash.Color     = glm::vec3(1.0f, 0.62f, 0.28f);
        flash.Intensity = 60.0f * (1.0f - glm::smoothstep(0.03f, 0.30f, b.age));
        lights.push_back(flash);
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
        // The exposure follows the picture, as an eye does: indoors it opens up and the view out
        // of the window goes bright. By night it opens less: a night stays a night.
        if (auto* tone = post->GetPass<se::TonemappingPass>()) {
            // (LOCO_AUTOEXPOSURE=0: a fixed exposure, so that two pictures can be compared.)
            static const bool fixedExposure = [] {
                const char* v = std::getenv("LOCO_AUTOEXPOSURE");
                return v && v[0] == '0';
            }();
            // A place's own exposure: with the eye-like exposure, how much further it may open up
            // in the place's shade (a wood's), the open sky at its edge still seen as anywhere
            // else; with a fixed exposure, that exposure.
            const bool  eye  = settings.autoExposure && !fixedExposure;
            const float zone = zoneExposure_ > 0.0f ? zoneExposure_ : 1.0f;
            // Light as it is: sRGB's encoding and Khronos PBR Neutral, which shows a lit colour as
            // it is up to 0.76 and only compresses what is brighter. Against ACES on the city,
            // beach and wood (2026-12-07): 1 to 1.3 stops more range, a third more colour, and
            // no grey veil over the shade. LOCO_TONEMAP=<n> picks another (se::TonemapOperator).
            tone->SetOutputSrgb(physical_);
            static const int curve = [] {
                const char* v = std::getenv("LOCO_TONEMAP");
                return v && v[0] ? std::atoi(v) : -1;
            }();
            tone->SetOperator(curve >= 0 ? static_cast<se::TonemapOperator>(curve) : physical_ ? se::TonemapOperator::PbrNeutral : se::TonemapOperator::ACES);
            // The key is the scene's mean brought to the screen. With that curve 0.22 lands near
            // code 118, inside sunlit photos' 122-159 once the sky's share is in; a lit night
            // street's photos sit at 54-77, key 0.08. The older gamma curve needed its own.
            // The day's clock takes it from the day's to the night's as the night falls.
            const float dark = night_ ? 1.0f : settings.day.on ? dayLight_.night : 0.0f;
            const float key  = physical_ ? glm::mix(0.22f, 0.08f, dark) : glm::mix(0.22f, 0.10f, dark);
            tone->SetAutoExposure(eye, key, glm::mix(0.45f, 0.8f, dark), glm::mix(2.8f * std::max(zone, 1.0f), 7.0f, dark));
            // Stops more or less (RenderSettings::exposureEv): the debug window's, or the engine's
            // own tone mapping slider when it was moved since this was last set (it is read back as
            // stops, not set over every frame).
            const float base = 0.898f * (eye ? 1.0f : zone);
            if (toneSet_ > 0.0f && std::abs(tone->GetExposure() - toneSet_) > 1e-4f)
                settings.exposureEv = std::clamp(std::log2(std::max(tone->GetExposure(), 1e-3f) / base), -8.0f, 8.0f);
            toneSet_ = base * std::exp2(settings.exposureEv);
            tone->SetExposure(toneSet_);
        }
    }
    // The air of the place: what it scatters of the sun and the lamps (mist round a street lamp).
    const glm::vec3 nightAir = glm::vec3(0.004f, 0.006f, 0.010f);
    glm::vec3       airLight = night_ ? nightAir : zoneAirLight_.x >= 0.0f ? zoneAirLight_ : glm::vec3(0.30f, 0.38f, 0.50f);
    if (settings.day.on && !night_) airLight = glm::mix(airLight * dayLight_.skyLight, nightAir, dayLight_.night);
    // LOCO_FOG_SCALE: the air's haze and fog times this (0: clear air), to measure what the air
    // takes from a picture's contrast.
    static const float fogScale = [] {
        const char* v = std::getenv("LOCO_FOG_SCALE");
        return v && v[0] ? static_cast<float>(std::atof(v)) : 1.0f;
    }();
    renderer.SetVolumetric(settings.volumetric ? zoneHaze_ * fogScale : 0.0f, airLight);
    renderer.SetHeightFog(settings.volumetric ? zoneFog_[0] * fogScale : 0.0f, zoneFog_[1], zoneFog_[2], zoneFogFar_);
    // LOCO_AIR_KEEP: the share of the air kept from the frames before (se::VolumetricPass::Keep;
    // 0: each frame's alone, grainy, to compare).
    static const float airKeep = [] {
        const char* v = std::getenv("LOCO_AIR_KEEP");
        return v && v[0] ? static_cast<float>(std::atof(v)) : -1.0f;
    }();
    if (airKeep >= 0.0f)
        if (auto* post = renderer.GetPostProcessPipeline())
            if (auto* air = post->GetPass<se::VolumetricPass>()) air->Keep() = airKeep;
    // The camera under water: the water's own light and colour take the place of the air's.
    {
        se::UnderwaterSettings under;
        const Water*           water = sim.GetWater();
        const glm::vec3        cam   = eyeSet_ ? eye_ : sim.Camera().Position();  // (the camera drawn from)
        float                  top   = 0.0f;
        const int              vol   = water ? water->VolumeAt(cam.x, cam.z) : -1;
        if (vol >= 0 && water->Surface(cam.x, cam.z, top) && cam.y < top - 0.03f) {
            const WaterVolume& v = water->Volumes()[vol];
            // Red goes first, then green, blue last: each colour lost as the tint says, scaled so
            // that the colour that carries furthest is down to 1/e at the water's clarity.
            const glm::vec3 lost = -glm::log(glm::max(v.tint, glm::vec3(0.02f)));
            const float     least = std::max(std::min(lost.x, std::min(lost.y, lost.z)), 1e-3f);
            const glm::vec3 ratio = lost / least;
            under.Enabled    = true;
            under.Surface    = top;
            under.Extinction = glm::pow(ratio, glm::vec3(1.5f)) / std::max(v.clarity, 1.0f);
            under.Down       = under.Extinction * 0.8f;
            const float dark = night_ ? 1.0f : settings.day.on ? dayLight_.night : 0.0f;
            under.Glow       = v.tint * (0.32f * zoneSun_ * glm::mix(1.0f, 0.03f, dark));
            under.Shafts     = 1.0f - dark;
            // (no air haze down there)
            renderer.SetVolumetric(0.0f, glm::vec3(0.0f));
            renderer.SetHeightFog(0.0f, zoneFog_[1], zoneFog_[2], zoneFogFar_);
        }
        underwater_ = under.Enabled;
        renderer.SetUnderwater(under);
    }
    // The ripples and the foam of what goes on in the water, round the eye: the simulation's map
    // of them sent up as a texture each frame, over the water of whichever level draws it.
    sim.SetRippleFocus(eyeSet_ ? eye_ : sim.Camera().Position());
    if (WaterRipples* rip = sim.Ripples(); rip && (islands_ || waterDraw_)) {
        const int n = rip->Cells();
        if (rippleCells_ != n) {
            se::SceneRenderer::DeleteTexture(rippleTex_);
            rippleTex_ = se::SceneRenderer::CreateShadingMap(n, n), rippleCells_ = n;
        }
        se::SceneRenderer::UpdateShadingMap(rippleTex_, rip->Texels().data(), n, n);
        if (!foamTried_) {
            foamTried_ = true;
            if (const std::string f = Nature::Get().Path("water.foam"); !f.empty()) foamLace_ = se::Texture::Create(f);
        }
        const uint32_t lace = foamLace_ && foamLace_->IsValid() ? foamLace_->GetId() : 0;
        if (islands_) islands_->SetWaterMap(rippleTex_, rip->Rect(), lace, 3.2f);
        if (waterDraw_) waterDraw_->SetWaterMap(rippleTex_, rip->Rect(), lace, 3.2f);
    }
    // And the dust hanging in it, seen where a sunbeam or a lamp's cone crosses it (LOCO_DUST=0: none).
    static const bool dustOff = [] {
        const char* v = std::getenv("LOCO_DUST");
        return v && v[0] == '0';
    }();
    renderer.SetDust(settings.volumetric && !dustOff ? zoneDust_ : 0.0f);
    renderer.SetSpotShadowsEnabled(settings.lampShadows);
    // The shadow of what touches, through the picture's depth (LOCO_CONTACT=0: none).
    static const bool contactOff = [] {
        const char* v = std::getenv("LOCO_CONTACT");
        return v && v[0] == '0';
    }();
    renderer.SetContactShadows(contactOff ? 0.0f : 0.25f);
    // Light bounced off what moves (LOCO_BOUNCE=0: none).
    static const bool bounceOff = [] {
        const char* v = std::getenv("LOCO_BOUNCE");
        return v && v[0] == '0';
    }();
    renderer.SetScreenBounce(bounceOff ? 0.0f : 2.0f);
    // The light the level's ground sends back up under an open sky: the sun's on level ground,
    // times a ground's colour (concrete, tarmac: 0.4). The sky's picture does not hold it (the
    // test level's is a forest, dark below the horizon), and a body with its back to the sun was
    // near black. Only where nothing is baked (the shader sees to that). LOCO_GROUND_BOUNCE=0: none.
    static const bool groundOff = [] {
        const char* v = std::getenv("LOCO_GROUND_BOUNCE");
        return v && v[0] == '0';
    }();
    {
        // (The light from afar as it is now: the sun, or the moon, with the hour's colour.)
        const glm::vec3 toSun = sun_.IsValid() ? sun_.GetComponent<se::TransformComponent>().GetForward() : glm::vec3(0.0f, 1.0f, 0.0f);
        const auto&     dl    = sun_.GetComponent<se::DirectionalLightComponent>();
        const glm::vec3 sun   = dl.Color * dl.Intensity;
        renderer.SetGroundBounce(groundOff ? glm::vec3(0.0f) : sun * (0.4f * std::max(toSun.y, 0.0f)));
    }
    // The light baked under the level's own sun, out in the open, as the day turns: the share of
    // it that came from the sun goes with the sun on the ground now (its colour too), the share
    // from the sky with the sky's light, and by night what the moon and the night sky give. Rooms
    // keep what was baked for them (their lamps are in it).
    {
        const bool outdoors = zoneIndex < 0 || zoneOpenSky_;
        if (settings.day.on && outdoors && !night_) {
            const float     noonSin = std::max(std::sin(Radians(std::max(settings.sunAngles.x, 1.0f))), 0.05f);
            const float     ground  = dayLight_.moon ? 0.0f : dayLight_.sunUp * std::max(dayLight_.toSun.y, 0.0f) / noonSin;
            const glm::vec3 scale   = 0.65f * dayLight_.sunTint * ground + glm::vec3(0.35f * dayLight_.skyLight) +
                                    glm::vec3(0.5f * dayLight_.night * settings.nightIbl / std::max(settings.iblIntensity, 1e-3f));
            renderer.SetBakedLightScale(glm::min(scale, glm::vec3(1.5f)), true);
        } else {
            renderer.SetBakedLightScale(glm::vec3(1.0f), false);
        }
        // Stars over the sky worked out from the sun, as the night comes (a bright one some tens
        // of times the sky straight up then).
        const float dark = settings.day.on && !night_ ? dayLight_.night : 0.0f;
        renderer.SetStars(liveSky_ && PhysicalSkyOn() ? dark * dark * settings.starLight * std::max(skyZenith_, 1e-4f) : 0.0f);
    }
    // A rough surface's reflection of the screen blurred by its roughness (LOCO_SSR_BLUR=0: sharp, as it was).
    static const bool blurOff = [] {
        const char* v = std::getenv("LOCO_SSR_BLUR");
        return v && v[0] == '0';
    }();
    renderer.SetReflectionBlur(!blurOff);
    // The lamps sorted by where in the view they reach (LOCO_CLUSTERS=0: every lamp for every pixel).
    // LOCO_CLUSTERS=1: sorted whatever their number (it pays from two dozen lamps on, and is on
    // by itself from there).
    static const int clusters = [] {
        const char* v = std::getenv("LOCO_CLUSTERS");
        return !v || !v[0] ? -1 : v[0] == '0' ? 0 : 1;
    }();
    renderer.SetLightClusters(clusters != 0, clusters == 1 ? 1 : 24);
    // The lens and the shutter, for filmed scenes (off in play). LOCO_DOF="focus,range" in metres
    // ("4,1": sharp from 3 to 5 m); LOCO_MOTION_BLUR=0.5: the shutter open half the frame.
    static const glm::vec3 lens = [] {
        glm::vec3   v(0.0f);
        const char* dof = std::getenv("LOCO_DOF");
        if (dof && dof[0]) {
            char* end = nullptr;
            v.x       = std::strtof(dof, &end);
            v.y       = end && *end == ',' ? std::strtof(end + 1, nullptr) : 1.0f;
        }
        const char* blur = std::getenv("LOCO_MOTION_BLUR");
        if (blur && blur[0]) v.z = std::strtof(blur, nullptr);
        return v;
    }();
    renderer.SetDepthOfField(lens.x, lens.y, lens.x > 0.0f ? 0.012f : 0.0f);
    // Behind a car at speed the sides of the picture streak a little (the middle, where the car and
    // the road ahead are, stays sharp): from 70 km/h, a fifth of a film camera's shutter at 250.
    if (const Car* car = sim.PlayerCar(); car && lens.z <= 0.0f) {
        const float fast = Saturate((car->vehicle.Telemetry().speedKmh - 70.0f) / 180.0f);
        renderer.SetMotionBlur(0.22f * fast, 1.0f);
    } else {
        renderer.SetMotionBlur(lens.z);
    }
}

void RenderWorld::AddBulletHole(const glm::vec3& point, const glm::vec3& normal, float depth, float size) { marks_.AddBulletHole(point, normal, depth, size); }

// What a round that went through a body throws on the wall behind it: one spatter where its line
// meets the wall, larger and fainter the further the wall is (the spray has spread, and thinned).
void RenderWorld::AddBloodSpatter(Simulation& sim, const glm::vec3& from, const glm::vec3& dir) {
    RayHit hit;
    if (!sim.Physics().Raycast(from + dir * 0.05f, from + dir * 3.6f, hit, Layer::Static)) return;
    const float far_ = glm::distance(from, hit.point);
    marks_.AddBlood(hit.point, hit.normal, 0.09f + 0.07f * far_);
}

// The marks on the scenery (world/Marks.h): the tyres' skids laid as the cars slide, then the ones
// in sight given to the renderer. LOCO_DECALS=0: none drawn.
void RenderWorld::SyncMarks(Simulation& sim) {
    marks_.UpdateSkids(sim.Cars());
    static const bool off = [] {
        const char* v = std::getenv("LOCO_DECALS");
        return v && v[0] == '0';
    }();
    auto& scene = se::Application::Get().GetRenderer().GetSceneRenderer();
    // (From the eye the picture is drawn from. From the player's own camera, a picture taken from
    // anywhere else had the marks near the player and none near itself: they went with the player
    // as the player went.) The frustum is the last frame's: widened by a little for a camera
    // turning fast.
    MarkView view;
    view.eye      = eyeSet_ ? eye_ : sim.Camera().Position();
    view.viewProj = scene.GetViewProjection();
    // (A perspective's last row is the eye's way, a unit vector; before the first frame it is nothing.)
    view.frustum  = glm::length(glm::vec3(view.viewProj[0][3], view.viewProj[1][3], view.viewProj[2][3])) > 0.5f;
    view.margin   = 0.15f;
    marks_.SetView(view, sim.Time());
    std::vector<se::SceneRenderer::Decal> shown;
    if (!off) {
        for (const Mark& m : marks_.Shown(sim.GetLevel(), view, se::SceneRenderer::kMaxDecals)) {
            se::SceneRenderer::Decal d;
            d.Position  = m.pos;
            d.Rotation  = m.rot;
            d.Half      = m.half;
            d.Color     = m.color;
            d.Kind      = m.kind;
            d.Roughness = m.roughness;
            shown.push_back(d);
        }
    }
    decalsShown_ = static_cast<int>(shown.size());
    scene.SetDecals(shown);
}

void RenderWorld::UpdateFx(Simulation& sim, float dt) {
    fx_.Update(dt, sim.Physics());
    trails_.Update(dt);
    if (dt <= 0.0f) return;
    // Blood where its drops fell: one drop in two leaves a mark, each its own size.
    for (const Particles::Landed& l : fx_.Landings()) {
        const float h = BlastHash(static_cast<uint32_t>(l.pos.x * 977.0f) ^ static_cast<uint32_t>(l.pos.z * 613.0f + l.pos.y * 211.0f));
        // (The fine spray out of an exit wound leaves specks, not splashes.)
        if (l.size < 0.0055f) marks_.AddBlood(l.pos, l.normal, 0.014f + 0.03f * h + l.size);
        else if (h < 0.55f) marks_.AddBlood(l.pos, l.normal, 0.03f + 0.10f * h + l.size * 2.0f);
    }
    fx_.Landings().clear();
    // And the pool under someone who lies dead: once they lie still.
    bled_.resize(sim.Characters().size(), 0.0f);
    for (size_t i = 0; i < sim.Characters().size(); ++i) {
        const Character& ch = *sim.Characters()[i];
        if (ch.State() != BodyState::Dead) {
            bled_[i] = 0.0f;
            continue;
        }
        if (bled_[i] < 0.0f) continue;
        bled_[i] += dt;
        if (bled_[i] < 2.5f) continue;
        RayHit          hit;
        const glm::vec3 chest = ch.ChestWorld();
        if (sim.Physics().Raycast(chest + kUp * 0.1f, chest - kUp * 1.2f, hit, Layer::Static)) marks_.AddBlood(hit.point, hit.normal, 0.34f + 0.12f * BlastHash(static_cast<uint32_t>(i) * 31u + 5u));
        bled_[i] = -1.0f;
    }
    for (const auto& carPtr : sim.Cars()) {
        const Car&      car  = *carPtr;
        const Vehicle&  v    = car.vehicle;
        const auto&     spec = car.def.spec;
        const glm::vec3 vel  = v.Velocity();
        for (int w = 0; w < 4; ++w) {
            const WheelState& ws = v.Wheel(w);
            if (ws.detached || ws.load <= 0.0f) continue;
            // Smoke where the tyre slides fast over the road (a burnout, a drift, a locked wheel).
            const float slideSpeed = std::abs(ws.slipRatio) * std::max(glm::length(vel), 1.0f) + std::abs(std::sin(ws.slipAngle)) * glm::length(vel);
            const float amount     = Saturate((ws.slide - 0.3f) / 0.5f) * Saturate((slideSpeed - 3.0f) / 8.0f);
            if (amount > 0.01f) fx_.TyreSmoke(ws.contact, vel, amount, dt);
        }
        if (v.EngineOn()) {
            const glm::vec3 back = v.ToWorld({0.0f, 0.0f, -1.0f}) - v.ToWorld(glm::vec3(0.0f));
            const glm::vec3 pipe = v.ToWorld({-0.32f * spec.size.x, spec.groundClearance + 0.12f, -0.5f * spec.size.z + 0.05f});
            fx_.Exhaust(pipe, back, vel, v.Telemetry().throttle, dt);
            fx_.EngineSmoke(v.ToWorld({0.0f, spec.size.y * 0.62f, spec.size.z * 0.33f}), vel, v.EngineHealth(), dt);
            // Badly hit, it burns: a plume of black smoke stands over the bonnet (a volume, as the clouds are).
            if (v.EngineHealth() < 0.3f) fx_.SmokeColumn(1000 + static_cast<int>(&carPtr - &sim.Cars()[0]), v.ToWorld({0.0f, spec.size.y + 2.6f, spec.size.z * 0.3f}), (0.3f - v.EngineHealth()) / 0.3f + 0.35f, dt);
        }
    }
}

// The strap as a flat webbing ribbon 38 mm wide along the rope's points: its face lies on the body
// where the strap is on it (turned to face out of the nearest capsule), and elsewhere carries on
// the way it lay at the point before (no twist of its own). Both faces are drawn.
void RenderWorld::SyncStrap(CharacterVisual& v, const Character& c) {
    const Sling& sling = c.GunSling();
    static const std::vector<glm::vec3> kNone;
    DrawRibbon(v.strap, sling.StrapShown() ? sling.Rope().Points() : kNone, sling.Body(), {0.13f, 0.12f, 0.09f}, 0.019f, 0.0015f, "gun_strap");
}

void RenderWorld::DrawRibbon(Ribbon& v, const std::vector<glm::vec3>& pts, const std::vector<se::RopeCapsule>& body, const glm::vec3& colour, float halfWidth,
                             float halfThick, const char* name, const std::vector<float>& twist) {
    const int n = static_cast<int>(pts.size());
    if (n < 2) {
        if (v.entity.IsValid()) v.entity.GetComponent<se::MeshRenderComponent>().IsVisible = false;
        return;
    }
    if (!v.entity.IsValid() || v.points != n) {
        if (v.entity.IsValid()) scene_->DestroyEntity(v.entity);
        v.points = n;
        v.verts.assign(static_cast<size_t>(n) * 4 * 8, 0.0f);
        v.vb = std::make_shared<se::VertexBuffer>(static_cast<uint32_t>(v.verts.size() * sizeof(float)));
        v.vb->SetLayout(se::BufferLayout({{se::ShaderDataType::Float3, "a_Position"}, {se::ShaderDataType::Float3, "a_Normal"}, {se::ShaderDataType::Float2, "a_TexCoord"}}));
        std::vector<uint32_t> idx;
        for (int i = 0; i + 1 < n; ++i) {
            const uint32_t a = static_cast<uint32_t>(i * 4), b = static_cast<uint32_t>((i + 1) * 4);
            idx.insert(idx.end(), {a, b, a + 1, a + 1, b, b + 1});              // the face out (+n)
            idx.insert(idx.end(), {a + 2, a + 3, b + 2, a + 3, b + 3, b + 2});  // the face in (-n)
        }
        auto ib = std::make_shared<se::IndexBuffer>(idx.data(), static_cast<uint32_t>(idx.size()));
        auto va = std::make_shared<se::VertexArray>();
        va->AddVertexBuffer(v.vb);
        va->SetIndexBuffer(ib);
        v.entity = Spawn(name, va, Material(colour, 0.0f, 0.88f));
    }
    v.entity.GetComponent<se::MeshRenderComponent>().IsVisible = true;
    glm::vec3 mid(0.0f);
    for (const glm::vec3& p : pts) mid += p;
    mid /= static_cast<float>(n);
    glm::vec3 face(0.0f);
    float     along = 0.0f;
    for (int i = 0; i < n; ++i) {
        const glm::vec3 t = SafeNormalize(pts[static_cast<size_t>(std::min(i + 1, n - 1))] - pts[static_cast<size_t>(std::max(i - 1, 0))], kUp);
        // Out of the nearest capsule it lies on (within 3 cm of it), else as it lay before.
        glm::vec3 out(0.0f);
        float     nearest = 0.03f;
        for (const se::RopeCapsule& cap : body) {
            const glm::vec3 ab = cap.b - cap.a;
            const float     l2 = glm::dot(ab, ab);
            const glm::vec3 on = l2 > 1e-12f ? cap.a + ab * std::clamp(glm::dot(pts[static_cast<size_t>(i)] - cap.a, ab) / l2, 0.0f, 1.0f) : cap.a;
            const glm::vec3 d  = pts[static_cast<size_t>(i)] - on;
            const float     gap = glm::length(d) - cap.radius;
            if (gap < nearest && glm::length(d) > 1e-5f) nearest = gap, out = glm::normalize(d);
        }
        if (glm::length(out) < 0.5f) out = glm::length(face) > 0.5f ? face : SafeNormalize(glm::cross(t, kUp), kFwd);
        out  = SafeNormalize(out - t * glm::dot(out, t), SafeNormalize(glm::cross(t, kUp), kFwd));
        face = out;
        if (static_cast<int>(twist.size()) == n && twist[static_cast<size_t>(i)] != 0.0f) out = glm::angleAxis(Radians(twist[static_cast<size_t>(i)]), t) * out;
        const glm::vec3 w = glm::cross(t, out) * halfWidth;
        if (i > 0) along += glm::distance(pts[static_cast<size_t>(i)], pts[static_cast<size_t>(i - 1)]);
        const glm::vec3 p = pts[static_cast<size_t>(i)] - mid;
        auto put = [&](int k, const glm::vec3& at, const glm::vec3& nrm, float u) {
            float* f = &v.verts[(static_cast<size_t>(i) * 4 + static_cast<size_t>(k)) * 8];
            f[0] = at.x, f[1] = at.y, f[2] = at.z, f[3] = nrm.x, f[4] = nrm.y, f[5] = nrm.z, f[6] = along * 8.0f, f[7] = u;
        };
        put(0, p + w + out * halfThick, out, 0.0f);
        put(1, p - w + out * halfThick, out, 1.0f);
        put(2, p + w - out * halfThick, -out, 0.0f);
        put(3, p - w - out * halfThick, -out, 1.0f);
    }
    v.vb->SetData(v.verts.data(), static_cast<uint32_t>(v.verts.size() * sizeof(float)));
    SetWorld(v.entity, glm::translate(glm::mat4(1.0f), mid));
}

void RenderWorld::Sync(Simulation& sim) {
    PollBake(sim);
    se::Application::Get().GetRenderer().GetSceneRenderer().SetShadingTime(static_cast<float>(sim.Time()));
    fxData_.clear();
    fx_.Fill(fxData_);
    trails_.Fill(fxData_);
    // The water thrown up (Simulation::Spray): each handful as the drops it is broken into, drawn
    // long along the way it flies (what a shutter open a sixtieth of a second has of it), white with
    // the light the drops turn back; the mist round a splash faint and soft.
    if (const WaterSpray* spray = sim.Spray()) {
        for (const WaterSpray::Drop& d : spray->Drops()) {
            if (d.age < 0.0f) continue;
            se::SceneRenderer::ParticleData p;
            const float t = std::clamp(d.age / std::max(d.life, 1e-3f), 0.0f, 1.0f);
            p.Position = d.pos;
            p.Velocity = d.vel;
            p.Seed     = d.seed;
            p.Age      = t;
            p.Rotation = d.seed * 6.2832f;
            if (d.mist) {
                p.Kind  = static_cast<float>(se::SceneRenderer::kParticleSmoke);
                p.Size  = d.size * (1.0f + 1.5f * t);
                p.Color = glm::vec4(0.86f, 0.9f, 0.92f, 0.22f * (1.0f - t) * (1.0f - t));
            } else {
                p.Kind   = static_cast<float>(se::SceneRenderer::kParticleDrop);
                p.Size   = d.size;
                p.Color  = glm::vec4(0.8f, 0.86f, 0.88f, 0.8f);
                p.Streak = 1.0f / 60.0f;
            }
            fxData_.push_back(p);
        }
    }
    se::Application::Get().GetRenderer().GetSceneRenderer().SetParticles(fxData_);
    {
        // The level's clouds (the nearest, where it has more than one).
        static const bool off = [] {
            const char* v = std::getenv("LOCO_CLOUDS");
            return v && v[0] == '0';
        }();
        se::CloudSettings cs;
        const float       now = static_cast<float>(sim.Time());
        int               seed = 0;
        for (const LevelClouds& c : sim.GetLevel().clouds) {
            if (off) break;
            ++seed;
            if (!c.bank) {  // the sky's layer
                cs.Layer     = true;
                cs.LayerBase = c.min.y, cs.LayerTop = c.max.y;
                cs.Coverage  = c.coverage;
                cs.Density   = c.density;
                cs.Scale     = 1.0f / std::max(c.billow, 1.0f);
                cs.Wind      = c.wind;
                cs.DetailScale = 14.0f;
                continue;
            }
            se::CloudVolume v;
            v.Min = c.min, v.Max = c.max;
            v.Density = c.density;
            v.Fill    = c.coverage;
            v.Billow  = c.billow;
            v.Detail  = 7.0f;
            v.Seed    = c.seed >= 0.0f ? c.seed : 0.137f * static_cast<float>(seed);
            v.Drift   = c.wind * now;
            cs.Volumes.push_back(v);
        }
        // LOCO_CLOUD_FADE=<m>: the distance over which a far cloud takes the sky's colour (a check
        // sets it near nothing: the clouds must then vanish into the sky they are drawn over).
        if (const char* fade = std::getenv("LOCO_CLOUD_FADE"); fade && fade[0]) cs.Fade = std::max(static_cast<float>(std::atof(fade)), 1e-3f);
        // Smoke, by the same march (Particles::Smokes): a blast's column, a burning car's plume.
        if (!off) {
            for (const Particles::Smoke& s : fx_.Smokes()) {
                se::CloudVolume v;
                const glm::vec3 half{s.radius, s.radius * (s.key >= 0 ? 2.2f : 1.25f), s.radius};
                v.Min = s.pos - half, v.Max = s.pos + half;
                v.Density = s.density;
                v.Fill    = 0.92f;
                v.Billow  = std::max(s.radius * 3.2f, 2.0f);
                v.Detail  = 5.0f;
                v.Smoke   = true;
                v.Seed    = s.seed;
                v.Color   = s.color;
                v.Age     = s.age / std::max(s.life, 1e-3f);
                v.Drift   = s.drift;
                cs.Volumes.push_back(v);
            }
        }
        if (cs.Layer || !cs.Volumes.empty()) {
            cs.Enabled = true;
            cs.Time    = now;
            // LOCO_CLOUD_SHADE=0: the clouds drawn, the shade they cast left out (to compare).
            static const bool noShade = [] {
                const char* v = std::getenv("LOCO_CLOUD_SHADE");
                return v && v[0] == '0';
            }();
            cs.Shadows = !noShade;
        }
        se::Application::Get().GetRenderer().GetSceneRenderer().SetClouds(cs);
    }
    SyncArrow();
    SyncLights(sim);
    SyncMarks(sim);
    for (size_t f = 0; f < fixtureEntities_.size() && f < sim.Fixtures().size(); ++f) {
        for (size_t p = 0; p < fixtureEntities_[f].size(); ++p) SetWorld(fixtureEntities_[f][p], sim.FixturePartPose(static_cast<int>(f), static_cast<int>(p)).ToMat4());
    }
    // One more person (an officer called in): that one is added; fewer (a new level), all again.
    // (Every one again for one more, the whole game stopped for as long as a model takes to load
    // for each person in it.)
    if (characters_.size() > sim.Characters().size()) Rebuild(sim);
    while (characters_.size() < sim.Characters().size() && AddCharacter(sim, characters_.size())) {
    }
    bool propsChanged = props_.size() != sim.Props().size();
    for (size_t i = 0; i < props_.size() && !propsChanged; ++i) propsChanged = props_[i].name != sim.Props()[i].def.name;
    if (propsChanged) RebuildProps(sim);
    SyncDebris(sim);
    SyncBreakables(sim);
    SyncScene(sim);
    SyncBlasts(sim);
    SelectCarLods(sim);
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

    // Soft bags: the body through its lattice, the strap along its line (worn) or its rope.
    for (size_t i = 0; i < props_.size() && i < sim.Props().size(); ++i) {
        const Prop& p = sim.Props()[i];
        if (!p.soft || !p.soft->Ready() || props_[i].soft.empty()) continue;
        const SoftBag& bag   = *p.soft;
        const Xform    fit   = bag.Pose();
        const Xform    toFit = fit.Inverse();
        const bool     shown = !p.inBag;
        for (SoftVisual& sv : props_[i].soft) {
            for (size_t k = 0; k + 7 < sv.rest.size(); k += 8) {
                const glm::vec3 q = toFit.Apply(bag.Deformed({sv.rest[k], sv.rest[k + 1], sv.rest[k + 2]}));
                sv.verts[k] = q.x, sv.verts[k + 1] = q.y, sv.verts[k + 2] = q.z;
            }
            sv.vb->SetData(sv.verts.data(), static_cast<uint32_t>(sv.verts.size() * sizeof(float)));
            SetWorld(sv.entity, fit.ToMat4());
            sv.entity.GetComponent<se::MeshRenderComponent>().IsVisible = shown;
        }
        static const std::vector<glm::vec3> kNone;
        std::vector<se::RopeCapsule>        on;
        if (p.heldBy >= 0 && p.heldBy < static_cast<int>(sim.Characters().size())) {
            const Character& who = *sim.Characters()[static_cast<size_t>(p.heldBy)];
            for (const BoneCapsule& c : who.BagLayout().body) {
                const Xform b = who.World() * who.Globals()[static_cast<size_t>(c.bone)];
                on.push_back({b.Apply(c.a), b.Apply(c.b), c.radius});
            }
        }
        // (As wide and thick as its wear layout has it: world/BagWear.h.)
        float halfWidth = 0.02f, halfThick = 0.002f;
        if (const BagWears::Entry& wear = BagWears::Get(p.def.model); wear.has) halfWidth = 0.5f * wear.wear.width, halfThick = 0.5f * wear.wear.thickness;
        DrawRibbon(props_[i].strap, shown ? bag.StrapLine() : kNone, on, {0.035f, 0.035f, 0.037f}, halfWidth, halfThick, "bag_strap", bag.StrapTwist());
    }

    se::anim::Pose enginePose;
    for (size_t i = 0; i < characters_.size(); ++i) {
        Character& c = *sim.Characters()[i];
        SetWorld(characters_[i].entity, c.World().ToMat4());
        SyncStrap(characters_[i], c);
        auto& anim = characters_[i].entity.GetComponent<se::AnimatorComponent>();
        if (!anim.animator) continue;
        ToEnginePose(sim.Skel(), c.FinalPose(), enginePose);
        anim.animator->ApplyPose(enginePose);
    }
    SyncExtras(sim);
}

void RenderWorld::ClearExtras() {
    for (ExtraVisual& e : extras_)
        if (e.entity.IsValid()) scene_->DestroyEntity(e.entity);
    extras_.clear(), extraModels_.clear(), extraPoses_.clear(), extraAnimator_.reset();
    extrasOf_ = nullptr, extrasCount_ = 0, extrasClips_ = -1;
    if (extrasSkinOn_) se::AutoClusters::SetSkinnedEnabled(false), extrasSkinOn_ = false;
}

void RenderWorld::SyncExtras(Simulation& sim) {
    const std::vector<LevelExtra>& list = sim.GetLevel().extras;
    if (list.data() != extrasOf_ || list.size() != extrasCount_) {
        ClearExtras();
        if (list.empty()) return;
        // Drawn as cluster geometry while they are there (their models made with their bind
        // poses kept for it), unless SE_SKINNED_CLUSTERS=0: the crowd is what that is for.
        const char* skin = std::getenv("SE_SKINNED_CLUSTERS");
        if (!(skin && skin[0] == '0') && se::AutoClusters::Enabled() && !se::AutoClusters::SkinnedEnabled())
            se::AutoClusters::SetSkinnedEnabled(true), extrasSkinOn_ = true;
        // Four tints, a model each: the character's, loaded afresh for materials of its own.
        static const glm::vec3 kTints[] = {{0.55f, 0.30f, 0.22f}, {0.25f, 0.33f, 0.45f}, {0.62f, 0.60f, 0.52f}, {0.30f, 0.40f, 0.26f}};
        const std::string& path = CharacterModel(sim);
        const std::string  stem = std::filesystem::path(path).stem().string();
        for (const glm::vec3& tint : kTints) {
            auto model = se::SkinnedModelManager::Load(path);
            se::SkinnedModelManager::Unload(stem);
            if (!model) {
                SE_LOG_ERROR("[loco] could not load the character model for the crowd");
                extraModels_.clear();
                return;
            }
            for (auto& mesh : model->GetMeshes()) {
                mesh.SetMaterialInstance(nullptr);
                auto tm = mesh.GetMaterial();
                if (!tm) tm = std::make_shared<se::TextureMaterial>(), mesh.SetMaterial(tm);
                tm->BaseColor       = glm::vec4(tint, 1.0f);
                tm->RoughnessFactor = 0.58f;
                tm->MetallicFactor  = 0.04f;
            }
            extraModels_.push_back(model);
        }
        extras_.reserve(list.size());
        for (size_t i = 0; i < list.size(); ++i) {
            const LevelExtra& x = list[i];
            const auto&       model = extraModels_[static_cast<size_t>(x.look) % extraModels_.size()];
            ExtraVisual       v;
            v.entity = scene_->CreateEntity("Extra_" + std::to_string(i));
            v.entity.AddComponent<se::SkinnedModelComponent>(model);
            v.entity.AddComponent<se::AnimatorComponent>().Init(model->GetModelData());
            v.world = glm::rotate(glm::translate(glm::mat4(1.0f), x.pos), x.yaw, glm::vec3(0.0f, 1.0f, 0.0f));
            v.phase = x.phase;
            extras_.push_back(v);
        }
        extrasOf_ = list.data(), extrasCount_ = list.size();
    }
    // Their clips, again whenever the animset changes (a clip reloaded is a new one).
    if (extrasClips_ != sim.Anims().Version()) {
        extrasClips_ = sim.Anims().Version();
        extraPoses_.clear();
        for (size_t i = 0; i < extras_.size(); ++i) {
            extras_[i].clip = sim.Anims().Get(list[i].clip);
            if (!extras_[i].clip) extras_[i].clip = sim.Anims().Get("idle");
            extras_[i].rate = sim.Anims().Rate(list[i].clip);
        }
    }
    static const bool share = [] {
        const char* v = std::getenv("LOCO_CROWD_SHARE");
        return !(v && v[0] == '0');
    }();
    static const float rate = [] {
        const char* v = std::getenv("LOCO_CROWD_RATE");
        const float r = v && v[0] ? static_cast<float>(std::atof(v)) : 30.0f;
        return std::clamp(r, 1.0f, 240.0f);
    }();
    if (share && !extraAnimator_ && !extraModels_.empty()) extraAnimator_ = std::make_shared<se::Animator>(extraModels_[0]->GetModelData().get());
    // LOCO_CROWD_TIME: every figure held at that time (pictures to compare, whatever a frame costs).
    static const float held = [] {
        const char* v = std::getenv("LOCO_CROWD_TIME");
        return v && v[0] ? static_cast<float>(std::atof(v)) : -1.0f;
    }();
    if (extras_.empty()) return;
    const auto  t0 = std::chrono::steady_clock::now();
    const float now = held >= 0.0f ? held : static_cast<float>(sim.Time());
    Pose           pose;
    se::anim::Pose enginePose;
    for (ExtraVisual& e : extras_) {
        SetWorld(e.entity, e.world);
        if (!e.clip || !e.clip->Valid()) continue;
        auto& anim = e.entity.GetComponent<se::AnimatorComponent>();
        if (!anim.animator) continue;
        const float t = now * e.rate + e.phase * e.clip->duration;
        if (share && extraAnimator_) {
            // The frame of the bank it is on: its clip's time at the crowd's rate, within one cycle.
            const int frames = std::max(1, static_cast<int>(std::lround(e.clip->duration * rate)));
            int       frame  = static_cast<int>(std::floor(t * rate)) % frames;
            if (frame < 0) frame += frames;
            auto& kept = extraPoses_[{e.clip, frame}];
            if (!kept) {
                e.clip->Sample(static_cast<float>(frame) / rate, pose, sim.Skel());
                ToEnginePose(sim.Skel(), pose, enginePose);
                extraAnimator_->ApplyPose(enginePose);
                kept = std::make_shared<std::vector<glm::mat4>>(extraAnimator_->GetBoneMatrices());
            }
            anim.sharedPose = kept;
        } else {
            anim.sharedPose.reset();
            e.clip->Sample(t, pose, sim.Skel());
            ToEnginePose(sim.Skel(), pose, enginePose);
            anim.animator->ApplyPose(enginePose);
        }
    }
    extrasMs_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (++extrasFrames_ == 120) {
        std::printf("## crowd: %zu figures, %zu models, posed in %.2f ms a frame, %s\n", extras_.size(), extraModels_.size(), extrasMs_ / extrasFrames_,
                    share ? ("poses shared: " + std::to_string(extraPoses_.size()) + " in the bank at " + std::to_string(static_cast<int>(rate)) + " a second").c_str()
                          : "each posed by itself");
        extrasMs_ = 0.0, extrasFrames_ = 0;
    }
}

}  // namespace loco
