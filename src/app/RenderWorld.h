#pragma once
/**
 * RenderWorld - Turns the Simulation into Monster Engine scene entities and keeps them in sync.
 * The simulation knows nothing about rendering; this is the only place that knows both sides.
 */

#include <chrono>
#include <cstdlib>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "engine/ecs/Entity.h"
#include "engine/renderer/IBLProcessor.h"
#include "engine/renderer/SceneRenderer.h"
#include "sim/Simulation.h"
#include "world/DayCycle.h"
#include "world/Flashlight.h"
#include "world/LightBake.h"
#include "world/Marks.h"
#include "world/SceneFormat.h"
#include "world/Tracers.h"
#include "world/WeaponBake.h"
#include "world/Weapons.h"
#include "world/Particles.h"

namespace se {
class AtmosphereModel;
class Scene;
class Material;
class Texture;
class VertexArray;
class VertexBuffer;
class SkinnedModel;
class Animator;
struct TextureMaterial;
struct IBLData;
}  // namespace se

namespace loco {

struct RenderSettings {
    float     exposure       = 0.95f;
    // Stops added to the exposure, the eye-like one or the fixed one (LOCO_EXPOSURE_EV; the
    // debug window's Exposure, and the engine's own tone mapping slider, set it).
    float     exposureEv     = 0.0f;
    // The sky worked out from where the sun is (DayCycle's MakeDaySky), drawn with its sun and,
    // by night, its stars; off: the photographed sky, its sun painted in where it was taken. The
    // day's clock turns it on. LOCO_PHYSICAL_SKY=1.
    bool      physicalSky    = false;
    // The day's clock (DayCycle.h): with it on, sunAngles is where the sun stands at noon.
    // LOCO_DAY_CYCLE=1, LOCO_HOUR=<0..24>, LOCO_DAY_MINUTES=<real minutes a day>.
    DayCycleSettings day;
    // With the sky worked out from the sun: the air itself on the GPU (the engine's
    // AtmospherePass), drawing the sky, the sun's disc and the air over the world and the clouds,
    // and giving the sun its colour on the ground. LOCO_ATMOSPHERE=0: the sky made on the CPU.
    // haze: the Angstrom turbidity (0.05 a clear summer's day; the sun's colour was set by it).
    // LOCO_HAZE=<turbidity>. iblAir: the sky lit with read from the same air (AtmosphereModel);
    // LOCO_IBL_AIR=0: from the CPU's own single-scattering sky, as before.
    bool      atmosphere     = true, iblAir = true;
    float     haze           = 0.05f;
    float     starLight      = 40.0f;  // a bright star's peak, in skies straight up at that hour
    float     sunIntensity   = 3.6f;
    float     iblIntensity   = 0.85f;
    glm::vec3 sunColor{1.0f, 0.93f, 0.82f};
    glm::vec3 sunAngles{48.0f, -38.0f, 0.0f};  // pitch, yaw, roll in degrees
    bool      postProcess = true, shadows = true, ssgi = false;
    bool      showWalkways = false;
    // In a part of the level marked night: the moon for the sun, a dark sky, no floor under the
    // ambient light; lamps light it. Night vision brightens it all `nightVisionGain` times before
    // the tube saturates.
    float     moonIntensity = 0.12f;
    glm::vec3 moonColor{0.55f, 0.66f, 1.0f};
    float     nightIbl = 0.035f, nightSky = 0.02f, nightExposure = 1.0f, nightVisionGain = 16.0f;
    float     irLamp = 1.4f;  // the night-vision goggles' infrared lamp, at the head (0: none)
    // 1: a shadow takes all of the sun away (the engine's own look lets a third through any roof).
    float     shadowStrength = 1.0f;
    // The engine's fills under the indirect light (a floor of 8% of the colour, an all-round
    // ambient, a rim light): off, only light that is there.
    bool      fills = false;
    bool      volumetric = true;  // light scattered by the air, where a zone's air has haze
    // How finely the light is baked: 0 draft (a quarter of the rays, coarser texels: seconds),
    // 1 normal, 2 high (noise halved), 3 ultra (halved again, finer texels: minutes).
    // LOCO_BAKE_QUALITY=draft|normal|high|ultra sets it. Each has its own kept file.
    int       bakeQuality = 1;
    bool      autoExposure = true;  // the exposure follows the picture's brightness, as an eye does
    // The air outside any zone (the test level): a thin fog near the ground, for distance to read.
    float     outdoorFog = 0.0035f, outdoorFogFalloff = 0.06f;
    bool      lampShadows = true;   // the nearest spots cast shadows
};

class IslandsRender;
class NatureRender;
class WaterRender;

class RenderWorld {
   public:
    RenderSettings settings;
    // The archipelago's ground, sea, plants and boats (null on any other level).
    IslandsRender* Islands() const { return islands_.get(); }
    NatureRender*  Nature() const { return nature_.get(); }

    bool Init(se::Scene& scene, Simulation& sim);
    // Init, a step at a time (0 .. kInitSteps - 1, in order), and what each step makes. The first
    // kStepsBeforeSimulation read nothing of the level but what its layout fixes (its sun, plants,
    // islands and where the player starts): they may run while the simulation is still being made
    // (SimOptions::levelReady), the rest only once it is.
    static constexpr int kInitSteps             = 5;
    static constexpr int kStepsBeforeSimulation = 2;
    void                 InitStep(se::Scene& scene, Simulation& sim, int step);
    static const char*   InitStepName(int step);
    void Shutdown();
    // Call after Scene::OnUpdate: writes world matrices and bone poses for this frame.
    void Sync(Simulation& sim);
    // The camera was under water at the last frame (its sounds go dull).
    bool Underwater() const { return underwater_; }
    // The world volumes' light (LightBake.h, BakeWorldProbes) on or off while the game runs; off:
    // the sky's light as if nothing stood round (as before them). LOCO_WORLD_GI=0 starts it off.
    void SetWorldGi(bool on) {
        if (on != worldGi_) worldGi_ = on, probeZone_ = -2;
    }
    bool WorldGi() const { return worldGi_; }
    // The particles Sync gave the renderer this frame (smoke, sparks, spray), for whoever draws
    // more of them after it (the sound cloud) to give all of them again.
    const std::vector<se::SceneRenderer::ParticleData>& DrawnParticles() const { return fxData_; }
    // The light baked again while the game runs, this finely (0 draft .. 3 ultra): on a thread of
    // its own; when it is done the level is drawn from the new bake. The bake window asks these.
    void        StartBake(Simulation& sim, int quality);
    bool        BakeBusy() const { return bakeBusy_; }
    float       BakeElapsed() const;  // s the bake going on has taken, or the last one took
    const std::string& BakeFile() const { return bakeFile_; }
    const Lightmap&    BakedLightmap() const { return lightmap_; }
    const std::vector<ProbeVolume>& BakedProbes() const { return probes_; }
    // A bullet's hole where it struck the scenery. The marks (these, tyres' skids, the level's
    // stains) are kept here; those in sight are drawn (SceneRenderer::SetDecals).
    void AddBulletHole(const glm::vec3& point, const glm::vec3& normal, float depth = 0.03f, float size = 0.045f);
    MarkLayer& Marks() { return marks_; }
    int        DecalsShown() const { return decalsShown_; }  // marks given to the renderer last frame
    void AddBloodSpatter(Simulation& sim, const glm::vec3& from, const glm::vec3& dir);
    // The eye the picture is drawn from (the marks nearest it are the ones drawn).
    void SetEye(const glm::vec3& eye) { eye_ = eye, eyeSet_ = true; }
    // What a burst leaves on the ground under it: a ring of holes burnt into it.
    void AddScorch(const glm::vec3& point, float radius);
    // Smoke, fire, sparks, chips, blood, glass (Particles.h): effects are added from the events,
    // and the ones a car keeps up (tyre smoke, exhaust, a hit engine) here, each step.
    loco::Particles& Fx() { return fx_; }
    // The lines rounds leave along their whole way (world/Tracers.h): added from the shots, faded here.
    Tracers&   Trails() { return trails_; }
    int        ShardsDrawn() const { return static_cast<int>(shards_.size()); }  // pieces of panes and boards drawn
    void       UpdateFx(Simulation& sim, float dt);
    // Props and characters are recreated (after Simulation::Reset or when counts change).
    void Rebuild(Simulation& sim);
    bool AddCharacter(Simulation& sim, size_t c);
    // The model the characters are drawn with: the set's own (empty), or another on the same
    // skeleton (Simulation::CharacterModels); the characters are made again with it.
    void               SetCharacterModel(Simulation& sim, const std::string& path);
    const std::string& CharacterModel(const Simulation& sim) const { return characterModel_.empty() ? sim.ModelPath() : characterModel_; }
    void ApplySettings();
    int  DrawnCharacters() const { return static_cast<int>(characters_.size()); }
    int  CarTriangles() const { return carTriangles_; }
    // What the cars cost to draw now: triangles at the levels chosen, and at full detail.
    int  CarTrianglesDrawn() const { return carDrawn_; }
    int  CarTrianglesFull() const { return carFull_; }
    int  CarUploads() const { return carUploads_; }  // meshes re-sent to the GPU since the start (dents, broken glass)
    // A thick, glowing arrow in the world (the videos show where a shove comes from with it).
    void ShowArrow(const glm::vec3& from, const glm::vec3& to, bool visible);
    // Night vision: turned on by itself on entering a part of the level marked night and off on
    // leaving it; the N key turns it on and off in between.
    void ToggleNightVision() { nightVision_ = !nightVision_; }
    bool NightVision() const { return nightVision_; }
    // The torch (L; LOCO_FLASHLIGHT=1 lit from the start): on the chest by the left shoulder,
    // pointing where the crosshair is; its light sent on off what it falls on (world/Flashlight.h;
    // LOCO_TORCH_BOUNCE=0: not). Out in a car. The renderer's probes follow the light on after
    // the beam's first bounce themselves (LocalGiPass's feedback; LOCO_TORCH_FEEDBACK=0: the
    // game's own three bounces sent as patches instead, as before).
    void              ToggleFlashlight() { flashlightOn_ = !flashlightOn_; }
    void              SetFlashlight(bool on) { flashlightOn_ = on; }
    bool              FlashlightOn() const { return flashlightOn_; }
    void              SetTorchBounce(bool on) { torchBounce_ = on; }
    // The clock pictures are taken by (s since the first frame): LOCO_TORCH_SWING turns by it.
    void              SetTorchClock(double t) { torchClock_ = t; }
    const Flashlight& Torch() const { return flashlight_; }
    bool Night() const { return night_; }
    int  LampsLit() const { return lampsLit_; }  // point lights sent to the renderer last frame
    // The day: this frame's light (where the sun and the moon are, how much night it is), and
    // the sky made for it (RenderSettings::physicalSky, day).
    const DayLight& Day() const { return dayLight_; }
    bool            PhysicalSkyOn() const { return (settings.physicalSky || settings.day.on) && dayIbl_ != nullptr; }
    int             SkiesMade() const { return skiesMade_; }
    float           SkyCpuMs() const { return skyCpuMs_; }  // the last sky's making on its thread
    float           SkyGpuMs() const { return skyGpuMs_; }  // ... and its maps, on this one
    // The level's sun, sky and clock (Level::sunAngles, sunIntensity, physicalSky, day) into the
    // settings: all of them, or (onlyChanged) those changed since they were last taken, so that a
    // map reloaded for another edit does not set the clock back.
    void            ApplyLevelSky(const Level& level, bool onlyChanged);

    // Data-driven scene rendering (Blender-exported archetypes, HD..SLOD4 LODs, MILO interiors).
    struct SceneRenderStats {
        int         instances        = 0;
        int         drawn            = 0;
        int         culledByDistance = 0;
        int         culledByPortal   = 0;
        int         lodCounts[6]     = {0, 0, 0, 0, 0, 0};
        int         visibleRooms     = 0;
        std::string activeRoom;
    };
    void                    RebuildScene(Simulation& sim);
    void                    RebuildLevelGeometry(Simulation& sim);
    void                    RebuildFullLevel(Simulation& sim);
    bool                    SyncSceneInstance(Simulation& sim, const std::string& guid);
    const SceneRenderStats& SceneStats() const { return sceneStats_; }

   private:
    // A strap: a flat ribbon along a rope's points, its vertices written every frame.
    struct Ribbon {
        se::Entity                        entity;
        std::shared_ptr<se::VertexBuffer> vb;
        int                               points = 0;
        std::vector<float>                verts;
    };
    struct CharacterVisual {
        se::Entity                        entity;
        std::shared_ptr<se::SkinnedModel> model;
        Ribbon                            strap;  // the long gun's
    };
    void SyncStrap(CharacterVisual& v, const Character& c);
    // The crowd (Level::extras): a model for each of its tints, shared by every figure in it (its
    // meshes made cluster geometry once, drawn as many times as there are figures), and a pose for
    // each figure every frame.
    struct ExtraVisual {
        se::Entity  entity;
        glm::mat4   world{1.0f};  // (written every frame: the scene's own update writes over it)
        const Clip* clip  = nullptr;
        float       rate  = 1.0f;
        float       phase = 0.0f;
    };
    std::vector<ExtraVisual>                       extras_;
    std::vector<std::shared_ptr<se::SkinnedModel>> extraModels_;
    const LevelExtra*                              extrasOf_       = nullptr;  // (the level's list they were made from)
    size_t                                         extrasCount_    = 0;
    int                                            extrasClips_    = -1;  // the animset's version their clips are from
    // Their poses: each clip's frames at the crowd's rate (LOCO_CROWD_RATE, 30 a second) worked
    // out once and kept, every figure on one of them handed it (se::AnimatorComponent::sharedPose),
    // as an animation bank. LOCO_CROWD_SHARE=0: each figure posed by itself every frame.
    std::map<std::pair<const Clip*, int>, std::shared_ptr<std::vector<glm::mat4>>> extraPoses_;
    std::shared_ptr<se::Animator>                  extraAnimator_;  // (works the bank's poses out)
    bool                                           extrasSkinOn_ = false;  // skinned cluster geometry turned on for them
    double                                         extrasMs_       = 0.0;
    int                                            extrasFrames_   = 0;
    void SyncExtras(Simulation& sim);
    void ClearExtras();
    // The ribbon along `pts`, its flat side out of the nearest of `body` it lies on; hidden with
    // fewer than two points.
    void DrawRibbon(Ribbon& r, const std::vector<glm::vec3>& pts, const std::vector<se::RopeCapsule>& body, const glm::vec3& colour, float halfWidth, float halfThick,
                    const char* name,
                    const std::vector<float>& twist = {});
    std::shared_ptr<se::Texture>         Grid(const glm::vec3& color, float line, float checker);
    std::shared_ptr<se::TextureMaterial> Material(const glm::vec3& color, float metallic, float roughness, float gridLine = 0.0f, float checker = 0.0f,
                                                  const glm::vec3& emissive = glm::vec3(0.0f));
    std::shared_ptr<se::TextureMaterial> Finish(Surface surface, const glm::vec3& color, const glm::vec3& emissive = glm::vec3(0.0f));
    struct Relief {
        std::shared_ptr<se::Texture> normal, rough;
    };
    std::unordered_map<int, Relief> relief_;  // by Surface
    se::Entity Spawn(const std::string& name, const std::shared_ptr<se::VertexArray>& mesh, const std::shared_ptr<se::TextureMaterial>& material,
                     bool castShadows = true);
    std::shared_ptr<se::VertexArray> PropMesh(const PropDef& def);
    // A weapon is drawn as one mesh per (moving part, material); each moves with its part.
    struct PieceVisual {
        se::Entity  entity;
        WeaponPiece piece = WeaponPiece::Body;
    };
    // A soft bag's body: drawn through its lattice, its vertices written every frame (in the
    // frame of the lattice's best rigid fit, so its bounds stay the rest shape's).
    struct SoftVisual {
        se::Entity                        entity;
        std::shared_ptr<se::VertexBuffer> vb;
        std::vector<float>                rest, verts;  // 8 floats a vertex, the prop's frame
    };
    struct PropVisual {
        std::string              name;
        std::vector<PieceVisual> pieces;
        std::vector<SoftVisual>  soft;
        Ribbon                   strap;  // a soft bag's
    };
    struct WeaponMesh {
        WeaponPiece                          piece;
        std::shared_ptr<se::TextureMaterial> look;
        std::shared_ptr<se::VertexArray>     mesh;
    };
    const std::vector<WeaponMesh>&       WeaponMeshes(WeaponModel model);
    const std::vector<WeaponMesh>&       PropModelMeshes(const std::string& model);  // PropDef::model
    // The meshes and looks of a bake; `texture` turns a material's texture file into its path.
    std::vector<WeaponMesh>              BakedMeshes(const WeaponBake& bake, std::string (*texture)(const std::string&));
    std::shared_ptr<se::TextureMaterial> WeaponMaterial(WeaponMat mat);  // cases and shells
    std::shared_ptr<se::Texture>         WeaponTexture(const std::string& path);
    void                                 RebuildProps(Simulation& sim);
    std::vector<std::vector<WeaponMesh>>                  weaponMeshes_;
    std::unordered_map<std::string, std::vector<WeaponMesh>> propModelMeshes_;
    std::vector<std::shared_ptr<se::TextureMaterial>>     weaponMaterials_;
    std::unordered_map<std::string, std::shared_ptr<se::Texture>> weaponTextures_;
    std::vector<PropVisual>                               props_;
    // Things that fell off weapons (magazines, cases): drawn while the simulation keeps them.
    struct DebrisVisual {
        int                     serial = -1;
        std::vector<se::Entity> entities;
    };
    std::vector<DebrisVisual> debris_;
    void                      SyncDebris(Simulation& sim);
    // The pieces of panes, boards and panels (world/Breakables.h), each its own mesh, made when a
    // piece is made (app/RenderBreakables.cpp); the marks on what came away taken off with it.
    struct ShardVisual {
        int        serial = -1, index = -1;
        se::Entity entity;
    };
    std::vector<ShardVisual> shards_;
    int                      shardsVersion_ = -1, breaksSeen_ = 0;
    std::shared_ptr<se::TextureMaterial> shardGlass_;
    void                     SyncBreakables(Simulation& sim);
    Tracers                  trails_;
    // Grenades in the air, and each burst: a ball of fire that swells and goes, smoke that rises
    // after it (SyncLights adds its flash to the lamps).
    void                      SyncBlasts(Simulation& sim);
    std::vector<se::Entity>   grenadeBalls_, fireBalls_, smokeBalls_;
    // One drawable per mesh of each car part; its vertices are re-uploaded when the part is dented.
    struct CarMeshVisual {
        se::Entity                        entity;
        std::shared_ptr<se::VertexArray>  array;
        std::shared_ptr<se::VertexBuffer> vertices;
        int                               part = 0, mesh = 0;
        // Levels of detail (engine MeshLod): shorter lists of triangles over the same vertices (a
        // dent moves the vertices, and every level with them). lods[0] is `array`; errors[i] is
        // how far level i strays from it, m.
        std::vector<std::shared_ptr<se::VertexArray>> lods;
        std::vector<float>                            errors;
        std::vector<int>                              triangles;
        int                                           level = 0;
    };
    struct CarVisual {
        std::vector<CarMeshVisual> meshes;
        const void*                model = nullptr;
    };
    void BuildCars(Simulation& sim);
    void UploadCarMesh(Car& car, CarMeshVisual& v, bool indices);
    void BuildCarLods(CarMeshVisual& v, const LiveMesh& live);
    void SelectCarLods(Simulation& sim);
    std::vector<CarVisual>           cars_;
    std::vector<float>               scratch_;
    void BuildPlants(Simulation& sim);
    void BuildLevel(Simulation& sim);
    // Data-driven scene (app/RenderScene.cpp): shared GPU mesh cache + per-GUID LOD/interior state.
    struct SceneMeshCache {
        int64_t                 stamp = 0;
        std::vector<WeaponMesh> meshes;
    };
    struct SceneLodGroup {
        LodLevel                level = LodLevel::HD;
        std::vector<se::Entity> entities;
    };
    struct SceneInstanceVisual {
        std::string                guid;
        std::string                archetype;
        std::string                room;
        glm::vec3                  boundsMin{0.0f}, boundsMax{0.0f};
        std::vector<SceneLodGroup> lods;
        int                        activeLod = -2;
    };
    const std::vector<WeaponMesh>&                      LoadSceneMesh(const std::string& wmeshPath, const std::string& metaPath);
    void                                                BuildScene(Simulation& sim);
    void                                                ClearScene();
    void                                                SyncScene(Simulation& sim);
    std::unordered_map<std::string, SceneMeshCache>     sceneMeshCache_;
    std::vector<SceneInstanceVisual>                    sceneInstances_;
    std::unordered_map<std::string, size_t>             sceneByGuid_;
    uint64_t                                            sceneRevision_ = 0;
    SceneRenderStats                                    sceneStats_;
    std::vector<std::vector<se::Entity>> fixtureEntities_;  // one for each part of each fixture
    void SyncArrow();
    void SetupLighting();
    void SyncLights(Simulation& sim);
    // The day, each frame: the clock, the light from afar (ApplySun), the sky (SyncSky).
    void SyncDay(Simulation& sim);
    void ApplySun();
    // The air for this frame to the renderer (when on): the sun, the moon, the haze.
    void SyncAtmosphere();
    bool AtmosphereOn() const { return PhysicalSkyOn() && settings.atmosphere && !night_; }
    se::AtmosphereSettings Air() const;
    // ... with this hour's sun and moon and the match to the level's sky: what the renderer is given.
    se::AtmosphereSettings AirNow() const;
    void SyncSky();
    void FreeLiveSky();
    DayLight dayLight_;
    double   dayClock_ = -1.0;
    struct SkyResult {
        DaySkyPicture picture;
        float         gain = 1.0f;
        // Under the GPU's air: the same air worked out here, the sky lit with read from it.
        std::shared_ptr<const se::AtmosphereModel> air;
    };
    std::future<SkyResult>       skyJob_;
    bool                         skyBusy_ = false, skyMade_ = false;
    DayLight                     skyFor_;                       // the light the last sky was started for
    float                        skyGain_ = 0.0f;               // noon's air sky to the level's own (DaySkyGain)
    glm::vec2                    skyGainFor_{-999.0f};          // ... for this noon
    std::shared_ptr<const se::AtmosphereModel> skyAir_;         // the air the last sky was read from (null: the old sky)
    float                        skyHazeFor_ = -1.0f;           // ... made for this haze
    float                        dayGroundLight_ = 0.0f;        // the photographed sky's light on level ground
    glm::vec3                    dayBelow_{0.03f, 0.07f, 0.06f};// ... and what it shows under the horizon
    std::shared_ptr<se::IBLData> liveSky_;                      // the sky made for the sun now (null: none yet)
    se::IBLRefresher             skyMaps_;                      // its maps, drawn a piece a frame
    SkyResult                    skyPending_;                   // the sky whose maps are being drawn
    bool                         skyBuilding_ = false;
    float                        skyZenith_ = 0.0f, skyCpuMs_ = 0.0f, skyGpuMs_ = 0.0f;
    int                          skiesMade_ = 0;
    // Frame times round each new sky (the frame it came in and the two after) against the rest, and
    // the worst time its maps took on this thread: what a hitch at each new sky would show.
    std::chrono::steady_clock::time_point skyLastFrame_{};
    int                          skySinceSwap_ = 99;
    std::vector<float>           skySwapFrameMs_, skyOtherFrameMs_;
    float                        skyWorstMapsMs_ = 0.0f, skyWorstApplyMs_ = 0.0f;
    float                        toneSet_ = -1.0f;              // the exposure last given the tone mapping
    struct LevelSky {
        glm::vec2        sunAngles{0.0f};
        float            sunIntensity = 0.0f;
        bool             physicalSky  = false;
        DayCycleSettings day;
        bool             taken = false;
    } levelSky_;
    void PollBake(Simulation& sim);
    std::future<bool>                     bakeJob_;
    bool                                  bakeBusy_ = false, bakeChosen_ = false;
    std::chrono::steady_clock::time_point bakeStarted_;
    float                                 bakeLastSeconds_ = 0.0f;
    std::string                           bakeFile_;
    void SyncMarks(Simulation& sim);
    MarkLayer marks_;
    int       decalsShown_ = 0;
    glm::vec3 eye_{0.0f};
    bool      eyeSet_ = false;
    std::shared_ptr<se::IBLData> dayIbl_;  // the sky as loaded; the night one is made from it
    bool                         night_ = false, nightVision_ = false, nightKnown_ = false;
    Flashlight                   flashlight_;
    bool                         flashlightOn_ = [] {
        const char* v = std::getenv("LOCO_FLASHLIGHT");
        return v && v[0] == '1';
    }();
    bool                         torchBounce_ = [] {
        const char* v = std::getenv("LOCO_TORCH_BOUNCE");
        return !(v && v[0] == '0');
    }();
    bool                         torchFeedback_ = [] {
        const char* v = std::getenv("LOCO_TORCH_FEEDBACK");
        return !(v && v[0] == '0');
    }();
    double                       flashlightTime_ = -1.0;
    bool                         torchFixed_ = false;  // LOCO_TORCH_FIX
    glm::vec3                    torchFixAt_{0.0f}, torchFixDir_{0.0f, 0.0f, 1.0f};
    double                       torchClock_ = 0.0;
    glm::vec3                    torchDir_{0.0f};
    std::vector<int>             boxOfBody_;  // the level's boxes by their bodies, for the torch's rays (BoxesByBody)
    size_t                       boxOfBodyFor_ = 0;
    bool                         underwater_ = false;  // the camera under water (SyncLights)
    bool                         physical_ = false;    // light as it is: sRGB output, uncut specular (BuildLevel)
    // The water's ripples and foam, as a texture each frame (Simulation::Ripples), and the lace of
    // the foam's bubbles (Nature "water.foam").
    uint32_t                     rippleTex_ = 0;
    int                          rippleCells_ = 0;
    std::shared_ptr<se::Texture> foamLace_;
    bool                         foamTried_ = false;
    int                          lampsLit_ = 0, appliedLook_ = -1;  // the zone, night and night vision as last applied
    bool                         zoneOpenSky_ = false;
    float                        zoneAmbient_ = 1.0f, zoneExposure_ = 0.0f, zoneHaze_ = 0.0f;
    glm::vec3                    zoneAirLight_{-1.0f};
    float                        zoneFog_[3] = {0.0f, 0.2f, 0.0f}, zoneDust_ = 0.0f;  // fog: density, falloff, base
    float                        zoneFogFar_ = 600.0f;
    // Baked light probes, one volume for each zone that asks for one (empty for the others); the
    // renderer holds the volume of the zone the player is in.
    void                         BakeLight(Simulation& sim);
    std::vector<ProbeVolume>     probes_;
    loco::Particles              fx_;
    std::vector<float>           bled_;  // for each character: s it has lain dead (below 0: its pool is there)
    std::vector<se::SceneRenderer::ParticleData> fxData_;
    Lightmap                     lightmap_;            // baked light on the level's own surfaces
    uint32_t                     lightmapTexture_ = 0;
    // Each zone's rooms as they reflect themselves: the box, where its picture was made, the
    // picture (a cubemap blurred by roughness) and the probes' ambient luma at that point.
    struct RoomReflection {
        glm::vec3 min{0.0f}, max{0.0f}, pos{0.0f};
        uint32_t  cubemap = 0;
        int       mips    = 5;
        float     ambient = 0.0f;
    };
    std::vector<std::vector<RoomReflection>> reflections_;
    std::vector<std::shared_ptr<se::IBLData>> zoneIbl_;  // the light of each zone's own sky (null: the test level's panorama)
    int                          zoneIndex_ = -1;
    float                        zoneSkyLight_ = 1.0f, zoneSun_ = 1.0f;
    int                          probeZone_ = -2;
    bool                         worldGi_   = [] {
        const char* v = std::getenv("LOCO_WORLD_GI");
        return !(v && v[0] == '0');
    }();

    se::Scene*                                               scene_ = nullptr;
    std::shared_ptr<se::Material>                            material_;
    std::shared_ptr<IslandsRender>                           islands_;
    std::shared_ptr<WaterRender>                             waterDraw_;
    std::shared_ptr<NatureRender>                            nature_;  // the level's plants and rocks (Level::plants)
    bool                                                     plantsMade_ = false;  // by BuildPlants, for the BuildLevel after it
    std::unordered_map<uint64_t, std::shared_ptr<se::Texture>> textures_;
    std::vector<se::Entity>                                  levelEntities_, walkwayEntities_;
    std::vector<CharacterVisual>                             characters_;
    std::string                                              characterModel_;  // (SetCharacterModel; empty: the set's)
    se::Entity                                               sun_;
    se::Entity                                               arrow_;
    glm::vec3                                                arrowFrom_{0.0f}, arrowTo_{0.0f};
    bool                                                     arrowOn_ = false;
    bool                                                     lightingReady_ = false;
    int                                                      carTriangles_ = 0, carUploads_ = 0, carDrawn_ = 0, carFull_ = 0;
};

}  // namespace loco
