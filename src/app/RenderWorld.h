#pragma once
/**
 * RenderWorld - Turns the Simulation into Monster Engine scene entities and keeps them in sync.
 * The simulation knows nothing about rendering; this is the only place that knows both sides.
 */

#include <memory>
#include <unordered_map>
#include <vector>

#include "engine/ecs/Entity.h"
#include "sim/Simulation.h"
#include "world/LightBake.h"
#include "world/Weapons.h"

namespace se {
class Scene;
class Material;
class Texture;
class VertexArray;
class VertexBuffer;
class SkinnedModel;
struct TextureMaterial;
struct IBLData;
}  // namespace se

namespace loco {

struct RenderSettings {
    float     exposure       = 0.95f;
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
};

class RenderWorld {
   public:
    RenderSettings settings;

    bool Init(se::Scene& scene, Simulation& sim);
    void Shutdown();
    // Call after Scene::OnUpdate: writes world matrices and bone poses for this frame.
    void Sync(Simulation& sim);
    // Props and characters are recreated (after Simulation::Reset or when counts change).
    void Rebuild(Simulation& sim);
    void ApplySettings();
    int  DrawnCharacters() const { return static_cast<int>(characters_.size()); }
    int  CarTriangles() const { return carTriangles_; }
    int  CarUploads() const { return carUploads_; }  // meshes re-sent to the GPU since the start (dents, broken glass)
    // A thick, glowing arrow in the world (the videos show where a shove comes from with it).
    void ShowArrow(const glm::vec3& from, const glm::vec3& to, bool visible);
    // Night vision: turned on by itself on entering a part of the level marked night and off on
    // leaving it; the N key turns it on and off in between.
    void ToggleNightVision() { nightVision_ = !nightVision_; }
    bool NightVision() const { return nightVision_; }
    bool Night() const { return night_; }
    int  LampsLit() const { return lampsLit_; }  // point lights sent to the renderer last frame

   private:
    struct CharacterVisual {
        se::Entity                        entity;
        std::shared_ptr<se::SkinnedModel> model;
    };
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
    struct PropVisual {
        std::string              name;
        std::vector<PieceVisual> pieces;
    };
    struct WeaponMesh {
        WeaponPiece                      piece;
        WeaponMat                        mat;
        std::shared_ptr<se::VertexArray> mesh;
    };
    const std::vector<WeaponMesh>&       WeaponMeshes(WeaponModel model);
    std::shared_ptr<se::TextureMaterial> WeaponMaterial(WeaponMat mat);
    void                                 RebuildProps(Simulation& sim);
    std::vector<std::vector<WeaponMesh>>                  weaponMeshes_;
    std::vector<std::shared_ptr<se::TextureMaterial>>     weaponMaterials_;
    std::vector<PropVisual>                               props_;
    // Things that fell off weapons (magazines, cases): drawn while the simulation keeps them.
    struct DebrisVisual {
        int                     serial = -1;
        std::vector<se::Entity> entities;
    };
    std::vector<DebrisVisual> debris_;
    void                      SyncDebris(Simulation& sim);
    // One drawable per mesh of each car part; its vertices are re-uploaded when the part is dented.
    struct CarMeshVisual {
        se::Entity                        entity;
        std::shared_ptr<se::VertexArray>  array;
        std::shared_ptr<se::VertexBuffer> vertices;
        int                               part = 0, mesh = 0;
    };
    struct CarVisual {
        std::vector<CarMeshVisual> meshes;
        const void*                model = nullptr;
    };
    void BuildCars(Simulation& sim);
    void UploadCarMesh(Car& car, CarMeshVisual& v, bool indices);
    std::vector<CarVisual>           cars_;
    std::vector<float>               scratch_;
    void BuildLevel(Simulation& sim);
    std::vector<std::vector<se::Entity>> fixtureEntities_;  // one for each part of each fixture
    void SyncArrow();
    void SetupLighting();
    void SyncLights(Simulation& sim);
    std::shared_ptr<se::IBLData> dayIbl_;  // the sky as loaded; the night one is made from it
    bool                         night_ = false, nightVision_ = false, nightKnown_ = false;
    int                          lampsLit_ = 0, appliedLook_ = -1;  // the zone, night and night vision as last applied
    bool                         zoneOpenSky_ = false;
    float                        zoneAmbient_ = 1.0f, zoneExposure_ = 0.0f, zoneHaze_ = 0.0f;
    // Baked light probes, one volume for each zone that asks for one (empty for the others); the
    // renderer holds the volume of the zone the player is in.
    void                         BakeLight(Simulation& sim);
    std::vector<ProbeVolume>     probes_;
    int                          probeZone_ = -2;

    se::Scene*                                               scene_ = nullptr;
    std::shared_ptr<se::Material>                            material_;
    std::unordered_map<uint64_t, std::shared_ptr<se::Texture>> textures_;
    std::vector<se::Entity>                                  levelEntities_, walkwayEntities_;
    std::vector<CharacterVisual>                             characters_;
    se::Entity                                               sun_;
    se::Entity                                               arrow_;
    glm::vec3                                                arrowFrom_{0.0f}, arrowTo_{0.0f};
    bool                                                     arrowOn_ = false;
    bool                                                     lightingReady_ = false;
    int                                                      carTriangles_ = 0, carUploads_ = 0;
};

}  // namespace loco
