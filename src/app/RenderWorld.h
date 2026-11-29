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

namespace se {
class Scene;
class Material;
class Texture;
class VertexArray;
class VertexBuffer;
class SkinnedModel;
struct TextureMaterial;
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

   private:
    struct CharacterVisual {
        se::Entity                        entity;
        std::shared_ptr<se::SkinnedModel> model;
    };
    std::shared_ptr<se::Texture>         Grid(const glm::vec3& color, float line, float checker);
    std::shared_ptr<se::TextureMaterial> Material(const glm::vec3& color, float metallic, float roughness, float gridLine = 0.0f, float checker = 0.0f,
                                                  const glm::vec3& emissive = glm::vec3(0.0f));
    se::Entity Spawn(const std::string& name, const std::shared_ptr<se::VertexArray>& mesh, const std::shared_ptr<se::TextureMaterial>& material,
                     bool castShadows = true);
    std::shared_ptr<se::VertexArray> PropMesh(const PropDef& def);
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
    void SyncArrow();
    void SetupLighting();

    se::Scene*                                               scene_ = nullptr;
    std::shared_ptr<se::Material>                            material_;
    std::unordered_map<uint64_t, std::shared_ptr<se::Texture>> textures_;
    std::vector<se::Entity>                                  levelEntities_, walkwayEntities_, propEntities_;
    std::vector<CharacterVisual>                             characters_;
    se::Entity                                               sun_;
    se::Entity                                               arrow_;
    glm::vec3                                                arrowFrom_{0.0f}, arrowTo_{0.0f};
    bool                                                     arrowOn_ = false;
    bool                                                     lightingReady_ = false;
    int                                                      carTriangles_ = 0, carUploads_ = 0;
};

}  // namespace loco
