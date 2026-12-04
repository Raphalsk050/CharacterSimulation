#pragma once
/**
 * NatureRender - draws a level's plants, rocks and dead wood (Level::plants): the nature set's glTF
 * models (world/NatureModels.h), each variant read once and made into a se::LodModel, each plant
 * then drawn at the detail its distance needs, with no change of level seen.
 *
 * A model's material becomes a look: its colour, normal map and packed AO / roughness / metal map;
 * a leaf's (a separate alpha map beside its colour, *_alpha_*) is cut out where the alpha is under a
 * half, drawn from both sides, and lets the sun through (se::TextureMaterial::Cutout). A part made
 * of leaves or blades is thinned with distance (fewer, bigger leaves), the rest simplified.
 *
 * All the plants are drawn a batch a mesh and level (se::LodBatch): a few dozen draws a pass for
 * the whole wood. LOCO_NATURE_BATCH=0 draws them one by one, to compare.
 */
#include <cstdint>
#include <memory>

namespace se {
class Material;
class SceneRenderer;
}  // namespace se

namespace loco {

struct Level;

class NatureRender {
   public:
    NatureRender();
    ~NatureRender();

    void Init(const Level& level, const std::shared_ptr<se::Material>& material);
    void Shutdown();
    bool Empty() const;
    void Frame(se::SceneRenderer& r);

    // The last frame's: plants in the level, plants sent to be drawn, and their triangles.
    struct Counts {
        int      plants = 0, drawn = 0;
        uint64_t triangles = 0, casting = 0;  // (casting: the triangles sent to the shadow maps, each map's)
        size_t   batches   = 0;  // draws a pass (se::LodBatch), each one many plants
        size_t   impostors = 0;  // plants drawn as a picture on a card (se::Impostor)
        size_t   handing   = 0;  // plants changing level, or to their picture, this frame (in time)
        // The ground cover (se::GroundCover): its copies, those drawn, their triangles, its draws.
        size_t   cover = 0, coverDrawn = 0, coverBatches = 0, coverCells = 0, coverImpostors = 0;
        uint64_t coverTriangles = 0;
    };
    Counts LastFrame() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loco
