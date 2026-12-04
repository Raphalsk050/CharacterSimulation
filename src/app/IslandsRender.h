#pragma once
/**
 * IslandsRender - Draws the archipelago's map (world/Islands.h): the ground, the sea, the plants
 * and the boats. The level's boxes (bridges, town, quays) are drawn as every level's are.
 *
 * The ground is cut in squares of 1 km, each drawn whole at 16 m between vertices (32 m far
 * away); near the eye a square is drawn instead as 16 tiles of 256 m, each at 2, 4 or 8 m as its
 * distance asks. Tiles wholly in deep water are not drawn (the sea over them shows nothing of
 * them). Edges between levels of detail are hidden by skirts hanging from every tile's rim.
 *
 * The plants the same way: a square of 1 km as one mesh of their far shapes (a few faces each);
 * nearer, its 256 m cells each as one mesh of their middle shapes; nearest, a cell as 64 m
 * patches of their full shapes (fronds, prop roots, leafy crowns), which cast shadows.
 *
 * Every mesh but the far squares is made on worker threads as the eye comes near and handed to
 * the GPU a few a frame; until it is there the coarser one is drawn. Meshes not drawn for a while
 * are let go. The sea is one wide flat mesh: its waves are in its shading (open_world.glsl).
 *
 * Drawn from SceneRenderer's submit hook, each frame, from where the camera is.
 */

#include <cstddef>
#include <memory>

#include "core/Math.h"

namespace se {
class SceneRenderer;
class Material;
}  // namespace se

namespace loco {

class IslandMap;

class IslandsRender {
   public:
    IslandsRender();
    ~IslandsRender();
    // Makes the far squares and what is near `eye` before returning (the level's load).
    void Init(std::shared_ptr<const IslandMap> map, const std::shared_ptr<se::Material>& modelMaterial, const glm::vec3& eye);
    void Shutdown();
    void Frame(se::SceneRenderer& r);
    // The ripples and foam of what goes on in the water (a texture over the ground plan, see
    // TextureMaterial::ShadingMap) and the foam's lace of bubbles, repeated every detailScale m.
    void SetWaterMap(uint32_t map, const glm::vec4& rect, uint32_t detail, float detailScale);

    struct Stats {
        int    terrainDraws = 0, plantDraws = 0, waterDraws = 0, boatDraws = 0;
        size_t trianglesSubmitted = 0;
        int    resident = 0;       // meshes on the GPU
        size_t gpuBytes = 0;       // their vertices and indices
        int    queued = 0;         // waiting for a worker or for their upload
        int    uploadsFrame = 0;   // handed to the GPU this frame
        float  uploadMs = 0.0f, worstUploadMs = 0.0f;   // that time this frame, and the most a frame since Init
        float  frameMs = 0.0f, worstFrameMs = 0.0f;     // the whole of Frame()
        int    built = 0, evicted = 0;                  // since Init
        double initSeconds = 0.0;
        size_t plants = 0;
    };
    const Stats& GetStats() const;
    void         ResetWorst();

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loco
