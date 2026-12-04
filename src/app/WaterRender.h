#pragma once
/**
 * WaterRender - draws a level's water and the ground of its height maps (Level::water,
 * Level::fields), through the scene renderer's submit hook, for any level that has them.
 *
 * The ground is drawn as open ground (the engine's terrain shading: dry and wet sand, rock where
 * steep, the sea floor under the water with the light the waves throw on it). Each water surface
 * that the level does not draw itself is a flat sheet with the engine's water shading, drawn from
 * above and from below (seen from under it: the sky through Snell's window, the water's own
 * mirror outside it).
 */
#include <cstdint>
#include <memory>

#include <glm.hpp>

namespace se {
class SceneRenderer;
class Material;
}  // namespace se

namespace loco {

struct Level;

class WaterRender {
   public:
    WaterRender();
    ~WaterRender();
    void Init(const Level& level);
    void Shutdown();
    void Frame(se::SceneRenderer& r);
    // The ripples and foam of what goes on in the water (a texture over the ground plan, see
    // TextureMaterial::ShadingMap) and the foam's lace of bubbles, repeated every detailScale m.
    void SetWaterMap(uint32_t map, const glm::vec4& rect, uint32_t detail, float detailScale);
    bool Empty() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace loco
