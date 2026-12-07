#pragma once
/**
 * GroundLayers - the ground's layered materials (engine LayeredMaterial): which textured materials
 * lie where, by height, slope and patches, for each level that has open ground.
 *
 * The textures come from Nature's ground.* roles (assets/nature.json). Where they are not there
 * (the set not downloaded), or with LOCO_GROUND_LAYERS=0, these give null and the level keeps its
 * ground made from noise (open_world.glsl's terrain). LOCO_GROUND_DEBUG=1 shows each layer's share
 * in a flat colour instead (the rules, not the textures).
 */
#include <cstdint>
#include <memory>
#include <vector>

#include <glm.hpp>

#include "engine/renderer/TextureMaterial.h"

namespace se {
class LayeredMaterial;
}

namespace loco {

struct LevelHeightfield;

// The water lab's ground: sea-floor sand with patches of stones, the beach's sand from just under
// the water up, sparse grass on the flat tops, rock on the steep faces (the blue hole's walls).
std::shared_ptr<se::LayeredMaterial> MakeWaterLabGround();
// The archipelago's: the same sea floor and beach, forest soil and leaves inland, grass in the
// clearings, mud in the low wet places, mossy rock where steep.
std::shared_ptr<se::LayeredMaterial> MakeIslandsGround();
// The forest's floor: soil under fallen leaves, mossy rock where steep, and where the level paints
// them (RGBA over `rect`: corner x, z, width, depth; LayeredMaterialDesc::paint) the trail's bare
// earth, the clearing's grass, mud round the puddles, stony ground by the rocks.
std::shared_ptr<se::LayeredMaterial> MakeForestGround(const std::vector<uint8_t>& paint, int paintSize, const glm::vec4& rect);

// A terrain shaped and painted in Blender (look "terrain"): its own layers, each where its weights
// put it (world/TerrainPaint); with no layers, grass with patches of soil and rock where steep.
std::shared_ptr<se::LayeredMaterial> MakeTerrainGround(const LevelHeightfield& f);

// Makes `look` draw `layers` (null: left as it was). Keeps its caustics.
void UseGroundLayers(se::TextureMaterial& look, const std::shared_ptr<se::LayeredMaterial>& layers);

}  // namespace loco
