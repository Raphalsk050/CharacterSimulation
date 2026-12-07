#pragma once
/**
 * TerrainPaint - a terrain's painted materials (LevelHeightfield::layers and ::weights, painted in
 * Blender a vertex at a time) as the layered material's paint (engine LayeredMaterial): two RGBA
 * pictures `size` texels a side over the whole field, channel k (0..3 the first's, 4..7 the
 * second's) layer k's share laid over the layers under it, read between the vertices.
 *
 * The weights w0..w7 of a vertex sum to 1. Laid in order, each over those before it, layer k with
 * alpha w_k / (w_0 + .. + w_k) gives each layer its weight back (layer 0, under all, needs none).
 */
#include <array>
#include <cstdint>
#include <vector>

namespace loco {

struct LevelHeightfield;

// The weights (0..1, one a layer) at world (x, z), between the vertices; all 0 off the field or
// with no weights.
std::array<float, 8> TerrainWeights(const LevelHeightfield& f, float x, float z);

// What layer k is laid over the ones under it by, for weights summing to 1.
std::array<float, 8> TerrainAlphas(const std::array<float, 8>& w);

// The paint: true and `first`, `second` filled (size x size RGBA, row by row from the corner along
// x, texel centres), when the field has weights for every vertex.
bool TerrainPaint(const LevelHeightfield& f, int size, std::vector<uint8_t>& first, std::vector<uint8_t>& second);

}  // namespace loco
