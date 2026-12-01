#pragma once
/**
 * Surfaces - What a furnished place is made of, drawn in code: for each finish a colour map, a
 * normal map (its relief) and a roughness map, made to repeat without a seam. No files, no
 * renderer: bytes that RenderWorld turns into textures.
 *
 * The finishes: stone tiles with veins and joints, the same stone as one slab (a worktop), wood
 * showing its grain, woven cloth, plastered wall, asphalt, cast concrete with its formwork lines.
 */

#include <cstdint>
#include <vector>

#include "world/Level.h"

namespace loco {

struct SurfaceMaps {
    int                  size = 0;                // pixels a side (0: this surface has no maps of its own)
    std::vector<uint8_t> albedo, normal, rough;   // RGBA8, size * size each; albedo is sRGB
    float                uvPerMetre = 0.5f;       // one repeat every 1 / uvPerMetre metres
    float                metallic   = 0.0f;
};

// The maps of a surface in a colour (the colour is the finish's mean: veins and grain play round
// it). The relief and the roughness are the same for every colour of a finish: ask for them once.
SurfaceMaps MakeSurface(Surface surface, const glm::vec3& color, bool relief = true);
// One repeat of a finish's pattern every 1 / this metres (0.5 for the surfaces without maps).
float SurfaceUvPerMetre(Surface surface);
// Whether the finish has maps drawn here (water has none), and how much of a metal it is.
bool  SurfaceHasMaps(Surface surface);
float SurfaceMetallic(Surface surface);

// Mean and spread of a map's first channel, 0..1 (the tests read the maps by numbers).
void MapStats(const std::vector<uint8_t>& rgba, float& mean, float& spread);

}  // namespace loco
