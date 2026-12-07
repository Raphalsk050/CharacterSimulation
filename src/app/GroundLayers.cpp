#include "app/GroundLayers.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "engine/renderer/LayeredMaterial.h"
#include "world/Level.h"
#include "world/Nature.h"
#include "world/TerrainPaint.h"

namespace loco {

namespace {

bool EnvIs(const char* name, const char* value) {
    const char* v = std::getenv(name);
    return v && std::string(v) == value;
}

// A layer from a Nature role's maps; false when the role's colour is not there.
bool FromRole(const char* role, se::MaterialLayerDesc& l) {
    const NatureTextures t = Nature::Get().Textures(role);
    if (!t.Found()) {
        std::printf("## ground layers: %s not found (assets/nature.json)\n", role);
        return false;
    }
    l.name = role, l.colour = t.colour, l.height = t.height, l.normal = t.normal, l.arm = t.arm;
    return true;
}

std::shared_ptr<se::LayeredMaterial> Make(se::LayeredMaterialDesc& d) {
    // LOCO_GROUND_HARD=1: each layer cut off at its contour, no noise, no relief (what the blend is
    // for, to show the render check catches a seam).
    if (EnvIs("LOCO_GROUND_HARD", "1")) {
        for (se::MaterialLayerDesc& l : d.layers) l.heightSoft = 0.01f, l.slopeSoft = 0.002f, l.noise = 0.0f;
        d.blendDepth = 0.01f;
    }
    std::string error;
    auto        m = se::LayeredMaterial::Create(d, &error);
    if (!m) std::printf("## ground layers: %s\n", error.c_str());
    return m;
}

}  // namespace

std::shared_ptr<se::LayeredMaterial> MakeWaterLabGround() {
    if (EnvIs("LOCO_GROUND_LAYERS", "0")) return nullptr;
    se::LayeredMaterialDesc d;
    se::MaterialLayerDesc   seabed, stones, beach, grass, rock;
    if (!FromRole("ground.seabed", seabed) || !FromRole("ground.seabed_rocks", stones) || !FromRole("ground.beach", beach) ||
        !FromRole("ground.grass", grass) || !FromRole("ground.rock", rock))
        return nullptr;
    // Under all: the sea floor's fine pale sand.
    seabed.tile = 5.0f, seabed.base = 1.0f, seabed.albedo = {0.62f, 0.58f, 0.44f};
    // Stones on it, in patches, from 3 m down; coming up through the sand stone by stone.
    stones.tile = 6.0f, stones.heightHi = -3.0f, stones.heightSoft = 2.0f, stones.patches = 0.4f, stones.noiseScale = 0.06f;
    // The beach's coarser sand from just under the water up, filling the hollows of the floor's.
    beach.albedo = {0.78f, 0.74f, 0.64f}, beach.tile = 4.0f, beach.heightLo = -1.2f, beach.heightSoft = 1.0f, beach.noise = 0.5f, beach.fillsHollows = true;
    // Sparse grass on the flat tops over the waves' reach.
    grass.albedo = {0.40f, 0.40f, 0.22f}, grass.tile = 3.0f, grass.heightLo = 0.8f, grass.heightSoft = 0.4f, grass.slopeLo = 0.86f, grass.slopeSoft = 0.05f, grass.noise = 0.5f;
    // Rock where it is steep (the blue hole's walls, the banks), projected three ways.
    rock.albedo = {0.36f, 0.33f, 0.29f}, rock.tile = 6.0f, rock.slopeHi = 0.74f, rock.slopeSoft = 0.08f, rock.noise = 0.35f, rock.triplanar = true;
    d.layers   = {seabed, stones, beach, grass, rock};
    d.wetTop   = 0.3f, d.wetSoft = 0.15f, d.wetBottom = -0.12f, d.wetGlossTop = 0.06f;
    d.blendDepth = 0.18f;
    return Make(d);
}

std::shared_ptr<se::LayeredMaterial> MakeIslandsGround() {
    if (EnvIs("LOCO_GROUND_LAYERS", "0")) return nullptr;
    se::LayeredMaterialDesc d;
    se::MaterialLayerDesc   seabed, stones, beach, soil, leaves, grass, mud, rock;
    if (!FromRole("ground.seabed", seabed) || !FromRole("ground.seabed_rocks", stones) || !FromRole("ground.beach", beach) ||
        !FromRole("ground.forest_soil", soil) || !FromRole("ground.forest", leaves) || !FromRole("ground.leafy_grass", grass) ||
        !FromRole("ground.mud", mud) || !FromRole("ground.mossy_rock", rock))
        return nullptr;
    seabed.tile = 5.0f, seabed.base = 1.0f, seabed.albedo = {0.62f, 0.58f, 0.44f};
    stones.tile = 6.0f, stones.heightHi = -4.0f, stones.heightSoft = 2.5f, stones.patches = 0.35f, stones.noiseScale = 0.04f;
    beach.albedo = {0.78f, 0.74f, 0.64f}, beach.tile = 4.0f, beach.heightLo = -1.2f, beach.heightSoft = 1.0f, beach.noise = 0.5f, beach.fillsHollows = true;
    // Inland from a metre and a half: the forest's soil, and its fallen leaves over most of it.
    soil.tile = 4.0f, soil.heightLo = 1.5f, soil.heightSoft = 0.6f, soil.noise = 0.6f, soil.noiseScale = 0.05f;
    leaves.tile = 4.0f, leaves.heightLo = 2.2f, leaves.heightSoft = 0.8f, leaves.patches = 0.6f, leaves.noiseScale = 0.05f;
    // Grass in the clearings, on the flatter ground.
    grass.tile = 3.0f, grass.heightLo = 1.8f, grass.heightSoft = 0.6f, grass.slopeLo = 0.9f, grass.slopeSoft = 0.04f, grass.patches = 0.3f,
    grass.noiseScale = 0.03f;
    // Mud in the low wet places just over the beach, filling hollows.
    mud.tile = 4.0f, mud.heightLo = 0.5f, mud.heightHi = 2.0f, mud.heightSoft = 0.5f, mud.patches = 0.35f, mud.noiseScale = 0.06f,
    mud.fillsHollows = true;
    rock.tile = 6.0f, rock.slopeHi = 0.72f, rock.slopeSoft = 0.08f, rock.noise = 0.35f, rock.triplanar = true;
    d.layers   = {seabed, stones, beach, soil, leaves, grass, mud, rock};
    d.wetTop   = 0.3f, d.wetSoft = 0.15f, d.wetBottom = -0.12f, d.wetGlossTop = 0.06f;
    d.blendDepth = 0.18f;
    return Make(d);
}

std::shared_ptr<se::LayeredMaterial> MakeForestGround(const std::vector<uint8_t>& paint, int paintSize, const glm::vec4& rect) {
    if (EnvIs("LOCO_GROUND_LAYERS", "0")) return nullptr;
    se::LayeredMaterialDesc d;
    se::MaterialLayerDesc   soil, leaves, litter, grass, trail, mud, stones, rock;
    if (!FromRole("ground.forest_soil", soil) || !FromRole("ground.forest", leaves) || !FromRole("ground.forest_litter", litter) ||
        !FromRole("ground.leafy_grass", grass) || !FromRole("ground.forest_floor", trail) || !FromRole("ground.mud", mud) ||
        !FromRole("ground.trail_rocks", stones) || !FromRole("ground.mossy_rock", rock))
        return nullptr;
    // Each layer's colour brought to what a forest floor's is (sRGB means; the photographed sets
    // are all near 0.5, twice too bright, and each its own: the trail had been brought down alone
    // and read as a black strip between leaves left as they were). The path the brightest (dry,
    // trodden, dusty: the photos), the leaves a dull orange-brown, the soil under them darker,
    // the mud darkest.
    // Under all: dark soil, and the trail's trodden earth where the paint's red has it: packed
    // dirt with grit and pebbles pressed in (the sandy "dirt floor" set was flat as plaster, and
    // the trail read as a smooth grey strip).
    soil.tile = 4.0f, soil.base = 1.0f, soil.albedo = {0.34f, 0.29f, 0.22f};
    trail.albedo = {0.44f, 0.37f, 0.28f};
    // (Its edge further out than the leaves': whole under the leaves that come onto it, so the
    // dark soil does not show as a band between the two.)
    trail.tile = 3.0f, trail.paint = 0, trail.paintSoft = 0.3f, trail.paintLevel = 0.22f, trail.noise = 0.3f, trail.noiseScale = 0.6f;
    // Over them, fallen leaves in two kinds, in drifts, everywhere the trail is not: at its edge
    // they come onto it leaf by leaf (their relief first), and lie on it where the paint thins
    // (blown in, or where few walk).
    // (LOCO_TRAIL_LEVEL: the trail's edge level, to see the band it hides: 0.5 is the leaves'.)
    if (const char* level = std::getenv("LOCO_TRAIL_LEVEL")) trail.paintLevel = std::strtof(level, nullptr);
    leaves.albedo = {0.40f, 0.31f, 0.19f};
    leaves.tile = 3.5f, leaves.patches = 0.75f, leaves.noiseScale = 0.05f, leaves.noise = 0.35f;
    leaves.paint = 0, leaves.paintInverse = true, leaves.paintSoft = 0.7f;
    litter.albedo = {0.36f, 0.29f, 0.19f};
    litter.tile = 3.0f, litter.patches = 0.4f, litter.noiseScale = 0.09f, litter.noise = 0.35f;
    litter.paint = 0, litter.paintInverse = true, litter.paintSoft = 0.6f;
    // Painted: the clearing's grass, mud round the puddles (in their hollows first, darker and
    // smoother: wet) and in the trail's ruts, stony ground by the rocks.
    // (Its edge at the trail wide and broken: the grass thins out over half a metre, not a line.)
    grass.tile = 3.0f, grass.paint = 1, grass.paintSoft = 0.5f, grass.noise = 0.25f;
    // (Dark wet mud: the "mud with leaves" set is red earth with clover in it.)
    mud.tile = 3.0f, mud.paint = 2, mud.paintSoft = 0.2f, mud.fillsHollows = true, mud.roughness = 0.55f, mud.albedo = {0.27f, 0.22f, 0.15f};
    stones.tile = 4.0f, stones.paint = 3, stones.paintSoft = 0.3f, stones.noise = 0.5f;
    // Mossy rock where it is steep, projected three ways.
    rock.tile = 5.0f, rock.slopeHi = 0.70f, rock.slopeSoft = 0.08f, rock.noise = 0.35f, rock.triplanar = true;
    d.layers    = {soil, trail, leaves, litter, grass, mud, stones, rock};
    d.blendDepth = 0.2f;
    if (paintSize == d.size && paint.size() == static_cast<size_t>(paintSize * paintSize * 4)) d.paint = paint, d.paintRect = rect;
    else std::printf("## ground layers: the forest's paint is %d texels a side, not %d: left out\n", paintSize, d.size);
    return Make(d);
}

std::shared_ptr<se::LayeredMaterial> MakeTerrainGround(const LevelHeightfield& f) {
    if (EnvIs("LOCO_GROUND_LAYERS", "0")) return nullptr;
    se::LayeredMaterialDesc d;
    d.blendDepth = 0.2f;
    if (f.layers.empty()) {
        se::MaterialLayerDesc grass, soil, rock;
        if (!FromRole("ground.leafy_grass", grass) || !FromRole("ground.forest_soil", soil) || !FromRole("ground.rock", rock)) return nullptr;
        grass.tile = 3.0f, grass.base = 1.0f;
        soil.tile = 4.0f, soil.patches = 0.3f, soil.noise = 0.5f, soil.noiseScale = 0.05f;
        rock.tile = 6.0f, rock.slopeHi = 0.74f, rock.slopeSoft = 0.08f, rock.noise = 0.35f, rock.triplanar = true;
        d.layers = {grass, soil, rock};
        return Make(d);
    }
    const int n = std::min(static_cast<int>(f.layers.size()), LevelHeightfield::kLayers);
    for (int k = 0; k < n; ++k) {
        se::MaterialLayerDesc l;
        // (A set not there: drawn grey, so the layers over it still lie where they were painted.)
        if (!FromRole(f.layers[k].role.c_str(), l)) l.name = f.layers[k].role;
        l.tile = std::max(f.layers[k].tile, 0.1f);
        if (k == 0) l.base = 1.0f;
        else {
            // Wholly where painted wholly, none where not: the noise only wanders the edge a little
            // (its reach is 3 x noise of the edge's width, which is the paint's whole range).
            l.paint = k, l.paintSoft = 0.5f, l.paintLevel = 0.5f, l.noise = 0.1f;
        }
        d.layers.push_back(l);
    }
    if (TerrainPaint(f, d.size, d.paint, d.paint2))
        d.paintRect = {f.corner.x, f.corner.y, static_cast<float>(f.columns - 1) * f.spacing, static_cast<float>(f.rows - 1) * f.spacing};
    else if (n > 1) std::printf("## ground layers: terrain with %d layers and no weights: the first alone\n", n);
    return Make(d);
}

void UseGroundLayers(se::TextureMaterial& look, const std::shared_ptr<se::LayeredMaterial>& layers) {
    if (!layers) return;
    look.Shading     = se::TextureMaterial::kShadingLayered;
    look.Layers      = layers;
    // (1: each layer in a colour; 2 + k: white where layer k shows.)
    const char* debug = std::getenv("LOCO_GROUND_DEBUG");
    look.LayersDebug  = debug ? std::max(0, std::atoi(debug)) : 0;
    // (Caustics: ShadingParams[5].w, as the terrain's; left as the look had it.)
}

}  // namespace loco
