#include "app/GroundLayers.h"

#include <cstdio>
#include <cstdlib>
#include <string>

#include "engine/renderer/LayeredMaterial.h"
#include "world/Nature.h"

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

void UseGroundLayers(se::TextureMaterial& look, const std::shared_ptr<se::LayeredMaterial>& layers) {
    if (!layers) return;
    look.Shading     = se::TextureMaterial::kShadingLayered;
    look.Layers      = layers;
    look.LayersDebug = EnvIs("LOCO_GROUND_DEBUG", "1") ? 1 : 0;
    // (Caustics: ShadingParams[5].w, as the terrain's; left as the look had it.)
}

}  // namespace loco
