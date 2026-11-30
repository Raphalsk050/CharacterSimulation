#pragma once
/**
 * WeaponBake - The weapon meshes baked in Blender (tools/blender/bake_weapons.py, run by
 * scripts/bake-weapons.ps1) from the recipes in Weapons.cpp: assets/weapons/<id>.wmesh.
 *
 * A bake carries the hash of the recipe it was made from. One made from other shapes than the
 * current ones is stale: the renderer then falls back to the mesh built in code (no holes) and
 * says so, and the weapon_bakes test fails until the bake is redone.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "world/Weapons.h"

namespace loco {

struct WeaponBakeChunk {
    WeaponPiece           piece = WeaponPiece::Body;
    WeaponMat             mat   = WeaponMat::Steel;
    std::vector<float>    vertices;  // x y z nx ny nz per vertex: metres, the weapon's frame
    std::vector<uint32_t> indices;   // triangles, counter-clockwise seen from outside
};

struct WeaponBake {
    enum Status { Fresh, Missing, Stale, Broken } status = Missing;
    uint32_t                     hash = 0;  // of the recipe it was baked from
    std::vector<WeaponBakeChunk> chunks;
    size_t                       Triangles() const;
};

namespace WeaponBakes {
std::string Path(WeaponModel model);
WeaponBake  Load(WeaponModel model);  // read and checked against the current recipe
const char* StatusName(WeaponBake::Status status);
}  // namespace WeaponBakes

}  // namespace loco
