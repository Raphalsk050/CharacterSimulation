#pragma once
/**
 * WeaponBake - The weapon models baked in Blender (tools/blender/bake_weapons.py, run by
 * scripts/bake-weapons.ps1) from the rigged model files named in Weapons.cpp:
 *
 *   assets/weapons/<id>.wmesh   the triangles per (moving piece, material): position, normal, uv
 *   assets/weapons/<id>.json    the model's bones (grip_r, grip_l, muzzle...) and its materials
 *   assets/weapons/<id>/*.png   the textures
 *
 * Everything is in the weapon's frame (Weapons.h). A bake carries the hash of the recipe it was made
 * for (the file and the bones that move pieces): one made for another recipe is stale, and the
 * weapon_bakes test fails until it is redone.
 */

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "world/Weapons.h"

namespace loco {

struct WeaponBakeChunk {
    WeaponPiece           piece    = WeaponPiece::Body;
    int                   material = 0;  // into WeaponBake::materials
    std::vector<float>    vertices;      // x y z nx ny nz u v per vertex: metres, the weapon's frame
    std::vector<uint32_t> indices;       // triangles, counter-clockwise seen from outside
};

struct WeaponBakeMaterial {
    std::string name;
    std::string albedo, normal, arm;  // texture files under assets/weapons ("" none); arm: AO, roughness, metal
    float       cutoff = 0.0f;        // over 0: a decal, cut where the albedo's alpha is under this
    glm::vec4   color{0.5f, 0.5f, 0.5f, 1.0f};
    float       metallic = 0.0f, roughness = 0.5f;
};

// A bone of the model: where it is and its axes, in the weapon's frame.
struct WeaponBone {
    glm::vec3   pos{0.0f}, x{1.0f, 0.0f, 0.0f}, y{0.0f, 1.0f, 0.0f}, z{0.0f, 0.0f, 1.0f};
    std::string parent;
};

struct WeaponBake {
    enum Status { Fresh, Missing, Stale, Broken } status = Missing;
    uint32_t                          hash = 0;  // of the recipe it was baked for
    std::string                       source;    // the model file it came from
    std::vector<WeaponBakeChunk>      chunks;
    std::vector<WeaponBakeMaterial>   materials;
    std::map<std::string, WeaponBone> bones;
    std::string                       error;  // what is wrong with a broken one

    size_t            Triangles() const;
    const WeaponBone* Bone(const std::string& name) const;
    // Every triangle of these pieces (three corners each), as baked.
    std::vector<glm::vec3> Corners(std::initializer_list<WeaponPiece> pieces) const;
};

namespace WeaponBakes {
std::string       Path(WeaponModel model);      // the .wmesh
std::string       MetaPath(WeaponModel model);  // the .json beside it
std::string       Texture(const std::string& file);  // a texture named by a material, on disk
WeaponBake        Load(WeaponModel model);      // read now, and checked against the current recipe
const WeaponBake& Get(WeaponModel model);       // read once and kept
const char*       StatusName(WeaponBake::Status status);
WeaponBake        ReadProp(const std::string& path, const std::string& metaPath);  // (PropBakes)
}  // namespace WeaponBakes

// Props drawn from a model file (PropDef::model): the same two files and textures under
// assets/props, one piece, in the prop's frame; baked by tools/blender/bake_props.py
// (scripts/bake-props.ps1) from assets/props/recipes.json. No recipe hash: Fresh once read.
namespace PropBakes {
std::string       Path(const std::string& model);    // the .wmesh
std::string       Texture(const std::string& file);  // a texture named by a material, on disk
WeaponBake        Load(const std::string& model);
const WeaponBake& Get(const std::string& model);     // read once and kept
}  // namespace PropBakes

}  // namespace loco
