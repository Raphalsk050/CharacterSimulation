#include "world/WeaponBake.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <mutex>

#include "anim/AnimSet.h"
#include "core/Json.h"

namespace loco {

size_t WeaponBake::Triangles() const {
    size_t n = 0;
    for (const WeaponBakeChunk& c : chunks) n += c.indices.size() / 3;
    return n;
}

const WeaponBone* WeaponBake::Bone(const std::string& name) const {
    auto it = bones.find(name);
    return it == bones.end() ? nullptr : &it->second;
}

std::vector<glm::vec3> WeaponBake::Corners(std::initializer_list<WeaponPiece> pieces) const {
    std::vector<glm::vec3> out;
    for (const WeaponBakeChunk& c : chunks) {
        if (std::find(pieces.begin(), pieces.end(), c.piece) == pieces.end()) continue;
        for (uint32_t i : c.indices) out.emplace_back(c.vertices[i * 8], c.vertices[i * 8 + 1], c.vertices[i * 8 + 2]);
    }
    return out;
}

namespace WeaponBakes {

std::string Path(WeaponModel model) { return AssetPath(std::string("weapons/") + Weapons::Id(model) + ".wmesh"); }
std::string MetaPath(WeaponModel model) { return AssetPath(std::string("weapons/") + Weapons::Id(model) + ".json"); }
std::string Texture(const std::string& file) { return file.empty() ? file : AssetPath("weapons/" + file); }

namespace {
glm::vec3 Vec3(const Json& j) {
    const auto& v = j.Items();
    return v.size() >= 3 ? glm::vec3(v[0].Float(), v[1].Float(), v[2].Float()) : glm::vec3(0.0f);
}
}  // namespace

namespace {
// The mesh and its materials from the two files; Fresh when both read, else Missing or Broken.
WeaponBake ReadFiles(const std::string& path, const std::string& metaPath) {
    WeaponBake    bake;
    std::ifstream in(path, std::ios::binary);
    if (!in) return bake;
    const std::vector<char> data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    size_t                  at   = 0;
    auto                    read = [&](void* to, size_t bytes) {
        if (at + bytes > data.size()) return false;
        std::memcpy(to, data.data() + at, bytes);
        at += bytes;
        return true;
    };
    bake.status = WeaponBake::Broken;
    char     magic[4];
    uint32_t version = 0, count = 0;
    if (!read(magic, 4) || std::memcmp(magic, "WMSH", 4) != 0 || !read(&version, 4) || version != 2 || !read(&bake.hash, 4) || !read(&count, 4)) {
        bake.error = "not a version 2 weapon mesh";
        return bake;
    }
    for (uint32_t c = 0; c < count; ++c) {
        uint8_t  piece = 0, mat = 0;
        uint16_t pad = 0;
        uint32_t nv = 0, ni = 0;
        if (!read(&piece, 1) || !read(&mat, 1) || !read(&pad, 2) || !read(&nv, 4) || !read(&ni, 4)) return bake;
        if (piece >= static_cast<uint8_t>(WeaponPiece::Count) || ni % 3 != 0) return bake;
        WeaponBakeChunk chunk;
        chunk.piece    = static_cast<WeaponPiece>(piece);
        chunk.material = mat;
        chunk.vertices.resize(static_cast<size_t>(nv) * 8);
        chunk.indices.resize(ni);
        if (!read(chunk.vertices.data(), chunk.vertices.size() * sizeof(float)) || !read(chunk.indices.data(), chunk.indices.size() * sizeof(uint32_t))) return bake;
        for (uint32_t i : chunk.indices) {
            if (i >= nv) return bake;
        }
        for (float v : chunk.vertices) {
            if (!std::isfinite(v)) return bake;
        }
        bake.chunks.push_back(std::move(chunk));
    }
    if (at != data.size()) return bake;
    Json        meta;
    std::string error;
    if (!Json::ParseFile(metaPath, meta, &error)) {
        bake.error = error;
        return bake;
    }
    bake.source = meta["source"].Str();
    for (const Json& m : meta["materials"].Items()) {
        WeaponBakeMaterial w;
        w.name   = m["name"].Str();
        w.albedo = m["albedo"].Str();
        w.normal = m["normal"].Str();
        w.arm    = m["arm"].Str();
        w.cutoff = m["cutoff"].Float();
        const auto& c = m["color"].Items();
        if (c.size() >= 4) w.color = {c[0].Float(), c[1].Float(), c[2].Float(), c[3].Float()};
        w.metallic  = m["metallic"].Float();
        w.roughness = m["roughness"].Float(0.5f);
        bake.materials.push_back(std::move(w));
    }
    const Json& bones = meta["bones"];
    for (const std::string& name : bones.Keys()) {
        const Json& b = bones[name];
        bake.bones[name] = {Vec3(b["pos"]), Vec3(b["x"]), Vec3(b["y"]), Vec3(b["z"]), b["parent"].Str()};
    }
    for (const WeaponBakeChunk& c : bake.chunks) {
        if (c.material >= static_cast<int>(bake.materials.size())) {
            bake.error = "a chunk names a material the file does not have";
            return bake;
        }
    }
    bake.status = WeaponBake::Fresh;
    return bake;
}
}  // namespace

WeaponBake Load(WeaponModel model) {
    WeaponBake bake = ReadFiles(Path(model), MetaPath(model));
    if (bake.status == WeaponBake::Fresh && bake.hash != Weapons::RecipeHash(model)) bake.status = WeaponBake::Stale;
    return bake;
}

const WeaponBake& Get(WeaponModel model) {
    static std::array<WeaponBake, static_cast<size_t>(WeaponModel::Count)> bakes;
    static std::array<bool, static_cast<size_t>(WeaponModel::Count)>       read{};
    static std::mutex                                                      lock;
    const size_t                                                           i = std::min(static_cast<size_t>(model), bakes.size() - 1);
    std::lock_guard<std::mutex>                                            hold(lock);
    if (!read[i]) {
        bakes[i] = Load(model);
        read[i]  = true;
    }
    return bakes[i];
}

const char* StatusName(WeaponBake::Status status) {
    switch (status) {
        case WeaponBake::Fresh: return "fresh";
        case WeaponBake::Missing: return "missing";
        case WeaponBake::Stale: return "stale";
        default: return "broken";
    }
}

WeaponBake ReadProp(const std::string& path, const std::string& metaPath) { return ReadFiles(path, metaPath); }

}  // namespace WeaponBakes

namespace PropBakes {

std::string Path(const std::string& model) { return AssetPath("props/" + model + ".wmesh"); }
std::string Texture(const std::string& file) { return file.empty() ? file : AssetPath("props/" + file); }
WeaponBake  Load(const std::string& model) { return WeaponBakes::ReadProp(Path(model), AssetPath("props/" + model + ".json")); }

const WeaponBake& Get(const std::string& model) {
    static std::map<std::string, WeaponBake> bakes;
    static std::mutex                        lock;
    std::lock_guard<std::mutex>              hold(lock);
    auto                                     it = bakes.find(model);
    if (it == bakes.end()) it = bakes.emplace(model, Load(model)).first;
    return it->second;
}

}  // namespace PropBakes

}  // namespace loco
