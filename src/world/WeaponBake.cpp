#include "world/WeaponBake.h"

#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>

#include "anim/AnimSet.h"

namespace loco {

size_t WeaponBake::Triangles() const {
    size_t n = 0;
    for (const WeaponBakeChunk& c : chunks) n += c.indices.size() / 3;
    return n;
}

namespace WeaponBakes {

std::string Path(WeaponModel model) { return AssetPath(std::string("weapons/") + Weapons::Id(model) + ".wmesh"); }

WeaponBake Load(WeaponModel model) {
    WeaponBake    bake;
    std::ifstream in(Path(model), std::ios::binary);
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
    if (!read(magic, 4) || std::memcmp(magic, "WMSH", 4) != 0 || !read(&version, 4) || version != 1 || !read(&bake.hash, 4) || !read(&count, 4)) return bake;
    for (uint32_t c = 0; c < count; ++c) {
        uint8_t  piece = 0, mat = 0;
        uint16_t pad = 0;
        uint32_t nv = 0, ni = 0;
        if (!read(&piece, 1) || !read(&mat, 1) || !read(&pad, 2) || !read(&nv, 4) || !read(&ni, 4)) return bake;
        if (piece >= static_cast<uint8_t>(WeaponPiece::Count) || mat >= static_cast<uint8_t>(WeaponMat::Count) || ni % 3 != 0) return bake;
        WeaponBakeChunk chunk;
        chunk.piece = static_cast<WeaponPiece>(piece);
        chunk.mat   = static_cast<WeaponMat>(mat);
        chunk.vertices.resize(static_cast<size_t>(nv) * 6);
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
    bake.status = bake.hash == Weapons::RecipeHash(model) ? WeaponBake::Fresh : WeaponBake::Stale;
    return bake;
}

const char* StatusName(WeaponBake::Status status) {
    switch (status) {
        case WeaponBake::Fresh: return "fresh";
        case WeaponBake::Missing: return "missing";
        case WeaponBake::Stale: return "stale";
        default: return "broken";
    }
}

}  // namespace WeaponBakes

}  // namespace loco
