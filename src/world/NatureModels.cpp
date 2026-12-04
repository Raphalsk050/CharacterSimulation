#include "world/NatureModels.h"

#include <algorithm>
#include <cctype>
#include <map>
#include <mutex>

#include <gtc/quaternion.hpp>

#include "core/Json.h"
#include "world/Nature.h"

namespace loco {

namespace {

// "pachira_aquatica_01_leaves_a" and "..._bark_a" are one plant: the name less its material word.
// "searsia_lucida_a_LOD0": less its level. -1 for a file's own coarser levels.
std::string VariantKey(std::string name, bool& coarser) {
    coarser = false;
    const size_t lod = name.rfind("_LOD");
    if (lod != std::string::npos && lod + 4 < name.size() && std::isdigit(static_cast<unsigned char>(name[lod + 4]))) {
        coarser = name[lod + 4] != '0';
        name    = name.substr(0, lod);
    }
    for (const char* word : {"_bark_", "_leaves_", "_twigs_", "_branches_", "_trunk_"}) {
        const size_t at = name.find(word);
        if (at != std::string::npos) name = name.substr(0, at) + "_" + name.substr(at + std::char_traits<char>::length(word));
    }
    return name;
}

glm::mat3 Basis(const Json& node) {
    glm::quat q(1.0f, 0.0f, 0.0f, 0.0f);
    glm::vec3 s(1.0f);
    if (node["rotation"].Items().size() == 4) {
        const auto& r = node["rotation"].Items();
        q = glm::quat(r[3].Float(), r[0].Float(), r[1].Float(), r[2].Float());  // (glTF: x, y, z, w)
    }
    if (node["scale"].Items().size() == 3)
        for (int k = 0; k < 3; ++k) s[k] = node["scale"].Items()[static_cast<size_t>(k)].Float();
    glm::mat3 m = glm::mat3_cast(q);
    m[0] *= s.x, m[1] *= s.y, m[2] *= s.z;
    return m;
}

}  // namespace

NatureModel ReadNatureModel(const std::string& file) {
    NatureModel m;
    m.file = file;
    Json g;
    if (file.empty() || !Json::ParseFile(file, g)) return m;
    const Json& nodes = g["nodes"];
    const Json& meshes = g["meshes"];
    const Json& accessors = g["accessors"];
    std::map<std::string, size_t> byKey;
    for (size_t n = 0; n < nodes.Items().size(); ++n) {
        const Json& node = nodes.Items()[n];
        if (!node.Has("mesh")) continue;
        bool              coarser = false;
        const std::string key     = VariantKey(node["name"].Str("node" + std::to_string(n)), coarser);
        if (coarser) continue;
        const Json&     mesh  = meshes.Items()[static_cast<size_t>(node["mesh"].Int())];
        const glm::mat3 basis = Basis(node);
        glm::vec3       lo(1e30f), hi(-1e30f);
        for (const Json& p : mesh["primitives"].Items()) {
            const Json& a = accessors.Items()[static_cast<size_t>(p["attributes"]["POSITION"].Int())];
            if (a["min"].Items().size() < 3 || a["max"].Items().size() < 3) continue;
            glm::vec3 alo, ahi;
            for (int k = 0; k < 3; ++k) alo[k] = a["min"].Items()[static_cast<size_t>(k)].Float(), ahi[k] = a["max"].Items()[static_cast<size_t>(k)].Float();
            for (int c = 0; c < 8; ++c) {  // the box's corners, turned and scaled as the node is
                const glm::vec3 p = basis * glm::vec3(c & 1 ? ahi.x : alo.x, c & 2 ? ahi.y : alo.y, c & 4 ? ahi.z : alo.z);
                lo = glm::min(lo, p), hi = glm::max(hi, p);
            }
        }
        auto it = byKey.find(key);
        if (it == byKey.end()) {
            it = byKey.emplace(key, m.variants.size()).first;
            NatureVariant v;
            v.name = key, v.min = lo, v.max = hi;
            m.variants.push_back(v);
        }
        NatureVariant& v = m.variants[it->second];
        v.nodes.push_back(static_cast<int>(n));
        v.basis.push_back(basis);
        v.min = glm::min(v.min, lo), v.max = glm::max(v.max, hi);
    }
    // In name order (a, b, c ...), whatever order the file has them in.
    std::sort(m.variants.begin(), m.variants.end(), [](const NatureVariant& a, const NatureVariant& b) { return a.name < b.name; });
    return m;
}

const NatureModel& NatureModelFor(const std::string& role) {
    static std::mutex                         lock;
    static std::map<std::string, NatureModel> cache;
    std::lock_guard<std::mutex>               g(lock);
    auto                                      it = cache.find(role);
    if (it == cache.end()) it = cache.emplace(role, ReadNatureModel(Nature::Get().Path(role))).first;
    return it->second;
}

}  // namespace loco
