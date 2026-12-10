// loco_tests clusters <model file> [...]: builds the engine's cluster geometry (renderer/ClusterMesh.h)
// of each model and prints, level by level, its clusters, triangles and error; then checks it:
//   - every cluster holds 1 to 128 triangles, of one material, and level 0 holds the model's own;
//   - errors and spheres grow up the graph (a cluster's within its group's), what makes the cut sound;
//   - seen from near to far, the cut drawn has no crack: an edge that only one drawn triangle has
//     must be an open edge of the whole level that triangle comes from;
//   - the cut's surface area stays within 10% of the model's.
// Exit 0 when every check holds.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm.hpp>
#include <gtc/matrix_transform.hpp>

#include "engine/renderer/ClusterMesh.h"
#include "engine/resources/AssimpModelLoader.h"

namespace {

struct Merged {
    std::vector<glm::vec3> positions, normals;
    std::vector<glm::vec2> uvs;
    std::vector<uint32_t>  indices, materials;
};

// Every sub-mesh in one vertex list, a material each (the file's own coarser levels, *_LOD1 and
// on, left out).
Merged Merge(const se::ModelData& data) {
    Merged m;
    for (size_t s = 0; s < data.SubMeshes.size(); ++s) {
        const se::SubMeshData& sub = data.SubMeshes[s];
        const size_t           lod = sub.Name.find("_LOD");
        if (lod != std::string::npos && lod + 4 < sub.Name.size() && sub.Name[lod + 4] != '0') continue;
        const uint32_t base = static_cast<uint32_t>(m.positions.size());
        for (const se::ModelVertex& v : sub.Vertices) {
            m.positions.push_back(v.Position);
            m.normals.push_back(v.Normal);
            m.uvs.push_back(v.TexCoord);
        }
        for (uint32_t i : sub.Indices) m.indices.push_back(base + i);
        for (size_t t = 0; t < sub.Indices.size() / 3; ++t) m.materials.push_back(static_cast<uint32_t>(s));
    }
    return m;
}

uint64_t EdgeKey(uint32_t a, uint32_t b) { return a < b ? (uint64_t(a) << 32) | b : (uint64_t(b) << 32) | a; }

int Check(const char* name, bool ok, const std::string& detail) {
    std::printf("  check %-26s %s  %s\n", name, ok ? "ok  " : "FAIL", detail.c_str());
    return ok ? 0 : 1;
}

int RunOne(const std::string& path) {
    se::AssimpModelLoader loader;
    auto                  data = loader.Load(path);
    if (!data || !data->IsValid()) {
        std::printf("%s: could not read\n", path.c_str());
        return 1;
    }
    Merged m = Merge(*data);
    // LOCO_CLUSTERS_WELD=1: vertices in the same place made one (texture seams gone; to see what they cost).
    if (const char* w = std::getenv("LOCO_CLUSTERS_WELD"); w && std::strcmp(w, "1") == 0) {
        std::unordered_map<std::string, uint32_t> first;
        for (uint32_t& i : m.indices) i = first.emplace(std::string(reinterpret_cast<const char*>(&m.positions[i]), sizeof(glm::vec3)), i).first->second;
    }
    se::ClusterMeshInput in;
    in.Positions    = &m.positions[0].x;
    in.VertexCount  = m.positions.size();
    in.Indices      = m.indices.data();
    in.IndexCount   = m.indices.size();
    in.Normals      = &m.normals[0].x;
    in.NormalStride = sizeof(glm::vec3);
    in.UVs          = &m.uvs[0].x;
    in.UVStride     = sizeof(glm::vec2);
    in.Materials    = m.materials.data();
    const auto            t0 = std::chrono::steady_clock::now();
    const se::ClusterMesh cm = se::ClusterMesh::BuildUncached(in);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    // Places: vertices in the same position are one (as the builder matches edges).
    std::unordered_map<std::string, uint32_t> placeOf;
    std::vector<uint32_t>                     place(m.positions.size());
    for (size_t v = 0; v < m.positions.size(); ++v)
        place[v] = placeOf.emplace(std::string(reinterpret_cast<const char*>(&m.positions[v]), sizeof(glm::vec3)), uint32_t(placeOf.size())).first->second;
    glm::vec3 lo(1e30f), hi(-1e30f);
    for (const glm::vec3& p : m.positions) lo = glm::min(lo, p), hi = glm::max(hi, p);
    const float radius = 0.5f * glm::length(hi - lo);

    std::printf("%s\n  %zu triangles, %zu vertices, %zu materials, radius %.3f; built in %.0f ms\n", path.c_str(), m.indices.size() / 3, m.positions.size(),
                data->SubMeshes.size(), radius, ms);
    for (size_t l = 0; l < cm.Levels.size(); ++l)
        std::printf("  level %2zu: %6u clusters %8u triangles %5u groups  error %.5f (%.3f%% of the radius)\n", l, cm.Levels[l].Clusters, cm.Levels[l].Triangles,
                    cm.Levels[l].Groups, cm.Levels[l].MaxError, 100.0f * cm.Levels[l].MaxError / radius);

    int fails = 0;
    // Sizes.
    {
        std::vector<uint32_t> vertexMaterial(m.positions.size(), 0);
        for (size_t t = 0; t < m.materials.size(); ++t)
            for (int k = 0; k < 3; ++k) vertexMaterial[m.indices[3 * t + k]] = m.materials[t];
        uint32_t bad = 0, mixed = 0, leafTris = 0;
        for (const se::ClusterMeshCluster& c : cm.Clusters) {
            bad += c.TriangleCount == 0 || c.TriangleCount > se::ClusterMesh::kMaxTriangles;
            for (uint32_t i = 0; i < 3 * c.TriangleCount; ++i) mixed += vertexMaterial[cm.Indices[c.FirstIndex + i]] != c.Material;
            if (c.Level == 0) leafTris += c.TriangleCount;
        }
        fails += Check("cluster sizes", bad == 0 && leafTris == m.indices.size() / 3,
                       std::to_string(bad) + " out of 1..128, level 0 holds " + std::to_string(leafTris) + " of " + std::to_string(m.indices.size() / 3));
        fails += Check("one material a cluster", mixed == 0, std::to_string(mixed) + " vertices of another");
    }
    // Monotonic errors and nested spheres.
    {
        uint32_t badError = 0, badSphere = 0;
        for (const se::ClusterMeshCluster& c : cm.Clusters) {
            const se::ClusterMeshGroup& g = cm.Groups[c.Group];
            if (c.LodError > g.ParentError) ++badError;
            const float d = glm::length(glm::vec3(c.LodBounds) - glm::vec3(g.LodBounds));
            if (d + c.LodBounds.w > g.LodBounds.w * 1.0001f + 1e-6f) ++badSphere;
        }
        fails += Check("errors grow up the graph", badError == 0, std::to_string(badError) + " clusters above their group's");
        fails += Check("spheres nest", badSphere == 0, std::to_string(badSphere) + " clusters outside their group's");
    }
    // The cut from near to far: triangles, no cracks, the area kept.
    {
        std::vector<std::unordered_map<uint64_t, uint32_t>> levelEdges(cm.Levels.size());
        for (const se::ClusterMeshCluster& c : cm.Clusters)
            for (uint32_t t = 0; t < c.TriangleCount; ++t)
                for (int e = 0; e < 3; ++e) {
                    const uint32_t a = place[cm.Indices[c.FirstIndex + 3 * t + e]], b = place[cm.Indices[c.FirstIndex + 3 * t + (e + 1) % 3]];
                    if (a != b) ++levelEdges[c.Level][EdgeKey(a, b)];
                }
        auto area = [&](const se::ClusterMeshCluster& c) {
            float s = 0.0f;
            for (uint32_t t = 0; t < c.TriangleCount; ++t) {
                const glm::vec3 a = m.positions[cm.Indices[c.FirstIndex + 3 * t]], b = m.positions[cm.Indices[c.FirstIndex + 3 * t + 1]],
                                cc = m.positions[cm.Indices[c.FirstIndex + 3 * t + 2]];
                s += 0.5f * glm::length(glm::cross(b - a, cc - a));
            }
            return s;
        };
        float fullArea = 0.0f;
        for (const se::ClusterMeshCluster& c : cm.Clusters)
            if (c.Level == 0) fullArea += area(c);
        const float lodScale = se::ClusterMesh::LodScale(glm::radians(60.0f), 1080.0f);
        const glm::vec3 center = 0.5f * (lo + hi);
        uint32_t cracks = 0, worstArea = 0;
        float    worstAreaShare = 1.0f;
        for (float k : {1.2f, 2.0f, 4.0f, 8.0f, 16.0f, 32.0f, 64.0f, 128.0f, 512.0f}) {  // (the eye outside the mesh's sphere: nothing behind it)
            for (int side = 0; side < 2; ++side) {  // from the front and from a corner
                const glm::vec3 dir = side == 0 ? glm::vec3(0, 0, 1) : glm::normalize(glm::vec3(1, 0.7f, 0.4f));
                const glm::vec3 eye = center + dir * (k * radius);
                const glm::mat4 view = glm::lookAt(eye, center, glm::vec3(0, 1, 0));
                uint32_t        tris = 0;
                const std::vector<uint32_t> cut = cm.Cut(view, lodScale, 0.05f, &tris);
                std::unordered_map<uint64_t, uint32_t> edges;
                std::vector<uint32_t>                  perLevel(cm.Levels.size(), 0);
                float                                  cutArea = 0.0f;
                for (uint32_t ci : cut) {
                    const se::ClusterMeshCluster& c = cm.Clusters[ci];
                    ++perLevel[c.Level];
                    cutArea += area(c);
                    for (uint32_t t = 0; t < c.TriangleCount; ++t)
                        for (int e = 0; e < 3; ++e) {
                            const uint32_t a = place[cm.Indices[c.FirstIndex + 3 * t + e]], b = place[cm.Indices[c.FirstIndex + 3 * t + (e + 1) % 3]];
                            if (a != b) ++edges[EdgeKey(a, b)];
                        }
                }
                uint32_t here = 0;
                for (uint32_t ci : cut) {
                    const se::ClusterMeshCluster& c = cm.Clusters[ci];
                    for (uint32_t t = 0; t < c.TriangleCount; ++t)
                        for (int e = 0; e < 3; ++e) {
                            const uint32_t a = place[cm.Indices[c.FirstIndex + 3 * t + e]], b = place[cm.Indices[c.FirstIndex + 3 * t + (e + 1) % 3]];
                            if (a == b) continue;
                            const uint64_t key = EdgeKey(a, b);
                            if (edges[key] == 1 && levelEdges[c.Level][key] > 1) ++here;
                        }
                }
                cracks += here;
                const float share = fullArea > 0 ? cutArea / fullArea : 1.0f;
                if (k <= 8.0f && std::fabs(share - 1.0f) > std::fabs(worstAreaShare - 1.0f)) worstAreaShare = share, worstArea = 0;  // (seen big: over 100 pixels across)
                {
                    std::string levels;
                    for (size_t l = 0; l < perLevel.size(); ++l)
                        if (perLevel[l]) levels += " L" + std::to_string(l) + ":" + std::to_string(perLevel[l]);
                    std::printf("  %s %6.1f radii: %7u triangles in %5zu clusters, area %.3f, open edges not open in their level %u |%s\n", side ? "corner" : "front ", k, tris, cut.size(), share,
                                here, levels.c_str());
                }
            }
        }
        (void)worstArea;
        fails += Check("no cracks in the cut", cracks == 0, std::to_string(cracks) + " edges");
        fails += Check("area kept", std::fabs(worstAreaShare - 1.0f) < 0.1f, "worst " + std::to_string(worstAreaShare));
    }
    return fails;
}

}  // namespace

int RunClusterTool(int argc, char** argv) {
    if (argc < 3) {
        std::printf("usage: loco_tests clusters <model file> [...]\n");
        return 2;
    }
    int fails = 0;
    for (int i = 2; i < argc; ++i) fails += RunOne(argv[i]);
    std::printf(fails ? "clusters: %d checks failed\n" : "clusters: all checks hold\n", fails);
    return fails ? 1 : 0;
}
