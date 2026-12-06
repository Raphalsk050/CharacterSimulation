// The pieces of panes, boards and panels (world/Breakables.h): each piece its own mesh, a slab of
// the panel's thickness with the piece's outline, made when the piece is made and placed every
// frame where its body is (the pieces still in place where the panel is). Glass is drawn in the
// glass pass as the level's panes are; wood and plywood with the wood's finish.
#include <string>
#include <unordered_map>

#include "app/MeshBuilder.h"
#include "app/RenderWorld.h"
#include "world/Breakables.h"

#include "engine/ecs/Scene.h"
#include "engine/ecs/SimpleComponents.h"
#include "engine/renderer/TextureMaterial.h"

namespace loco {

namespace {

void Place(se::Entity e, const glm::mat4& m) {
    if (e.IsValid()) e.GetComponent<se::TransformComponent>().WorldMatrix = m;
}

// A slab: the outline (round its middle, counter-clockwise in x, y) from z -h to +h; uv in metres
// times `uvPerMetre` across the faces, along the edge round the sides.
std::shared_ptr<se::VertexArray> Slab(const std::vector<glm::vec2>& outline, float h, float uvPerMetre, const glm::vec2& at) {
    std::vector<float>    v;
    std::vector<uint32_t> idx;
    auto vertex = [&](const glm::vec3& p, const glm::vec3& n, const glm::vec2& uv) {
        v.insert(v.end(), {p.x, p.y, p.z, n.x, n.y, n.z, uv.x, uv.y});
        return static_cast<uint32_t>(v.size() / 8 - 1);
    };
    const size_t k = outline.size();
    for (int side = 0; side < 2; ++side) {
        const float     z = side == 0 ? h : -h;
        const glm::vec3 n(0.0f, 0.0f, side == 0 ? 1.0f : -1.0f);
        const uint32_t  base = static_cast<uint32_t>(v.size() / 8);
        for (const glm::vec2& q : outline) vertex({q.x, q.y, z}, n, (q + at) * uvPerMetre);
        for (size_t i = 1; i + 1 < k; ++i) {
            if (side == 0) idx.insert(idx.end(), {base, base + static_cast<uint32_t>(i), base + static_cast<uint32_t>(i + 1)});
            else idx.insert(idx.end(), {base, base + static_cast<uint32_t>(i + 1), base + static_cast<uint32_t>(i)});
        }
    }
    float run = 0.0f;
    for (size_t i = 0; i < k; ++i) {
        const glm::vec2 a = outline[i], b = outline[(i + 1) % k];
        const glm::vec2 d = b - a;
        const float     len = glm::length(d);
        if (len < 1e-6f) continue;
        const glm::vec3 n(d.y / len, -d.x / len, 0.0f);
        const uint32_t  a0 = vertex({a.x, a.y, h}, n, glm::vec2(run, h) * uvPerMetre), a1 = vertex({a.x, a.y, -h}, n, glm::vec2(run, -h) * uvPerMetre);
        const uint32_t  b0 = vertex({b.x, b.y, h}, n, glm::vec2(run + len, h) * uvPerMetre), b1 = vertex({b.x, b.y, -h}, n, glm::vec2(run + len, -h) * uvPerMetre);
        idx.insert(idx.end(), {a0, a1, b1, a0, b1, b0});
        run += len;
    }
    MeshBuilder mb;
    mb.AppendTextured(v.data(), v.size() / 8, idx.data(), idx.size());
    return mb.Build();
}

}  // namespace

void RenderWorld::SyncBreakables(Simulation& sim) {
    Breakables& br = sim.Breaks();
    // What came away takes the marks on it with it (the holes in a board that broke there).
    for (const Breakables::Break& b : br.Breaks()) {
        if (b.serial <= breaksSeen_) continue;
        breaksSeen_ = b.serial;
        for (const Breakables::Break::Box& box : b.gone) marks_.EraseInside(box.centre, box.rot, box.half);
    }
    const auto& pieces = br.Pieces();
    if (br.Version() != shardsVersion_) {
        shardsVersion_ = br.Version();
        std::unordered_map<int, int> live;
        for (size_t i = 0; i < pieces.size(); ++i) live[pieces[i].serial] = static_cast<int>(i);
        // Gone: gone from the scene; the rest told where their piece is now in the list.
        for (size_t i = 0; i < shards_.size();) {
            const auto it = live.find(shards_[i].serial);
            if (it != live.end()) {
                shards_[i].index = it->second;
                live.erase(it);
                ++i;
                continue;
            }
            if (shards_[i].entity.IsValid()) scene_->DestroyEntity(shards_[i].entity);
            shards_.erase(shards_.begin() + static_cast<std::ptrdiff_t>(i));
        }
        // New: a mesh each.
        if (!shardGlass_) {
            shardGlass_            = Material(glm::vec3(0.02f), 0.0f, 0.02f, 0.0f, 0.0f, glm::vec3(0.0f));
            shardGlass_->Glass     = 0.9f;
            shardGlass_->GlassDirt = 0.35f;
        }
        for (const auto& [serial, index] : live) {
            const Breakables::Piece& pc    = pieces[static_cast<size_t>(index)];
            const LevelPanel&        panel = br.Panels()[static_cast<size_t>(pc.panel)];
            const bool               glass = panel.kind == PanelKind::Glass;
            const auto look = glass ? shardGlass_ : Finish(Surface::Grain, panel.color);
            const auto mesh = Slab(pc.outline, panel.thickness * 0.5f, glass ? 0.0f : 1.0f, pc.middle);
            shards_.push_back({serial, index, Spawn("shard_" + std::to_string(serial), mesh, look, !glass)});
        }
    }
    for (const ShardVisual& v : shards_) {
        if (v.index < 0 || v.index >= static_cast<int>(pieces.size())) continue;
        Place(v.entity, br.PoseOf(pieces[static_cast<size_t>(v.index)], sim.Physics()).ToMat4());
    }
}

}  // namespace loco
