// RenderScene.cpp - Static mesh, HD..SLOD4 LOD switching, MILO interior portal culling,
// and per-GUID live-edit sync for Blender-authored LevelScene data.

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <unordered_set>

#include "app/MeshBuilder.h"
#include "app/RenderWorld.h"
#include "world/SceneFormat.h"

#include "engine/Application.h"
#include "engine/Log.h"
#include "engine/ecs/Scene.h"
#include "engine/ecs/SimpleComponents.h"
#include "engine/renderer/TextureMaterial.h"

namespace fs = std::filesystem;

namespace loco {

namespace {

glm::mat4 InstanceMatrix(const SceneInstance& inst) {
    return glm::translate(glm::mat4(1.0f), inst.pos) * glm::mat4_cast(inst.rot) * glm::scale(glm::mat4(1.0f), inst.scale);
}

void PlaceEntity(se::Entity e, const glm::mat4& m) {
    if (e.IsValid()) e.GetComponent<se::TransformComponent>().WorldMatrix = m;
}

void SetEntityVisible(se::Entity e, bool visible) {
    if (e.IsValid()) e.GetComponent<se::MeshRenderComponent>().IsVisible = visible;
}

std::string ResolveTextureNear(const std::string& metaPath, const std::string& texRel) {
    if (texRel.empty()) return {};
    const fs::path t(texRel);
    if (t.is_absolute()) return t.lexically_normal().string();
    const fs::path dir = fs::path(metaPath).parent_path();
    const fs::path candidate = dir / t;
    if (fs::exists(candidate)) return candidate.lexically_normal().string();
    return candidate.lexically_normal().string();
}

}  // namespace

const std::vector<RenderWorld::WeaponMesh>& RenderWorld::LoadSceneMesh(const std::string& wmeshPath, const std::string& metaPath) {
    static const std::vector<WeaponMesh> kEmpty;
    if (wmeshPath.empty()) return kEmpty;

    std::error_code ec;
    int64_t         stamp = 0;
    if (fs::exists(wmeshPath, ec)) {
        stamp = fs::last_write_time(wmeshPath, ec).time_since_epoch().count();
    }
    auto it = sceneMeshCache_.find(wmeshPath);
    if (it != sceneMeshCache_.end() && it->second.stamp == stamp && !it->second.meshes.empty()) {
        return it->second.meshes;
    }

    std::string resolvedMeta = metaPath;
    if (resolvedMeta.empty()) {
        fs::path mp(wmeshPath);
        mp.replace_extension(".json");
        resolvedMeta = mp.string();
    }

    WeaponBake bake = WeaponBakes::ReadProp(wmeshPath, resolvedMeta);
    if (bake.status != WeaponBake::Fresh) {
        SE_LOG_WARN("[loco] scene mesh unreadable ({}): {}", wmeshPath, bake.error);
        return kEmpty;
    }

    std::vector<WeaponMesh>                           out;
    std::vector<std::shared_ptr<se::TextureMaterial>> looks;
    looks.reserve(bake.materials.size());
    for (const WeaponBakeMaterial& m : bake.materials) {
        auto look             = std::make_shared<se::TextureMaterial>();
        look->Albedo          = WeaponTexture(ResolveTextureNear(resolvedMeta, m.albedo));
        look->Normal          = WeaponTexture(ResolveTextureNear(resolvedMeta, m.normal));
        look->Packed          = WeaponTexture(ResolveTextureNear(resolvedMeta, m.arm));
        look->BaseColor       = m.color;
        look->MetallicFactor  = m.metallic;
        look->RoughnessFactor = m.roughness;
        look->AlphaCutoff     = m.cutoff;
        looks.push_back(std::move(look));
    }
    for (const WeaponBakeChunk& c : bake.chunks) {
        MeshBuilder mb;
        mb.AppendTextured(c.vertices.data(), c.vertices.size() / 8, c.indices.data(), c.indices.size());
        if (!mb.Empty()) {
            const size_t mi = static_cast<size_t>(std::clamp(c.material, 0, static_cast<int>(looks.size()) - 1));
            out.push_back({c.piece, looks[mi], mb.Build()});
        }
    }

    SceneMeshCache& entry = sceneMeshCache_[wmeshPath];
    entry.stamp           = stamp;
    entry.meshes          = std::move(out);
    return entry.meshes;
}

void RenderWorld::ClearScene() {
    if (scene_) {
        for (auto& iv : sceneInstances_) {
            for (auto& lg : iv.lods) {
                for (se::Entity& e : lg.entities) {
                    if (e.IsValid()) scene_->DestroyEntity(e);
                }
            }
        }
    }
    sceneInstances_.clear();
    sceneByGuid_.clear();
    sceneRevision_ = 0;
    sceneStats_    = SceneRenderStats{};
}

void RenderWorld::BuildScene(Simulation& sim) {
    ClearScene();
    const LevelScene* sc = sim.GetLevel().scene.get();
    if (!sc || !scene_) return;

    sceneInstances_.reserve(sc->instances.size());
    for (size_t i = 0; i < sc->instances.size(); ++i) {
        const SceneInstance&  inst = sc->instances[i];
        const SceneArchetype* arch = sc->FindArchetype(inst.archetype);

        SceneInstanceVisual iv;
        iv.guid      = inst.guid;
        iv.archetype = inst.archetype;
        iv.room      = inst.room;
        if (arch) {
            iv.boundsMin = arch->boundsMin;
            iv.boundsMax = arch->boundsMax;
            const glm::mat4 worldM = InstanceMatrix(inst);
            for (size_t li = 0; li < arch->lods.size(); ++li) {
                const SceneLodEntry& le        = arch->lods[li];
                const std::string    wmeshPath = sc->ResolvePath(le.mesh);
                const std::string    metaPath  = le.meta.empty() ? std::string() : sc->ResolvePath(le.meta);
                const auto&          meshes    = LoadSceneMesh(wmeshPath, metaPath);

                SceneLodGroup group;
                group.level = le.level;
                for (size_t ci = 0; ci < meshes.size(); ++ci) {
                    const std::string ename = "scene_" + inst.guid + "_L" + std::to_string(li) + "_" + std::to_string(ci);
                    se::Entity        e     = Spawn(ename, meshes[ci].mesh, meshes[ci].look, inst.castShadows);
                    PlaceEntity(e, worldM);
                    SetEntityVisible(e, false);
                    group.entities.push_back(e);
                }
                iv.lods.push_back(std::move(group));
            }
        }
        sceneByGuid_[iv.guid] = sceneInstances_.size();
        sceneInstances_.push_back(std::move(iv));
    }

    sceneRevision_ = sc->revision;
    SE_LOG_INFO("[loco] scene '{}': {} archetypes, {} instances, {} interiors, {} occluders",
                sc->name, sc->archetypes.size(), sc->instances.size(), sc->interiors.size(), sc->occluders.size());
}

void RenderWorld::RebuildScene(Simulation& sim) {
    sceneMeshCache_.clear();
    BuildScene(sim);
    SyncScene(sim);
}

void RenderWorld::RebuildLevelGeometry(Simulation& sim) {
    if (!scene_) return;
    for (auto& e : levelEntities_) {
        if (e.IsValid()) scene_->DestroyEntity(e);
    }
    levelEntities_.clear();
    for (auto& e : walkwayEntities_) {
        if (e.IsValid()) scene_->DestroyEntity(e);
    }
    walkwayEntities_.clear();
    for (auto& parts : fixtureEntities_) {
        for (auto& e : parts) {
            if (e.IsValid()) scene_->DestroyEntity(e);
        }
    }
    fixtureEntities_.clear();
    BuildLevel(sim);
    SyncScene(sim);
}

void RenderWorld::RebuildFullLevel(Simulation& sim) {
    if (!scene_) return;
    // The map read again (an edit in the editor): its sun, sky and clock as they are now saved,
    // those that changed (the clock is not set back by an edit to something else).
    ApplyLevelSky(sim.GetLevel(), true);
    ApplySettings();
    sceneMeshCache_.clear();
    RebuildLevelGeometry(sim);
    Rebuild(sim);
    BuildCars(sim);
    shardsVersion_ = -1;
}

bool RenderWorld::SyncSceneInstance(Simulation& sim, const std::string& guid) {
    const LevelScene* sc = sim.GetLevel().scene.get();
    if (!sc) return false;
    const auto it = sceneByGuid_.find(guid);
    const int  si = sc->FindInstanceIndex(guid);
    if (it == sceneByGuid_.end() || si < 0) return false;

    const SceneInstance& inst   = sc->instances[static_cast<size_t>(si)];
    SceneInstanceVisual& iv     = sceneInstances_[it->second];
    const glm::mat4      worldM = InstanceMatrix(inst);
    iv.room                     = inst.room;
    iv.activeLod                = -2;  // force LOD visibility refresh on next SyncScene
    for (auto& lg : iv.lods) {
        for (se::Entity& e : lg.entities) {
            PlaceEntity(e, worldM);
            if (e.IsValid()) e.GetComponent<se::MeshRenderComponent>().CastShadows = inst.castShadows;
        }
    }
    return true;
}

void RenderWorld::SyncScene(Simulation& sim) {
    const LevelScene* sc = sim.GetLevel().scene.get();
    if (!sc) {
        if (!sceneInstances_.empty()) ClearScene();
        return;
    }

    // If instances were added/removed or archetype assignments changed, rebuild visuals cleanly.
    bool structureChanged = sceneInstances_.size() != sc->instances.size();
    if (!structureChanged && sceneRevision_ != sc->revision) {
        for (size_t i = 0; i < sc->instances.size(); ++i) {
            if (sceneInstances_[i].guid != sc->instances[i].guid || sceneInstances_[i].archetype != sc->instances[i].archetype) {
                structureChanged = true;
                break;
            }
        }
    }
    if (structureChanged) {
        BuildScene(sim);
    } else if (sceneRevision_ != sc->revision) {
        for (const SceneInstance& inst : sc->instances) SyncSceneInstance(sim, inst.guid);
        sceneRevision_ = sc->revision;
    }

    const glm::vec3 eye = eyeSet_ ? eye_ : sim.Camera().Position();
    const glm::vec3 fwd = sim.Camera().Forward();
    const float     fovRad = Radians(sim.Camera().Fov());
    // Slightly wider half-cone than vertical FOV to cover wide aspect ratio corners cleanly.
    const float     cosHalf = std::cos(std::min(fovRad * 0.85f, kPi * 0.48f));

    std::unordered_set<std::string> visibleRooms;
    const bool                      hasInteriors = !sc->interiors.empty();
    const SceneRoom*                curRoom      = hasInteriors ? sc->RoomAt(eye) : nullptr;
    if (hasInteriors) visibleRooms = sc->VisibleRooms(eye, fwd, cosHalf);

    // Map room names -> canonical room keys (guid) so instances can reference either name or GUID.
    std::unordered_map<std::string, std::string> roomAlias;
    if (hasInteriors) {
        for (const SceneInterior& interior : sc->interiors) {
            for (const SceneRoom& rm : interior.rooms) {
                const std::string canon = !rm.guid.empty() ? rm.guid : rm.name;
                if (!rm.guid.empty()) roomAlias[rm.guid] = canon;
                if (!rm.name.empty()) roomAlias[rm.name] = canon;
            }
        }
    }

    SceneRenderStats stats;
    stats.instances    = static_cast<int>(sc->instances.size());
    stats.visibleRooms = static_cast<int>(visibleRooms.size());
    stats.activeRoom   = curRoom ? curRoom->name : "exterior";

    for (size_t i = 0; i < sc->instances.size() && i < sceneInstances_.size(); ++i) {
        const SceneInstance& inst   = sc->instances[i];
        SceneInstanceVisual& iv     = sceneInstances_[i];
        const glm::mat4      worldM = InstanceMatrix(inst);

        int desired = -1;
        if (inst.visible && !iv.lods.empty()) {
            bool roomVisible = true;
            if (hasInteriors && !inst.room.empty()) {
                const auto        ait  = roomAlias.find(inst.room);
                const std::string rkey = ait != roomAlias.end() ? ait->second : inst.room;
                roomVisible            = visibleRooms.count(rkey) > 0;
                if (!roomVisible) ++stats.culledByPortal;
            }
            if (roomVisible) {
                const glm::vec3 halfExt = 0.5f * (iv.boundsMax - iv.boundsMin) * glm::abs(inst.scale);
                const float     radius  = glm::length(halfExt);
                const float     dist    = std::max(glm::distance(eye, inst.pos) - radius, 0.0f);
                desired                 = sc->SelectLod(inst, dist);
                if (desired < 0) ++stats.culledByDistance;
            }
        }

        if (desired != iv.activeLod) {
            for (size_t li = 0; li < iv.lods.size(); ++li) {
                const bool show = static_cast<int>(li) == desired;
                for (se::Entity& e : iv.lods[li].entities) SetEntityVisible(e, show);
            }
            iv.activeLod = desired;
        }

        // Monster Engine's scene_->OnUpdate() recomputes TransformComponent::WorldMatrix from local
        // TRS every frame, so every visible entity must receive its world matrix after OnUpdate()
        // (same pattern used by cars_, props_, fixtures_, and characters_ in RenderWorld::Sync).
        if (desired >= 0 && desired < static_cast<int>(iv.lods.size())) {
            for (se::Entity& e : iv.lods[static_cast<size_t>(desired)].entities) {
                PlaceEntity(e, worldM);
            }
            ++stats.drawn;
            const int lv = static_cast<int>(iv.lods[static_cast<size_t>(desired)].level);
            if (lv >= 0 && lv < 6) ++stats.lodCounts[lv];
        }
    }

    sceneStats_ = std::move(stats);
}

}  // namespace loco
