#include "world/SceneFormat.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
#include <queue>
#include <unordered_map>

#include "anim/AnimSet.h"
#include "world/NatureModels.h"
#include "world/Weapons.h"

namespace fs = std::filesystem;

namespace loco {

namespace {

glm::vec2 ReadVec2(const Json& j, const glm::vec2& fallback = {0.0f, 0.0f}) {
    const auto& v = j.Items();
    return v.size() >= 2 ? glm::vec2(v[0].Float(fallback.x), v[1].Float(fallback.y)) : fallback;
}

glm::vec3 ReadVec3(const Json& j, const glm::vec3& fallback = {0.0f, 0.0f, 0.0f}) {
    const auto& v = j.Items();
    return v.size() >= 3 ? glm::vec3(v[0].Float(fallback.x), v[1].Float(fallback.y), v[2].Float(fallback.z)) : fallback;
}

// Quaternions in scene.json are stored as [x, y, z, w].
glm::quat ReadQuat(const Json& j) {
    const auto& v = j.Items();
    if (v.size() < 4) return kQuatIdentity;
    glm::quat q(v[3].Float(1.0f), v[0].Float(0.0f), v[1].Float(0.0f), v[2].Float(0.0f));
    const float len = glm::length(q);
    return len > 1e-6f ? q / len : kQuatIdentity;
}

Json WriteVec2(const glm::vec2& v) {
    Json a = Json::Array();
    a.Push(Json(v.x));
    a.Push(Json(v.y));
    return a;
}

Json WriteVec3(const glm::vec3& v) {
    Json a = Json::Array();
    a.Push(Json(v.x));
    a.Push(Json(v.y));
    a.Push(Json(v.z));
    return a;
}

Json WriteQuat(const glm::quat& q) {
    Json a = Json::Array();
    a.Push(Json(q.x));
    a.Push(Json(q.y));
    a.Push(Json(q.z));
    a.Push(Json(q.w));
    return a;
}

std::string NormalizeRoomKey(const std::string& key) {
    if (key.empty() || key == "exterior" || key == "limbo" || key == "0") return "";
    return key;
}

const char* ColliderKindName(SceneCollider::Kind k) {
    switch (k) {
        case SceneCollider::Kind::None: return "none";
        case SceneCollider::Kind::Mesh: return "mesh";
        case SceneCollider::Kind::Box: return "box";
        case SceneCollider::Kind::Sphere: return "sphere";
        case SceneCollider::Kind::Capsule: return "capsule";
        case SceneCollider::Kind::Cylinder: return "cylinder";
        case SceneCollider::Kind::Compound: return "compound";
    }
    return "none";
}

SceneCollider::Kind ColliderKindFromName(const std::string& s) {
    if (s == "mesh") return SceneCollider::Kind::Mesh;
    if (s == "box") return SceneCollider::Kind::Box;
    if (s == "sphere") return SceneCollider::Kind::Sphere;
    if (s == "capsule") return SceneCollider::Kind::Capsule;
    if (s == "cylinder") return SceneCollider::Kind::Cylinder;
    if (s == "compound") return SceneCollider::Kind::Compound;
    return SceneCollider::Kind::None;
}

const char* ChildKindName(ShapeDesc::CompoundChild::Kind k) {
    switch (k) {
        case ShapeDesc::CompoundChild::Box: return "box";
        case ShapeDesc::CompoundChild::Sphere: return "sphere";
        case ShapeDesc::CompoundChild::Capsule: return "capsule";
        case ShapeDesc::CompoundChild::Cylinder: return "cylinder";
        case ShapeDesc::CompoundChild::Hull: return "hull";
    }
    return "box";
}

ShapeDesc::CompoundChild::Kind ChildKindFromName(const std::string& s) {
    if (s == "sphere") return ShapeDesc::CompoundChild::Sphere;
    if (s == "capsule") return ShapeDesc::CompoundChild::Capsule;
    if (s == "cylinder") return ShapeDesc::CompoundChild::Cylinder;
    if (s == "hull") return ShapeDesc::CompoundChild::Hull;
    return ShapeDesc::CompoundChild::Box;
}

const char* PanelKindName(PanelKind k) {
    switch (k) {
        case PanelKind::Glass: return "glass";
        case PanelKind::Wood: return "wood";
        case PanelKind::Board: return "board";
    }
    return "glass";
}

PanelKind PanelKindFromName(const std::string& s) {
    if (s == "wood") return PanelKind::Wood;
    if (s == "board") return PanelKind::Board;
    return PanelKind::Glass;
}

const char* BoxShapeName(BoxShape s) {
    switch (s) {
        case BoxShape::Box: return "box";
        case BoxShape::Cylinder: return "cylinder";
        case BoxShape::Sphere: return "sphere";
    }
    return "box";
}

BoxShape BoxShapeFromName(const std::string& s) {
    if (s == "cylinder") return BoxShape::Cylinder;
    if (s == "sphere") return BoxShape::Sphere;
    return BoxShape::Box;
}

const char* NpcBehaviourName(NpcBehaviour b) {
    switch (b) {
        case NpcBehaviour::Idle: return "idle";
        case NpcBehaviour::Patrol: return "patrol";
        case NpcBehaviour::Talk: return "talk";
        case NpcBehaviour::Police: return "police";
    }
    return "idle";
}

NpcBehaviour NpcBehaviourFromName(const std::string& s) {
    if (s == "patrol") return NpcBehaviour::Patrol;
    if (s == "talk") return NpcBehaviour::Talk;
    if (s == "police") return NpcBehaviour::Police;
    return NpcBehaviour::Idle;
}

const char* CarryKindName(CarryKind k) {
    switch (k) {
        case CarryKind::None: return "none";
        case CarryKind::OneHand: return "one_hand";
        case CarryKind::TwoHand: return "two_hand";
        case CarryKind::Weapon: return "weapon";
    }
    return "none";
}

CarryKind CarryKindFromName(const std::string& s) {
    if (s == "one_hand") return CarryKind::OneHand;
    if (s == "two_hand") return CarryKind::TwoHand;
    if (s == "weapon") return CarryKind::Weapon;
    return CarryKind::None;
}

const char* FixtureKindName(FixtureKind k) {
    return k == FixtureKind::Dispenser ? "dispenser" : "door";
}

FixtureKind FixtureKindFromName(const std::string& s) {
    return s == "dispenser" ? FixtureKind::Dispenser : FixtureKind::Door;
}

bool PropDefPreset(const std::string& name, PropDef& out) {
    if (name == "ball") { out = PropLibrary::Ball(); return true; }
    if (name == "can") { out = PropLibrary::Can(); return true; }
    if (name == "mug") { out = PropLibrary::Mug(); return true; }
    if (name == "loot_bag") { out = PropLibrary::LootBag(); return true; }
    if (name == "gold_bar") { out = PropLibrary::GoldBar(); return true; }
    if (name == "cash" || name == "cash_stack") { out = PropLibrary::CashStack(); return true; }
    if (name == "watch") { out = PropLibrary::Watch(); return true; }
    if (name == "bottle") { out = PropLibrary::Bottle(); return true; }
    if (name == "brick") { out = PropLibrary::Brick(); return true; }
    if (name == "small_box") { out = PropLibrary::SmallBox(); return true; }
    if (name == "crate") { out = PropLibrary::Crate(); return true; }
    if (name == "big_crate") { out = PropLibrary::BigCrate(); return true; }
    if (name == "barrel") { out = PropLibrary::Barrel(); return true; }
    if (name == "cone") { out = PropLibrary::Cone(); return true; }
    const WeaponModel wm = Weapons::FromId(name);
    if (wm != WeaponModel::None) {
        out = PropLibrary::Weapon(wm);
        return true;
    }
    return false;
}

Json WritePropDef(const PropDef& d) {
    Json j = Json::Object();
    if (d.weapon.model != WeaponModel::None) {
        j.Set("preset", Json(Weapons::Id(d.weapon.model)));
        j.Set("name", Json(d.name));
        return j;
    }
    PropDef base;
    const bool isPreset = PropDefPreset(d.name, base);
    if (isPreset) j.Set("preset", Json(d.name));
    j.Set("name", Json(d.name));
    if (!isPreset) {
        const char* st = d.shape.type == ShapeDesc::Sphere ? "sphere" : d.shape.type == ShapeDesc::Cylinder ? "cylinder" : d.shape.type == ShapeDesc::Capsule ? "capsule" : "box";
        j.Set("shape", Json(st));
        j.Set("half", WriteVec3(d.shape.half));
        j.Set("radius", Json(d.shape.radius));
        j.Set("height", Json(d.shape.height));
        j.Set("mass", Json(d.mass));
        j.Set("carry", Json(CarryKindName(d.carry)));
        j.Set("grip", WriteVec3(d.grip));
        j.Set("color", WriteVec3(d.color));
        j.Set("metallic", Json(d.metallic));
        j.Set("roughness", Json(d.roughness));
        j.Set("friction", Json(d.friction));
        j.Set("restitution", Json(d.restitution));
        j.Set("harm", Json(d.harm));
        if (d.sips != 0) j.Set("sips", Json(static_cast<double>(d.sips)));
        if (d.value != 0) j.Set("value", Json(static_cast<double>(d.value)));
        if (d.bag != 0) j.Set("bag", Json(static_cast<double>(d.bag)));
        if (d.soft) j.Set("soft", Json(d.soft));
        if (!d.model.empty()) j.Set("model", Json(d.model));
    } else {
        if (glm::length(d.color - base.color) > 1e-3f) j.Set("color", WriteVec3(d.color));
        if (std::abs(d.mass - base.mass) > 1e-3f) j.Set("mass", Json(d.mass));
        if (d.sips != base.sips) j.Set("sips", Json(static_cast<double>(d.sips)));
        if (d.value != base.value) j.Set("value", Json(static_cast<double>(d.value)));
        if (d.bag != base.bag) j.Set("bag", Json(static_cast<double>(d.bag)));
        if (d.soft != base.soft) j.Set("soft", Json(d.soft));
        if (d.model != base.model) j.Set("model", Json(d.model));
    }
    return j;
}

PropDef ReadPropDef(const Json& j) {
    PropDef d;
    const std::string preset = j["preset"].Str(j["name"].Str());
    const bool        found  = PropDefPreset(preset, d);
    if (!found) {
        d.name = j["name"].Str("prop");
        const std::string st = j["shape"].Str("box");
        if (st == "sphere") d.shape.type = ShapeDesc::Sphere;
        else if (st == "cylinder") d.shape.type = ShapeDesc::Cylinder;
        else if (st == "capsule") d.shape.type = ShapeDesc::Capsule;
        else d.shape.type = ShapeDesc::Box;
        d.shape.half   = ReadVec3(j["half"], {0.1f, 0.1f, 0.1f});
        d.shape.radius = j["radius"].Float(0.1f);
        d.shape.height = j["height"].Float(0.2f);
        d.carry        = CarryKindFromName(j["carry"].Str("none"));
        d.grip         = ReadVec3(j["grip"]);
        d.metallic     = j["metallic"].Float(0.0f);
        d.roughness    = j["roughness"].Float(0.6f);
        d.friction     = j["friction"].Float(0.8f);
        d.restitution  = j["restitution"].Float(0.15f);
        d.harm         = j["harm"].Float(1.0f);
    }
    if (j.Has("name") && !j["name"].Str().empty()) d.name = j["name"].Str();
    if (j.Has("color")) d.color = ReadVec3(j["color"], d.color);
    if (j.Has("mass")) d.mass = j["mass"].Float(d.mass);
    if (j.Has("sips")) d.sips = j["sips"].Int(d.sips);
    if (j.Has("value")) d.value = j["value"].Int(d.value);
    if (j.Has("bag")) d.bag = j["bag"].Int(d.bag);
    if (j.Has("soft")) d.soft = j["soft"].Bool(d.soft);
    if (j.Has("model")) d.model = j["model"].Str(d.model);
    return d;
}

struct MeshCacheEntry {
    fs::file_time_type stamp{};
    SceneMeshData      data;
};

std::mutex& MeshCacheMutex() {
    static std::mutex m;
    return m;
}

std::unordered_map<std::string, MeshCacheEntry>& MeshCache() {
    static std::unordered_map<std::string, MeshCacheEntry> c;
    return c;
}

// What a painted plant collides by, as world/ForestLevel.cpp puts them for its own: a post round
// a tree's trunk, a box a little inside a rock, a log, a stump or roots. false: nothing to bump
// into (a shrub, a fern, a stone under the knee, twigs).
bool PaintedPlantBody(const LevelPlant& p, LevelBox& b) {
    const NatureModel& m = NatureModelFor(p.role);
    if (m.Empty()) return false;
    const NatureVariant& v  = m.variants[static_cast<size_t>(p.variant)];
    const float          cs = std::cos(p.yaw), sn = std::sin(p.yaw);
    auto turned = [&](const glm::vec3& o) { return glm::vec3(cs * o.x + sn * o.z, o.y, -sn * o.x + cs * o.z); };
    b.visible = false, b.climbable = false;
    b.rot     = glm::angleAxis(p.yaw, glm::vec3(0.0f, 1.0f, 0.0f));
    const auto starts = [&](const char* s) { return p.role.compare(0, std::strlen(s), s) == 0; };
    if (starts("model.tree.") || starts("model.small_tree.")) {
        // The trunk where the model has it (measured off the models); a small tree's in its middle.
        struct Trunk {
            const char* role;
            glm::vec2   at;
            float       r;
        };
        static const Trunk kTrunks[] = {{"model.tree.wide_1", {-0.09f, -0.24f}, 0.22f}, {"model.tree.wide_2", {0.0f, 0.08f}, 0.24f},
                                        {"model.tree.gnarled", {0.45f, 0.33f}, 0.34f}, {"model.tree.slim", {0.04f, -0.03f}, 0.08f}};
        glm::vec2 at = 0.5f * glm::vec2(v.min.x + v.max.x, v.min.z + v.max.z);
        float     r  = 0.05f;
        for (const Trunk& t : kTrunks)
            if (p.role == t.role) at = t.at, r = t.r;
        r          = std::max(r * p.scale, 0.08f);
        const float tall = std::min((v.max.y - v.min.y) * p.scale, 4.0f);
        b.center   = p.pos + turned({at.x * p.scale, v.min.y * p.scale + 0.5f * tall, at.y * p.scale});
        b.half     = {r, 0.5f * tall, r};
        b.rot      = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        b.shape    = BoxShape::Cylinder;
        b.surface  = Surface::Wood;
        return true;
    }
    const bool rock = starts("model.rock."), wood = p.role == "model.wood.log" || p.role == "model.wood.stump" || p.role == "model.wood.roots";
    if (!rock && !wood) return false;
    const glm::vec3 half = 0.5f * (v.max - v.min) * p.scale * (p.role == "model.wood.log" ? glm::vec3(0.9f, 0.8f, 0.9f) : glm::vec3(0.8f, 1.0f, 0.8f));
    if (half.y < 0.15f || std::max(half.x, half.z) < 0.25f) return false;  // a stone stepped over
    b.center  = p.pos + turned(0.5f * (v.max + v.min) * p.scale);
    b.half    = half;
    b.shape   = BoxShape::Box;
    b.surface = rock ? Surface::Concrete : Surface::Wood;
    return true;
}

}  // namespace

const char* LodLevelName(LodLevel level) {
    switch (level) {
        case LodLevel::HD: return "HD";
        case LodLevel::LOD: return "LOD";
        case LodLevel::SLOD1: return "SLOD1";
        case LodLevel::SLOD2: return "SLOD2";
        case LodLevel::SLOD3: return "SLOD3";
        case LodLevel::SLOD4: return "SLOD4";
        case LodLevel::Count: break;
    }
    return "HD";
}

LodLevel LodLevelFromName(const std::string& name, LodLevel fallback) {
    if (name == "HD" || name == "hd") return LodLevel::HD;
    if (name == "LOD" || name == "lod" || name == "LOD0") return LodLevel::LOD;
    if (name == "SLOD1" || name == "slod1") return LodLevel::SLOD1;
    if (name == "SLOD2" || name == "slod2") return LodLevel::SLOD2;
    if (name == "SLOD3" || name == "slod3") return LodLevel::SLOD3;
    if (name == "SLOD4" || name == "slod4") return LodLevel::SLOD4;
    return fallback;
}

float DefaultLodDistance(LodLevel level) {
    switch (level) {
        case LodLevel::HD: return 45.0f;
        case LodLevel::LOD: return 140.0f;
        case LodLevel::SLOD1: return 350.0f;
        case LodLevel::SLOD2: return 800.0f;
        case LodLevel::SLOD3: return 1600.0f;
        case LodLevel::SLOD4: return 4000.0f;
        case LodLevel::Count: break;
    }
    return 45.0f;
}

const char* SurfaceName(Surface s) {
    switch (s) {
        case Surface::Floor: return "floor";
        case Surface::Concrete: return "concrete";
        case Surface::Paint: return "paint";
        case Surface::Metal: return "metal";
        case Surface::Wood: return "wood";
        case Surface::Rubber: return "rubber";
        case Surface::Water: return "water";
        case Surface::Stone: return "stone";
        case Surface::Slab: return "slab";
        case Surface::Grain: return "grain";
        case Surface::Fabric: return "fabric";
        case Surface::Plaster: return "plaster";
        case Surface::Asphalt: return "asphalt";
        case Surface::Cast: return "cast";
        case Surface::Brick: return "brick";
        case Surface::Grass: return "grass";
    }
    return "concrete";
}

Surface SurfaceFromName(const std::string& name, Surface fallback) {
    if (name == "floor") return Surface::Floor;
    if (name == "concrete") return Surface::Concrete;
    if (name == "paint") return Surface::Paint;
    if (name == "metal") return Surface::Metal;
    if (name == "wood") return Surface::Wood;
    if (name == "rubber") return Surface::Rubber;
    if (name == "water") return Surface::Water;
    if (name == "stone") return Surface::Stone;
    if (name == "slab") return Surface::Slab;
    if (name == "grain") return Surface::Grain;
    if (name == "fabric") return Surface::Fabric;
    if (name == "plaster") return Surface::Plaster;
    if (name == "asphalt") return Surface::Asphalt;
    if (name == "cast") return Surface::Cast;
    if (name == "brick") return Surface::Brick;
    if (name == "grass") return Surface::Grass;
    return fallback;
}

const SceneArchetype* LevelScene::FindArchetype(const std::string& id) const {
    for (const auto& a : archetypes) {
        if (a.id == id) return &a;
    }
    return nullptr;
}

SceneArchetype* LevelScene::FindArchetype(const std::string& id) {
    for (auto& a : archetypes) {
        if (a.id == id) return &a;
    }
    return nullptr;
}

const SceneInstance* LevelScene::FindInstance(const std::string& guid) const {
    for (const auto& inst : instances) {
        if (inst.guid == guid) return &inst;
    }
    return nullptr;
}

SceneInstance* LevelScene::FindInstance(const std::string& guid) {
    for (auto& inst : instances) {
        if (inst.guid == guid) return &inst;
    }
    return nullptr;
}

int LevelScene::FindInstanceIndex(const std::string& guid) const {
    for (size_t i = 0; i < instances.size(); ++i) {
        if (instances[i].guid == guid) return static_cast<int>(i);
    }
    return -1;
}

int LevelScene::FindBoxIndex(const std::string& guid) const {
    for (size_t i = 0; i < boxGuids.size(); ++i) {
        if (boxGuids[i] == guid) return static_cast<int>(i);
    }
    return -1;
}

int LevelScene::FindLightIndex(const std::string& guid) const {
    for (size_t i = 0; i < lightGuids.size(); ++i) {
        if (lightGuids[i] == guid) return static_cast<int>(i);
    }
    return -1;
}

int LevelScene::FindCloudIndex(const std::string& guid) const {
    for (size_t i = 0; i < cloudGuids.size(); ++i) {
        if (cloudGuids[i] == guid) return static_cast<int>(i);
    }
    return -1;
}

std::string LevelScene::ResolvePath(const std::string& rel) const {
    if (rel.empty()) return {};
    const fs::path p(rel);
    if (p.is_absolute()) return p.lexically_normal().string();
    if (!baseDir.empty()) {
        const fs::path candidate = fs::path(baseDir) / p;
        if (fs::exists(candidate)) return candidate.lexically_normal().string();
        return candidate.lexically_normal().string();
    }
    return AssetPath(rel);
}

int LevelScene::SelectLod(const SceneInstance& inst, float distToCam) const {
    if (!inst.visible) return -1;
    const SceneArchetype* arch = FindArchetype(inst.archetype);
    if (!arch || arch->lods.empty()) return -1;
    const float bias = std::max(inst.lodBias, 0.05f);
    if (inst.lodDistOverride > 0.0f && distToCam > inst.lodDistOverride) return -1;

    // Evaluate LOD entries in order of detail (HD -> LOD -> SLOD1..4).
    int   bestIdx   = -1;
    float bestLimit = 1e30f;
    for (size_t i = 0; i < arch->lods.size(); ++i) {
        const SceneLodEntry& e     = arch->lods[i];
        const float          base  = e.distance > 0.0f ? e.distance : DefaultLodDistance(e.level);
        float                limit = base * bias;
        if (inst.lodDistOverride > 0.0f) limit = std::min(limit, inst.lodDistOverride);
        if (distToCam <= limit && limit < bestLimit) {
            bestLimit = limit;
            bestIdx   = static_cast<int>(i);
        }
    }
    return bestIdx;
}

const SceneRoom* LevelScene::RoomAt(const glm::vec3& p) const {
    for (const SceneInterior& interior : interiors) {
        if (!interior.Contains(p)) continue;
        for (const SceneRoom& room : interior.rooms) {
            if (room.Contains(p)) return &room;
        }
    }
    return nullptr;
}

std::unordered_set<std::string> LevelScene::VisibleRooms(const glm::vec3& eye, const glm::vec3& forward, float cosHalfFov) const {
    std::unordered_set<std::string> visible;
    const SceneRoom*                startRoom = RoomAt(eye);
    const std::string               startKey  = startRoom ? (!startRoom->guid.empty() ? startRoom->guid : startRoom->name) : "";
    visible.insert(startKey);

    const glm::vec3 fwd = SafeNormalize(forward, kFwd);
    // Map both room guid and name to canonical room key and AABB center for half-space portal checks.
    std::unordered_map<std::string, std::string> alias;
    std::unordered_map<std::string, glm::vec3>   roomCenter;
    for (const SceneInterior& interior : interiors) {
        for (const SceneRoom& r : interior.rooms) {
            const std::string canon = !r.guid.empty() ? r.guid : r.name;
            if (!r.guid.empty()) alias[r.guid] = canon;
            if (!r.name.empty()) alias[r.name] = canon;
            roomCenter[canon] = 0.5f * (r.min + r.max);
        }
    }
    auto canonOf = [&](const std::string& raw) -> std::string {
        const std::string k = NormalizeRoomKey(raw);
        if (k.empty()) return "";
        const auto it = alias.find(k);
        return it != alias.end() ? it->second : k;
    };

    std::queue<std::string> q;
    q.push(startKey);
    while (!q.empty()) {
        const std::string cur = q.front();
        q.pop();
        for (const SceneInterior& interior : interiors) {
            for (const ScenePortal& portal : interior.portals) {
                if (!portal.enabled) continue;
                const std::string a = canonOf(portal.roomA);
                const std::string b = canonOf(portal.roomB);
                std::string       next;
                if (a == cur) next = b;
                else if (b == cur && !portal.oneWay) next = a;
                else continue;
                if (visible.count(next)) continue;

                // Portal center & radius (expanded by 0.10 m margin per MILO portal convention).
                glm::vec3 center{0.0f};
                for (int k = 0; k < 4; ++k) center += portal.corners[k];
                center *= 0.25f;
                float radius = 0.10f;
                for (int k = 0; k < 4; ++k) radius = std::max(radius, glm::length(portal.corners[k] - center) + 0.10f);

                // Half-space check: the camera must lie on the `cur` room's side of the portal plane
                // so standing behind a solid back wall looking toward the house cannot "see through"
                // a front-door portal on the far side of the room.
                const glm::vec3 edge1   = portal.corners[1] - portal.corners[0];
                const glm::vec3 edge2   = portal.corners[2] - portal.corners[0];
                const glm::vec3 planeN  = SafeNormalize(glm::cross(edge1, edge2), glm::vec3(0.0f));
                if (glm::length(planeN) > 0.5f) {
                    glm::vec3 intoCur{0.0f};
                    if (!cur.empty() && roomCenter.count(cur)) {
                        intoCur = roomCenter[cur] - center;
                    } else if (!next.empty() && roomCenter.count(next)) {
                        intoCur = center - roomCenter[next];  // exterior lies on the opposite side of `next`
                    }
                    const float refDot = glm::dot(intoCur, planeN);
                    if (std::abs(refDot) > 0.05f) {
                        const glm::vec3 curNormal = refDot > 0.0f ? planeN : -planeN;
                        if (glm::dot(eye - center, curNormal) < -0.18f) continue;
                    }
                }

                const glm::vec3 toPortal = center - eye;
                const float     dist     = glm::length(toPortal);
                if (portal.fadeDistance > 0.0f && dist - radius > portal.fadeDistance) continue;

                // If the camera is standing right inside the portal's bounding sphere, always traverse.
                bool inView = dist <= radius + 0.15f;
                if (!inView) {
                    // Check center and all four corners against the view cone.
                    const float centerCos = glm::dot(toPortal / dist, fwd);
                    if (centerCos >= cosHalfFov) inView = true;
                    for (int k = 0; k < 4 && !inView; ++k) {
                        const glm::vec3 d  = portal.corners[k] - eye;
                        const float     dl = glm::length(d);
                        if (dl <= 0.15f || glm::dot(d / dl, fwd) >= cosHalfFov) inView = true;
                    }
                }
                if (!inView) continue;

                visible.insert(next);
                q.push(next);
            }
        }
    }
    return visible;
}

bool LevelScene::BuildColliderShape(const SceneInstance& inst, ShapeDesc& outShape, std::string* error) const {
    if (!inst.collide) return false;
    const SceneArchetype* arch = FindArchetype(inst.archetype);
    if (!arch) return false;
    const SceneCollider& col = arch->collider;
    if (col.kind == SceneCollider::Kind::None) return false;

    const glm::vec3 sc = glm::max(glm::abs(inst.scale), glm::vec3(1e-4f));
    switch (col.kind) {
        case SceneCollider::Kind::None: return false;
        case SceneCollider::Kind::Mesh: {
            std::string meshRel = col.mesh;
            if (meshRel.empty() || meshRel == "@hd") {
                if (!arch->lods.empty()) meshRel = arch->lods.front().mesh;
            }
            if (meshRel.empty()) {
                if (error) *error = "collider mesh missing for archetype " + arch->id;
                return false;
            }
            SceneMeshData mesh;
            if (!LoadWmeshTriangles(ResolvePath(meshRel), mesh, error)) return false;
            outShape              = ShapeDesc{};
            outShape.type         = ShapeDesc::TriangleMesh;
            outShape.meshVertices = mesh.positions;
            outShape.meshIndices  = mesh.indices;
            outShape.meshScale    = sc;
            return true;
        }
        case SceneCollider::Kind::Box: {
            outShape      = ShapeDesc{};
            outShape.type = ShapeDesc::Box;
            if (!col.parts.empty()) {
                outShape.half = glm::max(col.parts[0].half * sc, glm::vec3(1e-3f));
            } else {
                outShape.half = glm::max(0.5f * (arch->boundsMax - arch->boundsMin) * sc, glm::vec3(1e-3f));
            }
            return true;
        }
        case SceneCollider::Kind::Sphere: {
            outShape        = ShapeDesc{};
            outShape.type   = ShapeDesc::Sphere;
            const float r   = !col.parts.empty() ? col.parts[0].radius : 0.5f * glm::length(arch->boundsMax - arch->boundsMin);
            outShape.radius = std::max(r * std::max({sc.x, sc.y, sc.z}), 1e-3f);
            return true;
        }
        case SceneCollider::Kind::Capsule: {
            outShape        = ShapeDesc{};
            outShape.type   = ShapeDesc::Capsule;
            outShape.radius = std::max((!col.parts.empty() ? col.parts[0].radius : 0.35f) * std::max(sc.x, sc.z), 1e-3f);
            outShape.height = std::max((!col.parts.empty() ? col.parts[0].height : 1.0f) * sc.y, 1e-3f);
            return true;
        }
        case SceneCollider::Kind::Cylinder: {
            outShape      = ShapeDesc{};
            outShape.type = ShapeDesc::Cylinder;
            outShape.half = glm::max((!col.parts.empty() ? col.parts[0].half : glm::vec3(0.5f)) * sc, glm::vec3(1e-3f));
            return true;
        }
        case SceneCollider::Kind::Compound: {
            if (col.parts.empty()) return false;
            outShape           = ShapeDesc{};
            outShape.type      = ShapeDesc::Compound;
            outShape.children  = col.parts;
            outShape.meshScale = sc;
            return true;
        }
    }
    return false;
}

bool LoadWmeshTriangles(const std::string& absPath, SceneMeshData& out, std::string* error) {
    std::error_code ec;
    const fs::path  p(absPath);
    if (!fs::exists(p, ec)) {
        if (error) *error = "wmesh not found: " + absPath;
        return false;
    }
    const auto stamp = fs::last_write_time(p, ec);
    {
        std::lock_guard<std::mutex> lock(MeshCacheMutex());
        const auto                  it = MeshCache().find(absPath);
        if (it != MeshCache().end() && it->second.stamp == stamp) {
            out = it->second.data;
            return true;
        }
    }

    std::ifstream in(absPath, std::ios::binary);
    if (!in) {
        if (error) *error = "cannot open wmesh: " + absPath;
        return false;
    }
    const std::vector<char> data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    size_t                  at   = 0;
    auto                    read = [&](void* to, size_t bytes) {
        if (at + bytes > data.size()) return false;
        std::memcpy(to, data.data() + at, bytes);
        at += bytes;
        return true;
    };

    char     magic[4]{};
    uint32_t version = 0, hash = 0, count = 0;
    if (!read(magic, 4) || std::memcmp(magic, "WMSH", 4) != 0 || !read(&version, 4) || version != 2 || !read(&hash, 4) || !read(&count, 4)) {
        if (error) *error = "invalid wmesh v2 header: " + absPath;
        return false;
    }

    auto      verts = std::make_shared<std::vector<glm::vec3>>();
    auto      idxs  = std::make_shared<std::vector<uint32_t>>();
    glm::vec3 lo(1e30f), hi(-1e30f);

    for (uint32_t c = 0; c < count; ++c) {
        uint8_t  piece = 0, mat = 0;
        uint16_t pad = 0;
        uint32_t nv = 0, ni = 0;
        if (!read(&piece, 1) || !read(&mat, 1) || !read(&pad, 2) || !read(&nv, 4) || !read(&ni, 4) || ni % 3 != 0) {
            if (error) *error = "corrupt wmesh chunk header: " + absPath;
            return false;
        }
        std::vector<float>    chunkV(static_cast<size_t>(nv) * 8);
        std::vector<uint32_t> chunkI(ni);
        if (!read(chunkV.data(), chunkV.size() * sizeof(float)) || !read(chunkI.data(), chunkI.size() * sizeof(uint32_t))) {
            if (error) *error = "truncated wmesh chunk payload: " + absPath;
            return false;
        }
        const uint32_t base = static_cast<uint32_t>(verts->size());
        verts->reserve(verts->size() + nv);
        for (uint32_t i = 0; i < nv; ++i) {
            const glm::vec3 v(chunkV[i * 8 + 0], chunkV[i * 8 + 1], chunkV[i * 8 + 2]);
            if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
                if (error) *error = "non-finite vertex in wmesh: " + absPath;
                return false;
            }
            lo = glm::min(lo, v);
            hi = glm::max(hi, v);
            verts->push_back(v);
        }
        idxs->reserve(idxs->size() + ni);
        for (uint32_t idx : chunkI) {
            if (idx >= nv) {
                if (error) *error = "index out of range in wmesh: " + absPath;
                return false;
            }
            idxs->push_back(base + idx);
        }
    }
    if (verts->empty() || idxs->empty()) {
        if (error) *error = "empty wmesh: " + absPath;
        return false;
    }

    SceneMeshData result;
    result.positions = std::move(verts);
    result.indices   = std::move(idxs);
    result.boundsMin = lo;
    result.boundsMax = hi;

    {
        std::lock_guard<std::mutex> lock(MeshCacheMutex());
        MeshCache()[absPath] = {stamp, result};
    }
    out = std::move(result);
    return true;
}

bool WriteWmeshFile(const std::string& wmeshPath, const std::vector<float>& vertices8, const std::vector<uint32_t>& indices, const glm::vec4& baseColor,
                    float metallic, float roughness, std::string* error) {
    if (vertices8.empty() || vertices8.size() % 8 != 0 || indices.empty() || indices.size() % 3 != 0) {
        if (error) *error = "WriteWmeshFile requires 8-float vertices and triangle indices";
        return false;
    }
    const fs::path p(wmeshPath);
    if (p.has_parent_path()) {
        std::error_code ec;
        fs::create_directories(p.parent_path(), ec);
    }
    std::ofstream out(wmeshPath, std::ios::binary);
    if (!out) {
        if (error) *error = "cannot write wmesh: " + wmeshPath;
        return false;
    }
    const char     magic[4] = {'W', 'M', 'S', 'H'};
    const uint32_t version = 2, hash = 0, chunks = 1;
    const uint8_t  piece = 0, mat = 0;
    const uint16_t pad = 0;
    const uint32_t nv  = static_cast<uint32_t>(vertices8.size() / 8);
    const uint32_t ni  = static_cast<uint32_t>(indices.size());
    out.write(magic, 4);
    out.write(reinterpret_cast<const char*>(&version), 4);
    out.write(reinterpret_cast<const char*>(&hash), 4);
    out.write(reinterpret_cast<const char*>(&chunks), 4);
    out.write(reinterpret_cast<const char*>(&piece), 1);
    out.write(reinterpret_cast<const char*>(&mat), 1);
    out.write(reinterpret_cast<const char*>(&pad), 2);
    out.write(reinterpret_cast<const char*>(&nv), 4);
    out.write(reinterpret_cast<const char*>(&ni), 4);
    out.write(reinterpret_cast<const char*>(vertices8.data()), static_cast<std::streamsize>(vertices8.size() * sizeof(float)));
    out.write(reinterpret_cast<const char*>(indices.data()), static_cast<std::streamsize>(indices.size() * sizeof(uint32_t)));
    out.close();

    // Matching sidecar material JSON (.wmesh -> .json) so RenderWorld::BakedMeshes can load it cleanly.
    fs::path metaPath = p;
    metaPath.replace_extension(".json");
    Json meta = Json::Object();
    meta.Set("source", Json(p.filename().string()));
    Json mats = Json::Array();
    Json m    = Json::Object();
    m.Set("name", Json("default"));
    m.Set("albedo", Json(""));
    m.Set("normal", Json(""));
    m.Set("arm", Json(""));
    m.Set("cutoff", Json(0.0));
    Json col = Json::Array();
    col.Push(Json(baseColor.x));
    col.Push(Json(baseColor.y));
    col.Push(Json(baseColor.z));
    col.Push(Json(baseColor.w));
    m.Set("color", std::move(col));
    m.Set("metallic", Json(metallic));
    m.Set("roughness", Json(roughness));
    mats.Push(std::move(m));
    meta.Set("materials", std::move(mats));
    meta.Set("bones", Json::Object());
    std::ofstream mout(metaPath);
    if (!mout) {
        if (error) *error = "cannot write wmesh metadata: " + metaPath.string();
        return false;
    }
    mout << meta.Dump(2);
    return true;
}

bool LoadSceneFromJson(const Json& root, const std::string& baseDir, Level& outLevel, std::string* error) {
    if (!root.IsObject()) {
        if (error) *error = "scene root must be a JSON object";
        return false;
    }
    outLevel = Level{};
    auto sc  = std::make_shared<LevelScene>();
    sc->formatVersion = root["formatVersion"].Int(1);
    sc->name          = root["name"].Str("scene");
    sc->sourceBlend   = root["source"].Str();
    sc->baseDir       = baseDir;

    outLevel.finished    = root["finished"].Bool(true);
    outLevel.playerSpawn = ReadVec3(root["playerSpawn"], {0.0f, 0.0f, 0.0f});
    outLevel.playerYaw   = root["playerYaw"].Float(0.0f);
    outLevel.sunAngles   = ReadVec2(root["sunAngles"], {0.0f, 0.0f});
    outLevel.sunIntensity = root["sunIntensity"].Float(0.0f);
    outLevel.physicalSky  = root["physicalSky"].Bool(false);
    if (root["dayCycle"].IsObject()) {
        const Json& jd            = root["dayCycle"];
        outLevel.day.on           = jd["on"].Bool(false);
        outLevel.day.hour         = jd["hour"].Float(12.0f);
        outLevel.day.dayMinutes   = jd["dayMinutes"].Float(24.0f);
    }

    // Archetypes (XRefs + LOD chains + colliders)
    for (const Json& ja : root["archetypes"].Items()) {
        SceneArchetype a;
        a.id        = ja["id"].Str();
        a.source    = ja["source"].Str();
        a.surface   = SurfaceFromName(ja["surface"].Str("concrete"));
        a.climbable = ja["climbable"].Bool(true);
        a.boundsMin = ReadVec3(ja["boundsMin"]);
        a.boundsMax = ReadVec3(ja["boundsMax"]);
        for (const Json& jl : ja["lods"].Items()) {
            SceneLodEntry e;
            e.level    = LodLevelFromName(jl["level"].Str("HD"));
            e.mesh     = jl["mesh"].Str();
            e.meta     = jl["meta"].Str();
            e.distance = jl["distance"].Float(0.0f);
            a.lods.push_back(std::move(e));
        }
        std::stable_sort(a.lods.begin(), a.lods.end(), [](const SceneLodEntry& l, const SceneLodEntry& r) {
            return static_cast<int>(l.level) < static_cast<int>(r.level);
        });
        if (ja["collider"].IsObject()) {
            const Json& jc   = ja["collider"];
            a.collider.kind  = ColliderKindFromName(jc["kind"].Str("none"));
            a.collider.mesh  = jc["mesh"].Str();
            for (const Json& jp : jc["parts"].Items()) {
                ShapeDesc::CompoundChild ch;
                ch.kind      = ChildKindFromName(jp["kind"].Str("box"));
                ch.local.pos = ReadVec3(jp["pos"]);
                ch.local.rot = ReadQuat(jp["rot"]);
                ch.half      = ReadVec3(jp["half"], {0.5f, 0.5f, 0.5f});
                ch.radius    = jp["radius"].Float(0.5f);
                ch.height    = jp["height"].Float(1.0f);
                ch.margin    = jp["margin"].Float(0.02f);
                for (const Json& pt : jp["points"].Items()) ch.points.push_back(ReadVec3(pt));
                a.collider.parts.push_back(std::move(ch));
            }
        }
        if (!a.id.empty()) sc->archetypes.push_back(std::move(a));
    }

    // Instances (GUID-addressed placements)
    for (const Json& ji : root["instances"].Items()) {
        SceneInstance inst;
        inst.guid            = ji["guid"].Str();
        inst.name            = ji["name"].Str();
        inst.archetype       = ji["archetype"].Str();
        inst.pos             = ReadVec3(ji["pos"]);
        inst.rot             = ReadQuat(ji["rot"]);
        inst.scale           = ReadVec3(ji["scale"], {1.0f, 1.0f, 1.0f});
        inst.lodBias         = ji["lodBias"].Float(1.0f);
        inst.lodDistOverride = ji["lodDistOverride"].Float(0.0f);
        inst.room            = NormalizeRoomKey(ji["room"].Str());
        inst.visible         = ji["visible"].Bool(true);
        inst.collide         = ji["collide"].Bool(true);
        inst.climbable       = ji["climbable"].Bool(true);
        inst.castShadows     = ji["castShadows"].Bool(true);
        if (inst.guid.empty()) inst.guid = "inst_" + std::to_string(sc->instances.size());
        sc->instances.push_back(std::move(inst));
    }

    // Interiors (MILO rooms & portals)
    for (const Json& jint : root["interiors"].Items()) {
        SceneInterior interior;
        interior.guid = jint["guid"].Str();
        interior.name = jint["name"].Str();
        interior.min  = ReadVec3(jint["min"]);
        interior.max  = ReadVec3(jint["max"]);
        for (const Json& jr : jint["rooms"].Items()) {
            SceneRoom room;
            room.guid      = jr["guid"].Str();
            room.name      = jr["name"].Str();
            room.interior  = interior.name;
            room.min       = ReadVec3(jr["min"]);
            room.max       = ReadVec3(jr["max"]);
            room.timecycle = jr["timecycle"].Str();
            room.zoneIndex = jr["zoneIndex"].Int(-1);
            interior.rooms.push_back(std::move(room));
        }
        for (const Json& jp : jint["portals"].Items()) {
            ScenePortal portal;
            portal.guid          = jp["guid"].Str();
            portal.name          = jp["name"].Str();
            portal.interior      = interior.name;
            portal.roomA         = NormalizeRoomKey(jp["roomA"].Str());
            portal.roomB         = NormalizeRoomKey(jp["roomB"].Str());
            const auto& corners  = jp["corners"].Items();
            for (int k = 0; k < 4 && k < static_cast<int>(corners.size()); ++k) portal.corners[k] = ReadVec3(corners[static_cast<size_t>(k)]);
            portal.fadeDistance  = jp["fadeDistance"].Float(60.0f);
            portal.enabled       = jp["enabled"].Bool(true);
            portal.oneWay        = jp["oneWay"].Bool(false);
            portal.linkedFixture = jp["linkedFixture"].Str();
            interior.portals.push_back(std::move(portal));
        }
        sc->interiors.push_back(std::move(interior));
    }

    // Occluders
    for (const Json& jo : root["occluders"].Items()) {
        SceneOccluder o;
        o.guid   = jo["guid"].Str();
        o.name   = jo["name"].Str();
        o.isMesh = jo["kind"].Str("box") == "mesh";
        o.center = ReadVec3(jo["center"]);
        o.half   = ReadVec3(jo["half"], {0.5f, 0.5f, 0.5f});
        o.rot    = ReadQuat(jo["rot"]);
        for (const Json& v : jo["vertices"].Items()) o.vertices.push_back(ReadVec3(v));
        for (const Json& i : jo["indices"].Items()) o.indices.push_back(static_cast<uint32_t>(i.Int(0)));
        sc->occluders.push_back(std::move(o));
    }

    // Primitive boxes (LevelBox)
    for (const Json& jb : root["boxes"].Items()) {
        LevelBox b;
        b.center    = ReadVec3(jb["center"]);
        b.half      = ReadVec3(jb["half"], {0.5f, 0.5f, 0.5f});
        b.rot       = ReadQuat(jb["rot"]);
        b.color     = ReadVec3(jb["color"], {0.5f, 0.5f, 0.5f});
        b.surface   = SurfaceFromName(jb["surface"].Str("concrete"));
        b.collide   = jb["collide"].Bool(true);
        b.walkway   = jb["walkway"].Bool(false);
        b.friction  = jb["friction"].Float(0.9f);
        b.climbable = jb["climbable"].Bool(true);
        b.visible   = jb["visible"].Bool(true);
        b.glass     = jb["glass"].Bool(false);
        b.glow      = ReadVec3(jb["glow"]);
        b.shape     = BoxShapeFromName(jb["shape"].Str("box"));
        b.shade     = jb["shade"].Bool(false);
        b.bevel     = jb["bevel"].Float(0.0f);
        b.metallic           = jb["metallic"].Float(-1.0f);
        b.roughness          = jb["roughness"].Float(-1.0f);
        b.clearCoat          = jb["clearCoat"].Float(0.0f);
        b.clearCoatRoughness = jb["clearCoatRoughness"].Float(0.05f);
        b.anisotropy         = jb["anisotropy"].Float(0.0f);
        b.sheen              = ReadVec3(jb["sheen"]);
        b.porosity           = jb["porosity"].Float(0.0f);
        outLevel.boxes.push_back(b);
        std::string g = jb["guid"].Str();
        if (g.empty()) g = "box_" + std::to_string(sc->boxGuids.size());
        sc->boxGuids.push_back(std::move(g));
    }

    // Lights
    for (const Json& jl : root["lights"].Items()) {
        LevelLight l;
        l.pos       = ReadVec3(jl["pos"]);
        l.color     = ReadVec3(jl["color"], {1.0f, 1.0f, 1.0f});
        l.intensity = jl["intensity"].Float(6.0f);
        l.range     = jl["range"].Float(8.0f);
        l.dir       = ReadVec3(jl["dir"], {0.0f, -1.0f, 0.0f});
        l.cone      = jl["cone"].Float(0.0f);
        l.haze      = jl["haze"].Float(1.0f);
        outLevel.lights.push_back(l);
        std::string g = jl["guid"].Str();
        if (g.empty()) g = "light_" + std::to_string(sc->lightGuids.size());
        sc->lightGuids.push_back(std::move(g));
    }

    // Zones
    for (const Json& jz : root["zones"].Items()) {
        LevelZone z;
        z.name         = jz["name"].Str();
        z.min          = ReadVec3(jz["min"]);
        z.max          = ReadVec3(jz["max"]);
        z.night        = jz["night"].Bool(false);
        z.bands        = jz["bands"].Bool(true);
        z.openSky      = jz["openSky"].Bool(false);
        z.ambient      = jz["ambient"].Float(1.0f);
        z.probeMin     = ReadVec3(jz["probeMin"]);
        z.probeMax     = ReadVec3(jz["probeMax"]);
        z.probeSpacing = ReadVec3(jz["probeSpacing"]);
        z.skyLight     = jz["skyLight"].Float(1.0f);
        z.lightTexel   = jz["lightTexel"].Float(0.0f);
        z.haze         = jz["haze"].Float(0.0f);
        z.fogDensity   = jz["fogDensity"].Float(0.0f);
        z.fogFalloff   = jz["fogFalloff"].Float(0.2f);
        z.fogBase      = jz["fogBase"].Float(0.0f);
        z.fogFar       = jz["fogFar"].Float(600.0f);
        z.dust         = jz["dust"].Float(0.0f);
        z.airLight     = ReadVec3(jz["airLight"], {-1.0f, -1.0f, -1.0f});
        z.skyZenith    = ReadVec3(jz["skyZenith"], {0.10f, 0.26f, 0.62f});
        z.skyHorizon   = ReadVec3(jz["skyHorizon"], {0.50f, 0.66f, 0.86f});
        z.skyBelow     = ReadVec3(jz["skyBelow"], {0.03f, 0.14f, 0.22f});
        z.sun          = jz["sun"].Float(1.0f);
        z.skyPhysical  = jz["skyPhysical"].Bool(true);
        z.exposure     = jz["exposure"].Float(0.0f);
        for (const Json& jr : jz["reflections"].Items()) {
            z.reflections.push_back({ReadVec3(jr["min"]), ReadVec3(jr["max"]), ReadVec3(jr["pos"])});
        }
        for (const Json& jo : jz["openings"].Items()) {
            z.openings.push_back({ReadVec3(jo["min"]), ReadVec3(jo["max"])});
        }
        outLevel.zones.push_back(std::move(z));
    }

    // Teleport portals
    for (const Json& jp : root["portals"].Items()) {
        LevelPortal p;
        p.name   = jp["name"].Str();
        p.pos    = ReadVec3(jp["pos"]);
        p.radius = jp["radius"].Float(0.55f);
        p.to     = jp["to"].Str();
        outLevel.portals.push_back(std::move(p));
    }

    // Breakable panels
    for (const Json& jp : root["panels"].Items()) {
        LevelPanel p;
        p.name      = jp["name"].Str();
        p.center    = ReadVec3(jp["center"]);
        p.rot       = ReadQuat(jp["rot"]);
        p.size      = ReadVec2(jp["size"], {1.0f, 1.0f});
        p.thickness = jp["thickness"].Float(0.006f);
        p.kind      = PanelKindFromName(jp["kind"].Str("glass"));
        p.color     = ReadVec3(jp["color"], {0.45f, 0.32f, 0.2f});
        p.held      = jp["held"].Int(0xF);
        p.strength  = jp["strength"].Float(0.0f);
        outLevel.panels.push_back(std::move(p));
    }

    // Water volumes
    for (const Json& jw : root["water"].Items()) {
        WaterVolume w;
        w.min     = ReadVec2(jw["min"], {-1e6f, -1e6f});
        w.max     = ReadVec2(jw["max"], {1e6f, 1e6f});
        w.level   = jw["level"].Float(0.0f);
        w.density = jw["density"].Float(1025.0f);
        w.chop    = jw["chop"].Float(1.0f);
        w.current = ReadVec2(jw["current"]);
        w.drawn   = jw["drawn"].Bool(true);
        w.tint    = ReadVec3(jw["tint"], {0.10f, 0.45f, 0.42f});
        w.clarity = jw["clarity"].Float(18.0f);
        outLevel.water.push_back(std::move(w));
    }

    // Cars
    for (const Json& jc : root["cars"].Items()) {
        CarSpawn c;
        c.car    = jc["car"].Str("hatchback");
        c.pos    = ReadVec3(jc["pos"]);
        c.yaw    = jc["yaw"].Float(0.0f);
        c.driver = jc["driver"].Bool(false);
        c.paint  = ReadVec3(jc["paint"], {-1.0f, -1.0f, -1.0f});
        outLevel.cars.push_back(std::move(c));
    }

    // NPCs
    for (const Json& jn : root["npcs"].Items()) {
        NpcSpawn n;
        n.pos       = ReadVec3(jn["pos"]);
        n.yaw       = jn["yaw"].Float(0.0f);
        n.behaviour = NpcBehaviourFromName(jn["behaviour"].Str("idle"));
        n.tint      = ReadVec3(jn["tint"], {0.6f, 0.6f, 0.6f});
        n.immortal  = jn["immortal"].Bool(false);
        if (jn.Has("weapon")) n.weapon = Weapons::FromId(jn["weapon"].Str());
        for (const Json& wp : jn["waypoints"].Items()) n.waypoints.push_back(ReadVec3(wp));
        outLevel.npcs.push_back(std::move(n));
    }

    // Dynamic physics props & weapon pickups
    for (const Json& jpr : root["props"].Items()) {
        PropSpawn ps;
        ps.def      = ReadPropDef(jpr.Has("def") && jpr["def"].IsObject() ? jpr["def"] : jpr);
        ps.pose.pos = ReadVec3(jpr["pos"]);
        ps.pose.rot = ReadQuat(jpr["rot"]);
        outLevel.props.push_back(std::move(ps));
    }

    // Interactive fixtures (doors & dispensers)
    for (const Json& jfx : root["fixtures"].Items()) {
        LevelFixture fx;
        fx.name     = jfx["name"].Str();
        fx.noun     = jfx["noun"].Str();
        fx.kind     = FixtureKindFromName(jfx["kind"].Str("door"));
        fx.pose.pos = ReadVec3(jfx["pos"]);
        fx.pose.rot = ReadQuat(jfx["rot"]);
        fx.handle   = ReadVec3(jfx["handle"]);
        fx.reach    = jfx["reach"].Float(1.05f);
        fx.seconds  = jfx["seconds"].Float(0.7f);
        if (jfx.Has("gives") && jfx["gives"].IsObject()) fx.gives = ReadPropDef(jfx["gives"]);
        fx.givesAt = ReadVec3(jfx["givesAt"]);
        for (const Json& jp : jfx["parts"].Items()) {
            FixturePart p;
            p.center  = ReadVec3(jp["center"]);
            p.half    = ReadVec3(jp["half"], {0.1f, 0.1f, 0.1f});
            p.color   = ReadVec3(jp["color"], {0.5f, 0.5f, 0.5f});
            p.surface = SurfaceFromName(jp["surface"].Str("paint"));
            p.bevel   = jp["bevel"].Float(0.0f);
            p.pivot   = ReadVec3(jp["pivot"]);
            p.axis    = ReadVec3(jp["axis"], {0.0f, 1.0f, 0.0f});
            p.angle   = jp["angle"].Float(0.0f);
            p.slide   = ReadVec3(jp["slide"]);
            p.collide = jp["collide"].Bool(true);
            p.glow    = ReadVec3(jp["glow"]);
            fx.parts.push_back(std::move(p));
        }
        outLevel.fixtures.push_back(std::move(fx));
    }

    // Static decals
    for (const Json& jd : root["decals"].Items()) {
        LevelDecal d;
        d.pos       = ReadVec3(jd["pos"]);
        d.normal    = ReadVec3(jd["normal"], {0.0f, 1.0f, 0.0f});
        d.radius    = jd["radius"].Float(0.4f);
        d.color     = ReadVec3(jd["color"], {0.02f, 0.018f, 0.015f});
        d.strength  = jd["strength"].Float(0.8f);
        d.roughness = jd["roughness"].Float(0.25f);
        d.kind      = jd["kind"].Int(1);
        d.along     = ReadVec3(jd["along"], {0.0f, 0.0f, 1.0f});
        outLevel.decals.push_back(std::move(d));
    }

    // Volumetric cloud banks / sky layers
    for (const Json& jcl : root["clouds"].Items()) {
        LevelClouds c;
        c.bank     = jcl["bank"].Bool(false);
        c.min      = ReadVec3(jcl["min"], {0.0f, 900.0f, 0.0f});
        c.max      = ReadVec3(jcl["max"], {0.0f, 2000.0f, 0.0f});
        c.coverage = jcl["coverage"].Float(0.5f);
        c.density  = jcl["density"].Float(0.045f);
        c.billow   = jcl["billow"].Float(5200.0f);
        c.wind     = ReadVec3(jcl["wind"], {6.0f, 0.0f, 2.5f});
        c.seed     = jcl["seed"].Float(-1.0f);
        outLevel.clouds.push_back(std::move(c));
        std::string g = jcl["guid"].Str();
        if (g.empty()) g = "cloud_" + std::to_string(sc->cloudGuids.size());
        sc->cloudGuids.push_back(std::move(g));
    }

    // Nature plants / rocks / deadwood
    for (const Json& jpl : root["plants"].Items()) {
        LevelPlant p;
        p.role    = jpl["role"].Str();
        p.variant = jpl["variant"].Int(0);
        p.pos     = ReadVec3(jpl["pos"]);
        p.yaw     = jpl["yaw"].Float(0.0f);
        p.scale   = jpl["scale"].Float(1.0f);
        p.shadows = jpl["shadows"].Bool(true);
        if (!p.role.empty()) outLevel.plants.push_back(std::move(p));
    }

    // Terrain: ground from a height map shaped in Blender (tools/blender/loco_map_editor/terrain.py).
    // Its heights file: raw little-endian float32, columns x rows, x fastest, rows along +z.
    for (const Json& jt : root["terrain"].Items()) {
        LevelHeightfield f;
        f.corner          = ReadVec2(jt["corner"]);
        f.columns         = jt["columns"].Int(0);
        f.rows            = jt["rows"].Int(0);
        f.spacing         = jt["spacing"].Float(0.0f);
        f.look            = jt["look"].Str("terrain");
        const std::string name = jt["name"].Str("terrain");
        const std::string path = sc->ResolvePath(jt["heights"].Str());
        if (f.columns < 2 || f.rows < 2 || f.columns > 4097 || f.rows > 4097 || !(f.spacing > 0.0f) || !std::isfinite(f.spacing)) {
            sc->problems.push_back("terrain " + name + ": grid " + std::to_string(f.columns) + " x " + std::to_string(f.rows) + " every " + std::to_string(f.spacing) + " m: left out");
            continue;
        }
        const size_t  n = static_cast<size_t>(f.columns) * static_cast<size_t>(f.rows);
        std::ifstream in(path, std::ios::binary);
        auto          h = std::make_shared<std::vector<float>>(n);
        if (in) in.read(reinterpret_cast<char*>(h->data()), static_cast<std::streamsize>(n * sizeof(float)));
        if (!in || static_cast<size_t>(in.gcount()) != n * sizeof(float) || in.peek() != std::char_traits<char>::eof()) {
            sc->problems.push_back("terrain " + name + ": " + path + " missing or not " + std::to_string(n) + " heights: left out");
            continue;
        }
        size_t bad = 0;
        for (float& v : *h)
            if (!std::isfinite(v)) v = 0.0f, ++bad;
        if (bad) sc->problems.push_back("terrain " + name + ": " + std::to_string(bad) + " heights not numbers, set to 0");
        f.heights = std::move(h);
        // Its materials (nature ground sets) and how much of each at each vertex (8 bytes a vertex).
        for (const Json& jl : jt["layers"].Items()) f.layers.push_back({jl["role"].Str(), jl["tile"].Float(4.0f)});
        if (static_cast<int>(f.layers.size()) > LevelHeightfield::kLayers) {
            sc->problems.push_back("terrain " + name + ": " + std::to_string(f.layers.size()) + " layers, the first 8 kept");
            f.layers.resize(LevelHeightfield::kLayers);
        }
        if (const std::string wrel = jt["weights"].Str(); !wrel.empty()) {
            const size_t  bytes = n * LevelHeightfield::kLayers;
            const std::string wpath = sc->ResolvePath(wrel);
            std::ifstream win(wpath, std::ios::binary);
            auto          w = std::make_shared<std::vector<uint8_t>>(bytes);
            if (win) win.read(reinterpret_cast<char*>(w->data()), static_cast<std::streamsize>(bytes));
            if (!win || static_cast<size_t>(win.gcount()) != bytes || win.peek() != std::char_traits<char>::eof())
                sc->problems.push_back("terrain " + name + ": " + wpath + " missing or not " + std::to_string(bytes) + " bytes: drawn with its first layer");
            else f.weights = std::move(w);
        }
        outLevel.fields.push_back(std::move(f));
    }
    // Foliage painted in Blender (tools/blender/loco_map_editor/foliage.py): its kinds, and a points
    // file of 7 float32 a copy: x, y, z, yaw, scale, kind, variant. Ground cover kinds go to
    // Level::cover (drawn by the ten thousand, no shadow), the rest to Level::plants.
    for (const Json& jf : root["foliage"].Items()) {
        const std::string name = jf["name"].Str("foliage");
        std::vector<std::pair<std::string, bool>> kinds;
        for (const Json& jk : jf["kinds"].Items()) kinds.emplace_back(jk["role"].Str(), jk["cover"].Bool(false));
        const std::string path = sc->ResolvePath(jf["points"].Str());
        std::ifstream     in(path, std::ios::binary | std::ios::ate);
        const auto        bytes = in ? static_cast<long long>(in.tellg()) : -1;
        if (bytes < 0 || bytes % (7 * sizeof(float)) != 0) {
            sc->problems.push_back("foliage " + name + ": " + path + " missing or not 7 numbers a copy: left out");
            continue;
        }
        std::vector<float> v(static_cast<size_t>(bytes) / sizeof(float));
        in.seekg(0);
        in.read(reinterpret_cast<char*>(v.data()), bytes);
        size_t skipped = 0, solid = 0;
        for (size_t i = 0; i + 7 <= v.size(); i += 7) {
            const float* r    = &v[i];
            bool         ok   = true;
            for (int k = 0; k < 7 && ok; ++k) ok = std::isfinite(r[k]);
            const int kind = ok ? static_cast<int>(r[5]) : -1;
            ok = ok && kind >= 0 && kind < static_cast<int>(kinds.size()) && r[4] > 0.0f && r[6] >= 0.0f;
            const NatureModel* m = ok ? &NatureModelFor(kinds[static_cast<size_t>(kind)].first) : nullptr;
            if (!m || m->Empty()) {
                ++skipped;
                continue;
            }
            LevelPlant p;
            p.role    = kinds[static_cast<size_t>(kind)].first;
            p.pos     = {r[0], r[1], r[2]};
            p.yaw     = r[3];
            p.scale   = r[4];
            p.variant = static_cast<int>(r[6]) % static_cast<int>(m->variants.size());  // (Blender may count more than the game has)
            p.shadows = !kinds[static_cast<size_t>(kind)].second;
            LevelBox b;
            if (!kinds[static_cast<size_t>(kind)].second && PaintedPlantBody(p, b)) outLevel.boxes.push_back(b), ++solid;
            (kinds[static_cast<size_t>(kind)].second ? outLevel.cover : outLevel.plants).push_back(std::move(p));
        }
        if (skipped) sc->problems.push_back("foliage " + name + ": " + std::to_string(skipped) + " copies of no kind, not in the nature set or not numbers left out");
        std::printf("## foliage %s: %zu copies, %zu solid\n", name.c_str(), v.size() / 7 - skipped, solid);
    }
    for (const std::string& p : sc->problems) std::fprintf(stderr, "## scene: %s\n", p.c_str());

    // Markers & labels
    for (const Json& jm : root["markers"].Items()) {
        outLevel.markers.push_back({jm["name"].Str(), ReadVec3(jm["pos"]), jm["yaw"].Float(0.0f)});
    }
    for (const Json& jlb : root["labels"].Items()) {
        outLevel.labels.push_back({ReadVec3(jlb["pos"]), jlb["text"].Str()});
    }

    outLevel.scene = std::move(sc);
    return true;
}

Json SaveSceneToJson(const Level& level) {
    Json root = Json::Object();
    const LevelScene* sc = level.scene.get();
    root.Set("formatVersion", Json(static_cast<double>(sc ? sc->formatVersion : 1)));
    root.Set("name", Json(sc ? sc->name : std::string("level")));
    if (sc && !sc->sourceBlend.empty()) root.Set("source", Json(sc->sourceBlend));
    root.Set("finished", Json(level.finished));
    root.Set("playerSpawn", WriteVec3(level.playerSpawn));
    root.Set("playerYaw", Json(level.playerYaw));
    root.Set("sunAngles", WriteVec2(level.sunAngles));
    // (Written where they differ from a map without them, as the editor writes them.)
    if (level.sunIntensity > 0.0f) root.Set("sunIntensity", Json(level.sunIntensity));
    if (level.physicalSky) root.Set("physicalSky", Json(true));
    if (level.day.on || level.day.hour != 12.0f || level.day.dayMinutes != 24.0f) {
        Json day = Json::Object();
        day.Set("on", Json(level.day.on));
        day.Set("hour", Json(level.day.hour));
        day.Set("dayMinutes", Json(level.day.dayMinutes));
        root.Set("dayCycle", day);
    }

    Json archetypes = Json::Array();
    if (sc) {
        for (const SceneArchetype& a : sc->archetypes) {
            Json ja = Json::Object();
            ja.Set("id", Json(a.id));
            if (!a.source.empty()) ja.Set("source", Json(a.source));
            ja.Set("surface", Json(SurfaceName(a.surface)));
            ja.Set("climbable", Json(a.climbable));
            ja.Set("boundsMin", WriteVec3(a.boundsMin));
            ja.Set("boundsMax", WriteVec3(a.boundsMax));
            Json lods = Json::Array();
            for (const SceneLodEntry& e : a.lods) {
                Json jl = Json::Object();
                jl.Set("level", Json(LodLevelName(e.level)));
                jl.Set("mesh", Json(e.mesh));
                if (!e.meta.empty()) jl.Set("meta", Json(e.meta));
                jl.Set("distance", Json(e.distance));
                lods.Push(std::move(jl));
            }
            ja.Set("lods", std::move(lods));
            Json jc = Json::Object();
            jc.Set("kind", Json(ColliderKindName(a.collider.kind)));
            if (!a.collider.mesh.empty()) jc.Set("mesh", Json(a.collider.mesh));
            if (!a.collider.parts.empty()) {
                Json parts = Json::Array();
                for (const auto& ch : a.collider.parts) {
                    Json jp = Json::Object();
                    jp.Set("kind", Json(ChildKindName(ch.kind)));
                    jp.Set("pos", WriteVec3(ch.local.pos));
                    jp.Set("rot", WriteQuat(ch.local.rot));
                    jp.Set("half", WriteVec3(ch.half));
                    jp.Set("radius", Json(ch.radius));
                    jp.Set("height", Json(ch.height));
                    jp.Set("margin", Json(ch.margin));
                    if (!ch.points.empty()) {
                        Json pts = Json::Array();
                        for (const glm::vec3& pt : ch.points) pts.Push(WriteVec3(pt));
                        jp.Set("points", std::move(pts));
                    }
                    parts.Push(std::move(jp));
                }
                jc.Set("parts", std::move(parts));
            }
            ja.Set("collider", std::move(jc));
            archetypes.Push(std::move(ja));
        }
    }
    root.Set("archetypes", std::move(archetypes));

    Json instances = Json::Array();
    if (sc) {
        for (const SceneInstance& inst : sc->instances) {
            Json ji = Json::Object();
            ji.Set("guid", Json(inst.guid));
            ji.Set("name", Json(inst.name));
            ji.Set("archetype", Json(inst.archetype));
            ji.Set("pos", WriteVec3(inst.pos));
            ji.Set("rot", WriteQuat(inst.rot));
            ji.Set("scale", WriteVec3(inst.scale));
            ji.Set("lodBias", Json(inst.lodBias));
            ji.Set("lodDistOverride", Json(inst.lodDistOverride));
            if (!inst.room.empty()) ji.Set("room", Json(inst.room));
            ji.Set("visible", Json(inst.visible));
            ji.Set("collide", Json(inst.collide));
            ji.Set("climbable", Json(inst.climbable));
            ji.Set("castShadows", Json(inst.castShadows));
            instances.Push(std::move(ji));
        }
    }
    root.Set("instances", std::move(instances));

    Json interiors = Json::Array();
    if (sc) {
        for (const SceneInterior& interior : sc->interiors) {
            Json jint = Json::Object();
            jint.Set("guid", Json(interior.guid));
            jint.Set("name", Json(interior.name));
            jint.Set("min", WriteVec3(interior.min));
            jint.Set("max", WriteVec3(interior.max));
            Json rooms = Json::Array();
            for (const SceneRoom& r : interior.rooms) {
                Json jr = Json::Object();
                jr.Set("guid", Json(r.guid));
                jr.Set("name", Json(r.name));
                jr.Set("min", WriteVec3(r.min));
                jr.Set("max", WriteVec3(r.max));
                if (!r.timecycle.empty()) jr.Set("timecycle", Json(r.timecycle));
                if (r.zoneIndex >= 0) jr.Set("zoneIndex", Json(static_cast<double>(r.zoneIndex)));
                rooms.Push(std::move(jr));
            }
            jint.Set("rooms", std::move(rooms));
            Json portals = Json::Array();
            for (const ScenePortal& p : interior.portals) {
                Json jp = Json::Object();
                jp.Set("guid", Json(p.guid));
                jp.Set("name", Json(p.name));
                jp.Set("roomA", Json(p.roomA));
                jp.Set("roomB", Json(p.roomB));
                Json cs = Json::Array();
                for (int k = 0; k < 4; ++k) cs.Push(WriteVec3(p.corners[k]));
                jp.Set("corners", std::move(cs));
                jp.Set("fadeDistance", Json(p.fadeDistance));
                jp.Set("enabled", Json(p.enabled));
                jp.Set("oneWay", Json(p.oneWay));
                if (!p.linkedFixture.empty()) jp.Set("linkedFixture", Json(p.linkedFixture));
                portals.Push(std::move(jp));
            }
            jint.Set("portals", std::move(portals));
            interiors.Push(std::move(jint));
        }
    }
    root.Set("interiors", std::move(interiors));

    Json occluders = Json::Array();
    if (sc) {
        for (const SceneOccluder& o : sc->occluders) {
            Json jo = Json::Object();
            jo.Set("guid", Json(o.guid));
            jo.Set("name", Json(o.name));
            jo.Set("kind", Json(o.isMesh ? "mesh" : "box"));
            jo.Set("center", WriteVec3(o.center));
            jo.Set("half", WriteVec3(o.half));
            jo.Set("rot", WriteQuat(o.rot));
            if (o.isMesh) {
                Json vs = Json::Array(), is = Json::Array();
                for (const glm::vec3& v : o.vertices) vs.Push(WriteVec3(v));
                for (uint32_t i : o.indices) is.Push(Json(static_cast<double>(i)));
                jo.Set("vertices", std::move(vs));
                jo.Set("indices", std::move(is));
            }
            occluders.Push(std::move(jo));
        }
    }
    root.Set("occluders", std::move(occluders));

    Json boxes = Json::Array();
    for (size_t i = 0; i < level.boxes.size(); ++i) {
        const LevelBox& b  = level.boxes[i];
        Json            jb = Json::Object();
        if (sc && i < sc->boxGuids.size()) jb.Set("guid", Json(sc->boxGuids[i]));
        jb.Set("center", WriteVec3(b.center));
        jb.Set("half", WriteVec3(b.half));
        jb.Set("rot", WriteQuat(b.rot));
        jb.Set("color", WriteVec3(b.color));
        jb.Set("surface", Json(SurfaceName(b.surface)));
        jb.Set("collide", Json(b.collide));
        jb.Set("walkway", Json(b.walkway));
        jb.Set("friction", Json(b.friction));
        jb.Set("climbable", Json(b.climbable));
        jb.Set("visible", Json(b.visible));
        jb.Set("glass", Json(b.glass));
        jb.Set("glow", WriteVec3(b.glow));
        jb.Set("shape", Json(BoxShapeName(b.shape)));
        jb.Set("shade", Json(b.shade));
        jb.Set("bevel", Json(b.bevel));
        if (b.metallic >= 0.0f) jb.Set("metallic", Json(b.metallic));
        if (b.roughness >= 0.0f) jb.Set("roughness", Json(b.roughness));
        if (b.clearCoat > 0.0f) jb.Set("clearCoat", Json(b.clearCoat));
        if (std::abs(b.clearCoatRoughness - 0.05f) > 1e-4f) jb.Set("clearCoatRoughness", Json(b.clearCoatRoughness));
        if (b.anisotropy != 0.0f) jb.Set("anisotropy", Json(b.anisotropy));
        if (glm::length(b.sheen) > 1e-4f) jb.Set("sheen", WriteVec3(b.sheen));
        if (b.porosity > 0.0f) jb.Set("porosity", Json(b.porosity));
        boxes.Push(std::move(jb));
    }
    root.Set("boxes", std::move(boxes));

    Json lights = Json::Array();
    for (size_t i = 0; i < level.lights.size(); ++i) {
        const LevelLight& l  = level.lights[i];
        Json              jl = Json::Object();
        if (sc && i < sc->lightGuids.size()) jl.Set("guid", Json(sc->lightGuids[i]));
        jl.Set("pos", WriteVec3(l.pos));
        jl.Set("color", WriteVec3(l.color));
        jl.Set("intensity", Json(l.intensity));
        jl.Set("range", Json(l.range));
        jl.Set("dir", WriteVec3(l.dir));
        jl.Set("cone", Json(l.cone));
        jl.Set("haze", Json(l.haze));
        lights.Push(std::move(jl));
    }
    root.Set("lights", std::move(lights));

    Json zones = Json::Array();
    for (const LevelZone& z : level.zones) {
        Json jz = Json::Object();
        jz.Set("name", Json(z.name));
        jz.Set("min", WriteVec3(z.min));
        jz.Set("max", WriteVec3(z.max));
        jz.Set("night", Json(z.night));
        jz.Set("bands", Json(z.bands));
        jz.Set("openSky", Json(z.openSky));
        jz.Set("ambient", Json(z.ambient));
        jz.Set("probeMin", WriteVec3(z.probeMin));
        jz.Set("probeMax", WriteVec3(z.probeMax));
        jz.Set("probeSpacing", WriteVec3(z.probeSpacing));
        jz.Set("skyLight", Json(z.skyLight));
        jz.Set("lightTexel", Json(z.lightTexel));
        jz.Set("haze", Json(z.haze));
        jz.Set("fogDensity", Json(z.fogDensity));
        jz.Set("fogFalloff", Json(z.fogFalloff));
        jz.Set("fogBase", Json(z.fogBase));
        jz.Set("fogFar", Json(z.fogFar));
        jz.Set("dust", Json(z.dust));
        jz.Set("airLight", WriteVec3(z.airLight));
        jz.Set("skyZenith", WriteVec3(z.skyZenith));
        jz.Set("skyHorizon", WriteVec3(z.skyHorizon));
        jz.Set("skyBelow", WriteVec3(z.skyBelow));
        jz.Set("sun", Json(z.sun));
        jz.Set("skyPhysical", Json(z.skyPhysical));
        jz.Set("exposure", Json(z.exposure));
        if (!z.reflections.empty()) {
            Json refs = Json::Array();
            for (const LevelReflection& rf : z.reflections) {
                Json jrf = Json::Object();
                jrf.Set("min", WriteVec3(rf.min));
                jrf.Set("max", WriteVec3(rf.max));
                jrf.Set("pos", WriteVec3(rf.pos));
                refs.Push(std::move(jrf));
            }
            jz.Set("reflections", std::move(refs));
        }
        if (!z.openings.empty()) {
            Json ops = Json::Array();
            for (const LevelOpening& op : z.openings) {
                Json jop = Json::Object();
                jop.Set("min", WriteVec3(op.min));
                jop.Set("max", WriteVec3(op.max));
                ops.Push(std::move(jop));
            }
            jz.Set("openings", std::move(ops));
        }
        zones.Push(std::move(jz));
    }
    root.Set("zones", std::move(zones));

    Json portals = Json::Array();
    for (const LevelPortal& p : level.portals) {
        Json jp = Json::Object();
        jp.Set("name", Json(p.name));
        jp.Set("pos", WriteVec3(p.pos));
        jp.Set("radius", Json(p.radius));
        jp.Set("to", Json(p.to));
        portals.Push(std::move(jp));
    }
    root.Set("portals", std::move(portals));

    Json panels = Json::Array();
    for (const LevelPanel& p : level.panels) {
        Json jp = Json::Object();
        jp.Set("name", Json(p.name));
        jp.Set("center", WriteVec3(p.center));
        jp.Set("rot", WriteQuat(p.rot));
        jp.Set("size", WriteVec2(p.size));
        jp.Set("thickness", Json(p.thickness));
        jp.Set("kind", Json(PanelKindName(p.kind)));
        jp.Set("color", WriteVec3(p.color));
        jp.Set("held", Json(static_cast<double>(p.held)));
        jp.Set("strength", Json(p.strength));
        panels.Push(std::move(jp));
    }
    root.Set("panels", std::move(panels));

    Json water = Json::Array();
    for (const WaterVolume& w : level.water) {
        Json jw = Json::Object();
        jw.Set("min", WriteVec2(w.min));
        jw.Set("max", WriteVec2(w.max));
        jw.Set("level", Json(w.level));
        jw.Set("density", Json(w.density));
        jw.Set("chop", Json(w.chop));
        jw.Set("current", WriteVec2(w.current));
        jw.Set("drawn", Json(w.drawn));
        jw.Set("tint", WriteVec3(w.tint));
        jw.Set("clarity", Json(w.clarity));
        water.Push(std::move(jw));
    }
    root.Set("water", std::move(water));

    Json cars = Json::Array();
    for (const CarSpawn& c : level.cars) {
        Json jc = Json::Object();
        jc.Set("car", Json(c.car));
        jc.Set("pos", WriteVec3(c.pos));
        jc.Set("yaw", Json(c.yaw));
        jc.Set("driver", Json(c.driver));
        if (c.paint.x >= 0.0f) jc.Set("paint", WriteVec3(c.paint));
        cars.Push(std::move(jc));
    }
    root.Set("cars", std::move(cars));

    Json npcs = Json::Array();
    for (const NpcSpawn& n : level.npcs) {
        Json jn = Json::Object();
        jn.Set("pos", WriteVec3(n.pos));
        jn.Set("yaw", Json(n.yaw));
        jn.Set("behaviour", Json(NpcBehaviourName(n.behaviour)));
        jn.Set("tint", WriteVec3(n.tint));
        jn.Set("immortal", Json(n.immortal));
        if (n.weapon != WeaponModel::None) jn.Set("weapon", Json(Weapons::Id(n.weapon)));
        if (!n.waypoints.empty()) {
            Json wps = Json::Array();
            for (const glm::vec3& wp : n.waypoints) wps.Push(WriteVec3(wp));
            jn.Set("waypoints", std::move(wps));
        }
        npcs.Push(std::move(jn));
    }
    root.Set("npcs", std::move(npcs));

    Json props = Json::Array();
    for (const PropSpawn& ps : level.props) {
        Json jpr = Json::Object();
        jpr.Set("def", WritePropDef(ps.def));
        jpr.Set("pos", WriteVec3(ps.pose.pos));
        jpr.Set("rot", WriteQuat(ps.pose.rot));
        props.Push(std::move(jpr));
    }
    root.Set("props", std::move(props));

    Json fixtures = Json::Array();
    for (const LevelFixture& fx : level.fixtures) {
        Json jfx = Json::Object();
        jfx.Set("name", Json(fx.name));
        jfx.Set("noun", Json(fx.noun));
        jfx.Set("kind", Json(FixtureKindName(fx.kind)));
        jfx.Set("pos", WriteVec3(fx.pose.pos));
        jfx.Set("rot", WriteQuat(fx.pose.rot));
        jfx.Set("handle", WriteVec3(fx.handle));
        jfx.Set("reach", Json(fx.reach));
        jfx.Set("seconds", Json(fx.seconds));
        if (!fx.gives.name.empty()) jfx.Set("gives", WritePropDef(fx.gives));
        jfx.Set("givesAt", WriteVec3(fx.givesAt));
        Json parts = Json::Array();
        for (const FixturePart& p : fx.parts) {
            Json jp = Json::Object();
            jp.Set("center", WriteVec3(p.center));
            jp.Set("half", WriteVec3(p.half));
            jp.Set("color", WriteVec3(p.color));
            jp.Set("surface", Json(SurfaceName(p.surface)));
            jp.Set("bevel", Json(p.bevel));
            jp.Set("pivot", WriteVec3(p.pivot));
            jp.Set("axis", WriteVec3(p.axis));
            jp.Set("angle", Json(p.angle));
            jp.Set("slide", WriteVec3(p.slide));
            jp.Set("collide", Json(p.collide));
            jp.Set("glow", WriteVec3(p.glow));
            parts.Push(std::move(jp));
        }
        jfx.Set("parts", std::move(parts));
        fixtures.Push(std::move(jfx));
    }
    root.Set("fixtures", std::move(fixtures));

    Json decals = Json::Array();
    for (const LevelDecal& d : level.decals) {
        Json jd = Json::Object();
        jd.Set("pos", WriteVec3(d.pos));
        jd.Set("normal", WriteVec3(d.normal));
        jd.Set("radius", Json(d.radius));
        jd.Set("color", WriteVec3(d.color));
        jd.Set("strength", Json(d.strength));
        jd.Set("roughness", Json(d.roughness));
        jd.Set("kind", Json(static_cast<double>(d.kind)));
        jd.Set("along", WriteVec3(d.along));
        decals.Push(std::move(jd));
    }
    root.Set("decals", std::move(decals));

    Json clouds = Json::Array();
    for (size_t i = 0; i < level.clouds.size(); ++i) {
        const LevelClouds& c   = level.clouds[i];
        Json               jcl = Json::Object();
        if (sc && i < sc->cloudGuids.size()) jcl.Set("guid", Json(sc->cloudGuids[i]));
        jcl.Set("bank", Json(c.bank));
        jcl.Set("min", WriteVec3(c.min));
        jcl.Set("max", WriteVec3(c.max));
        jcl.Set("coverage", Json(c.coverage));
        jcl.Set("density", Json(c.density));
        jcl.Set("billow", Json(c.billow));
        jcl.Set("wind", WriteVec3(c.wind));
        jcl.Set("seed", Json(c.seed));
        clouds.Push(std::move(jcl));
    }
    root.Set("clouds", std::move(clouds));

    Json plants = Json::Array();
    for (const LevelPlant& p : level.plants) {
        Json jpl = Json::Object();
        jpl.Set("role", Json(p.role));
        jpl.Set("variant", Json(static_cast<double>(p.variant)));
        jpl.Set("pos", WriteVec3(p.pos));
        jpl.Set("yaw", Json(p.yaw));
        jpl.Set("scale", Json(p.scale));
        jpl.Set("shadows", Json(p.shadows));
        plants.Push(std::move(jpl));
    }
    root.Set("plants", std::move(plants));

    Json markers = Json::Array();
    for (const auto& m : level.markers) {
        Json jm = Json::Object();
        jm.Set("name", Json(m.name));
        jm.Set("pos", WriteVec3(m.pos));
        jm.Set("yaw", Json(m.yaw));
        markers.Push(std::move(jm));
    }
    root.Set("markers", std::move(markers));

    Json labels = Json::Array();
    for (const auto& l : level.labels) {
        Json jlb = Json::Object();
        jlb.Set("pos", WriteVec3(l.pos));
        jlb.Set("text", Json(l.text));
        labels.Push(std::move(jlb));
    }
    root.Set("labels", std::move(labels));

    return root;
}

bool LoadSceneFromFile(const std::string& path, Level& outLevel, std::string* error) {
    const std::string resolved = ResolveScenePath(path);
    Json              root;
    if (!Json::ParseFile(resolved, root, error)) return false;
    const fs::path p(resolved);
    const std::string dir = p.has_parent_path() ? p.parent_path().string() : std::string();
    if (!LoadSceneFromJson(root, dir, outLevel, error)) return false;
    if (outLevel.scene) outLevel.scene->sourcePath = resolved;
    return true;
}

bool SaveSceneToFile(const std::string& path, const Level& level, std::string* error) {
    const fs::path p(path);
    if (p.has_parent_path()) {
        std::error_code ec;
        fs::create_directories(p.parent_path(), ec);
    }
    std::ofstream out(path);
    if (!out) {
        if (error) *error = "cannot write scene file: " + path;
        return false;
    }
    out << SaveSceneToJson(level).Dump(2);
    return true;
}

bool IsSceneLevelSpec(const std::string& spec) {
    if (spec.rfind("scene:", 0) == 0) return true;
    return spec.size() >= 5 && spec.compare(spec.size() - 5, 5, ".json") == 0;
}

std::string ResolveScenePath(const std::string& spec) {
    std::string raw = spec.rfind("scene:", 0) == 0 ? spec.substr(6) : spec;
    const fs::path p(raw);
    if (p.is_absolute() || fs::exists(p)) return p.lexically_normal().string();
    return AssetPath(raw);
}

}  // namespace loco
