#pragma once

// SceneFormat.h - Data-driven map format (inspired by SceneXml) for Blender-authored worlds.
// Stores archetypes (XRef-compatible reusable meshes with HD..SLOD4 LOD chains and colliders),
// placed instances with persistent GUIDs, MILO-style interiors (rooms and portals), visibility
// occluders, and LocoLab world primitives (boxes, lights, zones, panels, water, spawns, markers).

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "core/Json.h"
#include "core/Math.h"
#include "physics/PhysicsWorld.h"
#include "world/Level.h"

namespace loco {

enum class LodLevel : uint8_t {
    HD    = 0,
    LOD   = 1,
    SLOD1 = 2,
    SLOD2 = 3,
    SLOD3 = 4,
    SLOD4 = 5,
    Count = 6,
};

const char* LodLevelName(LodLevel level);
LodLevel    LodLevelFromName(const std::string& name, LodLevel fallback = LodLevel::HD);
float       DefaultLodDistance(LodLevel level);

const char* SurfaceName(Surface s);
Surface     SurfaceFromName(const std::string& name, Surface fallback = Surface::Concrete);

struct SceneLodEntry {
    LodLevel    level    = LodLevel::HD;
    std::string mesh;      // path relative to scene baseDir (e.g. "meshes/building_hd.wmesh")
    std::string meta;      // optional material metadata JSON; empty -> mesh path with .json extension
    float       distance = 0.0f;  // max visible distance (m); 0 uses DefaultLodDistance(level)
};

struct SceneCollider {
    enum class Kind : uint8_t { None, Mesh, Box, Sphere, Capsule, Cylinder, Compound };
    Kind                                   kind = Kind::None;
    std::string                            mesh;  // "@hd" to reuse HD render mesh, or relative .wmesh path
    std::vector<ShapeDesc::CompoundChild>  parts;
};

struct SceneArchetype {
    std::string                id;
    std::string                source;  // XRef origin (.blend library path), preserved for live editing
    std::vector<SceneLodEntry> lods;
    SceneCollider              collider;
    Surface                    surface   = Surface::Concrete;
    bool                       climbable = true;
    glm::vec3                  boundsMin{0.0f}, boundsMax{0.0f};
};

struct SceneInstance {
    std::string guid;
    std::string name;
    std::string archetype;
    glm::vec3   pos{0.0f};
    glm::quat   rot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3   scale{1.0f};
    float       lodBias         = 1.0f;
    float       lodDistOverride = 0.0f;  // > 0 overrides the max draw distance (m)
    std::string room;                    // interior room guid or name; empty means exterior
    bool        visible     = true;
    bool        collide     = true;
    bool        climbable   = true;
    bool        castShadows = true;
    // Runtime state (not serialized)
    int         body        = -1;
};

struct SceneRoom {
    std::string guid;
    std::string name;
    std::string interior;
    glm::vec3   min{0.0f}, max{0.0f};
    std::string timecycle;
    int         zoneIndex = -1;  // optional index into Level::zones

    bool Contains(const glm::vec3& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z;
    }
};

struct ScenePortal {
    std::string guid;
    std::string name;
    std::string interior;
    std::string roomA;  // room guid/name, or "" / "exterior" for outside (limbo)
    std::string roomB;
    glm::vec3   corners[4]{};
    float       fadeDistance = 60.0f;
    bool        enabled      = true;
    bool        oneWay       = false;
    std::string linkedFixture;  // optional LevelFixture::name
};

struct SceneInterior {
    std::string              guid;
    std::string              name;
    glm::vec3                min{0.0f}, max{0.0f};
    std::vector<SceneRoom>   rooms;
    std::vector<ScenePortal> portals;

    bool Contains(const glm::vec3& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z;
    }
};

struct SceneOccluder {
    std::string            guid;
    std::string            name;
    bool                   isMesh = false;
    glm::vec3              center{0.0f}, half{0.5f};
    glm::quat              rot{1.0f, 0.0f, 0.0f, 0.0f};
    std::vector<glm::vec3> vertices;
    std::vector<uint32_t>  indices;
};

struct SceneMeshData {
    std::shared_ptr<std::vector<glm::vec3>> positions;
    std::shared_ptr<std::vector<uint32_t>>  indices;
    glm::vec3                               boundsMin{0.0f}, boundsMax{0.0f};
};

struct LevelScene {
    int                        formatVersion = 1;
    std::string                name;
    std::string                sourceBlend;
    std::string                sourcePath;  // absolute/resolved path of scene.json
    std::string                baseDir;     // directory containing scene.json (meshes resolve relative to this)
    std::vector<SceneArchetype> archetypes;
    std::vector<SceneInstance>  instances;
    std::vector<SceneInterior>  interiors;
    std::vector<SceneOccluder>  occluders;
    std::vector<std::string>    boxGuids;    // parallel to Level::boxes
    std::vector<std::string>    lightGuids;  // parallel to Level::lights
    std::vector<std::string>    cloudGuids;  // parallel to Level::clouds
    // What was left out while loading, and why (a height map whose file is missing or short).
    std::vector<std::string>    problems;
    uint64_t                    revision = 1;

    const SceneArchetype* FindArchetype(const std::string& id) const;
    SceneArchetype*       FindArchetype(const std::string& id);
    const SceneInstance*  FindInstance(const std::string& guid) const;
    SceneInstance*        FindInstance(const std::string& guid);
    int                   FindInstanceIndex(const std::string& guid) const;
    int                   FindBoxIndex(const std::string& guid) const;
    int                   FindLightIndex(const std::string& guid) const;
    int                   FindCloudIndex(const std::string& guid) const;

    // Resolves a scene-relative asset path (e.g. "meshes/wall.wmesh") against baseDir.
    std::string ResolvePath(const std::string& rel) const;

    // Selects the active LOD entry index in archetype.lods for an instance at distToCam, or -1 if culled.
    int SelectLod(const SceneInstance& inst, float distToCam) const;

    // Interior room/portal queries ("" represents exterior / limbo room 0).
    const SceneRoom*                RoomAt(const glm::vec3& p) const;
    std::unordered_set<std::string> VisibleRooms(const glm::vec3& eye, const glm::vec3& forward, float cosHalfFov = 0.2f) const;

    // Builds a Bullet ShapeDesc for a scene instance (returns false if no collider or invalid mesh).
    bool BuildColliderShape(const SceneInstance& inst, ShapeDesc& outShape, std::string* error = nullptr) const;
};

// Loads a LevelScene from a scene.json file (path may be absolute or relative to LOCO_ASSETS_DIR).
bool LoadSceneFromFile(const std::string& path, Level& outLevel, std::string* error = nullptr);
bool LoadSceneFromJson(const Json& root, const std::string& baseDir, Level& outLevel, std::string* error = nullptr);
Json SaveSceneToJson(const Level& level);
bool SaveSceneToFile(const std::string& path, const Level& level, std::string* error = nullptr);

// Reads vertex positions and triangle indices from a .wmesh v2 binary file (cached by path + mtime).
bool LoadWmeshTriangles(const std::string& absPath, SceneMeshData& out, std::string* error = nullptr);

// Writes a minimal single-chunk .wmesh v2 + matching .json metadata file (used by tools and tests).
bool WriteWmeshFile(const std::string& wmeshPath, const std::vector<float>& vertices8, const std::vector<uint32_t>& indices,
                    const glm::vec4& baseColor = {0.7f, 0.7f, 0.7f, 1.0f}, float metallic = 0.0f, float roughness = 0.65f,
                    std::string* error = nullptr);

// Resolves a scene level specification ("scene:maps/foo/scene.json" or "maps/foo/scene.json").
bool IsSceneLevelSpec(const std::string& spec);
std::string ResolveScenePath(const std::string& spec);

}  // namespace loco
