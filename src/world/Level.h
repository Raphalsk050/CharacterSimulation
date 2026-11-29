#pragma once
/**
 * Level - Static geometry, prop spawns and NPC spawns. Pure data: the simulation turns it into
 * physics bodies and the app turns it into meshes.
 *
 * BuildAnimationTestLevel() is the animation gym: every station exists to exercise one part of
 * the character (gait, slopes, stairs, rough ground, pickups at several heights, a shooting
 * range with people in it, and a pile of physics props).
 */

#include <string>
#include <vector>

#include "world/Props.h"

namespace loco {

enum class Surface { Floor, Concrete, Paint, Metal, Wood, Rubber };

struct LevelBox {
    glm::vec3 center{0.0f}, half{0.5f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 color{0.5f};
    Surface   surface  = Surface::Concrete;
    bool      collide  = true;   // false: decal-like marking
    bool      walkway  = false;  // invisible ramp for character capsules only (laid over stairs)
    float     friction = 0.9f;   // 0.9 is dry tarmac; tyres read it as their grip (ice 0.1, wet 0.55)
    bool      climbable = true;  // false: the edge of the map, never climbed or vaulted
    int       body     = -1;
};

struct LevelLabel {
    glm::vec3   pos{0.0f};
    std::string text;
};

enum class NpcBehaviour { Idle, Patrol, Talk };

struct NpcSpawn {
    glm::vec3              pos{0.0f};
    float                  yaw = 0.0f;
    NpcBehaviour           behaviour = NpcBehaviour::Idle;
    std::vector<glm::vec3> waypoints;
    glm::vec3              tint{0.6f};
};

struct PropSpawn {
    PropDef def;
    Xform   pose;
};

struct CarSpawn {
    std::string car;         // "hatchback", "pickup", "sports", "suv", "truck"
    glm::vec3   pos{0.0f};   // on the ground, under the middle of the car
    float       yaw = 0.0f;
    bool        driver = false;  // someone sits at the wheel (to be pulled out)
    glm::vec3   paint{-1.0f};    // negative: the car's own colour
};

struct Level {
    std::vector<CarSpawn>   cars;
    std::vector<LevelBox>   boxes;
    std::vector<LevelLabel> labels;
    std::vector<PropSpawn>  props;
    std::vector<NpcSpawn>   npcs;
    glm::vec3               playerSpawn{0.0f};
    float                   playerYaw = 0.0f;
    // Named spots the tests teleport to.
    struct Marker {
        std::string name;
        glm::vec3   pos;
        float       yaw;
    };
    std::vector<Marker> markers;
    const Marker*       FindMarker(const std::string& name) const {
        for (const auto& m : markers) {
            if (m.name == name) return &m;
        }
        return nullptr;
    }
};

Level BuildAnimationTestLevel();
// The vehicle proving ground on its own (what the vehicle tests load: no gym, no bystanders in the way).
Level BuildVehicleTestLevel();
// Where the proving ground sits when it is attached to the gym (through a gate in its east wall).
constexpr float kProvingGroundX = 50.0f;
// Bare floor, for unit-style tests.
Level BuildFlatLevel();

}  // namespace loco
