#pragma once
/**
 * VehicleModel - A car as the game needs it: named parts that can move or come off, each a list
 * of triangle meshes, plus where things are (wheels, hinges, seats, handles).
 *
 * It is produced once, offline, by the car_bake tool from a model file (glTF, Collada, FBX) and
 * a small recipe, and saved as `car.json` + `car.bin` under assets/vehicles/<name>. Nothing at
 * run time reads the original model file.
 *
 * Space: car space (see VehicleSpec.h). Body, door, bonnet and boot vertices are in car space
 * with the part closed; wheel and steering wheel vertices are relative to the part's own pivot.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "core/Math.h"

namespace loco {

enum class PartKind : uint8_t { Body, Door, Hood, Trunk, Wheel, SteeringWheel };

struct CarVertex {
    glm::vec3 pos{0.0f}, normal{0.0f, 1.0f, 0.0f};
    glm::vec2 uv{0.0f};
};

struct CarMaterial {
    std::string name;
    glm::vec3   color{0.8f};
    float       metallic = 0.0f, roughness = 0.5f;
    glm::vec3   emissive{0.0f};
    std::string albedo;         // texture file next to car.json, empty for a plain colour
    bool        glass = false;  // drawn see-through, breaks in a crash
    bool        paint = false;  // takes the car's body colour
    bool        paint2 = false; // the second body colour (trim)
};

struct CarMesh {
    int                    material = 0;
    std::vector<CarVertex> vertices;
    std::vector<uint32_t>  indices;
};

struct CarPart {
    std::string          name;
    PartKind             kind  = PartKind::Body;
    int                  index = 0;  // door: 0 FL, 1 FR, 2 RL, 3 RR; wheel: 0 FL, 1 FR, 2 RL, 3 RR
    std::vector<CarMesh> meshes;
    // Door, bonnet, boot: a point on the hinge line and its direction, car space. A positive
    // angle about the axis opens the part. Wheel: the hub. Steering wheel: its centre, with the
    // axis along the column.
    glm::vec3 pivot{0.0f}, axis{0.0f, 1.0f, 0.0f};
    float     openAngle  = 0.0f;   // radians, fully open
    bool      deformable = true;   // false: moves with the dent field but is not what gets hit (interior trim)
    glm::vec3 centre{0.0f};        // middle of the part's bounds, car space (closed)
    glm::vec3 half{0.0f};
    float     mass = 15.0f;        // when it comes off the car
    bool      spins = true;        // wheel parts: false for what stays still on the hub (brake caliper)
};

struct CarSeat {
    glm::vec3 hip{0.0f};      // where the pelvis goes, car space
    int       door = -1;      // which door gives access (index into doors: 0 FL, 1 FR, ...)
    bool      driver = false;
    float     recline = 0.0f; // radians the whole body leans back in this seat (a low bucket seat)
    glm::vec3 feet{0.0f};     // where the ankles rest, car space, midway between the two (zero: worked out from the hip)
};

struct CarDoorInfo {
    int       part = -1;          // index into parts
    glm::vec3 handleOut{0.0f};    // where a hand takes the outside handle, car space, door closed
    glm::vec3 handleIn{0.0f};     // and the inside pull
    glm::vec3 stand{0.0f};        // where someone stands on the ground to open it
};

struct VehicleModel {
    std::string              name;
    std::vector<CarPart>     parts;
    std::vector<CarMaterial> materials;
    std::vector<CarSeat>     seats;
    CarDoorInfo              doors[4];
    int                      doorCount = 0;
    glm::vec3                boundsMin{0.0f}, boundsMax{0.0f};
    glm::vec3                wheelCentre[4]{};   // car space, at rest
    float                    wheelRadius[2]{0.3f, 0.3f}, wheelWidth[2]{0.2f, 0.2f};  // front, rear
    glm::vec3                steeringCentre{0.0f};
    float                    steeringRadius = 0.18f;
    std::vector<glm::vec3>   hull;       // car-space points whose convex hull is the collision body
    std::string              credit;     // author and licence of the source model
    int                      triangles = 0, sourceTriangles = 0;

    bool Load(const std::string& folder, std::string* error = nullptr);
    bool Save(const std::string& folder, std::string* error = nullptr) const;
    int  FindPart(PartKind kind, int index) const;
    int  TriangleCount() const;
};

}  // namespace loco
