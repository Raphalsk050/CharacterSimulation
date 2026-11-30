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

// From Stone on, the finishes of a place made to look real, each with a colour, a relief and a
// roughness map drawn in code (app/Surfaces.h): stone tiles with veins, the same stone as one
// slab (a worktop), wood showing its grain, woven cloth, a plastered wall, asphalt, cast concrete.
enum class Surface { Floor, Concrete, Paint, Metal, Wood, Rubber, Water, Stone, Slab, Grain, Fabric, Plaster, Asphalt, Cast };

// How a box is drawn. It collides as a box whatever this says: a round table is a drawn cylinder
// and two unseen boxes making an octagon.
enum class BoxShape { Box, Cylinder, Sphere };  // Cylinder: axis Y, radius half.x; Sphere: radius half.x

struct LevelBox {
    glm::vec3 center{0.0f}, half{0.5f};
    glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};
    glm::vec3 color{0.5f};
    Surface   surface  = Surface::Concrete;
    bool      collide  = true;   // false: decal-like marking
    bool      walkway  = false;  // invisible ramp for character capsules only (laid over stairs)
    float     friction = 0.9f;   // 0.9 is dry tarmac; tyres read it as their grip (ice 0.1, wet 0.55)
    bool      climbable = true;  // false: the edge of the map, never climbed or vaulted
    bool      visible  = true;   // false: collides but is not drawn (glass, the bars' one collider)
    glm::vec3 glow{0.0f};        // emitted light (lamps, LED strips), HDR
    BoxShape  shape    = BoxShape::Box;
    bool      shade    = false;  // casts a shadow though it is not solid (the drawn part of a round thing)
    float     bevel    = 0.0f;   // m cut off each edge as it is drawn (a worktop 0.004, a cushion 0.04); it collides as a sharp box
    int       body     = -1;
};

// A lamp: a point light without shadows (the renderer draws the nearest ones).
struct LevelLight {
    glm::vec3 pos{0.0f};
    glm::vec3 color{1.0f};
    float     intensity = 6.0f;  // as the sun's at 1 m
    float     range     = 8.0f;  // m: nothing beyond
    // A spot (a ceiling downlight, a street lamp's head): the way it points and its cone's half
    // angle in degrees. 0: shines all round.
    glm::vec3 dir{0.0f, -1.0f, 0.0f};
    float     cone = 0.0f;
    float     haze = 1.0f;  // how much of it the air scatters where the zone has haze (0: none)
};

// A pad on the floor: standing on it on foot takes the player to the marker `to`.
struct LevelPortal {
    std::string name;
    glm::vec3   pos{0.0f};  // centre, on the floor
    float       radius = 0.55f;
    std::string to;
};

// A part of the level with its own light: day or night, and whether its climbable edges carry a
// band (the interiors look like real places: no bands, their edges are found all the same).
struct LevelZone {
    std::string name;
    glm::vec3   min{0.0f}, max{0.0f};
    bool        night = false;
    bool        bands = true;
    bool        openSky = false;  // a plain sky down to a sea horizon, in place of the gym's panorama (its hills and trees)
    float       ambient = 1.0f;   // the sky's light, scaled (where no probes are baked)
    // Baked light (LightBake.h): a box of probes, this far apart. No spacing: none, and the place
    // is lit by the sky as if nothing stood over it. Put the box's sides one spacing outside the
    // walls: the probes then sit half a spacing either side of each wall, none in it.
    glm::vec3   probeMin{0.0f}, probeMax{0.0f}, probeSpacing{0.0f};
    float       skyLight = 0.5f;  // the sky's light in the bake, as a share of what the skybox draws
    float       haze     = 0.0f;  // how much the air scatters light, per metre (0: clear; a misty night 0.03)
    float       exposure = 0.0f;  // the camera's, in this place (0: the settings')
    bool        Contains(const glm::vec3& p) const { return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z; }
};

// A fixture: a thing fixed in the level that the interact key works. A hand reaches to its handle
// and touches it; then a door opens or closes, a dispenser starts making what it gives. Its
// moving pieces are boxes that turn about a hinge and / or slide as it opens.
struct FixturePart {
    glm::vec3 center{0.0f}, half{0.1f};  // in the fixture's frame, closed
    glm::vec3 color{0.5f};
    Surface   surface = Surface::Paint;
    float     bevel   = 0.0f;
    glm::vec3 pivot{0.0f}, axis{0.0f, 1.0f, 0.0f};
    float     angle = 0.0f;   // radians turned about the axis through the pivot, fully open
    glm::vec3 slide{0.0f};    // and moved by this
    bool      collide = true;
    glm::vec3 glow{0.0f};
};

enum class FixtureKind { Door, Dispenser };

struct LevelFixture {
    std::string name;  // what a mission names ("fridge", "coffee_machine")
    std::string noun;  // what the prompt calls it ("fridge", "coffee machine")
    FixtureKind kind = FixtureKind::Door;
    Xform       pose;
    std::vector<FixturePart> parts;  // the first carries the handle
    glm::vec3   handle{0.0f};        // where the hand goes, in the fixture's frame, closed
    float       reach   = 1.05f;     // m from the chest to the handle at most
    float       seconds = 0.7f;      // a door: to open or close; a dispenser: to make what it gives
    PropDef     gives;               // a dispenser: what it makes ...
    glm::vec3   givesAt{0.0f};       // ... and where it puts it, in its frame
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
    bool                   immortal = false;  // knocked down like anyone, never killed (CharacterTuning::immortal)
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
    std::vector<LevelLight>  lights;
    std::vector<LevelPortal> portals;
    std::vector<LevelZone>   zones;
    std::vector<LevelFixture> fixtures;
    const LevelZone*         ZoneAt(const glm::vec3& p) const {
        for (const auto& z : zones) {
            if (z.Contains(p)) return &z;
        }
        return nullptr;
    }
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
// The two places reached through the pads by the spawn (each is its own zone of the level):
// a flat by the sea on a 10th floor, by day, and a container yard by night, entered through a
// drain pipe, seen through night vision.
constexpr float kApartmentX = -140.0f, kApartmentFloor = 30.0f, kNightYardX = -320.0f, kNightYardZ = -80.0f;

}  // namespace loco
