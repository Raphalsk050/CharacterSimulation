#pragma once
/**
 * Car - One car in the world: its dynamics (Vehicle), its sheet metal (VehicleBody), who sits
 * in it and what a crash does to it. This is the object the simulation, the tests and the app
 * talk to.
 */

#include <memory>
#include <string>
#include <vector>

#include "vehicle/Vehicle.h"
#include "vehicle/VehicleBody.h"

namespace loco {

struct CarDef {
    VehicleSpec spec;
    std::string model;  // folder under assets/vehicles
    glm::vec3   paint{0.6f, 0.05f, 0.05f}, paint2{0.05f};
};

struct CrashRecord {
    double    time = 0.0;
    float     speed = 0.0f;   // m/s the hit took out of the car
    float     depth = 0.0f;   // metres of dent it left
    glm::vec3 point{0.0f};    // car space
    int       other = -1;     // physics body it hit
};

class Car {
   public:
    bool Init(PhysicsWorld& world, const CarDef& def, std::shared_ptr<const VehicleModel> model, const Xform& origin, int index);
    void Shutdown();
    void Reset(const Xform& origin);  // as new, at this place

    void PreTick(float dt) { vehicle.PreTick(dt); }
    void Update(float dt, double time);

    // A collision: `point` and `normal` in world space, the normal pointing into this car.
    void OnImpact(const glm::vec3& point, const glm::vec3& normal, float impulse, int otherBody, double time, const ImpactEvent* detail = nullptr);
    // A bullet. Returns true when it hit a tyre or broke glass (so the shot stops there).
    void OnBullet(const glm::vec3& point, const glm::vec3& dir);
    // Ray against the four tyres; returns the wheel index or -1.
    int RayWheel(const glm::vec3& from, const glm::vec3& to, float* fraction = nullptr) const;

    // World matrix for a part's vertices (attached or loose).
    glm::mat4 PartMatrix(int part) const;
    // Seats and doors, world space.
    glm::vec3 SeatHip(int seat) const { return vehicle.ToWorld(model->seats[static_cast<size_t>(seat)].hip); }
    int       SeatCount() const { return static_cast<int>(model->seats.size()); }
    int       DoorPart(int door) const { return door >= 0 && door < model->doorCount ? model->doors[door].part : -1; }
    // The handle as it is now, with the door wherever it is.
    glm::vec3 HandleWorld(int door, bool inside = false) const;
    glm::vec3 StandWorld(int door) const { return vehicle.ToWorld(model->doors[door].stand); }
    bool      DoorUsable(int door) const;
    float     DoorAngle(int door) const;
    int       NearestDoor(const glm::vec3& worldPoint, float maxDistance, bool driverFirst = true) const;
    int       FreeSeatForDoor(int door) const;

    Vehicle                             vehicle;
    VehicleBody                         body;
    std::shared_ptr<const VehicleModel> model;
    CarDef                              def;
    int                                 occupant[6] = {-1, -1, -1, -1, -1, -1};  // character id per seat
    std::vector<CrashRecord>            crashes;  // the last few, newest last
    // The boot: the props put in it (indices into the level's props), the last one in on top.
    std::vector<int> trunk;
    int              TrunkPart() const { return model ? model->FindPart(PartKind::Trunk, 0) : -1; }
    // How many things it takes: by the floor of the car, a pickup's bed and a van's box more.
    int              TrunkSlots() const;
    // Open far enough to reach in. A car with no lid of its own (a hatch welded to its body, a
    // pickup's bed) is always open.
    bool             TrunkOpen() const;
    // Where someone stands to use it, and where the load lies (world).
    glm::vec3        TrunkStand() const;
    glm::vec3        TrunkMouth() const;
    float                               steeringWheelAngle = 0.0f;
    int                                 index = -1;

   private:
    void SpawnLoose(int part);

    PhysicsWorld* world_ = nullptr;
    glm::vec3     lastVelocity_{0.0f};
    // The crash in progress: shoves that come close together in time and place are one crash.
    float     crashSpeed_ = 0.0f;
    double    crashTime_  = -10.0;
    glm::vec3 crashPoint_{0.0f};
    bool          hasLast_ = false;
    Xform         spawn_;
};

// The cars of the project, and their models (cached; null when the folder is missing).
namespace CarLibrary {
CarDef              Hatchback();
CarDef              Pickup();
CarDef              Sports();
CarDef              Suv();
CarDef              Truck();
CarDef              Sedan();
CarDef              Coupe();
CarDef              SuvLarge();
CarDef              PickupLarge();
std::vector<CarDef> All();
}  // namespace CarLibrary
std::shared_ptr<const VehicleModel> LoadVehicleModel(const std::string& name, std::string* error = nullptr);

// Hands this step's collisions (PhysicsWorld::Impacts) to the cars they involve.
void DispatchCarImpacts(PhysicsWorld& world, Car* const* cars, int count, double time);

// Fits a spec to a model: wheel positions and sizes, body size, where the weight sits.
void FitSpecToModel(VehicleSpec& spec, const VehicleModel& model);

}  // namespace loco
