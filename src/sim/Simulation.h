#pragma once
/**
 * Simulation - The whole game state, steppable without a window.
 *
 * Owns the physics world, the level, the props, the player, the NPCs and the camera. The app
 * feeds it PlayerControls and draws what it exposes; the e2e tests feed it scripted controls and
 * read the metrics. Same code path either way.
 */

#include <memory>
#include <string>
#include <vector>

#include "camera/ThirdPersonCamera.h"
#include "character/Character.h"
#include "vehicle/Car.h"
#include "world/Level.h"

namespace se {
struct SkinnedModelData;
}

namespace loco {

class MotionAudit;

struct PlayerControls {
    glm::vec2 move{0.0f};               // x: right, y: forward (camera relative), length 0..1
    float     lookYaw = 0.0f, lookPitch = 0.0f;  // radians this tick (yaw > 0 turns left)
    bool      sprint = false, walk = false, crouch = false, aim = false, fire = false;
    bool      jump = false, interact = false, drop = false, throwItem = false, roll = false, reload = false;  // edges
    int       equip = -1;
    bool      ragdoll = false;  // debug: knock the player over
    // Cars. `vehicle` is the get in / get out key. At the wheel, `move` drives (forward = gas,
    // back = brake then reverse, sideways = steer) unless these are given.
    bool  vehicle  = false;  // edge
    float throttle = 0.0f, brake = 0.0f, steer = 0.0f;  // 0..1, 0..1, -1..1 (positive left)
    bool  handbrake = false;
};

struct SimEvent {
    enum Type { Shot, Impact, Hit, Thump, Crash } type = Shot;  // Crash: value = m/s the hit took out of the car, character = car index
    glm::vec3 a{0.0f}, b{0.0f}, normal{0.0f, 1.0f, 0.0f};
    int       character = -1;
    float     value     = 0.0f;
};

struct NpcBrain {
    NpcBehaviour           behaviour = NpcBehaviour::Idle;
    std::vector<glm::vec3> waypoints;
    int                    next  = 0;
    float                  wait  = 0.0f, alarm = 0.0f;
    glm::vec3              home{0.0f};
    float                  homeYaw = 0.0f;
    glm::vec3              tint{0.6f};
};

struct SimOptions {
    std::string animset = "animsets/uefn.json";  // relative to the assets folder (the former default: animsets/ual.json)
    bool        flatLevel = false;
    bool        spawnNpcs = true;
    bool        spawnProps = true;
    bool        spawnCars  = true;
    bool        vehicleLevel = false;  // the proving ground alone, without the gym
};

class Simulation : public ICharacterHost {
   public:
    ~Simulation() override;
    bool Init(const SimOptions& options, std::string* error = nullptr);
    void Shutdown();
    void Reset();  // back to the spawn state without reloading assets

    void Step(const PlayerControls& controls, float dt);

    // ICharacterHost
    PhysicsWorld&      Physics() override { return *physics_; }
    std::vector<Prop>& Props() override { return props_; }
    void               Fire(const BulletShot& shot) override;
    int                CarCount() override { return static_cast<int>(cars_.size()); }
    Car*               GetCar(int i) override { return i >= 0 && i < static_cast<int>(cars_.size()) ? cars_[static_cast<size_t>(i)].get() : nullptr; }
    Character*         GetCharacter(int id) override { return id >= 0 && id < static_cast<int>(characters_.size()) ? characters_[static_cast<size_t>(id)].get() : nullptr; }
    std::vector<std::unique_ptr<Car>>& Cars() { return cars_; }
    // The car the player sits in (any seat), or null.
    Car* PlayerCar() { return Player().InVehicle() ? GetCar(Player().CarIndex()) : nullptr; }
    int  AddCar(const CarDef& def, const Xform& origin);
    // Puts the player at the wheel of a car at this place, engine running (tests, the tour).
    Car* PutPlayerInCar(const std::string& car, const glm::vec3& pos, float yaw);

    Character&                                     Player() { return *characters_[0]; }
    std::vector<std::unique_ptr<Character>>&       Characters() { return characters_; }
    const std::vector<NpcBrain>&                   Brains() const { return brains_; }  // index = character id - 1
    ThirdPersonCamera&                             Camera() { return camera_; }
    Level&                                         GetLevel() { return level_; }
    const Skeleton&                                Skel() const { return skeleton_; }
    AnimSet&                                       Anims() { return anims_; }
    std::shared_ptr<se::SkinnedModelData>          ModelData() const { return model_; }
    const std::string&                             ModelPath() const { return modelPath_; }
    const std::vector<SimEvent>&                   Events() const { return events_; }  // from the last Step
    const glm::vec3&                               AimPoint() const { return aimPoint_; }
    double                                         Time() const { return time_; }
    int                                            AddProp(const PropDef& def, const Xform& pose);
    // Throws a new prop from `from` so that it arrives at `target` at `speed` m/s (the drop under
    // gravity on the way is allowed for). Returns the prop.
    int                                            Launch(const PropDef& def, const glm::vec3& from, const glm::vec3& target, float speed);
    int                                            SpawnNpc(const NpcSpawn& spawn);
    void                                           TeleportPlayer(const glm::vec3& feet, float yaw);
    bool                                           TeleportPlayerTo(const std::string& marker);
    int                                            PickedProp() const { return pickCandidate_; }  // what "interact" would take

    // When set, every Step is handed to it (see sim/MotionAudit.h).
    MotionAudit* audit = nullptr;

   private:
    CharacterInput NpcInput(int index, float dt);
    void           ProcessContacts();
    void ProcessFlying(float dt);
    void ProcessRunOver(float dt);

    SimOptions                              options_;
    std::unique_ptr<PhysicsWorld>           physics_;
    Level                                   level_;
    std::vector<std::unique_ptr<Car>>       cars_;
    std::vector<size_t>                     carCrashSeen_;
    std::vector<Prop>                       props_;
    std::vector<glm::vec3>                  propPrevVel_;
    std::vector<float>                      propHitCooldown_;
    std::vector<std::unique_ptr<Character>> characters_;
    std::vector<NpcBrain>                   brains_;
    ThirdPersonCamera                       camera_;
    Skeleton                                skeleton_;
    AnimSet                                 anims_;
    std::shared_ptr<se::SkinnedModelData>   model_;
    std::string                             modelPath_;
    std::vector<SimEvent>                   events_;
    glm::vec3                               aimPoint_{0.0f, 1.5f, 30.0f};
    double                                  time_ = 0.0;
    int                                     pickCandidate_ = -1;
    bool                                    crouchState_ = false;
};

}  // namespace loco
