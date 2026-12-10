#pragma once
/**
 * Vehicle - One car's dynamics on top of a single rigid body.
 *
 * The body is a convex hull at the centre of mass. Everything else is computed here, 240 times a
 * second (PreTick), and handed to the physics as impulses:
 *   - suspension: each wheel is swept down its strut as a cylinder; spring, damper with separate
 *     bump and rebound, bump stop and anti-roll bar give the load on the tyre;
 *   - tyres: one combined-slip curve gives traction and cornering force from how the contact
 *     patch slides, limited by the load and the surface; forces act at the contact patch, so
 *     weight transfer, roll, dive and squat come out of the rigid body by themselves;
 *   - driveline: engine torque curve, clutch, gears, differential, brakes; every wheel has its
 *     own spin, so wheelspin and lock-up are real states and not effects.
 * Nothing here knows about meshes or dents: VehicleBody deforms and tells this class what the
 * damage did to the wheels and the engine.
 */

#include <vector>

#include "physics/PhysicsWorld.h"
#include "vehicle/VehicleSpec.h"

namespace loco {

// What the driver's hands and feet do. `forward`/`backward` are the two pedals of a game pad or
// W/S: the car decides which one is the brake from the way it is moving.
struct DriveInput {
    float forward = 0.0f, backward = 0.0f;  // 0..1
    float steer     = 0.0f;                 // -1..1, positive turns left
    float handbrake = 0.0f;                 // 0..1
};

struct WheelState {
    // Suspension
    float     travel   = 0.0f;   // wheel centre above its resting position (negative: drooping)
    float     load     = 0.0f;   // N pressing the tyre on the ground
    bool      grounded = false;
    glm::vec3 contact{0.0f}, normal{0.0f, 1.0f, 0.0f};
    int       groundBody = -1;
    // Tyre
    float     omega = 0.0f;       // rad/s, positive rolls the car forwards
    float     spin  = 0.0f;       // accumulated angle, for drawing
    float     steer = 0.0f;       // radians, positive to the left
    float     slipRatio = 0.0f;   // (wheel surface speed - ground speed) / ground speed
    float     slipAngle = 0.0f;   // radians between where the wheel points and where it goes
    float     slide     = 0.0f;   // 0 gripping .. 1 fully sliding (for skid marks and sound)
    glm::vec3 force{0.0f};        // tyre force on the car, world space, N
    float     surface = 1.0f;     // grip of what it stands on (1 = dry tarmac)
    // Damage
    float toe         = 0.0f;   // radians the wheel points off true after a hit
    float gripScale   = 1.0f;
    float radiusScale = 1.0f;   // a burst tyre runs on the rim
    bool  burst       = false;
    bool  detached    = false;
    // Holding still on a slope
    bool      anchored = false;
    glm::vec3 anchor{0.0f};
};

struct VehicleTelemetry {
    float speed        = 0.0f;  // m/s along the car's nose (negative in reverse)
    float speedKmh     = 0.0f;  // absolute
    float rpm          = 0.0f;
    int   gear         = 1;     // -1 reverse, 0 neutral, 1.. forward
    float throttle     = 0.0f, brake = 0.0f;
    glm::vec3 accel{0.0f};      // car space, m/s^2 (x left, y up, z forward), smoothed
    float     lateralG = 0.0f, longitudinalG = 0.0f;
    float     roll = 0.0f, pitch = 0.0f;  // radians (roll > 0 leans to the right side)
    float     yawRate = 0.0f;             // rad/s, positive turns left
    float     sideSlip = 0.0f;            // radians between the nose and the direction of travel
    int       wheelsOnGround = 0;
    float     airTime = 0.0f;             // seconds with no wheel on the ground
    bool      upsideDown = false;
};

class Vehicle {
   public:
    // `origin` is where the car-space origin goes (a point on the ground) and which way the nose
    // points. `hull` are car-space points whose convex hull is the body; empty builds one from
    // the spec's box.
    bool Init(PhysicsWorld& world, const VehicleSpec& spec, const Xform& origin, int index, const std::vector<glm::vec3>& hull = {});
    void Shutdown();
    bool Valid() const { return world_ != nullptr && body_ >= 0; }

    void SetInput(const DriveInput& in) { input_ = in; }
    void SetEngine(bool on) { engineOn_ = on; }
    // The body has just struck something: the helpers let go for a moment (what they read as a
    // slide is the wall turning the car, and holding against that drives it along the wall).
    void Struck() { aidOn_ = 0.0f; }
    void SetParked(bool parked) { parked_ = parked; }  // handbrake held with nobody inside
    bool EngineOn() const { return engineOn_; }

    void PreTick(float dt);  // forces, once per physics substep
    void Update(float dt);   // gears, steering, telemetry: once per simulation step

    void  Teleport(const Xform& origin);
    void  SetHull(const std::vector<glm::vec3>& carSpacePoints);
    Xform Origin() const;                       // car space -> world
    Xform BodyPose() const;                     // centre of mass frame -> world
    Xform WheelPose(int i) const;               // wheel centre, rotated by steer and spin
    glm::vec3 WheelCentre(int i) const;         // world
    glm::vec3 WheelRest(int i) const;           // car space
    glm::vec3 Velocity() const;
    glm::vec3 PointVelocity(const glm::vec3& world) const;
    glm::vec3 ToWorld(const glm::vec3& carPoint) const { return Origin().Apply(carPoint); }
    glm::vec3 ToCar(const glm::vec3& worldPoint) const { return Origin().Inverse().Apply(worldPoint); }

    const VehicleSpec&      Spec() const { return spec_; }
    VehicleSpec&            Spec() { return spec_; }
    const VehicleTelemetry& Telemetry() const { return telemetry_; }
    const WheelState&       Wheel(int i) const { return wheels_[i]; }
    WheelState&             Wheel(int i) { return wheels_[i]; }
    int                     Body() const { return body_; }
    int                     Index() const { return index_; }
    float                   EngineHealth() const { return engineHealth_; }
    void                    SetEngineHealth(float h) { engineHealth_ = std::clamp(h, 0.0f, 1.0f); }
    const DriveInput&       Input() const { return input_; }

    // Numbers the tests assert on.
    float SpringRate(int axle) const { return springRate_[axle]; }

   private:
    void  Drivetrain(float dt, float driveTorque[4], float inertia[4]);
    float GearRatio() const;

    PhysicsWorld*    world_ = nullptr;
    VehicleSpec      spec_;
    int              body_  = -1;
    int              index_ = -1;
    WheelState       wheels_[4];
    DriveInput       input_;
    VehicleTelemetry telemetry_;
    float            springRate_[2]{}, damperBump_[2]{}, damperRebound_[2]{};
    float            wheelInertia_[2]{};
    bool             engineOn_ = false, parked_ = true;
    float            engineOmega_ = 0.0f;   // rad/s
    float            engineHealth_ = 1.0f;
    int              gear_      = 1;
    float            shiftTimer_ = 0.0f, shiftCooldown_ = 0.0f;
    float            steer_      = 0.0f;    // -1..1 after rate limiting
    float            throttle_ = 0.0f, brake_ = 0.0f;
    float            aidBrake_[4] = {};   // N m the stability helper puts on each wheel's brake
    float            aidCut_      = 0.0f;  // 0..1 of the throttle it takes away
    float            aidRearBrake_ = 1.0f; // share of the pedal's braking the rear wheels are left with
    float            aidOn_       = 1.0f;  // 0 while the handbrake is on, back over half a second
    bool             clutchLocked_ = false;
    glm::vec3        lastVelocity_{0.0f};
    bool             hasLastVelocity_ = false;
};

}  // namespace loco
