#pragma once
/**
 * VehicleSpec - Everything that makes one car drive differently from another, as plain data.
 *
 * "Car space" is the frame every number here uses: origin on the ground under the middle of the
 * car, +Y up, +Z to the front, +X to the car's LEFT (the same handedness as character space),
 * metres. The physics body sits at the centre of mass, so body-local = car space - com.
 *
 * Wheels are numbered 0 front-left, 1 front-right, 2 rear-left, 3 rear-right.
 */

#include <string>
#include <vector>

#include "core/Math.h"

namespace loco {

enum class DriveLayout { Front, Rear, All };

struct AxleSpec {
    float z         = 1.3f;   // where the axle is along the car
    float halfTrack = 0.78f;  // wheel centre to the car's centre line
    float radius    = 0.32f;
    float width     = 0.21f;
    float wheelMass = 18.0f;  // wheel + tyre + brake: sets how fast a wheel spins up or locks

    // The spring is given as the frequency the body bounces at on this axle, so the same
    // number feels the same on a light car and on a heavy one. Soft road car 1.1-1.4 Hz, sports
    // car 1.8-2.5 Hz.
    float frequency      = 1.35f;
    float dampingBump    = 0.28f;  // fraction of critical damping while the wheel moves up
    float dampingRebound = 0.55f;  // ... and while it moves back down
    float travelUp       = 0.10f;  // from the resting position to the bump stop
    float travelDown     = 0.12f;  // from the resting position to full droop
    float antiRoll       = 0.35f;  // anti-roll bar stiffness as a fraction of the spring rate

    float maxSteer    = 0.0f;     // radians at the wheel (0 on a rear axle)
    float brakeTorque = 1800.0f;  // N m per wheel at full pedal
    bool  handbrake   = false;

    float grip          = 1.0f;            // peak friction coefficient on dry tarmac
    float peakSlipAngle = 0.14f;           // radians where cornering force peaks (smaller = sharper)
    float peakSlipRatio = 0.10f;           // wheel slip where traction peaks
    float slideGrip     = 0.80f;           // what is left of the peak once the tyre is sliding
};

struct EngineSpec {
    // (rpm, N m) at full throttle, rpm ascending.
    std::vector<glm::vec2> torque{{1000, 120}, {2500, 160}, {4500, 170}, {6000, 140}, {6500, 110}};
    float idleRpm     = 850.0f;
    float redlineRpm  = 6500.0f;
    float inertia     = 0.18f;  // kg m^2 of everything that spins with the crankshaft
    float brakeTorque = 55.0f;  // N m of engine braking at the redline with the throttle closed
    float launchRpm   = 2600.0f;  // where the clutch holds the engine while pulling away
    int   cylinders   = 4;        // what it sounds like (world/EngineSynth.h)
    bool  diesel      = false;

    float Torque(float rpm) const {
        if (torque.empty()) return 0.0f;
        if (rpm <= torque.front().x) return torque.front().y;
        for (size_t i = 1; i < torque.size(); ++i) {
            if (rpm <= torque[i].x) {
                float t = (rpm - torque[i - 1].x) / (torque[i].x - torque[i - 1].x);
                return Lerp(torque[i - 1].y, torque[i].y, t);
            }
        }
        return torque.back().y;
    }
    float PeakPowerKw() const {
        float best = 0.0f;
        for (float rpm = idleRpm; rpm <= redlineRpm; rpm += 50.0f) best = std::max(best, Torque(rpm) * rpm * (kTwoPi / 60.0f) / 1000.0f);
        return best;
    }
};

struct GearboxSpec {
    std::vector<float> ratios{3.6f, 2.1f, 1.4f, 1.0f, 0.8f};
    float              reverse    = 3.4f;
    float              finalDrive = 3.9f;
    float              efficiency = 0.9f;
    float              shiftTime  = 0.28f;   // seconds with no drive while a gear changes
    float              upRpm      = 6000.0f;
    float              downRpm    = 2200.0f;
};

// How the body gives way in a crash. Depths are metres of dent per unit of "crash speed": the
// speed the hit took out of the car, in m/s, above `threshold`.
struct CrushSpec {
    float threshold  = 2.0f;    // m/s: below this a hit leaves no mark (parking bumps)
    float depthPerMs = 0.020f;  // metres of dent per m/s above the threshold, on a soft panel
    float radius     = 0.55f;   // how far around the point of impact the dent reaches, at 10 m/s
    float maxDepth   = 0.55f;   // no vertex ever moves further than this from where it was built
    float cabin      = 0.25f;   // the passenger cell gives way this much compared with the ends
    float cabinSide  = 0.80f;   // ... but its sides are only doors: a hit from the side goes in further
    float partLoose  = 0.16f;   // mean dent on a door, bonnet or boot lid before its latch fails
    float partOff    = 0.34f;   // ... and before it comes off the car
    float wheelBend  = 0.05f;   // radians of toe a wheel picks up per m/s of a hit near it
    float engineHit  = 0.035f;  // engine health lost per m/s of a frontal hit above the threshold
};

struct VehicleSpec {
    std::string name = "car";
    std::string model;  // folder under assets/vehicles

    float     mass = 1350.0f;  // kg, without the wheels' spin (a wheel still weighs its wheelMass)
    glm::vec3 com{0.0f, 0.52f, 0.05f};
    // The body as a box, for the moments of inertia and the default collision shape.
    glm::vec3 size{1.80f, 1.42f, 4.50f};     // width, height, length
    glm::vec3 inertiaScale{1.0f, 1.0f, 1.0f};  // pitch, yaw, roll multipliers on the box values
    float     groundClearance = 0.16f;
    // Used when the spec is fitted to a model (FitSpecToModel): the model gives the wheels and
    // the size, these say where the weight is.
    float frontWeight = 0.58f;  // share of the weight on the front axle
    float comHeight   = 0.55f;
    bool  engineRear  = false;

    AxleSpec    axle[2];  // 0 front, 1 rear
    DriveLayout drive         = DriveLayout::Front;
    float       frontShare    = 0.4f;  // all-wheel drive: share of the torque that goes forwards
    float       diffLock      = 0.0f;  // 0 open differential .. 1 nearly locked
    EngineSpec  engine;
    GearboxSpec gearbox;

    float dragArea        = 0.68f;   // drag coefficient x frontal area, m^2
    float liftArea        = 0.0f;    // downforce coefficient x area, m^2 (negative lift)
    float liftBalance     = 0.45f;   // share of the downforce on the front axle
    float rollResistance  = 0.013f;

    float steerSpeed      = 3.2f;    // lock to lock is 2 * maxSteer / steerSpeed seconds
    float steerReturn     = 5.0f;    // faster back to centre than away from it
    float steerFade       = 26.0f;   // m/s at which the usable lock is down to half
    bool  abs             = true;
    bool  tractionControl = true;
    // The driver's helpers, 0 (none) to 1: what stands between a wheel and pedals that are all the
    // way or not at all (keys) and a car that comes round. The lock asked of the front wheels is
    // no more than their tyres can use at the speed; a slide is met with the wheel turned into it;
    // a car turning more or less than it is steered is braked on one wheel back into line and its
    // throttle eased. Off while the handbrake is on: that slide is asked for.
    float stability = 1.0f;
    // How far out the tail may be, radians of side slip at the rear axle, before the helpers take
    // the car back: inside this the driver slides it with the pedal and the wheel, and the helpers
    // only keep the front wheels pointing the way the car goes. 0 is a car on rails.
    float slideAllow = 0.0f;

    CrushSpec crush;

    float Wheelbase() const { return axle[0].z - axle[1].z; }
    // Weight carried by one wheel of the axle when the car sits level.
    float StaticLoad(int ax, float gravity = 9.81f) const {
        float wb    = Wheelbase();
        float front = (com.z - axle[1].z) / wb;
        return mass * gravity * (ax == 0 ? front : 1.0f - front) * 0.5f;
    }
};

namespace VehicleLibrary {
VehicleSpec Hatchback();  // small front-wheel drive car: soft, safe, understeers
VehicleSpec Pickup();     // tall, long-travel suspension, rear-wheel drive: rolls and wallows
VehicleSpec Sports();     // low, stiff, powerful rear-wheel drive: sharp and easy to spin
VehicleSpec Suv();        // heavy, tall, all-wheel drive: grips, leans, takes kerbs
VehicleSpec Truck();      // box truck: slow, long, very heavy
VehicleSpec Sedan();      // full-size sedan, rear drive (user's pack)
VehicleSpec Coupe();      // two-seat coupe, front engine, rear drive (user's pack)
VehicleSpec SuvLarge();   // full-size SUV, all-wheel drive (user's pack)
VehicleSpec PickupLarge();  // lifted crew-cab pickup on big tyres, four-wheel drive (user's pack)
std::vector<VehicleSpec> All();
}  // namespace VehicleLibrary

}  // namespace loco
