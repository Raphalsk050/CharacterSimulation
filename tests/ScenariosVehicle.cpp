// Vehicle scenarios. The dynamics ones run a car alone on a test pad (their own physics world),
// so a number that moves here moved because of the car and nothing else.
#include "TestKit.h"
#include "world/Marks.h"
#include "vehicle/Car.h"

using namespace kit;

namespace {

// Every car in the car park (Level.cpp): the first row and the four from the vehicle pack.
const char* const kCarNames[] = {"hatchback", "pickup", "sports", "suv", "truck", "sedan", "coupe", "suv_large", "pickup_large"};

// A flat pad with one car on it.
struct Pad {
    PhysicsWorld world;
    Vehicle      car;
    int          ground = -1;
    float        time   = 0.0f;

    explicit Pad(const VehicleSpec& spec, float friction = 0.9f, float slopeDeg = 0.0f, float bankDeg = 0.0f) {
        ShapeDesc s;
        s.type = ShapeDesc::Box;
        s.half = {30.0f, 0.5f, 30.0f};
        // Slope: the nose points uphill. Bank: the left side is higher.
        glm::quat rot = glm::angleAxis(Radians(-slopeDeg), glm::vec3(1, 0, 0)) * glm::angleAxis(Radians(-bankDeg), glm::vec3(0, 0, 1));
        // Tiles, not one huge slab: ray casts lose their precision on very large boxes.
        for (int ix = -3; ix <= 3; ++ix) {
            for (int iz = -3; iz <= 50; ++iz) {
                ground = world.AddBody(s, {rot * glm::vec3(ix * 60.0f, -0.5f, iz * 60.0f), rot}, 0.0f, Layer::Static, Layer::All, {}, friction, 0.05f);
            }
        }
        car.Init(world, spec, {rot * glm::vec3(0.0f, 0.03f, 0.0f), rot}, 0);
        world.SetPreTick([this](float dt) { car.PreTick(dt); });
        car.SetEngine(true);
        car.SetParked(false);
    }
    void Step(const DriveInput& in) {
        car.SetInput(in);
        car.Update(kDt);
        world.Step(kDt);
        time += kDt;
    }
    void Run(float seconds, const DriveInput& in, const std::function<void()>& each = {}) {
        int n = static_cast<int>(std::lround(seconds / kDt));
        for (int i = 0; i < n; ++i) {
            Step(in);
            if (each) each();
        }
    }
    float Speed() const { return glm::length(car.Velocity()); }
};

DriveInput Gas(float f = 1.0f, float steer = 0.0f) {
    DriveInput in;
    in.forward = f;
    in.steer   = steer;
    return in;
}
DriveInput Brake(float b = 1.0f) {
    DriveInput in;
    in.backward = b;
    return in;
}

struct Numbers {
    float rideError = 0, settle = 0, to100 = 0, top = 0, brake100 = 0, brakeG = 0, lateralG = 0, rollDeg = 0, pitchBrakeDeg = 0, squatDeg = 0;
    float quarterMile = 0;
};

// The standard figures a car magazine would print, measured the same way for every car.
Numbers Measure(const VehicleSpec& spec, Report& r) {
    Numbers n;
    {
        // Dropped from 3 cm: where does it come to rest, and how fast does it stop bouncing?
        Pad   pad(spec);
        float lastMove = 0.0f;
        pad.Run(4.0f, {}, [&] {
            if (std::abs(pad.car.Velocity().y) > 0.02f) lastMove = pad.time;
        });
        float worst = 0.0f;
        for (int i = 0; i < 4; ++i) worst = std::max(worst, std::abs(pad.car.Wheel(i).travel));
        n.rideError = worst;
        n.settle    = lastMove;
        r.Max("rest: wheel off its design height", worst, 0.012f, "m");
        r.Max("rest: time to stop bouncing", lastMove, 2.5f, "s");
        r.Max("rest: creep while parked", glm::length(Flatten(pad.car.Origin().pos)), 0.02f, "m");
        r.Near("rest: weight on the wheels", (pad.car.Wheel(0).load + pad.car.Wheel(1).load + pad.car.Wheel(2).load + pad.car.Wheel(3).load) / (spec.mass * 9.81f), 1.0f, 0.03f);
    }
    {
        // Flat out from rest.
        Pad   pad(spec);
        pad.Run(1.0f, {});
        float t0 = pad.time, x0 = pad.car.Origin().pos.z;
        float maxSlip = 0.0f, squat = 0.0f, drift = 0.0f;
        bool  got100 = false, gotQuarter = false;
        pad.Run(45.0f, Gas(), [&] {
            if (!got100 && pad.Speed() >= 100.0f / 3.6f) {
                got100  = true;
                n.to100 = pad.time - t0;
            }
            if (!gotQuarter && pad.car.Origin().pos.z - x0 >= 402.3f) {
                gotQuarter    = true;
                n.quarterMile = pad.time - t0;
            }
            if (pad.time - t0 < 3.0f) squat = std::max(squat, Degrees(pad.car.Telemetry().pitch));
            for (int i = 0; i < 4; ++i) maxSlip = std::max(maxSlip, pad.car.Wheel(i).slipRatio);
            if (pad.time - t0 < 10.0f) drift = std::max(drift, std::abs(Degrees(YawOfQuat(pad.car.Origin().rot))));
        });
        n.top      = pad.Speed() * 3.6f;
        n.squatDeg = squat;
        r.True("launch: reached 100 km/h", got100);
        r.Info("launch: 0-100 km/h", n.to100, "s");
        r.Info("launch: quarter mile", n.quarterMile, "s");
        r.Info("launch: top speed", n.top, "km/h");
        r.Info("launch: top gear", static_cast<float>(pad.car.Telemetry().gear));
        r.Info("launch: worst wheelspin", maxSlip);
        r.Info("launch: squat", squat, "deg");
        r.Max("launch: heading change in 10 s, hands off", drift, 3.0f, "deg");
    }
    {
        // Full brakes from 100 km/h.
        Pad pad(spec);
        pad.Run(1.0f, {});
        while (pad.Speed() < 100.0f / 3.6f && pad.time < 60.0f) pad.Step(Gas());
        float z0 = pad.car.Origin().pos.z, t0 = pad.time, dive = 0.0f, yaw0 = YawOfQuat(pad.car.Origin().rot);
        while (pad.Speed() > 0.3f && pad.time - t0 < 15.0f) {
            // Hold the brake without letting the gearbox take it for "reverse".
            DriveInput in;
            in.backward  = 1.0f;
            in.handbrake = 0.0f;
            pad.Step(in);
            dive = std::min(dive, Degrees(pad.car.Telemetry().pitch));
            if (pad.car.Telemetry().speed < 0.5f) break;
        }
        n.brake100      = pad.car.Origin().pos.z - z0;
        n.brakeG        = (100.0f / 3.6f) * (100.0f / 3.6f) / (2.0f * std::max(n.brake100, 0.1f)) / 9.81f;
        n.pitchBrakeDeg = -dive;
        r.Info("brake: 100-0 km/h distance", n.brake100, "m");
        r.Info("brake: mean deceleration", n.brakeG, "g");
        r.Info("brake: dive", -dive, "deg");
        r.Max("brake: turned while stopping", std::abs(Degrees(AngleDiff(YawOfQuat(pad.car.Origin().rot), yaw0))), 4.0f, "deg");
    }
    {
        // Steady circle: a little more throttle every second until the car no longer holds it.
        Pad pad(spec);
        pad.Run(1.0f, {});
        float bestG = 0.0f, roll = 0.0f;
        for (float throttle = 0.15f; throttle <= 1.0f; throttle += 0.05f) {
            pad.Run(1.6f, Gas(throttle, 0.55f), [&] {
                const auto& t = pad.car.Telemetry();
                if (std::abs(t.sideSlip) < Radians(12.0f) && std::abs(t.lateralG) > bestG) {
                    bestG = std::abs(t.lateralG);
                    roll  = std::abs(Degrees(t.roll));
                }
            });
        }
        n.lateralG = bestG;
        n.rollDeg  = roll;
        r.Info("corner: best lateral grip", bestG, "g");
        r.Info("corner: body roll at that grip", roll, "deg");
    }
    return n;
}

void Figures(Simulation&, Report& r) {
    auto                 specs = VehicleLibrary::All();
    std::vector<Numbers> n(specs.size());
    for (size_t i = 0; i < specs.size(); ++i) {
        r.prefix = specs[i].name;
        n[i]     = Measure(specs[i], r);
    }
    r.prefix.clear();
    // The cars have to be different cars.
    const Numbers &hatch = n[0], &pickup = n[1], &sports = n[2], &suv = n[3], &truck = n[4];
    r.True("sports is the quickest to 100", sports.to100 < hatch.to100 && sports.to100 < pickup.to100 && sports.to100 < suv.to100);
    r.True("sports corners hardest", sports.lateralG > hatch.lateralG + 0.1f && hatch.lateralG > pickup.lateralG);
    r.True("pickup rolls more than the hatchback, sports least", pickup.rollDeg > hatch.rollDeg && hatch.rollDeg > sports.rollDeg);
    r.True("pickup needs more road to stop than the hatchback, sports least", pickup.brake100 > hatch.brake100 && hatch.brake100 > sports.brake100);
    r.True("sports has the highest top speed", sports.top > hatch.top && sports.top > pickup.top && sports.top > suv.top && sports.top > truck.top);
    r.True("the truck is the slowest to 100", truck.to100 > hatch.to100 && truck.to100 > pickup.to100 && truck.to100 > suv.to100);
    r.True("the truck needs the longest road to stop", truck.brake100 > pickup.brake100 && truck.brake100 > suv.brake100);
}

// How a car answers someone driving it with keys: every pedal and the wheel all the way or not at
// all. It must not come round on them (the angle between the nose and the way it is going, the
// side slip, stays small), must settle after a swerve, and must still slide when the handbrake asks.
void Handling(Simulation&, Report& r) {
    // The most side slip allowed, degrees: flat out in a corner, swerve, braking in a corner, pulling
    // away on full lock. (By name: a car with none fails, rather than reading past the table.)
    struct Limit {
        const char* name;
        float       slip[4];
    };
    const Limit kLimits[] = {{"hatchback", {12.0f, 12.0f, 14.0f, 14.0f}}, {"pickup", {14.0f, 14.0f, 16.0f, 16.0f}}, {"sports", {12.0f, 12.0f, 14.0f, 16.0f}},
                             {"suv", {14.0f, 14.0f, 16.0f, 16.0f}},       {"truck", {16.0f, 16.0f, 18.0f, 16.0f}},  {"sedan", {12.0f, 12.0f, 14.0f, 14.0f}},
                             {"coupe", {12.0f, 12.0f, 14.0f, 16.0f}},     {"suv_large", {14.0f, 14.0f, 16.0f, 16.0f}}, {"pickup_large", {14.0f, 14.0f, 16.0f, 16.0f}}};
    auto specs = VehicleLibrary::All();
    for (size_t i = 0; i < specs.size(); ++i) {
        const VehicleSpec& spec = specs[i];
        r.prefix = spec.name;
        const Limit* lim = nullptr;
        for (const Limit& l : kLimits) if (spec.name == l.name) lim = &l;
        if (!lim) {
            r.True("side slip limits for this car", false);
            continue;
        }
        // (What the car is let slide by, VehicleSpec::slideAllow, comes on top: that is asked for.)
        float kLimit[4];
        for (int k = 0; k < 4; ++k) kLimit[k] = lim->slip[k] + Degrees(spec.slideAllow);
        auto upTo = [](Pad& pad, float kmh) {
            pad.Run(1.0f, {});
            while (pad.Speed() < kmh / 3.6f && pad.time < 60.0f) pad.Step(Gas());
        };
        auto slip = [](Pad& pad) { return std::abs(Degrees(pad.car.Telemetry().sideSlip)); };
        {
            // Into a corner flat out: the wheel all the way over, the pedal down, 4 s.
            Pad pad(spec);
            upTo(pad, 80.0f);
            float worst = 0.0f, g = 0.0f;
            pad.Run(4.0f, Gas(1.0f, 1.0f), [&] { worst = std::max(worst, slip(pad)), g = std::max(g, std::abs(pad.car.Telemetry().lateralG)); });
            r.Max("corner flat out from 80 km/h: side slip, the most", worst, kLimit[0], "deg");
            r.Min("... and it does turn (lateral g, the most)", g, 0.55f * spec.axle[0].grip, "g");
            r.Min("... still moving at the end", pad.Speed() * 3.6f, 30.0f, "km/h");
        }
        {
            // A swerve at 100 km/h: left, right, straight; then it has to settle.
            Pad pad(spec);
            upTo(pad, 100.0f);
            float worst = 0.0f;
            pad.Run(0.5f, Gas(0.6f, 1.0f), [&] { worst = std::max(worst, slip(pad)); });
            pad.Run(0.5f, Gas(0.6f, -1.0f), [&] { worst = std::max(worst, slip(pad)); });
            pad.Run(1.5f, Gas(0.6f, 0.0f), [&] { worst = std::max(worst, slip(pad)); });
            r.Max("swerve at 100 km/h: side slip, the most", worst, kLimit[1], "deg");
            r.Max("... 1.5 s after it: side slip left", slip(pad), 3.0f, "deg");
            r.Max("... and turning rate left", std::abs(pad.car.Telemetry().yawRate), 0.15f, "rad/s");
        }
        {
            // Off the pedal and onto the brake in the middle of a corner.
            Pad pad(spec);
            upTo(pad, 90.0f);
            float worst = 0.0f;
            pad.Run(1.5f, Gas(0.7f, 0.6f), [&] { worst = std::max(worst, slip(pad)); });
            DriveInput in;
            in.backward = 1.0f, in.steer = 0.6f;
            pad.Run(1.5f, in, [&] {
                if (pad.Speed() > 8.0f) worst = std::max(worst, slip(pad));  // (slower, on full lock, a car's middle goes sideways by the turn itself: no slide)
            });
            r.Max("braking in a corner from 90 km/h: side slip, the most", worst, kLimit[2], "deg");
        }
        {
            // Pulling away with the wheel all the way over and the pedal down.
            Pad pad(spec);
            pad.Run(1.0f, {});
            float worst = 0.0f;
            pad.Run(4.0f, Gas(1.0f, 1.0f), [&] {
                if (pad.Speed() > 8.0f) worst = std::max(worst, slip(pad));  // (slower, on full lock, a car's middle goes sideways by the turn itself: no slide)
            });
            r.Max("pulling away on full lock: side slip, the most", worst, kLimit[3], "deg");
        }
        {
            // The handbrake still brings the tail round: that is asked for.
            Pad pad(spec);
            upTo(pad, 60.0f);
            float      most = 0.0f;
            DriveInput in;
            in.steer = 1.0f, in.handbrake = 1.0f;
            pad.Run(1.5f, in, [&] {
                if (pad.Speed() > 3.0f) most = std::max(most, slip(pad));
            });
            r.Min("handbrake turn at 60 km/h: the tail comes round (side slip, the most)", most, 18.0f, "deg");
        }
    }
    r.prefix.clear();
}

// What the magazine figures leave out: how the car answers the wheel, kerbs, a jump, a wet road,
// reversing. Numbers only, one line per car and test, to compare with what a real car does.
void Probe(Simulation&, Report& r) {
    auto hold = [](Pad& pad, float kmh, float steer = 0.0f) {
        DriveInput in;
        in.forward = pad.Speed() < kmh / 3.6f ? 0.6f : 0.0f;
        in.steer   = steer;
        return in;
    };
    auto upTo = [](Pad& pad, float kmh) {
        pad.Run(1.0f, {});
        while (pad.Speed() < kmh / 3.6f && pad.time < 60.0f) pad.Step(Gas());
    };
    auto box = [](Pad& pad, const glm::vec3& centre, const glm::vec3& half, const glm::quat& rot = kQuatIdentity) {
        ShapeDesc s;
        s.type = ShapeDesc::Box;
        s.half = half;
        pad.world.AddBody(s, {centre, rot}, 0.0f, Layer::Static, Layer::All, {}, 0.9f, 0.05f);
    };
    char line[260];
    for (const VehicleSpec& spec : VehicleLibrary::All()) {
        r.prefix = spec.name;
        // The wheel put over at once (a key), at two speeds.
        for (float kmh : {60.0f, 120.0f}) {
            Pad pad(spec);
            upTo(pad, kmh);
            std::vector<float> yaw;
            float              slipMax = 0.0f, gMax = 0.0f, rollMax = 0.0f;
            for (int k = 0; k < static_cast<int>(3.0f / kDt); ++k) {
                pad.Step(hold(pad, kmh, 1.0f));
                const auto& t = pad.car.Telemetry();
                yaw.push_back(t.yawRate);
                slipMax = std::max(slipMax, std::abs(Degrees(t.sideSlip)));
                gMax    = std::max(gMax, std::abs(t.lateralG));
                rollMax = std::max(rollMax, std::abs(Degrees(t.roll)));
            }
            float steady = 0.0f, peak = 0.0f, rise = -1.0f;
            int   tail = static_cast<int>(0.5f / kDt);
            for (size_t i = yaw.size() - tail; i < yaw.size(); ++i) steady += yaw[i] / tail;
            for (size_t i = 0; i < yaw.size(); ++i) {
                peak = std::max(peak, std::abs(yaw[i]));
                if (rise < 0.0f && std::abs(yaw[i]) >= 0.9f * std::abs(steady)) rise = i * kDt;
            }
            std::snprintf(line, sizeof(line), "step steer %3.0f km/h: yaw rate %.2f rad/s after %.2f s, overshoot %.0f%%, %.2f g, slip %.1f deg, roll %.1f deg, ends at %.0f km/h", kmh,
                          std::abs(steady), rise, (peak / std::max(std::abs(steady), 1e-3f) - 1.0f) * 100.0f, gMax, slipMax, rollMax, pad.Speed() * 3.6f);
            r.Summary(line);
        }
        {
            // Feet off at 100 km/h.
            Pad pad(spec);
            upTo(pad, 100.0f);
            float v0 = pad.Speed();
            pad.Run(3.0f, {});
            float v1 = pad.Speed();
            pad.Run(12.0f, {});
            std::snprintf(line, sizeof(line), "coasting from 100 km/h: %.3f g in the first 3 s, %.0f km/h after 15 s, gear %d", (v0 - v1) / 3.0f / 9.81f, pad.Speed() * 3.6f, pad.car.Telemetry().gear);
            r.Summary(line);
        }
        // A kerb square on, and one under the left wheels only.
        for (int side = 0; side < 2; ++side) {
            for (float h : {0.08f, 0.15f}) {
                Pad pad(spec);
                box(pad, {side ? 30.0f : 0.0f, h * 0.5f, 70.0f}, {30.0f, h * 0.5f, 30.0f});
                float before = 0.0f, after = 1e9f, pitch = 0.0f, roll = 0.0f, up = 0.0f, air = 0.0f, gUp = 0.0f, yaw0 = 0.0f;
                pad.Run(1.0f, {});
                while (pad.time < 30.0f && pad.car.Origin().pos.z < 52.0f) {
                    pad.Step(hold(pad, 30.0f));
                    const auto& t = pad.car.Telemetry();
                    float       nose = pad.car.Origin().pos.z + spec.axle[0].z;
                    if (nose < 39.5f && after > 1e8f) before = pad.Speed(), yaw0 = YawOfQuat(pad.car.Origin().rot);
                    else {
                        after = std::min(after, pad.Speed());
                        pitch = std::max(pitch, std::abs(Degrees(t.pitch)));
                        roll  = std::max(roll, std::abs(Degrees(t.roll)));
                        up    = std::max(up, pad.car.Velocity().y);
                        gUp   = std::max(gUp, t.accel.y / 9.81f);
                        if (t.wheelsOnGround == 0) air += kDt;
                    }
                }
                std::snprintf(line, sizeof(line), "kerb %2.0f cm %s at 30 km/h: %.0f -> %.0f km/h, pitch %.1f deg, roll %.1f deg, thrown up %.2f m/s (%.1f g), in the air %.2f s, turned %.1f deg",
                              h * 100.0f, side ? "left wheels" : "square", before * 3.6f, after * 3.6f, pitch, roll, up, gUp, air,
                              std::abs(Degrees(AngleDiff(YawOfQuat(pad.car.Origin().rot), yaw0))));
                r.Summary(line);
            }
        }
        {
            // Off a ramp at 80 km/h: 12 degrees, 1 m high.
            Pad         pad(spec);
            const float ang = Radians(12.0f), len = 1.0f / std::sin(ang);
            glm::quat   rot = glm::angleAxis(-ang, glm::vec3(1, 0, 0));
            box(pad, glm::vec3(0.0f, 0.0f, 120.0f) + rot * glm::vec3(0.0f, -0.25f, len * 0.5f), {4.0f, 0.25f, len * 0.5f}, rot);
            float air = 0.0f, airNow = 0.0f, pitchAir = 0.0f, pitchLand = 0.0f, high = 0.0f, land = -1.0f, lastMove = 0.0f, rollMax = 0.0f, vAfter = 0.0f, gLand = 0.0f;
            int   hops = 0;
            bool  flying = false;
            pad.Run(1.0f, {});
            while (pad.time < 40.0f && pad.car.Origin().pos.z < 119.0f) pad.Step(hold(pad, 80.0f));
            float v0 = pad.Speed(), yaw0 = YawOfQuat(pad.car.Origin().rot);
            pad.Run(8.0f, {}, [&] {
                const auto& t = pad.car.Telemetry();
                bool        off = t.wheelsOnGround == 0;
                high    = std::max(high, pad.car.Origin().pos.y);
                rollMax = std::max(rollMax, std::abs(Degrees(t.roll)));
                if (off) {
                    airNow += kDt;
                    air = std::max(air, airNow);
                    pitchAir = Degrees(t.pitch);
                    if (!flying && land >= 0.0f && airNow > 0.05f) ++hops, flying = true;
                    if (land < 0.0f) flying = true;
                } else {
                    if (flying && airNow > 0.15f && land < 0.0f) land = pad.time, pitchLand = pitchAir, vAfter = pad.Speed();
                    if (land >= 0.0f) gLand = std::max(gLand, t.accel.y / 9.81f);
                    flying = false;
                    airNow = 0.0f;
                }
                if (land >= 0.0f && std::abs(pad.car.Velocity().y) > 0.08f) lastMove = pad.time;
            });
            std::snprintf(line, sizeof(line), "ramp 12 deg 1 m at %.0f km/h: %.2f s in the air, %.2f m high, nose %.1f deg at landing, %.1f g, hops %d, settles in %.2f s, roll %.1f deg, turned %.1f deg, upside down %d",
                          v0 * 3.6f, air, high, pitchLand, gLand, hops, land >= 0.0f ? lastMove - land : -1.0f, rollMax, std::abs(Degrees(AngleDiff(YawOfQuat(pad.car.Origin().rot), yaw0))),
                          pad.car.Telemetry().upsideDown ? 1 : 0);
            r.Summary(line);
        }
        {
            // Full lock at walking pace: the circle it turns in.
            Pad pad(spec);
            pad.Run(1.0f, {});
            float radius = 0.0f;
            int   n = 0;
            for (int k = 0; k < static_cast<int>(15.0f / kDt); ++k) {
                pad.Step(hold(pad, 10.0f, 1.0f));
                float y = std::abs(pad.car.Telemetry().yawRate);
                if (k * kDt > 12.0f && y > 0.02f) radius += pad.Speed() / y, ++n;
            }
            radius /= std::max(n, 1);
            // Reverse.
            Pad   back(spec);
            float vBack = 0.0f, t10 = -1.0f;
            back.Run(1.0f, {});
            float t0 = back.time;
            back.Run(10.0f, Brake(), [&] {
                vBack = std::max(vBack, -back.car.Telemetry().speed);
                if (t10 < 0.0f && vBack > 20.0f / 3.6f) t10 = back.time - t0;
            });
            std::snprintf(line, sizeof(line), "turning circle %.1f m between kerbs; reverse: 20 km/h in %.1f s, %.0f km/h the most", 2.0f * (radius + spec.axle[0].halfTrack), t10, vBack * 3.6f);
            r.Summary(line);
        }
        {
            // A wet road.
            Pad pad(spec, 0.5f);
            upTo(pad, 100.0f);
            float z0 = pad.car.Origin().pos.z, t0 = pad.time, yaw0 = YawOfQuat(pad.car.Origin().rot);
            while (pad.time - t0 < 20.0f && pad.car.Telemetry().speed > 0.5f) pad.Step(Brake());
            float stop = pad.car.Origin().pos.z - z0, turned = std::abs(Degrees(AngleDiff(YawOfQuat(pad.car.Origin().rot), yaw0)));
            Pad   wet(spec, 0.5f);
            upTo(wet, 80.0f);
            float slip = 0.0f, g = 0.0f;
            wet.Run(4.0f, Gas(1.0f, 1.0f), [&] { slip = std::max(slip, std::abs(Degrees(wet.car.Telemetry().sideSlip))), g = std::max(g, std::abs(wet.car.Telemetry().lateralG)); });
            std::snprintf(line, sizeof(line), "wet (grip 0.56): stops from 100 km/h in %.1f m turning %.1f deg; corner flat out %.2f g, slip %.1f deg", stop, turned, g, slip);
            r.Summary(line);
        }
        {
            // Foot off in the middle of a corner, and the same corner with no helpers at all.
            Pad pad(spec);
            upTo(pad, 90.0f);
            pad.Run(2.0f, Gas(0.6f, 0.5f));
            float slip = 0.0f;
            DriveInput in;
            in.steer = 0.5f;
            pad.Run(2.5f, in, [&] { slip = std::max(slip, std::abs(Degrees(pad.car.Telemetry().sideSlip))); });
            VehicleSpec raw = spec;
            raw.stability = 0.0f, raw.tractionControl = false, raw.abs = false;
            Pad   bare(raw);
            upTo(bare, 80.0f);
            float bareSlip = 0.0f;
            bare.Run(4.0f, Gas(1.0f, 1.0f), [&] { bareSlip = std::max(bareSlip, std::abs(Degrees(bare.car.Telemetry().sideSlip))); });
            Pad   stop(raw);
            upTo(stop, 100.0f);
            float z0 = stop.car.Origin().pos.z, t0 = stop.time;
            while (stop.time - t0 < 20.0f && stop.car.Telemetry().speed > 0.5f) stop.Step(Brake());
            std::snprintf(line, sizeof(line), "lift off in a corner at 90 km/h: slip %.1f deg; no helpers: corner flat out slip %.1f deg, stops from 100 in %.1f m", slip, bareSlip, stop.car.Origin().pos.z - z0);
            r.Summary(line);
        }
    }
    r.prefix.clear();
}

// Sliding on purpose: the wheel over and the pedal down. A rear-drive car should bring its tail out
// and hold it there, not stay on rails and not spin; with the wheel straight and the pedal eased it
// should come back into line.
struct Slide {
    float most = 0, held = 0, speedEnd = 0, left = 0, yawLeft = 0, flick = 0;
    bool  spun = false;
};
Slide MeasureSlide(const VehicleSpec& spec) {
    Slide s;
    auto  slip = [](Pad& pad) { return std::abs(Degrees(pad.car.Telemetry().sideSlip)); };
    {
        Pad pad(spec);
        pad.Run(1.0f, {});
        while (pad.Speed() < 50.0f / 3.6f && pad.time < 60.0f) pad.Step(Gas());
        float t0 = pad.time, sum = 0.0f;
        int   n = 0;
        pad.Run(5.0f, Gas(1.0f, 1.0f), [&] {
            float b = slip(pad);
            s.most = std::max(s.most, b);
            if (pad.time - t0 > 3.0f) sum += b, ++n;
            if (b > 60.0f || pad.car.Telemetry().speed < -1.0f) s.spun = true;
        });
        s.held     = sum / std::max(n, 1);
        s.speedEnd = pad.Speed() * 3.6f;
        pad.Run(2.5f, Gas(0.3f, 0.0f));
        s.left    = slip(pad);
        s.yawLeft = std::abs(pad.car.Telemetry().yawRate);
    }
    {
        // Thrown in: off the pedal and full lock at 80 km/h, then the pedal down.
        Pad pad(spec);
        pad.Run(1.0f, {});
        while (pad.Speed() < 80.0f / 3.6f && pad.time < 60.0f) pad.Step(Gas());
        pad.Run(0.6f, Gas(0.0f, 1.0f));
        pad.Run(3.0f, Gas(1.0f, 1.0f), [&] {
            s.flick = std::max(s.flick, slip(pad));
            if (slip(pad) > 60.0f || pad.car.Telemetry().speed < -1.0f) s.spun = true;
        });
    }
    return s;
}

void Drift(Simulation&, Report& r) {
    char line[220];
    for (const VehicleSpec& spec : VehicleLibrary::All()) {
        r.prefix = spec.name;
        Slide s  = MeasureSlide(spec);
        std::snprintf(line, sizeof(line), "pedal down on full lock from 50 km/h: slip %.1f deg the most, %.1f held, %.0f km/h at the end; let go: %.1f deg, %.2f rad/s left; thrown in at 80: %.1f deg; spun %d",
                      s.most, s.held, s.speedEnd, s.left, s.yawLeft, s.flick, s.spun ? 1 : 0);
        r.Summary(line);
        const float allow = Degrees(spec.slideAllow);
        r.True("never comes round", !s.spun);
        r.Max("tail out, the most (pedal down on full lock)", s.most, allow + 10.0f, "deg");
        r.Max("tail out, the most (thrown in at 80 km/h)", s.flick, allow + 9.0f, "deg");
        if (allow >= 12.0f) {
            // A car that is let slide does slide, and holds it.
            r.Min("tail out, the most", s.most, 0.9f * allow, "deg");
            r.Min("tail out, held over the last 2 s", s.held, 0.6f * allow, "deg");
            r.Min("still going while it slides", s.speedEnd, 35.0f, "km/h");
        }
        r.Max("wheel straight, 2.5 s on: side slip left", s.left, 2.0f, "deg");
        r.Max("... and turning rate left", s.yawLeft, 0.10f, "rad/s");
    }
    r.prefix.clear();
}

// ---- crashes ------------------------------------------------------------------------------------

// A pad with real cars (model, sheet metal, hinges) and whatever they are to hit.
struct CrashPad {
    PhysicsWorld                      world;
    std::vector<std::unique_ptr<Car>> cars;
    double                            time = 0.0;

    CrashPad() {
        ShapeDesc s;
        s.type = ShapeDesc::Box;
        s.half = {30.0f, 0.5f, 30.0f};
        for (int ix = -2; ix <= 2; ++ix) {
            for (int iz = -3; iz <= 8; ++iz) world.AddBody(s, {{ix * 60.0f, -0.5f, iz * 60.0f}, kQuatIdentity}, 0.0f, Layer::Static, Layer::All, {}, 0.9f, 0.05f);
        }
        world.SetPreTick([this](float dt) {
            for (auto& c : cars) c->PreTick(dt);
        });
    }
    Car* Add(const CarDef& def, const glm::vec3& at, float yaw = 0.0f) {
        auto model = LoadVehicleModel(def.model);
        if (!model) return nullptr;
        cars.push_back(std::make_unique<Car>());
        Car* c = cars.back().get();
        c->Init(world, def, model, {at + kUp * 0.02f, YawQuat(yaw)}, static_cast<int>(cars.size()) - 1);
        c->vehicle.SetEngine(true);
        c->vehicle.SetParked(false);
        return c;
    }
    int Wall(const glm::vec3& centre, const glm::vec3& half) {
        ShapeDesc s;
        s.type = ShapeDesc::Box;
        s.half = half;
        return world.AddBody(s, {centre, kQuatIdentity}, 0.0f, Layer::Static, Layer::All, {}, 0.7f, 0.02f);
    }
    void Step() {
        for (auto& c : cars) c->Update(kDt, time);
        world.Step(kDt);
        std::vector<Car*> list;
        for (auto& c : cars) list.push_back(c.get());
        DispatchCarImpacts(world, list.data(), static_cast<int>(list.size()), time);
        time += kDt;
    }
    void Run(float seconds, const std::function<void()>& each = {}) {
        int n = static_cast<int>(std::lround(seconds / kDt));
        for (int i = 0; i < n; ++i) {
            Step();
            if (each) each();
        }
    }
    // Puts the car in motion as if it had been driving at that speed (wheels turning too).
    void Launch(Car& c, float speed) {
        glm::vec3 dir = c.vehicle.Origin().rot * kFwd;
        world.SetVelocity(c.vehicle.Body(), dir * speed, glm::vec3(0.0f));
        for (int i = 0; i < 4; ++i) c.vehicle.Wheel(i).omega = speed / c.def.spec.axle[i / 2].radius;
    }
};

// The furthest any vertex built inside [z0, z1] (car space) is from where it was built.
float DentBetween(const Car& c, float z0, float z1) {
    float worst = 0.0f;
    for (size_t pi = 0; pi < c.model->parts.size(); ++pi) {
        const CarPart& mp = c.model->parts[pi];
        if (mp.kind == PartKind::Wheel || mp.kind == PartKind::SteeringWheel) continue;
        for (size_t mi = 0; mi < mp.meshes.size(); ++mi) {
            const auto& live = c.body.Parts()[pi].meshes[mi].positions;
            for (size_t v = 0; v < live.size(); ++v) {
                const glm::vec3& rest = mp.meshes[mi].vertices[v].pos;
                if (rest.z >= z0 && rest.z <= z1) worst = std::max(worst, glm::distance(rest, live[v]));
            }
        }
    }
    return worst;
}

bool FiniteCar(const Car& c) {
    Xform o = c.vehicle.Origin();
    if (!std::isfinite(o.pos.x + o.pos.y + o.pos.z + o.rot.w)) return false;
    for (const auto& p : c.body.Parts()) {
        for (const auto& m : p.meshes) {
            for (const auto& v : m.positions) {
                if (!std::isfinite(v.x + v.y + v.z)) return false;
            }
        }
    }
    return true;
}

// Head-on into a wall that does not move, at four speeds.
void CrashWall(Simulation&, Report& r) {
    for (const CarDef& def : CarLibrary::All()) {
        r.prefix = def.model;
        float depth[4] = {0, 0, 0, 0}, cabin[4] = {0, 0, 0, 0}, shrink[4] = {0, 0, 0, 0};
        const float kmh[4] = {12.0f, 40.0f, 70.0f, 110.0f};
        bool        loaded = true;
        for (int k = 0; k < 4; ++k) {
            CrashPad pad;
            Car*     car = pad.Add(def, {0.0f, 0.0f, 0.0f});
            if (!car) {
                loaded = false;
                break;
            }
            float front = car->model->boundsMax.z;
            pad.Wall({0.0f, 1.5f, front + 6.0f + 1.0f}, {8.0f, 1.5f, 1.0f});
            pad.Run(0.6f);
            pad.Launch(*car, kmh[k] / 3.6f);
            float maxZ = -1e9f, rebound = 0.0f, roll = 0.0f, lift = 0.0f;
            pad.Run(3.5f, [&] {
                maxZ    = std::max(maxZ, car->vehicle.Origin().pos.z);
                rebound = std::min(rebound, car->vehicle.Telemetry().speed);
                roll    = std::max(roll, std::abs(Degrees(car->vehicle.Telemetry().roll)));
                lift    = std::max(lift, car->vehicle.BodyPose().pos.y - def.spec.comHeight);
            });
            r.Max("square hit: the car does not roll over", roll, 20.0f, "deg");
            r.Max("square hit: the car is not thrown upwards", lift, 0.6f, "m");
            const auto& seats = car->model->seats;
            float       zc0 = 1e9f, zc1 = -1e9f;
            for (const auto& s : seats) zc0 = std::min(zc0, s.hip.z - 0.3f), zc1 = std::max(zc1, s.hip.z + 0.45f);
            depth[k]  = car->body.MaxDent();
            cabin[k]  = DentBetween(*car, zc0, zc1);
            shrink[k] = car->body.Shrink().z;
            char line[200];
            std::snprintf(line, sizeof(line), "%3.0f km/h: dent %.3f m, car %.3f m shorter, cabin %.3f m, engine %.2f, bounce %.1f m/s", kmh[k], depth[k], shrink[k], cabin[k],
                          car->vehicle.EngineHealth(), -rebound);
            r.Summary(line);
            r.True("finite after the crash", FiniteCar(*car));
            // (at 30 m/s the body is a few centimetres into the wall for a substep before it is pushed out)
            r.Max("nose stays this side of the wall", maxZ + front - std::max(shrink[k], depth[k]), front + 6.0f + 0.08f + 0.008f * kmh[k] / 3.6f, "m");
            r.Max("bounce back", -rebound, 0.25f * kmh[k] / 3.6f + 0.6f, "m/s");
            if (k == 3) {
                int hood = car->model->FindPart(PartKind::Hood, 0);
                if (hood >= 0 && !def.spec.engineRear) r.True("110 km/h: bonnet latch failed or bonnet gone", car->body.Parts()[static_cast<size_t>(hood)].latch != LatchState::Latched);
                if (!def.spec.engineRear) r.Max("110 km/h: engine health", car->vehicle.EngineHealth(), 0.35f);
            }
        }
        if (!loaded) {
            r.True("model loaded", false);
            continue;
        }
        r.Max("12 km/h: parking bump leaves no real dent", depth[0], 0.04f, "m");
        r.Min("40 km/h: visible dent", depth[1], 0.10f, "m");
        r.True("harder hit, deeper dent", depth[1] > depth[0] && depth[2] > depth[1] + 0.03f && depth[3] >= depth[2]);
        r.Min("110 km/h: the car is shorter", shrink[3], 0.3f * def.spec.crush.maxDepth, "m");
        r.Max("110 km/h: dent stays within the limit", depth[3], def.spec.crush.maxDepth + 0.01f, "m");
        r.Max("110 km/h: passenger cell holds", cabin[3], 0.5f * depth[3], "m");
    }
    r.prefix.clear();
}

// One car into the side of another that is standing still.
void CrashSide(Simulation&, Report& r) {
    auto defs = CarLibrary::All();
    // (who drives, who is hit)
    const int pairs[3][2] = {{0, 0}, {3, 0}, {2, 1}};  // hatchback into hatchback, SUV into hatchback, sports into pickup
    for (const auto& pr : pairs) {
        const CarDef &a = defs[static_cast<size_t>(pr[0])], &b = defs[static_cast<size_t>(pr[1])];
        r.prefix = a.model + " into " + b.model;
        CrashPad pad;
        Car*     target = pad.Add(b, {0.0f, 0.0f, 0.0f}, Radians(90.0f));  // side on
        Car*     bullet = pad.Add(a, {0.0f, 0.0f, -9.0f});
        if (!target || !bullet) {
            r.True("models loaded", false);
            continue;
        }
        target->vehicle.SetParked(true);
        pad.Run(0.6f);
        const float v0 = 55.0f / 3.6f;
        pad.Launch(*bullet, v0);
        pad.Run(0.45f);  // through the hit, before the tyres take the speed away again
        float after = 0.0f;
        {
            glm::vec3 va = bullet->vehicle.Velocity(), vb = target->vehicle.Velocity();
            float     ma = a.spec.mass, mb = b.spec.mass;
            after = (ma * va.z + mb * vb.z) / (ma * v0);
        }
        pad.Run(2.0f);
        int   doors = 0, panes = 0;
        float doorDamage = 0.0f;
        for (size_t pi = 0; pi < target->model->parts.size(); ++pi) {
            const LivePart& lp = target->body.Parts()[pi];
            panes += lp.brokenPanes;
            if (target->model->parts[pi].kind == PartKind::Door) {
                doorDamage = std::max(doorDamage, lp.damage);
                doors += lp.jammed || lp.latch != LatchState::Latched ? 1 : 0;
            }
        }
        char line[200];
        std::snprintf(line, sizeof(line), "momentum kept %.2f, struck car dent %.3f m (door %.3f), striking car dent %.3f m, doors hurt %d, panes broken %d", after,
                      target->body.MaxDent(), doorDamage, bullet->body.MaxDent(), doors, panes);
        r.Summary(line);
        r.True("finite", FiniteCar(*target) && FiniteCar(*bullet));
        r.Min("struck car is dented", target->body.MaxDent(), 0.025f, "m");
        r.Min("striking car is dented", bullet->body.MaxDent(), 0.03f, "m");
        r.Min("a door took the hit", doorDamage, 0.04f, "m");
        // The lighter car of the two comes off worse.
        if (a.spec.mass > b.spec.mass * 1.2f) r.True("the lighter (struck) car is dented more", target->body.MaxDent() > bullet->body.MaxDent());
        if (b.spec.mass > a.spec.mass * 1.2f) r.True("the lighter (striking) car is dented more", bullet->body.MaxDent() > target->body.MaxDent());
        r.Min("the struck car was shoved sideways", std::abs(target->vehicle.Origin().pos.z), 0.4f, "m");
        r.Near("momentum along the hit just after it", after, 0.9f, 0.25f);
        if (pr[0] == 3) r.Min("a tall nose into a side window: glass broke", static_cast<float>(panes), 1.0f);
        else r.Info("panes broken", static_cast<float>(panes));
    }
    r.prefix.clear();
}

// The hits that happen most while driving: along a wall at an angle, into the back of a car, nose
// to nose half a car apart.
void CrashGlance(Simulation&, Report& r) {
    auto defs = CarLibrary::All();
    char line[260];
    for (size_t di : {size_t(0), size_t(2), size_t(3)}) {
        const CarDef& def = defs[di];
        r.prefix = def.model;
        for (float deg : {10.0f, 25.0f, 45.0f}) {
            for (float kmh : {30.0f, 80.0f}) {
                CrashPad pad;
                Car*     car = pad.Add(def, {0.0f, 0.0f, 0.0f});
                if (!car) continue;
                const float     a = Radians(deg), front = car->model->boundsMax.z;
                const glm::vec3 along{std::sin(a), 0.0f, std::cos(a)}, out{-std::cos(a), 0.0f, std::sin(a)};
                ShapeDesc       s;
                s.type = ShapeDesc::Box;
                s.half = {40.0f, 1.5f, 1.0f};
                glm::quat rot = glm::quat_cast(glm::mat3(along, kUp, glm::cross(along, kUp)));
                pad.world.AddBody(s, {glm::vec3(0.0f, 1.5f, front + 5.0f) + out * 1.0f + along * 30.0f, rot}, 0.0f, Layer::Static, Layer::All, {}, 0.7f, 0.02f);
                pad.Run(0.6f);
                const float v0 = kmh / 3.6f;
                pad.Launch(*car, v0);
                float yawMost = 0.0f, roll = 0.0f, lift = 0.0f, away = 0.0f, slowest = 1e9f;
                // The driver does what one does: off the wall with the wheel, half pedal.
                DriveInput in;
                in.steer = 1.0f, in.forward = 0.5f;
                car->vehicle.SetInput(in);
                pad.Run(2.0f, [&] {
                    yawMost = std::max(yawMost, std::abs(car->vehicle.Telemetry().yawRate));
                    roll    = std::max(roll, std::abs(Degrees(car->vehicle.Telemetry().roll)));
                    lift    = std::max(lift, car->vehicle.BodyPose().pos.y - def.spec.comHeight);
                    slowest = std::min(slowest, glm::length(car->vehicle.Velocity()));
                });
                glm::vec3 v = car->vehicle.Velocity(), nose = car->vehicle.Origin().rot * kFwd;
                away = Degrees(std::atan2(-glm::dot(nose, out), glm::dot(nose, along)));  // + : pointing away from the wall
                std::snprintf(line, sizeof(line), "wall at %2.0f deg, %2.0f km/h, steering off it: slowest %.0f km/h, after 2 s %.0f km/h along the wall, nose %.0f deg off it, turned %.1f rad/s the most, roll %.0f deg, lift %.2f m, dent %.2f m",
                              deg, kmh, slowest * 3.6f, glm::dot(v, along) * 3.6f, away, yawMost, roll, lift, car->body.MaxDent());
                r.Summary(line);
                // A scrape is not a stop: what is left of the speed, at the least.
                std::snprintf(line, sizeof(line), "wall at %.0f deg, %.0f km/h: speed kept, the least", deg, kmh);
                r.Min(line, slowest / v0, deg < 15.0f ? 0.80f : deg < 30.0f ? 0.70f : 0.45f);
                std::snprintf(line, sizeof(line), "wall at %.0f deg, %.0f km/h: gets off the wall (nose)", deg, kmh);
                r.Min(line, away, 20.0f, "deg");
                std::snprintf(line, sizeof(line), "wall at %.0f deg, %.0f km/h: roll", deg, kmh);
                r.Max(line, roll, 15.0f, "deg");
                std::snprintf(line, sizeof(line), "wall at %.0f deg, %.0f km/h: lift", deg, kmh);
                r.Max(line, lift, 0.3f, "m");
            }
        }
        {
            // Into the back of the same car standing still, out of gear, at 60 km/h.
            CrashPad pad;
            Car*     front = pad.Add(def, {0.0f, 0.0f, 12.0f});
            Car*     back  = pad.Add(def, {0.0f, 0.0f, 0.0f});
            if (front && back) {
                pad.Run(0.6f);
                const float v0 = 60.0f / 3.6f;
                pad.Launch(*back, v0);
                float t = 0.0f, vf = 0.0f, vb = 0.0f;
                pad.Run(1.6f, [&] {
                    t += kDt;
                    if (front->vehicle.Velocity().z > vf) vf = front->vehicle.Velocity().z, vb = back->vehicle.Velocity().z;
                });
                std::snprintf(line, sizeof(line), "into the back of one standing still at 60 km/h: struck car leaves at %.0f km/h, striking at %.0f km/h, momentum kept %.2f, dents %.2f / %.2f m",
                              vf * 3.6f, vb * 3.6f, (vf + vb) / v0, front->body.MaxDent(), back->body.MaxDent());
                r.Summary(line);
                r.Near("into the back: momentum kept", (vf + vb) / v0, 0.95f, 0.12f);
                r.Min("into the back: the struck car is sent off", vf / v0, 0.35f);
                r.Min("into the back: both are dented", std::min(front->body.MaxDent(), back->body.MaxDent()), 0.04f, "m");
            }
        }
        {
            // Nose to nose at 50 km/h each, half a car apart sideways.
            CrashPad pad;
            Car*     a = pad.Add(def, {0.0f, 0.0f, 0.0f});
            Car*     b = pad.Add(def, {def.spec.size.x * 0.5f, 0.0f, 24.0f}, Radians(180.0f));
            if (a && b) {
                pad.Run(0.6f);
                pad.Launch(*a, 50.0f / 3.6f);
                pad.Launch(*b, 50.0f / 3.6f);
                float yaw = 0.0f, roll = 0.0f, lift = 0.0f;
                pad.Run(3.0f, [&] {
                    yaw  = std::max(yaw, std::abs(a->vehicle.Telemetry().yawRate));
                    roll = std::max(roll, std::abs(Degrees(a->vehicle.Telemetry().roll)));
                    lift = std::max(lift, a->vehicle.BodyPose().pos.y - def.spec.comHeight);
                });
                std::snprintf(line, sizeof(line), "nose to nose, half apart, 50 km/h each: spins at %.1f rad/s the most, roll %.0f deg, lift %.2f m, ends %.1f m from the hit turned %.0f deg, dent %.2f m, finite %d",
                              yaw, roll, lift, glm::length(Flatten(a->vehicle.Origin().pos) - glm::vec3(0.0f, 0.0f, 12.0f)), std::abs(Degrees(YawOfQuat(a->vehicle.Origin().rot))), a->body.MaxDent(),
                              FiniteCar(*a) && FiniteCar(*b) ? 1 : 0);
                r.Summary(line);
                r.True("nose to nose: finite", FiniteCar(*a) && FiniteCar(*b));
                r.Min("nose to nose, half apart: it spins the car", yaw, 0.6f, "rad/s");
                r.Max("nose to nose: roll", roll, 20.0f, "deg");
                r.Max("nose to nose: lift", lift, 0.4f, "m");
            }
        }
    }
    r.prefix.clear();
}

// Dropped on its roof.
void CrashRoof(Simulation&, Report& r) {
    for (const CarDef& def : CarLibrary::All()) {
        r.prefix = def.model;
        CrashPad pad;
        Car*     car = pad.Add(def, {0.0f, 0.0f, 0.0f});
        if (!car) {
            r.True("model loaded", false);
            continue;
        }
        float height = car->model->boundsMax.y;
        car->vehicle.Teleport({{0.0f, height + 2.6f, 0.0f}, glm::angleAxis(kPi, kFwd)});
        pad.Run(3.5f);
        float roof = 0.0f;
        int   panes = 0;
        for (const auto& lp : car->body.Parts()) panes += lp.brokenPanes;
        const auto& seats = car->model->seats;
        float       zc0 = 1e9f, zc1 = -1e9f;
        for (const auto& s : seats) zc0 = std::min(zc0, s.hip.z - 0.3f), zc1 = std::max(zc1, s.hip.z + 0.45f);
        roof = DentBetween(*car, zc0, zc1);
        // A vehicle whose load stands taller than its cab lands on the load.
        float cabTop = 0.0f;
        for (const auto& s : seats) cabTop = std::max(cabTop, s.hip.y + 1.25f);
        if (car->model->boundsMax.y > cabTop) roof = car->body.MaxDent();
        r.True("finite", FiniteCar(*car));
        r.True("ends up on its roof or back on its wheels, at rest", glm::length(car->vehicle.Velocity()) < 0.5f);
        r.Min("the roof gave", roof, 0.02f, "m");
        r.Max("but the cell kept its shape", roof, def.spec.crush.maxDepth * def.spec.crush.cabinSide + 0.02f, "m");
        r.Info("panes broken", static_cast<float>(panes));
        r.Min("above the ground", car->vehicle.BodyPose().pos.y, 0.15f, "m");
    }
    r.prefix.clear();
}

// Loose latches: a door left ajar swings with the car, and shuts when the car pulls away.
void Hinges(Simulation&, Report& r) {
    for (const CarDef& def : CarLibrary::All()) {
        r.prefix = def.model;
        CrashPad pad;
        Car*     car = pad.Add(def, {0.0f, 0.0f, 0.0f});
        if (!car) {
            r.True("model loaded", false);
            continue;
        }
        pad.Run(0.5f);
        int door = car->DoorPart(0);
        r.True("has a driver's door", door >= 0);
        if (door < 0) continue;
        const CarPart& mp = car->model->parts[static_cast<size_t>(door)];
        LivePart&      lp = car->body.Parts()[static_cast<size_t>(door)];
        // A hand opens it fully and lets go: it must stay open on level ground.
        car->body.Drive(door, mp.openAngle, 2.5f);
        pad.Run(1.2f);
        r.Near("opened by hand: angle", Degrees(lp.angle), Degrees(mp.openAngle), 1.0f, "deg");
        glm::vec3 handle = car->vehicle.ToCar(car->HandleWorld(0));
        r.Min("the handle swung away from the car", std::abs(handle.x) - std::abs(car->model->doors[0].handleOut.x), 0.25f, "m");
        car->body.Release(door);
        pad.Run(1.0f);
        r.Min("left open, standing still: stays open", Degrees(lp.angle), Degrees(mp.openAngle) - 12.0f, "deg");
        // Drive off: the door swings back and slams.
        DriveInput gas;
        gas.forward = 1.0f;
        car->vehicle.SetInput(gas);
        float least = lp.angle;
        pad.Run(4.0f, [&] { least = std::min(least, lp.angle); });
        r.True("pulling away shuts it", lp.latch == LatchState::Latched);
        // Closed by hand from open.
        car->vehicle.SetInput({});
        car->body.Drive(door, mp.openAngle * 0.6f, 2.5f);
        pad.Run(0.8f);
        car->body.Drive(door, 0.0f, 3.0f);
        pad.Run(0.8f);
        car->body.Release(door);
        r.True("closed by hand: latched", lp.latch == LatchState::Latched && lp.angle == 0.0f);
    }
    r.prefix.clear();
}

// ---- in the level, with people -------------------------------------------------------------------

Car* CarAt(Simulation& sim, const std::string& marker) {
    const auto* m = sim.GetLevel().FindMarker(marker);
    if (!m) return nullptr;
    Car*  best = nullptr;
    float d    = 6.0f;
    for (auto& c : sim.Cars()) {
        float dist = glm::distance(Flatten(c->vehicle.Origin().pos), Flatten(m->pos));
        if (dist < d) d = dist, best = c.get();
    }
    return best;
}

PlayerControls Pedals(float forward, float steer = 0.0f, bool handbrake = false) {
    PlayerControls c;
    c.throttle  = std::max(forward, 0.0f);
    c.brake     = std::max(-forward, 0.0f);
    c.steer     = steer;
    c.handbrake = handbrake;
    return c;
}

bool FinitePose(const Character& c) {
    for (const auto& g : c.Globals()) {
        if (!std::isfinite(g.pos.x + g.pos.y + g.pos.z + g.rot.w + g.rot.x + g.rot.y + g.rot.z)) return false;
    }
    Xform w = c.World();
    return std::isfinite(w.pos.x + w.pos.y + w.pos.z + w.rot.w);
}

// Walk up, open the door, get in, shut it, drive, stop, get out, shut it.
void EnterDriveExit(Simulation& sim, Report& r) {
    for (const char* name : kCarNames) {
        sim.Reset();
        r.prefix = name;
        Car* car = CarAt(sim, std::string("car_") + name);
        r.True("car is in the car park", car != nullptr);
        if (!car) continue;
        Character& p = sim.Player();
        // Start a few metres off, on the driver's side and behind the door.
        glm::vec3 start = car->vehicle.ToWorld({car->model->wheelCentre[0].x + 1.3f, 0.0f, -2.5f});
        sim.TeleportPlayer({start.x, 0.0f, start.z}, 0.0f);
        Run(sim, 0.4f, nullptr);
        int   door = car->DoorPart(0);
        Stat  hand, speed, poseSpeed;
        bool  finite = true, opened = false;
        float tSeated = -1.0f;
        int   i = 0;
        float footOff[2] = {0.0f, 0.0f};  // getting in: the furthest each foot got from where it stood, before the body is in
        Run(sim, 12.0f, [&](float t) {
            PlayerControls c;
            c.vehicle = t < kDt * 0.5f;
            return c;
        }, nullptr, [&](float t) {
            if (tSeated >= 0.0f) return;
            finite = finite && FinitePose(p);
            if (p.Metrics().carHandError > 0.0f) hand.Add(p.Metrics().carHandError);
            if (door >= 0 && car->body.Parts()[static_cast<size_t>(door)].angle > 0.6f) opened = true;
            if (p.VehiclePhase() == CarPhase::Seated) tSeated = t;
            // (Until the hips are in through the door, past the line of its handle: then the other leg
            // goes in after them.)
            const float hipsOut = std::abs(car->vehicle.ToCar(p.BoneWorld(p.Skel().Map().hips).pos).x) - std::abs(car->model->doors[0].handleOut.x);
            if (p.VehiclePhase() == CarPhase::GetIn && p.CarStepIn() > 0.05f && p.CarStepIn() < 0.60f && hipsOut > 0.0f) {
                for (int f = 0; f < 2; ++f) {
                    footOff[f] = std::max(footOff[f], glm::distance(p.BoneWorld(p.Skel().Map().foot[f]).pos, car->vehicle.ToWorld(p.CarStepFoot(f))));
                }
            }
            ++i;
        });
        r.True("ends up at the wheel", p.Driving());
        r.Info("time from the key to seated", tSeated, "s");
        r.Max("time from the key to seated", tSeated < 0.0f ? 99.0f : tSeated, 9.0f, "s");
        r.True("the door was opened to get in", opened);
        // One leg in first, the other still standing on the ground while the body goes in (it was
        // the whole body slid to the seat with both legs hanging).
        r.Min("getting in: one foot goes into the car before the body (how far from where it stood)", std::max(footOff[0], footOff[1]), 0.30f, "m");
        // (Up into a truck's cab the standing leg cannot stay on the ground: the seat is higher than the leg is long.
        // Nor with the van's clip, taken by a big SUV too: it climbs in, a step up with both feet.)
        if (car->model->seats[0].hip.y < 1.0f && p.CarClipKind() != "van") r.Max("getting in: the other foot stays where it stood meanwhile", std::min(footOff[0], footOff[1]), 0.08f, "m");
        else r.Info("getting in (a high cab): the other foot leaves the ground by", std::min(footOff[0], footOff[1]), "m");
        r.True("the door is shut again", door >= 0 && car->body.Parts()[static_cast<size_t>(door)].latch == LatchState::Latched);
        r.True("pose finite all the way", finite);
        r.Max("hand off the handle while holding it (max)", hand.Max(), 0.10f, "m");
        r.Max("hips off the seat", p.Metrics().carSeatError, 0.03f, "m");
        r.True("engine running", car->vehicle.EngineOn());
        // Drive off, then stop.
        glm::vec3 from = car->vehicle.Origin().pos;
        Run(sim, 4.0f, [](float) { return Pedals(1.0f); }, nullptr, [&](float) { speed.Add(car->vehicle.Telemetry().speed); });
        r.Min("drove off: top speed in 4 s", speed.Max() * 3.6f, 30.0f, "km/h");
        r.Min("drove off: distance", glm::distance(from, car->vehicle.Origin().pos), 15.0f, "m");
        r.Max("still seated: hips off the seat", p.Metrics().carSeatError, 0.03f, "m");
        Run(sim, 5.0f, [&](float) { return car->vehicle.Telemetry().speed > 0.4f ? Pedals(-1.0f) : PlayerControls{}; });
        r.Max("stopped", std::abs(car->vehicle.Telemetry().speed), 0.5f, "m/s");
        // Out again.
        float tOut = -1.0f;
        Run(sim, 8.0f, [&](float t) {
            PlayerControls c;
            c.vehicle = t < kDt * 0.5f;
            return c;
        }, nullptr, [&](float t) {
            finite = finite && FinitePose(p);
            if (tOut < 0.0f && !p.InVehicle()) tOut = t;
        });
        r.True("back on foot", !p.InVehicle() && p.State() == BodyState::Locomotion);
        r.Max("time to get out", tOut < 0.0f ? 99.0f : tOut, 5.0f, "s");
        r.True("pose finite getting out", finite);
        r.True("driver's seat is free", car->occupant[0] < 0);
        r.True("engine off, handbrake on", !car->vehicle.EngineOn());
        r.True("the door is shut behind", door >= 0 && car->body.Parts()[static_cast<size_t>(door)].latch == LatchState::Latched);
        glm::vec3 beside = car->vehicle.ToCar(p.Position());
        r.Min("standing outside the car", std::abs(beside.x), car->model->wheelCentre[0].x + 0.3f, "m");
        r.Near("standing on the ground", p.Position().y, 0.0f, 0.06f, "m");
    }
    r.prefix.clear();
}

// Someone is at the wheel: they are pulled out and the car changes hands.
void Carjack(Simulation& sim, Report& r) {
    Car* car = CarAt(sim, "carjack");
    r.True("the occupied car is there", car != nullptr && car->occupant[0] > 0);
    if (!car || car->occupant[0] <= 0) return;
    Character& victim = *sim.Characters()[static_cast<size_t>(car->occupant[0])];
    r.True("the other driver starts seated", victim.VehiclePhase() == CarPhase::Seated && victim.Driving());
    r.Max("the other driver's hips are on the seat", victim.Metrics().carSeatError, 0.03f, "m");
    glm::vec3 start = car->vehicle.ToWorld({car->model->boundsMax.x + 2.0f, 0.0f, -2.0f});
    sim.TeleportPlayer({start.x, 0.0f, start.z}, 0.0f);
    Run(sim, 0.4f, nullptr);
    bool thrown = false;
    Run(sim, 12.0f, [&](float t) {
        PlayerControls c;
        c.vehicle = t < kDt * 0.5f;
        return c;
    }, nullptr, [&](float) { thrown = thrown || victim.State() == BodyState::Ragdoll; });
    r.True("the driver was thrown out", thrown && !victim.InVehicle());
    r.True("the player is at the wheel", sim.Player().Driving() && car->occupant[0] == 0);
    glm::vec3 where = car->vehicle.ToCar(victim.GetRagdoll().PartPose(Ragdoll::Pelvis).pos);
    r.Min("the driver landed outside the car", std::abs(where.x), car->model->wheelCentre[0].x, "m");
}

// Getting out of a moving car is jumping out of it.
void BailOut(Simulation& sim, Report& r) {
    const auto* m = sim.GetLevel().FindMarker("strip");
    Car*        car = sim.PutPlayerInCar("hatchback", m->pos, m->yaw);
    r.True("at the wheel", car != nullptr && sim.Player().Driving());
    if (!car) return;
    Run(sim, 4.0f, [](float) { return Pedals(1.0f); });
    float v = car->vehicle.Telemetry().speed;
    r.Min("speed before jumping", v * 3.6f, 35.0f, "km/h");
    PlayerControls key;
    key.vehicle = true;
    sim.Step(key, kDt);
    Character& p = sim.Player();
    r.True("out as a rag doll", p.State() == BodyState::Ragdoll && !p.InVehicle());
    float carried = glm::length(Flatten(p.GetRagdoll().PartVelocity(Ragdoll::Pelvis)));
    r.Min("carrying the car's speed", carried, v * 0.5f, "m/s");
    Run(sim, 9.0f, nullptr);
    r.True("gets up afterwards", p.State() == BodyState::Locomotion || p.State() == BodyState::GetUp);
    r.True("the car rolls on without a driver, then stops", std::abs(car->vehicle.Telemetry().speed) < 3.0f);
    r.True("nobody in the seat", car->occupant[0] < 0);
}

// The boot as a place to keep things: opened from behind the car, a thing in the hands goes in, the
// last one in comes out into empty hands, an empty boot is shut. And what must not work: from the
// side, at a car that is moving, a jammed lid, a full boot.
void Trunk(Simulation& sim, Report& r) {
    auto press = [&] {
        Run(sim, kDt, [&](float) {
            PlayerControls c;
            c.interact = true;
            return c;
        });
    };
    for (const char* name : {"sedan", "hatchback"}) {
        sim.Reset();
        r.prefix = name;
        Car* car = CarAt(sim, std::string("car_") + name);
        r.True("car is in the car park", car != nullptr);
        if (!car) continue;
        int index = -1;
        for (int k = 0; k < sim.CarCount(); ++k) if (sim.GetCar(k) == car) index = k;
        Character&  p   = sim.Player();
        const float yaw = YawOfQuat(car->vehicle.Origin().rot);
        const bool  lid = car->TrunkPart() >= 0;
        // From the side: not the boot.
        glm::vec3 side = car->vehicle.ToWorld({car->model->boundsMax.x + 0.6f, 0.0f, 0.0f});
        sim.TeleportPlayer({side.x, 0.0f, side.z}, yaw);
        Run(sim, 0.3f, nullptr);
        r.True("beside the car: no boot in reach", sim.TrunkCandidate() < 0);
        glm::vec3 stand = car->TrunkStand();
        sim.TeleportPlayer({stand.x, 0.0f, stand.z}, yaw);
        Run(sim, 0.3f, nullptr);
        r.True("behind the car, facing it: its boot is in reach", sim.TrunkCandidate() == index);
        // Facing away from it: not in reach.
        sim.TeleportPlayer({stand.x, 0.0f, stand.z}, yaw + kPi);
        Run(sim, 0.3f, nullptr);
        r.True("back to the car: no boot in reach", sim.TrunkCandidate() < 0);
        sim.TeleportPlayer({stand.x, 0.0f, stand.z}, yaw);
        Run(sim, 0.3f, nullptr);
        if (lid) {
            r.True("starts shut", !car->TrunkOpen());
            LivePart& lp = car->body.Parts()[static_cast<size_t>(car->TrunkPart())];
            lp.jammed    = true;
            press();
            Run(sim, 1.2f, nullptr);
            r.True("a jammed lid stays shut", !car->TrunkOpen());
            lp.jammed = false;
            press();
            Run(sim, 1.5f, nullptr);
            r.True("the key opens it", car->TrunkOpen());
            r.Info("lid angle", Degrees(lp.angle), "deg");
        } else {
            r.True("no lid of its own: open as it stands", car->TrunkOpen());
        }
        // Things to put in: whatever one hand carries and lies free.
        std::vector<int> things;
        for (int i = 0; i < static_cast<int>(sim.Props().size()); ++i) {
            const Prop& q = sim.Props()[static_cast<size_t>(i)];
            if (q.def.carry == CarryKind::OneHand && q.heldBy < 0 && !q.inBag && q.body >= 0 && q.def.bag == 0 && q.def.value == 0) things.push_back(i);
        }
        r.Min("free things to carry in the level", static_cast<float>(things.size()), 2.0f);
        if (things.size() < 2) continue;
        const int slots = car->TrunkSlots();
        r.Min("room in the boot", static_cast<float>(slots), 4.0f);
        int in = 0;
        for (int i : things) {
            p.TakeInHand(i);
            Run(sim, 0.5f, nullptr);
            if (p.HandProp() != i) continue;
            press();
            Run(sim, 0.3f, nullptr);
            const Prop& q = sim.Props()[static_cast<size_t>(i)];
            if (in < slots) {
                ++in;
                if (in == 1) {
                    r.True("in it goes: out of the hands", p.HandProp() < 0);
                    r.True("... out of the world, in this car's boot", q.inBag && q.inTrunk == index && q.heldBy < 0);
                }
            } else {
                r.True("a full boot takes no more: still in the hands", p.HandProp() == i && !q.inBag);
                r.True("... and says so", sim.TrunkPrompt().find("full") != std::string::npos);
                // Thrown clear, to have the hands free (set down at the feet it would be the nearest
                // thing to pick up, and a thing to pick up comes before the boot).
                Run(sim, kDt, [&](float) {
                    PlayerControls c;
                    c.throwItem = true;
                    return c;
                });
                Run(sim, 1.4f, nullptr);
                break;
            }
        }
        r.Near("counted", static_cast<float>(car->trunk.size()), static_cast<float>(in), 0.0f);
        r.Min("at least two went in", static_cast<float>(in), 2.0f);
        // The car driven off and back keeps its load; moving, its boot is not in reach.
        car->vehicle.SetParked(false);
        sim.Physics().SetVelocity(car->vehicle.Body(), car->vehicle.Origin().rot * kFwd * 3.0f, glm::vec3(0.0f));
        Run(sim, 0.1f, nullptr);
        r.True("a car that is moving: no boot in reach", sim.TrunkCandidate() < 0);
        car->vehicle.SetParked(true);
        Run(sim, 2.5f, nullptr);
        stand = car->TrunkStand();
        sim.TeleportPlayer({stand.x, 0.0f, stand.z}, YawOfQuat(car->vehicle.Origin().rot));
        Run(sim, 0.4f, nullptr);
        r.Near("still loaded after the car moved", static_cast<float>(car->trunk.size()), static_cast<float>(in), 0.0f);
        if (lid && !car->TrunkOpen()) {  // (pulling away may have swung the lid shut)
            press();
            Run(sim, 1.5f, nullptr);
        }
        // Out they come, the last one in first.
        if (p.HandProp() >= 0) {
            r.True("hands free before taking out", false);
            continue;
        }
        const int last = car->trunk.back();
        press();
        Run(sim, 0.8f, nullptr);
        r.True("empty hands take the last thing put in", p.HandProp() == last);
        r.True("... back in the world", !sim.Props()[static_cast<size_t>(last)].inBag && sim.Props()[static_cast<size_t>(last)].inTrunk < 0);
        r.Max("... and at the player", glm::distance(sim.Physics().GetPose(sim.Props()[static_cast<size_t>(last)].body).pos, p.Position() + kUp * 1.0f), 1.2f, "m");
        r.Near("one fewer in the boot", static_cast<float>(car->trunk.size()), static_cast<float>(in - 1), 0.0f);
        // Emptied, one at a time, each set down.
        for (int guard = 0; guard < 20 && (!car->trunk.empty() || p.HandProp() >= 0); ++guard) {
            if (p.HandProp() >= 0) {
                // (thrown clear: set down at the feet it would be the nearest thing to pick up)
                Run(sim, kDt, [&](float) {
                    PlayerControls c;
                    c.throwItem = true;
                    return c;
                });
                Run(sim, 1.4f, nullptr);
            } else {
                press();
                Run(sim, 0.8f, nullptr);
            }
        }
        r.True("emptied", car->trunk.empty() && p.HandProp() < 0);
        if (lid) {
            if (sim.TrunkCandidate() == index && sim.TrunkPrompt() == "shut boot") {
                press();
                Run(sim, 1.5f, nullptr);
            }
            const LivePart& lp = car->body.Parts()[static_cast<size_t>(car->TrunkPart())];
            r.True("empty and open: the key shuts it, and it latches", !car->TrunkOpen() && lp.latch == LatchState::Latched);
        }
        r.True("pose finite", std::isfinite(p.Position().x + p.Position().y + p.Position().z));
    }
    r.prefix.clear();
}

// A car and people on foot.
void RunOver(Simulation& sim, Report& r) {
    const auto* m = sim.GetLevel().FindMarker("crossing");
    Car*        car = sim.PutPlayerInCar("pickup", m->pos, m->yaw);
    r.True("at the wheel", car != nullptr);
    if (!car) return;
    // The two bystanders on the crossing are the ones nearest to it.
    std::vector<Character*> people;
    for (size_t i = 1; i < sim.Characters().size(); ++i) {
        Character* c = sim.Characters()[i].get();
        if (!c->InVehicle() && glm::distance(Flatten(c->Position()), Flatten(m->pos + glm::vec3(0.0f, 0.0f, 30.0f))) < 4.0f) people.push_back(c);
    }
    r.Min("bystanders on the crossing", static_cast<float>(people.size()), 1.0f);
    if (people.empty()) return;
    float before = people[0]->Health();
    int   down = 0;
    float speedAtHit = 0.0f;
    Run(sim, 5.0f, [](float) { return Pedals(1.0f); }, nullptr, [&](float) {
        int now = 0;
        for (Character* c : people) now += c->State() == BodyState::Ragdoll || c->State() == BodyState::Dead ? 1 : 0;
        if (now > down) speedAtHit = car->vehicle.Telemetry().speed;
        down = std::max(down, now);
    });
    r.Min("people knocked down", static_cast<float>(down), 1.0f);
    r.Info("speed at the hit", speedAtHit * 3.6f, "km/h");
    float worst = before;
    for (Character* c : people) worst = std::min(worst, c->Health());
    r.Max("being run over hurts", worst, before - 10.0f);
    r.True("the car kept going", car->vehicle.Origin().pos.z > m->pos.z + 32.0f);
    r.True("car finite", FiniteCar(*car));
}

// The stations of the proving ground, with each car.
void Stations(Simulation& sim, Report& r) {
    auto at = [&](const char* marker, const char* name) -> Car* {
        sim.Reset();
        const auto* m = sim.GetLevel().FindMarker(marker);
        return m ? sim.PutPlayerInCar(name, m->pos, m->yaw) : nullptr;
    };
    for (const char* name : kCarNames) {
        r.prefix = name;
        // Hill: drive up the 20 degree ramp, stop half way and let go of everything.
        if (Car* car = at("hill20", name)) {
            // (Past half way: the foot brake until it stands, then the handbrake. On the handbrake
            // alone at speed the big pickup ran over the top and down the far side.)
            float top = 0.0f;
            bool  stopping = false;
            Run(sim, 6.0f,
                [&](float) {
                    stopping = stopping || car->vehicle.Origin().pos.y >= 1.2f;
                    if (!stopping) return Pedals(0.7f);
                    return car->vehicle.Telemetry().speed > 0.3f ? Pedals(-1.0f) : Pedals(0.0f, 0.0f, true);
                },
                nullptr, [&](float) { top = std::max(top, car->vehicle.Origin().pos.y); });
            r.Min("hill 20 deg: climbs", top, 1.0f, "m");
            r.Info("hill 20 deg: highest", top, "m");
            // (the brake pedal held at a standstill is "reverse": stopping on a hill is the handbrake)
            Run(sim, 1.5f, [](float) { return Pedals(0.0f, 0.0f, true); });
            glm::vec3 held = car->vehicle.Origin().pos;
            Run(sim, 4.0f, nullptr);
            r.Max("hill 20 deg: stopped car creeps", glm::distance(held, car->vehicle.Origin().pos), 0.05f, "m");
            r.Min("hill 20 deg: still on the slope", car->vehicle.Origin().pos.y, 0.5f, "m");
            r.Info("hill 20 deg: held at", held.y, "m");
        }
        // Ice against tarmac: the same stop takes several times the road.
        float stop[2] = {0.0f, 0.0f};
        const char* where[2] = {"strip", "ice"};
        for (int k = 0; k < 2; ++k) {
            Car* car = at(where[k], name);
            if (!car) continue;
            const auto* m = sim.GetLevel().FindMarker(where[k]);
            // Reach 50 km/h before the patch (it starts 16 m after the ice marker), then brake.
            sim.Physics().SetVelocity(car->vehicle.Body(), glm::vec3(0.0f, 0.0f, 50.0f / 3.6f), glm::vec3(0.0f));
            for (int w = 0; w < 4; ++w) car->vehicle.Wheel(w).omega = 50.0f / 3.6f / car->def.spec.axle[w / 2].radius;
            float z0 = -1e9f;
            Run(sim, 12.0f, [&](float) {
                bool on = car->vehicle.Origin().pos.z > m->pos.z + 20.0f;
                if (on && z0 < -1e8f) z0 = car->vehicle.Origin().pos.z;
                return on ? (car->vehicle.Telemetry().speed > 0.3f ? Pedals(-1.0f) : PlayerControls{}) : Pedals(0.35f);
            });
            stop[k] = car->vehicle.Origin().pos.z - z0;
        }
        r.Info("braking from ~50 km/h on tarmac", stop[0], "m");
        r.Info("braking from ~50 km/h on ice", stop[1], "m");
        r.Min("ice: several times the stopping distance", stop[1] / std::max(stop[0], 0.1f), 3.0f, "x");
        // Jump: off the table top.
        if (Car* car = at("jump", name)) {
            float air = 0.0f, lowest = 1e9f;
            bool  finite = true;
            Run(sim, 9.0f, [&](float) { return car->vehicle.Origin().pos.z < 62.0f ? Pedals(1.0f) : Pedals(-0.6f); }, nullptr, [&](float) {
                air    = std::max(air, car->vehicle.Telemetry().airTime);
                lowest = std::min(lowest, car->vehicle.BodyPose().pos.y);
                finite = finite && FiniteCar(*car);
            });
            r.Min("jump: time in the air", air, 0.25f, "s");
            r.True("jump: lands on its wheels", !car->vehicle.Telemetry().upsideDown && car->vehicle.Telemetry().wheelsOnGround >= 3);
            r.Min("jump: body never goes through the ground", lowest, 0.2f, "m");
            r.True("jump: finite", finite);
        }
        // Bumps and kerbs at town speed: every wheel works, nothing explodes.
        if (Car* car = at("bumps", name)) {
            float travelMin = 0.0f, travelMax = 0.0f, pitch = 0.0f, up = 0.0f;
            const float time = car->def.spec.mass > 4000.0f ? 15.0f : 9.0f;  // a truck takes longer to reach town speed
            Run(sim, time, [&](float) { return car->vehicle.Telemetry().speed < 9.0f ? Pedals(0.6f) : Pedals(0.0f); }, nullptr, [&](float) {
                for (int w = 0; w < 4; ++w) {
                    travelMin = std::min(travelMin, car->vehicle.Wheel(w).travel);
                    travelMax = std::max(travelMax, car->vehicle.Wheel(w).travel);
                }
                pitch = std::max(pitch, std::abs(Degrees(car->vehicle.Telemetry().pitch)));
                up    = std::max(up, car->vehicle.Velocity().y);
            });
            r.Min("bumps: suspension works (travel range)", travelMax - travelMin, 0.06f, "m");
            r.Max("bumps: body pitch", pitch, 9.0f, "deg");
            r.Max("bumps: thrown upwards", up, 2.5f, "m/s");
            r.True("bumps: got through", car->vehicle.Origin().pos.z > 110.0f);
        }
        if (Car* car = at("kerbs", name)) {
            float pitch = 0.0f, up = 0.0f, slowest = 1e9f, gUp = 0.0f, t = 0.0f;
            Run(sim, 11.0f, [&](float) { return car->vehicle.Telemetry().speed < 5.0f ? Pedals(0.5f) : Pedals(0.0f); }, nullptr, [&](float dt) {
                t += dt;
                pitch = std::max(pitch, std::abs(Degrees(car->vehicle.Telemetry().pitch)));
                up    = std::max(up, car->vehicle.Velocity().y);
                gUp   = std::max(gUp, car->vehicle.Telemetry().accel.y / 9.81f);
                if (t > 3.0f) slowest = std::min(slowest, car->vehicle.Telemetry().speed);
            });
            r.Info("kerbs: how far it got", car->vehicle.Origin().pos.z - 50.0f, "m");
            r.Info("kerbs: body pitch", pitch, "deg");
            r.Info("kerbs: thrown upwards", up, "m/s");
            r.Info("kerbs: upward jolt", gUp, "g");
            r.Info("kerbs: slowest after 3 s", slowest * 3.6f, "km/h");
            // A car climbs what fits under it: the sports car's nose is 12 cm off the road, the
            // second kerb is 15 cm tall.
            if (car->def.spec.groundClearance > 0.135f) r.True("kerbs: over the 8 cm and the 15 cm one", car->vehicle.Origin().pos.z > 80.0f);
            else r.True("kerbs: a low car is stopped by a kerb taller than its clearance", car->vehicle.Origin().pos.z < 92.0f);
            r.True("kerbs: upright", !car->vehicle.Telemetry().upsideDown);
        }
    }
    r.prefix.clear();
}

// Bullets: a tyre goes flat, a window breaks, the body takes a small dent.
void ShootCar(Simulation& sim, Report& r) {
    Car* car = CarAt(sim, "car_hatchback");
    r.True("the hatchback is there", car != nullptr);
    if (!car) return;
    Run(sim, 0.5f, nullptr);
    WeaponDef  gun = PropLibrary::Pistol().weapon;
    BulletShot shot;
    shot.weapon  = gun;
    shot.shooter = 0;
    // Tyre: from the side, at hub height.
    glm::vec3 hub = car->vehicle.WheelCentre(0);
    glm::vec3 out = car->vehicle.Origin().rot * glm::vec3(1.0f, 0.0f, 0.0f);
    shot.from = hub + out * 4.0f - kUp * 0.1f;
    shot.dir  = -out;
    sim.Fire(shot);
    r.True("a shot in the tyre bursts it", car->vehicle.Wheel(0).burst);
    Run(sim, 1.5f, nullptr);
    // (the hub comes down by what the tyre lost; the body cannot twist, so half of that shows as
    // a difference between the two front corners, and the anti-roll bar takes about half again)
    const float lost = car->def.spec.axle[0].radius * (1.0f - car->vehicle.Wheel(0).radiusScale);
    r.Max("the corner sits lower on the flat", car->vehicle.ToCar(car->vehicle.WheelCentre(0)).y - car->vehicle.ToCar(car->vehicle.WheelCentre(1)).y, -0.2f * lost, "m");
    // Glass: the driver's window.
    int panes = 0;
    for (const auto& lp : car->body.Parts()) panes += lp.brokenPanes;
    const CarPart& door = car->model->parts[static_cast<size_t>(car->DoorPart(0))];
    glm::vec3      win  = car->vehicle.ToWorld({door.centre.x, door.centre.y + door.half.y * 0.55f, door.centre.z});
    shot.from = win + out * 4.0f;
    shot.dir  = -out;
    sim.Fire(shot);
    int after = 0;
    for (const auto& lp : car->body.Parts()) after += lp.brokenPanes;
    r.Min("a shot in the window breaks it", static_cast<float>(after - panes), 1.0f);
    // Panel: the door skin, low.
    float before = car->body.TotalDamage();
    glm::vec3 skin = car->vehicle.ToWorld({door.centre.x, door.centre.y - door.half.y * 0.5f, door.centre.z});
    shot.from = skin + out * 4.0f;
    sim.Fire(shot);
    r.Min("a shot in the door leaves a mark", car->body.TotalDamage() - before, 0.004f, "m");
    r.Max("but only a small one", car->body.MaxDent(), 0.06f, "m");
}

// What tyres leave on the road (world/Marks.h): nothing while they grip, a run of pieces of
// rubber behind each wheel that slides, lying on the road along the way the wheel went.
void SkidMarks(Simulation& sim, Report& r) {
    const auto* m   = sim.GetLevel().FindMarker("strip");
    Car*        car = sim.PutPlayerInCar("hatchback", m->pos, m->yaw);
    r.True("at the wheel", car != nullptr && sim.Player().Driving());
    if (!car) return;
    Run(sim, 1.0f, [](float) { return Pedals(0.0f); });
    // Driven gently: none.
    MarkLayer gentle;
    Run(sim, 4.0f, [](float) { return Pedals(0.25f); }, nullptr, [&](float) { gentle.UpdateSkids(sim.Cars()); });
    r.Max("driven gently: pieces of skid", static_cast<float>(gentle.Kept().size()), 0.0f);
    // Up to speed, then the handbrake with the wheel turned.
    Run(sim, 4.0f, [](float) { return Pedals(1.0f); });
    r.Min("speed before the slide", car->vehicle.Telemetry().speed * 3.6f, 50.0f, "km/h");
    MarkLayer marks;
    float     slid = 0.0f, mostSlide = 0.0f, road = 0.0f;
    int       roadSamples = 0;
    glm::vec3 last[4];
    bool      was[4] = {false, false, false, false};
    Run(sim, 3.0f, [](float) { return Pedals(0.0f, 1.0f, true); }, nullptr, [&](float) {
        marks.UpdateSkids(sim.Cars());
        for (int w = 0; w < 4; ++w) {
            const WheelState& wheel   = car->vehicle.Wheel(w);
            const bool        sliding = wheel.grounded && wheel.slide >= MarkLayer::kSlide;
            mostSlide                 = std::max(mostSlide, wheel.slide);
            if (sliding && was[w]) slid += glm::distance(wheel.contact, last[w]);
            if (sliding) road += wheel.contact.y, ++roadSamples;
            was[w]  = sliding;
            last[w] = wheel.contact;
        }
    });
    r.Min("the wheels slid (most, 0..1)", mostSlide, MarkLayer::kSlide);
    r.Min("metres slid, the four wheels together", slid, 8.0f, "m");
    r.Min("pieces of skid laid", static_cast<float>(marks.Kept().size()), 12.0f);
    const float ground = roadSamples > 0 ? road / static_cast<float>(roadSamples) : 0.0f;
    float       laid = 0.0f, above = 0.0f, tilt = 1.0f, slope = 0.0f, shortest = 1e9f, longest = 0.0f;
    for (const Mark& k : marks.Kept()) {
        const float len = 2.0f * (k.half.y - 0.06f);
        laid    += len;
        shortest = std::min(shortest, len);
        longest  = std::max(longest, len);
        above    = std::max(above, std::abs(k.pos.y - ground));
        tilt     = std::min(tilt, (k.rot * glm::vec3(0.0f, 0.0f, 1.0f)).y);
        slope    = std::max(slope, std::abs((k.rot * glm::vec3(0.0f, 1.0f, 0.0f)).y));
        r.True("it is a skid", k.kind == 2);
    }
    // (A wheel's last few centimetres before it grips again are short of a piece and are not laid.)
    r.Near("rubber laid, over the metres slid", slid > 0.0f ? laid / slid : 0.0f, 0.9f, 0.15f);
    r.Min("pieces: shortest", shortest, MarkLayer::kSkidPiece - 0.01f, "m");
    r.Max("pieces: longest", longest, 1.5f, "m");
    r.Max("pieces: furthest off the road", above, 0.05f, "m");
    r.Min("pieces: facing up (least)", tilt, 0.95f);
    r.Max("pieces: lying along the road (most slope)", slope, 0.15f);
}

// ---- the camera behind a car ---------------------------------------------------------------------

// The game takes one step per drawn frame, as long as that frame took (50 ms at most). Vsync at
// 60 Hz with a GPU frame of about 36 ms gives 33 and 50 ms in turn; a busy machine, 60 Hz with a
// long frame now and then.
// Measured at 60 Hz, a frame is never quite 16.7 ms: 15 to 18 ms, frame after frame.
enum class Cadence { Even, Uneven, Alternating, Hitches };
float FrameTime(Cadence c, int frame) {
    if (c == Cadence::Alternating) return frame % 2 ? 1.0f / 20.0f : 1.0f / 30.0f;
    if (c == Cadence::Hitches) return frame % 23 == 22 ? 1.0f / 20.0f : 1.0f / 60.0f;
    if (c == Cadence::Uneven) {
        const float h = std::sin(static_cast<float>(frame) * 12.9898f) * 43758.5453f;
        return (15.2f + 3.0f * (h - std::floor(h))) * 0.001f;
    }
    return 1.0f / 60.0f;
}
const char* CadenceName(Cadence c) {
    return c == Cadence::Alternating ? "33/50 ms" : c == Cadence::Hitches ? "60 Hz, a 50 ms frame now and then" : c == Cadence::Uneven ? "15 to 18 ms" : "60 Hz";
}

// What is drawn after each step: the car where the physics left it, and the camera. A car going
// steadily keeps its place in the picture, or drifts in it as it speeds up and slows down; one
// that leaps ahead in a frame and falls back in the next is the camera jerking behind it.
struct CarInView {
    glm::vec3 car{0.0f}, cam{0.0f};
    bool      have = false, counted = false;
    std::vector<glm::vec2> run;  // the car seen from the camera (ahead, to the right), frame after frame
    Stat      kinkAhead, kinkSide, pace;  // m off the line through the frames either side; the camera's way over the car's
    // Counted while `count` holds and the camera looks the way the car goes (not while it swings
    // round to it).
    void Sample(Simulation& sim, const Car& c, bool count, float t, float dt) {
        const glm::vec3 carNow = c.vehicle.Origin().pos, camNow = sim.Camera().Position();
        const float     speed  = c.vehicle.Telemetry().speed;
        const glm::vec3 dir    = SafeNormalize(Flatten(c.vehicle.Origin().rot * kFwd), kFwd) * (speed < 0.0f ? -1.0f : 1.0f);
        const glm::vec2 seen   = {glm::dot(carNow - camNow, dir), glm::dot(carNow - camNow, sim.Camera().FlatRight())};
        const float     carWay = glm::dot(carNow - car, dir), camWay = glm::dot(camNow - cam, dir);
        const bool      on     = have && count && glm::dot(sim.Camera().FlatForward(), dir) > std::cos(Radians(20.0f));
        if (!on) run.clear();
        if (on) {
            run.push_back(seen);
            const size_t n = run.size();
            if (n >= 3) {
                const glm::vec2 kink = run[n - 2] - 0.5f * (run[n - 3] + run[n - 1]);
                kinkAhead.Add(std::abs(kink.x));
                kinkSide.Add(std::abs(kink.y));
            }
            if (carWay > 0.05f) pace.Add(camWay / carWay);
        }
        static const bool trace = std::getenv("LOCO_CARCAM_TRACE") != nullptr;
        if (trace && have) std::printf("## carcam t %6.3f dt %4.1f v %6.2f ahead %7.3f side %7.3f car %6.3f cam %6.3f %s\n", t, dt * 1000.0f, speed, seen.x, seen.y, carWay, camWay, on ? "*" : "");
        car = carNow, cam = camNow, have = true;
    }
};

// Steps the simulation at a cadence, sampling what is drawn after each step.
struct Drive {
    Simulation& sim;
    Car&        car;
    Cadence     cadence;
    float       t     = 0.0f;
    int         frame = 0;
    // How fast the camera's turn changes, frame to frame (deg/s each second), the whole way.
    Stat        turn;
    float       yawWas = 0.0f, rateWas = 0.0f;
    float Step(const PlayerControls& controls) {
        const float dt = FrameTime(cadence, frame++);
        sim.Step(controls, dt);
        t += dt;
        const float yaw = sim.Camera().Yaw(), rate = Degrees(AngleDiff(yaw, yawWas)) / dt;
        if (frame > 2) turn.Add(std::abs(rate - rateWas) / dt);
        if (std::getenv("LOCO_CARCAM_TRACE") && frame > 2 && std::abs(rate - rateWas) / dt > 2000.0f)
            std::printf("## carcam turn t %6.3f rate %7.1f was %7.1f v %6.2f%c", t, rate, rateWas, car.vehicle.Telemetry().speed, 10);
        yawWas = yaw, rateWas = rate;
        return dt;
    }
    void Run(float seconds, const std::function<PlayerControls()>& controls, CarInView* view = nullptr, float countAbove = 1e9f) {
        for (const float until = t + seconds; t < until;) {
            const float dt = Step(controls());
            if (view) view->Sample(sim, car, std::abs(car.vehicle.Telemetry().speed) > countAbove, t, dt);
        }
    }
};

void ViewChecks(Report& r, const char* what, const CarInView& v) {
    const std::string key = what;
    r.True((key + ": frames measured").c_str(), v.kinkAhead.v.size() > 30);
    // Frame by frame the car's place in the picture lies on the line through the frames either
    // side of it, to a centimetre or two. (The camera reading the car where it was before it moved:
    // a long frame among short ones put the car 30 to 50 cm ahead for that frame at 130 km/h.)
    r.Max((key + ": the car jumps ahead or back in the picture (most)").c_str(), v.kinkAhead.Max(), 0.03f, "m");
    r.Max((key + ": the car jumps sideways in the picture (most)").c_str(), v.kinkSide.Max(), 0.03f, "m");
    r.Info((key + ": the camera's way over the car's, in a frame (least)").c_str(), v.pace.Min());
    r.Info((key + ": the camera's way over the car's, in a frame (most)").c_str(), v.pace.Max());
}

// Driving: the camera behind the car follows it smoothly however long the frames take.
void CameraFollow(Simulation& sim, Report& r) {
    const auto* strip   = sim.GetLevel().FindMarker("strip");
    const auto* skidpad = sim.GetLevel().FindMarker("skidpad");
    r.True("the drag strip and the skid pad are there", strip && skidpad);
    if (!strip || !skidpad) return;
    float evenTop = 0.0f, evenWay = 0.0f;
    for (Cadence cadence : {Cadence::Even, Cadence::Uneven, Cadence::Alternating, Cadence::Hitches}) {
        sim.Reset();
        r.prefix = CadenceName(cadence);
        Car* car = sim.PutPlayerInCar("sports", strip->pos, strip->yaw);
        r.True("at the wheel", car && sim.Player().Driving());
        if (!car) continue;
        Drive     d{sim, *car, cadence};
        CarInView flat, slowing, reverse, circle;
        d.Run(1.0f, [] { return PlayerControls{}; });
        const glm::vec3 from = car->vehicle.Origin().pos;
        const float     t0   = d.t;
        d.Run(8.0f, [] { return Pedals(1.0f); }, &flat, 8.0f);
        // However long the frames, the car goes as far in the same time: the physics is stepped
        // through all of it. (It took 8 steps of 1/240 s at most, 33 ms: a frame of 50 ms lost a
        // third of itself, and the car ran in slow motion while the camera did not.)
        const float top = car->vehicle.Telemetry().speed * 3.6f, way = glm::distance(from, car->vehicle.Origin().pos) * 8.0f / (d.t - t0);
        r.Info("top speed on the strip after 8 s", top, "km/h");
        if (cadence == Cadence::Even) evenTop = top, evenWay = way;
        else {
            r.Near("top speed after 8 s, against 60 Hz", top / std::max(evenTop, 1.0f), 1.0f, 0.02f);
            r.Near("way driven in 8 s, against 60 Hz", way / std::max(evenWay, 1.0f), 1.0f, 0.02f);
        }
        d.Run(4.0f, [&] { return car->vehicle.Telemetry().speed > 0.3f ? Pedals(-1.0f) : PlayerControls{}; }, &slowing, 4.0f);
        // In reverse the camera turns round to look the way the car goes (counted once it has).
        d.Run(6.0f, [] { return Pedals(-1.0f); }, &reverse, 3.0f);
        r.Info("reverse speed", car->vehicle.Telemetry().speed * 3.6f, "km/h");
        ViewChecks(r, "full throttle", flat);
        ViewChecks(r, "braking", slowing);
        ViewChecks(r, "reversing", reverse);
        // Left alone, the camera swings round behind the car, and round again when it goes into
        // reverse: its turn eases in and out. (It began at full rate at once: from standing to 400
        // deg/s in one frame, going into reverse.)
        r.Max("the camera's turn speeds up or slows down (most)", d.turn.Max(), 3000.0f, "deg/s2");
        // Round the skid pad: the camera swings after the car without jerking either way.
        car = sim.PutPlayerInCar("sports", skidpad->pos, skidpad->yaw);
        if (!car) continue;
        Drive c{sim, *car, cadence};
        c.Run(1.0f, [] { return PlayerControls{}; });
        c.Run(3.0f, [] { return Pedals(0.7f, 0.5f); });
        c.Run(6.0f, [] { return Pedals(0.45f, 0.5f); }, &circle, 6.0f);
        r.Info("round the skid pad at", car->vehicle.Telemetry().speed * 3.6f, "km/h");
        ViewChecks(r, "round the skid pad", circle);
        r.Max("round the skid pad: the camera's turn speeds up or slows down (most)", c.turn.Max(), 3000.0f, "deg/s2");
    }
    r.prefix.clear();
    // The measure sees the fault it is for: the camera placed before the car moves (the old order,
    // LOCO_CAR_CAMERA_EARLY=1) at 60 Hz with a long frame now and then.
    _putenv_s("LOCO_CAR_CAMERA_EARLY", "1");
    sim.Reset();
    if (Car* car = sim.PutPlayerInCar("sports", strip->pos, strip->yaw)) {
        Drive     d{sim, *car, Cadence::Hitches};
        CarInView old;
        d.Run(1.0f, [] { return PlayerControls{}; });
        d.Run(8.0f, [] { return Pedals(1.0f); }, &old, 8.0f);
        r.Min("the old order: the car jumps ahead in the picture (most)", old.kinkAhead.Max(), 0.15f, "m");
    }
    _putenv_s("LOCO_CAR_CAMERA_EARLY", "0");
}

// Getting in and out at the game's uneven frames: the camera goes from behind the shoulder to
// behind the car and back without a jump.
void CameraGetInOut(Simulation& sim, Report& r) {
    Car* car = CarAt(sim, "car_hatchback");
    r.True("the hatchback is in the car park", car != nullptr);
    if (!car) return;
    const glm::vec3 start = car->vehicle.ToWorld({car->model->wheelCentre[0].x + 1.3f, 0.0f, -2.5f});
    sim.TeleportPlayer({start.x, 0.0f, start.z}, 0.0f);
    Run(sim, 0.4f, nullptr);
    Drive     d{sim, *car, Cadence::Alternating};
    glm::vec3 last = sim.Camera().Position();
    Stat      in, out, inWall;
    // One press of the key, then the frames until it is done: the camera's speed in each, and how
    // deep it stands in anything solid.
    auto      across = [&](Drive& drive, Stat& speed, const std::function<bool()>& done) {
        last = sim.Camera().Position();
        for (int i = 0; i < 400; ++i) {
            PlayerControls c;
            c.vehicle         = i == 0;
            const float     dt  = drive.Step(c);
            const glm::vec3 now = sim.Camera().Position();
            speed.Add(glm::distance(now, last) / dt);
            inWall.Add(sim.Physics().CapsulePenetration(now, 0.1f, 0.001f, Layer::Static));
            if (std::getenv("LOCO_CARCAM_TRACE")) {
                std::printf("## carcam %d phase %d dt %4.1f cam (%6.2f %5.2f %6.2f) dist %5.2f step %5.2f%c", i, static_cast<int>(sim.Player().VehiclePhase()), dt * 1000.0f, now.x, now.y, now.z,
                            sim.Camera().Distance(), glm::distance(now, last), 10);
            }
            last = now;
            if (done()) return true;
        }
        return false;
    };
    // (sim.Player() each time: a reset makes the people anew.)
    auto       onFoot = [&] { return !sim.Player().InVehicle() && sim.Player().State() == BodyState::Locomotion; };
    const bool seated = across(d, in, [&] { return sim.Player().VehiclePhase() == CarPhase::Seated; });
    d.Run(1.5f, [] { return PlayerControls{}; });
    const bool outAgain = across(d, out, onFoot);
    r.True("seated", seated);
    r.True("out again", outAgain);
    // The camera eases across: a few metres in half a second, never a leap in one frame (out of the
    // car it came in by a metre and a half in one: 30 to 40 m/s).
    r.Max("getting in: the camera's speed (most)", in.Max(), 6.0f, "m/s");
    r.Max("getting out: the camera's speed (most)", out.Max(), 6.0f, "m/s");
    r.Max("the camera in anything solid (deepest)", inWall.Max(), 0.02f, "m");
    // Backed up to a wall: the camera stands in front of it at the wheel, and getting out it still
    // does (coming in from the car's distance, it must not pass through the wall).
    const auto* strip = sim.GetLevel().FindMarker("strip");
    r.True("the drag strip is there", strip != nullptr);
    if (!strip) return;
    sim.Reset();
    Car* parked = sim.PutPlayerInCar("hatchback", {strip->pos.x, 0.0f, -215.6f}, 0.0f);
    r.True("at the wheel, backed up to the south wall", parked && sim.Player().Driving());
    if (!parked) return;
    Drive w{sim, *parked, Cadence::Alternating};
    Stat  wallOut;
    w.Run(1.5f, [] { return PlayerControls{}; });
    r.Max("backed up to a wall, at the wheel: the camera in it", sim.Physics().CapsulePenetration(sim.Camera().Position(), 0.1f, 0.001f, Layer::Static), 0.02f, "m");
    r.Info("backed up to a wall, at the wheel: the camera's distance", sim.Camera().Distance(), "m");
    inWall = Stat{};
    r.True("backed up to a wall: out again", across(w, wallOut, onFoot));
    r.Max("backed up to a wall, getting out: the camera in it (deepest)", inWall.Max(), 0.02f, "m");
    r.Max("backed up to a wall, getting out: the camera's speed (most)", wallOut.Max(), 6.0f, "m/s");
}

// Getting in and out with the pack's clips, every car: which kind of clip it takes, the hand on the
// handle while it works the door, the door's swing, the outside foot, the seat. LOCO_CAR_TRACE=1
// prints the way through it, a line a tenth of a second.
void CarClips(Simulation& sim, Report& r) {
    const bool trace = std::getenv("LOCO_CAR_TRACE") != nullptr;
    for (const char* name : kCarNames) {
        sim.Reset();
        r.prefix = name;
        Car* car = CarAt(sim, std::string("car_") + name);
        if (!car) {
            r.True("car is in the car park", false);
            continue;
        }
        Character& p = sim.Player();
        glm::vec3  start = car->vehicle.ToWorld({car->model->wheelCentre[0].x + 1.3f, 0.0f, -2.5f});
        sim.TeleportPlayer({start.x, 0.0f, start.z}, 0.0f);
        Run(sim, 0.4f, nullptr);
        const int door = car->DoorPart(0);
        Stat      handOut, handIn;
        float     opened = 0.0f, next = 0.0f, tSeated = -1.0f;
        auto      watch = [&](float t, const char* way) {
            const CarPhase ph   = p.VehiclePhase();
            const auto&    hm   = p.Skel().Map();
            const bool     outside = ph == CarPhase::OpenDoor || ph == CarPhase::ShutOut;
            const bool     inside  = ph == CarPhase::ShutIn || ph == CarPhase::GetOut;
            // The grip: a palm's length (8 cm) past the wrist, along the forearm, as the hand is aimed.
            const glm::vec3 wrist = p.BoneWorld(hm.hand[p.CarHand()]).pos, elbow = p.BoneWorld(hm.lowerArm[p.CarHand()]).pos;
            const glm::vec3 grip  = wrist + SafeNormalize(wrist - elbow, glm::vec3(0.0f, 0.0f, 1.0f)) * 0.08f;
            const float    gap  = glm::distance(grip, car->HandleWorld(0, inside));
            // (Once it has hold of it, as the game judges it: the weight eases in and out.)
            if (p.CarHandOn() > 0.95f && outside) handOut.Add(gap);
            if (p.CarHandOn() > 0.95f && inside) handIn.Add(gap);
            if (door >= 0) opened = std::max(opened, car->body.Parts()[static_cast<size_t>(door)].angle);
            if (trace && t >= next) {
                next += 0.1f;
                const glm::vec3 fl = car->vehicle.ToCar(p.BoneWorld(hm.foot[kLeft]).pos), fr = car->vehicle.ToCar(p.BoneWorld(hm.foot[kRight]).pos);
                const glm::vec3 hips = car->vehicle.ToCar(p.BoneWorld(hm.hips).pos);
                std::printf("#V %s %s %5.2f %-18s kind %-6s hand %d on %.2f gap %.3f wrist %.3f ik %.3f door %.2f in %.2f hips %5.2f %5.2f %5.2f feet %5.2f %5.2f %5.2f | %5.2f %5.2f %5.2f\n", name, way, t,
                            ToString(ph), p.CarClipKind().c_str(), static_cast<int>(p.CarHand()), p.CarHandOn(), gap, glm::distance(p.BoneWorld(hm.hand[p.CarHand()]).pos, car->HandleWorld(0, inside)), p.Metrics().carHandError,
                            door >= 0 ? car->body.Parts()[static_cast<size_t>(door)].angle : 0.0f, p.CarStepIn(), hips.x, hips.y, hips.z, fl.x, fl.y, fl.z, fr.x, fr.y, fr.z);
            }
        };
        Run(sim, 10.0f, [&](float t) {
            PlayerControls c;
            c.vehicle = t < kDt * 0.5f;
            return c;
        }, nullptr, [&](float t) {
            if (tSeated >= 0.0f) return;
            watch(t, "in ");
            if (p.VehiclePhase() == CarPhase::Seated) tSeated = t;
        });
        r.Info("kind of clip", p.CarClipKind() == "std" ? 1.0f : p.CarClipKind() == "sports" ? 2.0f : p.CarClipKind() == "van" ? 3.0f : 0.0f, "(1 std, 2 sports, 3 van)");
        r.True("gets in with the pack's clips", !p.CarClipKind().empty());
        r.True("ends up seated", p.VehiclePhase() == CarPhase::Seated);
        r.Info("time from the key to seated", tSeated, "s");
        r.Min("the door swung open (most)", Degrees(opened), 45.0f, "deg");
        r.Min("the hand holds the outside handle (ticks)", static_cast<float>(handOut.v.size()), 5.0f, "");
        r.Min("the hand holds the inside handle (ticks)", static_cast<float>(handIn.v.size()), 5.0f, "");
        r.Max("hand off the outside handle while it holds it (most)", handOut.Max(), 0.08f, "m");
        r.Max("hand off the inside handle while it holds it (most)", handIn.Max(), 0.08f, "m");
        r.Max("hips off the seat", p.Metrics().carSeatError, 0.03f, "m");
        // Out again.
        handOut = handIn = Stat{};
        next             = 0.0f;
        float tOut       = -1.0f;
        Run(sim, 8.0f, [&](float t) {
            PlayerControls c;
            c.vehicle = t < kDt * 0.5f;
            return c;
        }, nullptr, [&](float t) {
            if (tOut >= 0.0f) return;
            watch(t, "out");
            if (!p.InVehicle()) tOut = t;
        });
        r.True("back on foot", !p.InVehicle());
        r.Info("time to get out", tOut, "s");
        r.Min("the hand holds the inside handle, out (ticks)", static_cast<float>(handIn.v.size()), 5.0f, "");
        r.Min("the hand holds the outside handle, out (ticks)", static_cast<float>(handOut.v.size()), 5.0f, "");
        r.Max("hand off the inside handle while it holds it, out (most)", handIn.Max(), 0.08f, "m");
        r.Max("hand off the outside handle while it holds it, out (most)", handOut.Max(), 0.08f, "m");
        r.True("the door is shut behind", door >= 0 && car->body.Parts()[static_cast<size_t>(door)].latch == LatchState::Latched);
    }
    r.prefix.clear();
}

}  // namespace

std::vector<kit::Scenario> VehicleScenarios() {
    return {
        {"vehicle_enter_drive_exit", EnterDriveExit},
        {"vehicle_clips", CarClips},
        {"vehicle_carjack", Carjack},
        {"vehicle_bail_out", BailOut},
        {"vehicle_trunk", Trunk},
        {"vehicle_run_over", RunOver},
        {"vehicle_stations", Stations},
        {"vehicle_shoot", ShootCar},
        {"vehicle_figures", Figures},
        {"vehicle_handling", Handling},
        {"vehicle_probe", Probe},
        {"vehicle_drift", Drift},
        {"vehicle_crash_wall", CrashWall},
        {"vehicle_crash_side", CrashSide},
        {"vehicle_crash_glance", CrashGlance},
        {"vehicle_crash_roof", CrashRoof},
        {"vehicle_hinges", Hinges},
        {"vehicle_skid_marks", SkidMarks},
        {"vehicle_camera_follow", CameraFollow},
        {"vehicle_camera_get_in_out", CameraGetInOut},
    };
}

// loco_tests car <hatchback|pickup|sports|suv|truck> <rest|launch|brake|circle> [seconds] [every]
int VehicleProbe(int argc, char** argv) {
    std::string name = argc > 2 ? argv[2] : "hatchback", mode = argc > 3 ? argv[3] : "rest";
    float       seconds = argc > 4 ? static_cast<float>(std::atof(argv[4])) : 3.0f;
    int         every   = argc > 5 ? std::atoi(argv[5]) : 6;
    VehicleSpec spec    = VehicleLibrary::Hatchback();
    for (const auto& s : VehicleLibrary::All()) {
        if (s.name == name) spec = s;
    }
    Pad pad(spec);
    int i = 0;
    auto print = [&] {
        if (i++ % every) return;
        const auto& t = pad.car.Telemetry();
        Xform       o = pad.car.Origin();
        std::printf("## t=%5.2f pos=(%6.2f %6.3f %7.2f) v=%6.2f rpm=%5.0f g=%d thr=%.1f pitch=%5.2f roll=%5.2f yaw=%6.1f |", pad.time, o.pos.x, o.pos.y, o.pos.z,
                    t.speed, t.rpm, t.gear, t.throttle, Degrees(t.pitch), Degrees(t.roll), Degrees(YawOfQuat(o.rot)));
        for (int w = 0; w < 4; ++w) {
            const auto& ws = pad.car.Wheel(w);
            std::printf(" [%d x=%6.3f N=%5.0f w=%6.1f k=%5.2f a=%5.1f]", ws.grounded ? 1 : 0, ws.travel, ws.load, ws.omega, ws.slipRatio, Degrees(ws.slipAngle));
        }
        std::printf("\n");
    };
    if (mode == "rest") pad.Run(seconds, {}, print);
    if (mode == "forces") {
        pad.Run(seconds, {}, [&] {
            if (i++ % every) return;
            glm::vec3 av = pad.world.AngularVelocity(pad.car.Body()), lv = pad.car.Velocity();
            std::printf("## t=%5.2f lin=(%8.5f %8.5f %8.5f) ang=(%8.5f %8.5f %8.5f)\n", pad.time, lv.x, lv.y, lv.z, av.x, av.y, av.z);
            for (int w = 0; w < 4; ++w) {
                const auto& ws = pad.car.Wheel(w);
                glm::vec3   c  = pad.car.ToCar(ws.contact), a = pad.car.ToCar(ws.anchor);
                std::printf("##    w%d n=(%7.4f %7.4f %7.4f) F=(%8.1f %8.1f %8.1f) contact=(%7.4f %7.4f %7.4f) anchor=(%7.4f %7.4f %7.4f) anch=%d\n", w, ws.normal.x, ws.normal.y,
                            ws.normal.z, ws.force.x, ws.force.y, ws.force.z, c.x, c.y, c.z, a.x, a.y, a.z, ws.anchored ? 1 : 0);
            }
        });
    }
    if (mode == "launch") {
        pad.Run(1.0f, {});
        pad.Run(seconds, Gas(), print);
    }
    if (mode == "brake") {
        pad.Run(1.0f, {});
        while (pad.Speed() < 100.0f / 3.6f && pad.time < 60.0f) pad.Step(Gas());
        pad.Run(seconds, Brake(), print);
    }
    if (mode == "circle") {
        pad.Run(1.0f, {});
        pad.Run(seconds, Gas(0.4f, 0.55f), print);
    }
    return 0;
}
