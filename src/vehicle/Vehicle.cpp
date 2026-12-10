#include "vehicle/Vehicle.h"

namespace loco {

namespace {

constexpr float kSweepHead   = 0.22f;  // the wheel sweep starts this far above the bump stop
constexpr int   kWheelMask   = Layer::Static | Layer::Prop | Layer::Vehicle;
constexpr int   kChassisMask = Layer::Static | Layer::Prop | Layer::Vehicle | Layer::Ragdoll;
constexpr float kAirDensity  = 1.225f;
const glm::vec3 kLeftDir{1.0f, 0.0f, 0.0f};

float RpmToRad(float rpm) { return rpm * (kTwoPi / 60.0f); }
float RadToRpm(float rad) { return rad * (60.0f / kTwoPi); }

// Tyre force over peak force against slip over peak slip: rises to 1 at x = 1, then falls
// towards `slide` (a sliding tyre grips less than one at its limit).
float TyreCurve(float x, float slide) {
    const float c = 1.45f;
    const float b = 2.2460f;  // tan(pi / (2 c)): puts the peak at x = 1
    float       y = std::sin(c * std::atan(b * x));
    if (x <= 1.0f) return y;
    const float tail = 0.7616f;  // sin(c * pi / 2): where the curve ends up
    return slide + (y - tail) * (1.0f - slide) / (1.0f - tail);
}

std::vector<glm::vec3> BoxHull(const VehicleSpec& s) {
    // A lower body the length of the car and a narrower cabin on top.
    float hw = s.size.x * 0.5f, hl = s.size.z * 0.5f;
    float y0 = s.groundClearance, y1 = s.size.y * 0.58f, y2 = s.size.y;
    std::vector<glm::vec3> p;
    for (float sx : {-1.0f, 1.0f}) {
        for (float sz : {-1.0f, 1.0f}) {
            p.push_back({sx * hw * 0.92f, y0, sz * hl * 0.90f});
            p.push_back({sx * hw, y0 + 0.14f, sz * hl});
            p.push_back({sx * hw, y1, sz * hl});
        }
        p.push_back({sx * hw * 0.80f, y2, hl * 0.10f});
        p.push_back({sx * hw * 0.80f, y2, -hl * 0.52f});
    }
    return p;
}

}  // namespace

bool Vehicle::Init(PhysicsWorld& world, const VehicleSpec& spec, const Xform& origin, int index, const std::vector<glm::vec3>& hull) {
    Shutdown();
    world_ = &world;
    spec_  = spec;
    index_ = index;

    ShapeDesc shape;
    shape.type = ShapeDesc::Hull;
    for (const auto& p : hull.empty() ? BoxHull(spec) : hull) shape.points.push_back(p - spec.com);
    body_ = world.AddBody(shape, {origin.Apply(spec.com), origin.rot}, spec.mass, Layer::Vehicle, kChassisMask, {BodyKind::Vehicle, index, -1}, 0.45f, 0.03f);
    if (body_ < 0) return false;

    const float w = spec.size.x, h = spec.size.y, l = spec.size.z, m = spec.mass / 12.0f;
    world.SetInertia(body_, {m * (h * h + l * l) * spec.inertiaScale.x, m * (w * w + l * l) * spec.inertiaScale.y, m * (w * w + h * h) * spec.inertiaScale.z});
    world.SetDamping(body_, 0.0f, 0.03f);
    world.KeepAwake(body_, true);

    const float g = -world.Gravity();
    for (int a = 0; a < 2; ++a) {
        const AxleSpec& ax     = spec.axle[a];
        float           sprung = spec.StaticLoad(a, g) / g;
        float           k      = sprung * std::pow(kTwoPi * ax.frequency, 2.0f);
        float           crit   = 2.0f * std::sqrt(k * sprung);
        springRate_[a]         = k;
        damperBump_[a]         = crit * ax.dampingBump;
        damperRebound_[a]      = crit * ax.dampingRebound;
        wheelInertia_[a]       = 0.8f * ax.wheelMass * ax.radius * ax.radius;
    }
    for (auto& ws : wheels_) ws = WheelState{};
    engineOn_ = false;
    parked_   = true;
    gear_     = 1;
    engineOmega_ = 0.0f;
    engineHealth_ = 1.0f;
    steer_ = throttle_ = brake_ = 0.0f;
    shiftTimer_ = shiftCooldown_ = 0.0f;
    hasLastVelocity_ = false;
    telemetry_       = VehicleTelemetry{};
    return true;
}

void Vehicle::Shutdown() {
    if (world_ && body_ >= 0) world_->RemoveBody(body_);
    world_ = nullptr;
    body_  = -1;
}

Xform Vehicle::BodyPose() const { return world_->GetPose(body_); }

Xform Vehicle::Origin() const {
    Xform t = BodyPose();
    return {t.Apply(-spec_.com), t.rot};
}

glm::vec3 Vehicle::Velocity() const { return world_->LinearVelocity(body_); }
glm::vec3 Vehicle::PointVelocity(const glm::vec3& world) const { return world_->PointVelocity(body_, world); }

glm::vec3 Vehicle::WheelRest(int i) const {
    const AxleSpec& ax = spec_.axle[i / 2];
    return {(i % 2 == 0 ? 1.0f : -1.0f) * ax.halfTrack, ax.radius, ax.z};
}

glm::vec3 Vehicle::WheelCentre(int i) const { return Origin().Apply(WheelRest(i) + kUp * wheels_[i].travel); }

Xform Vehicle::WheelPose(int i) const {
    const WheelState& ws = wheels_[i];
    Xform             o  = Origin();
    glm::quat         r  = glm::angleAxis(ws.steer + ws.toe, kUp) * glm::angleAxis(ws.spin, kLeftDir);
    return {o.Apply(WheelRest(i) + kUp * ws.travel), glm::normalize(o.rot * r)};
}

void Vehicle::Teleport(const Xform& origin) {
    world_->SetPose(body_, {origin.Apply(spec_.com), origin.rot});
    world_->SetVelocity(body_, glm::vec3(0.0f), glm::vec3(0.0f));
    for (auto& ws : wheels_) {
        ws.omega    = 0.0f;
        ws.anchored = false;
        ws.travel   = 0.0f;
    }
    hasLastVelocity_ = false;
}

void Vehicle::SetHull(const std::vector<glm::vec3>& carSpacePoints) {
    std::vector<glm::vec3> local;
    local.reserve(carSpacePoints.size());
    for (const auto& p : carSpacePoints) local.push_back(p - spec_.com);
    world_->SetHullPoints(body_, local);
}

float Vehicle::GearRatio() const {
    if (shiftTimer_ > 0.0f || gear_ == 0) return 0.0f;
    if (gear_ < 0) return -spec_.gearbox.reverse * spec_.gearbox.finalDrive;
    return spec_.gearbox.ratios[static_cast<size_t>(gear_ - 1)] * spec_.gearbox.finalDrive;
}

void Vehicle::Drivetrain(float dt, float torque[4], float inertia[4]) {
    float share[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    switch (spec_.drive) {
        case DriveLayout::Front: share[0] = share[1] = 0.5f; break;
        case DriveLayout::Rear: share[2] = share[3] = 0.5f; break;
        case DriveLayout::All:
            share[0] = share[1] = spec_.frontShare * 0.5f;
            share[2] = share[3] = (1.0f - spec_.frontShare) * 0.5f;
            break;
    }
    float wheelOmega = 0.0f;
    for (int i = 0; i < 4; ++i) {
        torque[i]  = 0.0f;
        inertia[i] = wheelInertia_[i / 2];
        wheelOmega += share[i] * wheels_[i].omega;
    }
    const EngineSpec& e    = spec_.engine;
    const float       idle = RpmToRad(e.idleRpm), red = RpmToRad(e.redlineRpm);
    if (!engineOn_ || engineHealth_ <= 0.0f) {
        engineOmega_ += (0.0f - engineOmega_) * Damp(4.0f, dt);
        clutchLocked_ = false;
        return;
    }
    float thr = throttle_ * (1.0f - aidCut_);
    if (spec_.tractionControl) {
        // Back off while a driven wheel spins.
        float worst = 0.0f;
        for (int i = 0; i < 4; ++i) {
            if (share[i] > 0.0f && wheels_[i].grounded) worst = std::max(worst, std::abs(wheels_[i].slipRatio));
        }
        // (A car that is let slide needs its wheels to spin to do it.)
        thr *= 1.0f - 0.75f * Saturate((worst - 0.14f - 1.2f * spec_.slideAllow) / 0.12f);
    }
    // A hurt engine gives less, and misses more the worse it gets.
    float health = 0.35f + 0.65f * engineHealth_;
    float ratio  = GearRatio();
    float locked = wheelOmega * ratio;  // engine speed with the clutch fully home
    float total  = 0.0f;
    if (ratio != 0.0f && locked >= idle * 1.02f) {
        clutchLocked_ = true;
        engineOmega_  = locked;
        float drive   = locked < red ? thr * e.Torque(RadToRpm(locked)) * health : 0.0f;  // the limiter cuts at the redline
        float drag    = (1.0f - thr) * e.brakeTorque * (locked / red);
        total         = (drive - drag) * ratio * spec_.gearbox.efficiency;
        for (int i = 0; i < 4; ++i) inertia[i] += e.inertia * ratio * ratio * share[i];
    } else {
        // Pulling away, or out of gear: the clutch slips and the engine sits where the throttle
        // holds it.
        clutchLocked_ = false;
        float target  = idle + thr * ((ratio == 0.0f ? red * 0.96f : RpmToRad(e.launchRpm)) - idle);
        engineOmega_ += (target - engineOmega_) * Damp(ratio == 0.0f ? 5.0f : 9.0f, dt);
        if (ratio != 0.0f) total = thr * e.Torque(RadToRpm(engineOmega_)) * health * ratio * spec_.gearbox.efficiency;
    }
    for (int i = 0; i < 4; ++i) torque[i] = total * share[i];
    // Limited-slip differential: a torque that resists the two wheels of an axle turning at
    // different speeds.
    if (spec_.diffLock > 0.0f) {
        for (int a = 0; a < 2; ++a) {
            int l = a * 2, r = l + 1;
            if (share[l] <= 0.0f) continue;
            float t = std::clamp(spec_.diffLock * 420.0f * (wheels_[l].omega - wheels_[r].omega), -spec_.diffLock * 1400.0f, spec_.diffLock * 1400.0f);
            torque[l] -= t;
            torque[r] += t;
        }
    }
}

void Vehicle::PreTick(float dt) {
    if (!Valid()) return;
    PhysicsWorld&   w    = *world_;
    const Xform     T    = w.GetPose(body_);
    const glm::vec3 up   = T.rot * kUp, fwd = T.rot * kFwd;
    const float     g    = -w.Gravity();

    // ---- 1. Suspension: where each wheel is and how hard it presses down ----------------------
    float spring[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 4; ++i) {
        WheelState&     ws = wheels_[i];
        const int       a  = i / 2;
        const AxleSpec& ax = spec_.axle[a];
        ws.grounded   = false;
        ws.load       = 0.0f;
        ws.force      = glm::vec3(0.0f);
        ws.groundBody = -1;
        float droop   = std::max(-ax.travelDown, ws.travel - 2.5f * dt);
        if (ws.detached) {
            ws.travel = droop;
            continue;
        }
        const float     r    = ax.radius * ws.radiusScale;
        const float     sink = ax.radius - r;  // a flat tyre lets the hub down
        const glm::vec3 rest = WheelRest(i) - spec_.com;
        const float     top  = ax.travelUp + kSweepHead;
        const float     len  = top + ax.travelDown + sink;
        const glm::quat rot  = T.rot * glm::angleAxis(ws.steer + ws.toe, kUp);
        const glm::vec3 roll = rot * kFwd, axle = rot * kLeftDir;
        // The wheel as a fan of rays in its own plane, each as long as the tyre is deep at that
        // point of its arc: on flat ground they all agree, on a kerb the front ones lift the wheel
        // before the hub reaches it, the way a round wheel climbs. (A swept cylinder would be the
        // exact shape, but convex sweeps against large flat boxes are too noisy to hang a spring on.)
        struct Probe {
            float along, across;
        };
        static const Probe probes[] = {{0.0f, 0.0f}, {0.0f, 0.42f}, {0.0f, -0.42f}, {0.45f, 0.0f}, {-0.45f, 0.0f}, {0.80f, 0.0f}, {-0.80f, 0.0f}};
        float  x = -1e9f;
        RayHit hit;
        for (const Probe& pr : probes) {
            float     o    = pr.along * r, deep = std::sqrt(r * r - o * o);
            glm::vec3 from = T.Apply(rest + kUp * top) + roll * o + axle * (pr.across * ax.width);
            RayHit    h;
            if (!w.Raycast(from, from - up * (len + deep), h, kWheelMask, body_)) continue;
            float xi = top - (h.fraction * (len + deep) - deep);
            if (pr.along != 0.0f && xi > ax.travelUp + 0.03f) continue;  // too tall to roll over: that is for the body to hit
            if (xi > x + 0.002f) {
                x   = xi;
                hit = h;
                if (pr.along != 0.0f) hit.normal = SafeNormalize(T.Apply(rest + kUp * xi) - h.point, h.normal);  // the tyre presses along its radius
            }
        }
        if (!hit.hit || x < -(ax.travelDown + sink) || glm::dot(hit.normal, up) < 0.2f) {
            ws.travel = droop;
            continue;
        }
        const float k  = springRate_[a];
        float       f  = spec_.StaticLoad(a, g) + k * x;
        if (x > ax.travelUp) f += 9.0f * k * (x - ax.travelUp);  // bump stop
        glm::vec3 ground = w.Mass(hit.body) > 0.0f ? w.PointVelocity(hit.body, hit.point) : glm::vec3(0.0f);
        float     vn     = glm::dot(w.PointVelocity(body_, hit.point) - ground, up);  // > 0: the body is rising off the wheel
        f -= (vn < 0.0f ? damperBump_[a] : damperRebound_[a]) * vn;
        ws.travel     = std::min(x, ax.travelUp + 0.02f);
        ws.grounded   = true;
        ws.contact    = hit.point;
        ws.normal     = hit.normal;
        ws.groundBody = hit.body;
        ws.surface    = std::clamp(w.Friction(hit.body) / 0.9f, 0.04f, 1.25f);
        spring[i]     = f;
    }
    for (int a = 0; a < 2; ++a) {
        int   l = a * 2, r = l + 1;
        float bar = spec_.axle[a].antiRoll * springRate_[a] * (wheels_[l].travel - wheels_[r].travel);
        if (wheels_[l].grounded) spring[l] += bar;
        if (wheels_[r].grounded) spring[r] -= bar;
    }

    // ---- 2. Driveline: torque at each wheel ---------------------------------------------------
    float drive[4], inertia[4];
    Drivetrain(dt, drive, inertia);

    // ---- 3. Tyres -----------------------------------------------------------------------------
    const float handbrake = std::max(input_.handbrake, parked_ ? 1.0f : 0.0f);
    for (int i = 0; i < 4; ++i) {
        WheelState&     ws = wheels_[i];
        const int       a  = i / 2;
        const AxleSpec& ax = spec_.axle[a];
        const float     r  = ax.radius * ws.radiusScale;
        const float     I  = inertia[i];
        const float     staticLoad = spec_.StaticLoad(a, g);
        float           N  = 0.0f;
        if (ws.grounded) {
            N       = std::clamp(spring[i], 0.0f, staticLoad * 8.0f) * std::max(glm::dot(ws.normal, up), 0.0f);
            ws.load = N;
        }
        // Spin the wheel as if it were off the ground: drive first, then the brakes, which can
        // stop it but never turn it backwards.
        float brakeT = brake_ * ax.brakeTorque * (a == 1 ? aidRearBrake_ : 1.0f) + aidBrake_[i];
        if (spec_.abs && brake_ > 0.0f && ws.grounded && ws.slipRatio < -0.16f && std::abs(telemetry_.speed) > 3.0f) brakeT *= 0.25f;
        if (ax.handbrake) brakeT += handbrake * ax.brakeTorque * 1.3f;
        const bool braked = brakeT > 1.0f;  // a brake is on (rolling resistance alone never holds a car)
        brakeT += spec_.rollResistance * N * r + (ws.burst ? 0.06f * N * r : 0.0f);
        float wFree = ws.omega + drive[i] / I * dt;
        float dw    = brakeT / I * dt;
        bool  held  = std::abs(wFree) <= dw;
        wFree       = held ? 0.0f : wFree - std::copysign(dw, wFree);
        held        = held && braked;
        if (!ws.grounded || N <= 0.0f) {
            ws.omega = wFree * (1.0f - 0.2f * dt);
            ws.spin  = std::fmod(ws.spin + ws.omega * dt, kTwoPi);
            ws.slipRatio = ws.slipAngle = ws.slide = 0.0f;
            ws.anchored = false;
            continue;
        }
        const glm::vec3 n      = ws.normal;
        const glm::quat rot    = T.rot * glm::angleAxis(ws.steer + ws.toe, kUp);
        const glm::vec3 wf     = SafeNormalize((rot * kFwd) - n * glm::dot(rot * kFwd, n), fwd);
        const glm::vec3 wl     = glm::cross(n, wf);
        const bool      moving = w.Mass(ws.groundBody) > 0.0f;  // standing on something that can move
        const glm::vec3 ground = moving ? w.PointVelocity(ws.groundBody, ws.contact) : glm::vec3(0.0f);
        const glm::vec3 v      = w.PointVelocity(body_, ws.contact) - ground;
        const float     vLong  = glm::dot(v, wf), vLat = glm::dot(v, wl);

        float mu = ax.grip * ws.surface * ws.gripScale * (ws.burst ? 0.55f : 1.0f);
        mu *= std::clamp(1.0f - 0.10f * (N / staticLoad - 1.0f), 0.72f, 1.08f);  // a tyre loaded twice as hard does not grip twice as much
        const float peak   = mu * N;
        const float share  = std::clamp(N / g, 15.0f, spec_.mass);  // how much of the car this tyre carries, kg
        const float vref   = std::max(std::abs(vLong), 3.0f);
        const float kx     = 1.0f / (vref * ax.peakSlipRatio), ky = 1.0f / (vref * std::tan(ax.peakSlipAngle));
        const float sFree  = wFree * r - vLong;   // slip speed if the tyre pushed nothing
        const float give   = dt * (r * r / I + 1.0f / share);  // slip speed removed per newton this step
        const float sy     = vLat * ky;
        // Traction force and slip have to agree at the end of the step, not at its start (a wheel
        // is light: judged at the start, any brake torque looks like a locked wheel). Search down
        // from the largest force for the first one the tyre can actually give.
        auto tyre = [&](float fx, float& sigma) {
            float sx = (sFree - fx * give) * kx;
            sigma    = std::sqrt(sx * sx + sy * sy);
            return sigma > 1e-6f ? peak * TyreCurve(sigma, ax.slideGrip) * sx / sigma : 0.0f;
        };
        const float sign = sFree >= 0.0f ? 1.0f : -1.0f;
        float       hi   = std::min(std::abs(sFree) / give, peak), lo = 0.0f, sigma = 0.0f;
        {
            const int steps = 8;
            float     prev  = hi;
            bool      found = false;
            for (int k = 0; k <= steps && !found; ++k) {
                float f = hi * (1.0f - static_cast<float>(k) / steps);
                if (sign * tyre(sign * f, sigma) >= f) {
                    lo    = f;
                    hi    = prev;
                    found = true;
                }
                prev = f;
            }
            if (!found) hi = lo = 0.0f;
            for (int k = 0; k < 10 && hi - lo > 1.0f; ++k) {
                float mid = 0.5f * (lo + hi);
                (sign * tyre(sign * mid, sigma) >= mid ? lo : hi) = mid;
            }
        }
        float fx = sign * lo;
        tyre(fx, sigma);
        float fy = sigma > 1e-6f ? -peak * TyreCurve(sigma, ax.slideGrip) * sy / sigma : 0.0f;
        float capY = share * std::abs(vLat) / dt * 0.5f;  // never more than what stops the sideways slide this step
        fy         = std::clamp(fy, -capY, capY);

        // Standing still: velocity-based friction lets a car creep down a slope a millimetre at
        // a time. Hold the contact patch to a point on the ground with a stiff spring instead.
        const bool slow = !moving && std::abs(vLong) < 0.6f && std::abs(vLat) < 0.5f && std::abs(sFree) < 0.8f;
        if (slow) {
            if (!ws.anchored) {
                ws.anchored = true;
                ws.anchor   = ws.contact;
            }
            const float w0 = 22.0f, ka = share * w0 * w0, ca = 2.0f * share * w0;
            glm::vec3   d  = ws.anchor - ws.contact;
            d -= n * glm::dot(d, n);
            if (!held) {
                // The wheel is free to roll: the anchor rolls with it and only holds sideways.
                ws.anchor -= wf * glm::dot(d, wf);
                d = wl * glm::dot(d, wl);
            }
            float ay = ka * glm::dot(d, wl) - ca * vLat;
            float axl = held ? ka * glm::dot(d, wf) - ca * vLong : fx;
            float mag = std::sqrt(ay * ay + (held ? axl * axl : 0.0f));
            if (mag > peak) {
                // Past what the tyre holds: it slips, and the anchor is dragged along.
                float s = peak / mag;
                ay *= s;
                if (held) axl *= s;
                ws.anchor = ws.contact + d * s;
            }
            fy = ay;
            fx = axl;
        } else {
            ws.anchored = false;
        }

        ws.omega = held && slow ? 0.0f : wFree - fx * r * dt / I;
        ws.spin  = std::fmod(ws.spin + ws.omega * dt, kTwoPi);
        ws.slipRatio = (ws.omega * r - vLong) / vref;
        ws.slipAngle = std::atan2(vLat, std::max(std::abs(vLong), 1.0f));
        ws.slide     = glm::length(v) > 1.0f || std::abs(ws.omega * r) > 1.5f ? Saturate((sigma - 1.0f) / 1.5f) : 0.0f;
        ws.force     = n * N + wf * fx + wl * fy;
        w.ApplyImpulse(body_, ws.force * dt, ws.contact);
        if (moving) w.ApplyImpulse(ws.groundBody, -ws.force * dt, ws.contact);
    }

    // ---- 4. Air -------------------------------------------------------------------------------
    const glm::vec3 vel   = w.LinearVelocity(body_);
    const float     speed = glm::length(vel);
    if (speed > 0.5f) {
        w.ApplyCentralImpulse(body_, -vel * (0.5f * kAirDensity * spec_.dragArea * speed * dt));
        if (spec_.liftArea > 0.0f) {
            float vz   = glm::dot(vel, fwd);
            float down = 0.5f * kAirDensity * spec_.liftArea * vz * vz;
            for (int a = 0; a < 2; ++a) {
                float     part = a == 0 ? spec_.liftBalance : 1.0f - spec_.liftBalance;
                glm::vec3 at   = T.Apply(glm::vec3(0.0f, 0.0f, spec_.axle[a].z - spec_.com.z));
                w.ApplyImpulse(body_, -up * (down * part * dt), at);
            }
        }
    }
}

void Vehicle::Update(float dt) {
    if (!Valid()) return;
    const Xform     T   = BodyPose();
    const glm::vec3 up  = T.rot * kUp, fwd = T.rot * kFwd, left = T.rot * kLeftDir;
    const glm::vec3 vel = Velocity();
    const float     vz  = glm::dot(vel, fwd);

    // Pedals: which one is the brake depends on the way the car is set to go.
    const float f = Saturate(input_.forward), b = Saturate(input_.backward);
    shiftTimer_    = std::max(0.0f, shiftTimer_ - dt);
    shiftCooldown_ = std::max(0.0f, shiftCooldown_ - dt);
    if (!engineOn_) {
        // Nobody driving: a car left rolling slows down on its own (in gear, engine off).
        throttle_ = 0.0f;
        brake_    = std::max(std::max(f, b), 0.22f);
    } else if (gear_ >= 0) {
        throttle_ = f;
        brake_    = b;
        if (b > 0.1f && f < 0.1f && vz < 0.6f && shiftTimer_ <= 0.0f) {
            gear_       = -1;
            shiftTimer_ = 0.12f;
        }
    } else {
        throttle_ = b;
        brake_    = f;
        if (f > 0.1f && b < 0.1f && vz > -0.6f && shiftTimer_ <= 0.0f) {
            gear_       = 1;
            shiftTimer_ = 0.12f;
        }
    }

    // Stopped with the feet off the pedals: the gearbox holds the car, as an automatic in "P"
    // (or a driver resting a foot on the brake) does.
    if (throttle_ < 0.02f && std::abs(vz) < 0.35f && glm::length(vel) < 0.5f) brake_ = std::max(brake_, 0.7f);

    // Automatic gearbox.
    const GearboxSpec& gb = spec_.gearbox;
    if (engineOn_ && gear_ >= 1 && shiftTimer_ <= 0.0f && shiftCooldown_ <= 0.0f) {
        float share[4] = {0, 0, 0, 0};
        if (spec_.drive != DriveLayout::Rear) share[0] = share[1] = spec_.drive == DriveLayout::All ? spec_.frontShare * 0.5f : 0.5f;
        if (spec_.drive != DriveLayout::Front) share[2] = share[3] = spec_.drive == DriveLayout::All ? (1.0f - spec_.frontShare) * 0.5f : 0.5f;
        float wheelOmega = 0.0f, slip = 0.0f;
        bool  grip = false;
        for (int i = 0; i < 4; ++i) {
            wheelOmega += share[i] * wheels_[i].omega;
            if (share[i] > 0.0f && wheels_[i].grounded) {
                grip = true;
                slip = std::max(slip, std::abs(wheels_[i].slipRatio));
            }
        }
        float rpm  = RadToRpm(engineOmega_);
        float up2  = Lerp(0.60f, 1.0f, throttle_) * gb.upRpm;
        float down = Lerp(1.0f, 1.65f, throttle_) * gb.downRpm;
        int   n    = static_cast<int>(gb.ratios.size());
        auto  shift = [&](int to) {
            gear_          = to;
            shiftTimer_    = gb.shiftTime;
            shiftCooldown_ = gb.shiftTime + 0.45f;
        };
        if (clutchLocked_ && rpm > up2 && gear_ < n && grip && slip < 0.35f) {
            shift(gear_ + 1);
        } else if (gear_ > 1) {
            float lower = RadToRpm(wheelOmega * gb.ratios[static_cast<size_t>(gear_ - 2)] * gb.finalDrive);
            if (rpm < down && lower < gb.upRpm * 0.90f) shift(gear_ - 1);
        }
    }

    // Steering: rate limited, less lock the faster the car goes, quicker back to the centre.
    {
        float speed  = glm::length(vel);
        float target = std::clamp(input_.steer, -1.0f, 1.0f) / (1.0f + (speed / spec_.steerFade) * (speed / spec_.steerFade));
        // ---- The driver's helpers (VehicleSpec::stability) ----
        const float aidWant = input_.handbrake > 0.3f || parked_ ? 0.0f : 1.0f;
        aidOn_ += std::clamp(aidWant - aidOn_, -dt * 20.0f, dt * 2.0f);
        const float aid   = spec_.stability * aidOn_ * Saturate((vz - 3.0f) / 4.0f);  // (going forwards, above walking pace)
        const float lock  = std::max(spec_.axle[0].maxSteer, 1e-3f), base = spec_.Wheelbase();
        const float yaw   = glm::dot(world_->AngularVelocity(body_), up);  // + : turning left
        // How far sideways the rear axle goes, as an angle (+ : to the left). At the rear axle, not at
        // the car's middle: in a tight turn the middle goes sideways by the turn itself, the rear
        // wheels only when they slide.
        const float rearZ = spec_.com.z - spec_.axle[1].z;
        const float beta  = speed > 2.0f ? std::atan2(glm::dot(vel, left) - yaw * rearZ, std::max(std::abs(vz), 2.0f)) : 0.0f;
        const float muG   = 0.5f * (spec_.axle[0].grip + spec_.axle[1].grip) * 9.81f;
        for (float& b : aidBrake_) b = 0.0f;
        aidCut_ = 0.0f, aidRearBrake_ = 1.0f;
        const float allow = spec_.slideAllow;
        if (aid > 0.0f) {
            // 1. No more lock than the front tyres can use: the angle that turns the car as hard as
            // its tyres hold at this speed, and the slip angle at which they hold most.
            const float useful = std::atan(base * muG / std::max(speed * speed, 1.0f)) + spec_.axle[0].peakSlipAngle * 1.05f;
            const float most   = glm::mix(1.0f, std::min(useful / lock, 1.0f), aid);
            target             = std::clamp(target, -most, most);
            // 2. Into the slide: the front wheels are turned the way the car is really going.
            const float slide = std::copysign(std::max(std::abs(beta) - Radians(1.5f), 0.0f), beta);
            target            = std::clamp(target + aid * 1.2f * slide / lock, -1.0f, 1.0f);
            // 3. One wheel braked to turn the car back into line. What it should be turning at, by
            // the wheel and the speed, and no more than its tyres could hold.
            const float limit  = 0.9f * muG / std::max(speed, 3.0f);
            const float should = std::clamp(speed * std::tan(steer_ * lock) / base, -limit, limit);
            const float over   = std::copysign(std::max(std::abs(beta) - Radians(2.5f) - allow, 0.0f), beta);
            // + : it needs turning to the right (it turns left more than it should, or its tail is out to the right).
            // (Inside the slide it is let have, a car turning faster than its front wheels ask is the
            // slide itself: that is left alone.)
            const float inSlide = allow > 0.0f ? Saturate(std::abs(beta) / Radians(2.5f) - 1.0f) * (1.0f - Saturate((std::abs(beta) - allow) / Radians(4.0f))) : 0.0f;
            const float need    = std::clamp(1.4f * (yaw - should) * (1.0f - inSlide) - 5.0f * over, -1.0f, 1.0f);
            // (With the pedal hard down the four wheels are at their limit already: a little turning
            // is left alone there, or the helper's one wheel pulls the car aside.)
            const float quiet = brake_ > 0.5f ? 0.10f : 0.02f;
            // (What a driver's hands do without thinking: a car that turns a little with the wheel
            // straight, braking hard, is held straight with the wheel.)
            if (std::abs(input_.steer) < 0.05f) target = std::clamp(target - aid * 0.30f * yaw / lock, -0.2f, 0.2f);
            if (std::abs(need) > quiet) {
                const bool  right = need > 0.0f;
                // Turning more than asked (or sliding): the front wheel on the outside of the turn.
                // Less than asked: the rear wheel on the inside.
                const bool  tooMuch = std::abs(yaw) > std::abs(should) || yaw * should < 0.0f || std::abs(over) > 0.0f;
                const int   wheel   = tooMuch ? (right ? 1 : 0) : (right ? 3 : 2);
                const float size    = Saturate((std::abs(need) - quiet) / 0.5f);
                aidBrake_[wheel]    = aid * size * spec_.axle[tooMuch ? 0 : 1].brakeTorque * (tooMuch ? 0.75f : 0.45f);
            }
            // 4. And the throttle eased while it slides, and the rear brakes with it: braked hard in a
            // corner, the rear wheels have little weight on them and none of their grip left to hold the tail.
            aidRearBrake_ = 1.0f - aid * 0.85f * Saturate((std::abs(beta) - Radians(1.5f)) / Radians(4.0f));
            aidCut_ = aid * 0.9f * Saturate((std::abs(beta) - Radians(3.5f) - allow) / Radians(6.0f));
        }
        bool  back   = std::abs(target) < std::abs(steer_) || target * steer_ < 0.0f;
        float rate   = (back ? spec_.steerReturn : spec_.steerSpeed) * dt;
        steer_ += std::clamp(target - steer_, -rate, rate);
        float delta = steer_ * spec_.axle[0].maxSteer;
        float wb    = spec_.Wheelbase(), ht = spec_.axle[0].halfTrack;
        if (std::abs(delta) > 1e-4f) {
            // Ackermann: the inner wheel follows a tighter circle.
            float radius = wb / std::tan(std::abs(delta));
            float inner  = std::atan(wb / std::max(radius - ht, 0.5f)), outer = std::atan(wb / (radius + ht));
            wheels_[0].steer = delta > 0.0f ? inner : -outer;
            wheels_[1].steer = delta > 0.0f ? outer : -inner;
        } else {
            wheels_[0].steer = wheels_[1].steer = 0.0f;
        }
        float rear = steer_ * spec_.axle[1].maxSteer;
        wheels_[2].steer = wheels_[3].steer = rear;
    }

    // Telemetry.
    VehicleTelemetry& t = telemetry_;
    t.speed    = vz;
    t.speedKmh = glm::length(vel) * 3.6f;
    t.rpm      = RadToRpm(engineOmega_);
    t.gear     = gear_;
    t.throttle = throttle_;
    t.brake    = brake_;
    if (hasLastVelocity_ && dt > 0.0f) {
        glm::vec3 a   = (vel - lastVelocity_) / dt;
        glm::vec3 car{glm::dot(a, left), glm::dot(a, up), glm::dot(a, fwd)};
        t.accel += (car - t.accel) * Damp(12.0f, dt);
    }
    lastVelocity_    = vel;
    hasLastVelocity_ = true;
    t.lateralG       = t.accel.x / 9.81f;
    t.longitudinalG  = t.accel.z / 9.81f;
    t.roll           = std::asin(std::clamp(left.y, -1.0f, 1.0f));
    t.pitch          = std::asin(std::clamp(fwd.y, -1.0f, 1.0f));
    t.yawRate        = glm::dot(world_->AngularVelocity(body_), up);
    t.sideSlip       = glm::length(vel) > 2.0f ? std::atan2(glm::dot(vel, left), std::abs(vz)) : 0.0f;
    t.wheelsOnGround = 0;
    for (const auto& ws : wheels_) t.wheelsOnGround += ws.grounded ? 1 : 0;
    t.airTime    = t.wheelsOnGround == 0 ? t.airTime + dt : 0.0f;
    t.upsideDown = up.y < -0.3f;
}

namespace VehicleLibrary {

// The numbers the models give (wheel places and sizes, body size) are written here as they are in
// the model files, so that a spec drives the same with or without its model (FitSpecToModel).
VehicleSpec Hatchback() {
    VehicleSpec s;
    s.name  = "hatchback";
    s.slideAllow = Radians(6.0f);
    s.mass  = 1180.0f;
    s.size  = {1.60f, 1.24f, 3.95f};
    s.com   = {0.0f, 0.55f, 0.22f};
    s.frontWeight = 0.59f, s.comHeight = 0.55f;
    s.drive = DriveLayout::Front;
    AxleSpec& f = s.axle[0];
    f.z = 1.19f, f.halfTrack = 0.705f, f.radius = 0.268f, f.width = 0.200f, f.wheelMass = 15.0f;
    f.frequency = 1.12f, f.dampingBump = 0.30f, f.dampingRebound = 0.55f, f.travelUp = 0.09f, f.travelDown = 0.11f, f.antiRoll = 0.29f;
    f.maxSteer = Radians(35.0f), f.brakeTorque = 2100.0f, f.grip = 1.0f, f.peakSlipAngle = Radians(8.5f), f.slideGrip = 0.82f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.19f, r.frequency = 1.26f, r.antiRoll = 0.15f, r.maxSteer = 0.0f, r.brakeTorque = 1050.0f, r.handbrake = true, r.grip = 1.02f;
    s.engine.torque     = {{1000, 130}, {2000, 165}, {4000, 178}, {5500, 165}, {6500, 132}};
    s.engine.redlineRpm = 6500.0f;
    s.engine.launchRpm  = 2400.0f;
    s.gearbox.ratios    = {3.55f, 1.95f, 1.30f, 0.97f, 0.76f};
    s.gearbox.finalDrive = 4.1f;
    s.gearbox.upRpm      = 6000.0f;
    s.dragArea           = 0.66f;
    s.tractionControl    = true;
    return s;
}

VehicleSpec Pickup() {
    VehicleSpec s;
    s.name  = "pickup";
    s.slideAllow = Radians(14.0f);
    s.mass  = 1780.0f;
    s.size  = {1.58f, 1.26f, 4.29f};
    s.com   = {0.0f, 0.64f, 0.13f};
    s.frontWeight = 0.55f, s.comHeight = 0.64f;
    s.groundClearance = 0.20f;
    s.inertiaScale    = {1.0f, 1.05f, 1.1f};
    s.drive = DriveLayout::Rear;
    s.diffLock = 0.35f;
    AxleSpec& f = s.axle[0];
    f.z = 1.276f, f.halfTrack = 0.663f, f.radius = 0.307f, f.width = 0.187f, f.wheelMass = 24.0f;
    f.frequency = 1.03f, f.dampingBump = 0.26f, f.dampingRebound = 0.48f, f.travelUp = 0.14f, f.travelDown = 0.17f, f.antiRoll = 0.14f;
    f.maxSteer = Radians(34.0f), f.brakeTorque = 2600.0f, f.grip = 0.92f, f.peakSlipAngle = Radians(10.5f), f.slideGrip = 0.84f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.276f, r.frequency = 1.30f, r.antiRoll = 0.07f, r.maxSteer = 0.0f, r.brakeTorque = 950.0f, r.handbrake = true, r.grip = 0.92f, r.slideGrip = 0.88f;
    s.engine.torque      = {{800, 270}, {1800, 340}, {3500, 365}, {4800, 325}, {5600, 270}};
    s.engine.idleRpm     = 700.0f;
    s.engine.redlineRpm  = 5600.0f;
    s.engine.inertia     = 0.35f;
    s.engine.brakeTorque = 110.0f;
    s.engine.launchRpm   = 1900.0f;
    s.gearbox.ratios     = {4.0f, 2.4f, 1.5f, 1.0f, 0.75f};
    s.gearbox.finalDrive = 3.7f;
    s.gearbox.upRpm      = 5100.0f;
    s.gearbox.downRpm    = 1700.0f;
    s.gearbox.shiftTime  = 0.38f;
    s.dragArea           = 1.15f;
    s.steerSpeed         = 2.4f;
    s.steerFade          = 22.0f;
    s.crush.depthPerMs   = 0.016f;
    s.crush.maxDepth     = 0.45f;
    s.engine.cylinders   = 6;
    return s;
}

VehicleSpec Sports() {
    VehicleSpec s;
    s.name  = "sports";
    s.slideAllow = Radians(24.0f);
    s.mass  = 1380.0f;
    s.size  = {2.18f, 1.01f, 4.36f};
    s.com   = {0.0f, 0.42f, -0.10f};
    s.frontWeight = 0.45f, s.comHeight = 0.42f, s.engineRear = true;
    s.groundClearance = 0.11f;
    s.inertiaScale    = {0.9f, 0.85f, 0.9f};
    s.drive = DriveLayout::Rear;
    s.diffLock = 0.55f;
    AxleSpec& f = s.axle[0];
    f.z = 1.272f, f.halfTrack = 0.821f, f.radius = 0.322f, f.width = 0.277f, f.wheelMass = 17.0f;
    f.frequency = 1.78f, f.dampingBump = 0.36f, f.dampingRebound = 0.70f, f.travelUp = 0.07f, f.travelDown = 0.08f, f.antiRoll = 0.25f;
    f.maxSteer = Radians(30.0f), f.brakeTorque = 3300.0f, f.grip = 1.25f, f.peakSlipAngle = Radians(6.0f), f.slideGrip = 0.78f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.272f, r.halfTrack = 0.852f, r.radius = 0.360f, r.width = 0.373f, r.wheelMass = 21.0f, r.frequency = 1.95f, r.antiRoll = 0.19f, r.maxSteer = 0.0f;
    r.brakeTorque = 2300.0f, r.handbrake = true, r.grip = 1.30f;
    s.engine.torque      = {{1500, 300}, {3000, 400}, {5000, 440}, {7000, 420}, {8200, 360}};
    s.engine.idleRpm     = 950.0f;
    s.engine.redlineRpm  = 8200.0f;
    s.engine.inertia     = 0.14f;
    s.engine.brakeTorque = 70.0f;
    s.engine.launchRpm   = 4200.0f;
    s.gearbox.ratios     = {3.2f, 2.1f, 1.5f, 1.15f, 0.92f, 0.76f};
    s.gearbox.finalDrive = 3.6f;
    s.gearbox.upRpm      = 7800.0f;
    s.gearbox.downRpm    = 3600.0f;
    s.gearbox.shiftTime  = 0.14f;
    s.dragArea           = 0.62f;
    s.liftArea           = 0.9f;
    s.steerSpeed         = 4.2f;
    s.steerFade          = 34.0f;
    s.crush.depthPerMs   = 0.023f;
    s.engine.cylinders   = 8;
    return s;
}

VehicleSpec Suv() {
    VehicleSpec s;
    s.name  = "suv";
    s.slideAllow = Radians(8.0f);
    s.mass  = 2050.0f;
    s.size  = {1.82f, 1.47f, 4.21f};
    s.com   = {0.0f, 0.72f, 0.10f};
    s.frontWeight = 0.54f, s.comHeight = 0.72f;
    s.groundClearance = 0.22f;
    s.drive = DriveLayout::All;
    s.frontShare = 0.4f, s.diffLock = 0.25f;
    AxleSpec& f = s.axle[0];
    f.z = 1.323f, f.halfTrack = 0.780f, f.radius = 0.351f, f.width = 0.231f, f.wheelMass = 28.0f;
    f.frequency = 1.12f, f.dampingBump = 0.28f, f.dampingRebound = 0.52f, f.travelUp = 0.12f, f.travelDown = 0.14f, f.antiRoll = 0.21f;
    f.maxSteer = Radians(34.0f), f.brakeTorque = 2800.0f, f.grip = 0.97f, f.peakSlipAngle = Radians(9.5f), f.slideGrip = 0.83f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.323f, r.frequency = 1.28f, r.antiRoll = 0.13f, r.maxSteer = 0.0f, r.brakeTorque = 1700.0f, r.handbrake = true, r.grip = 0.95f;
    s.engine.torque      = {{1000, 300}, {2000, 420}, {3800, 440}, {5200, 400}, {6200, 330}};
    s.engine.redlineRpm  = 6200.0f;
    s.engine.inertia     = 0.26f;
    s.engine.brakeTorque = 80.0f;
    s.engine.launchRpm   = 2200.0f;
    s.gearbox.ratios     = {4.0f, 2.4f, 1.55f, 1.0f, 0.76f};
    s.gearbox.finalDrive = 3.7f;
    s.gearbox.upRpm      = 5700.0f;
    s.gearbox.downRpm    = 1900.0f;
    s.gearbox.shiftTime  = 0.32f;
    s.dragArea           = 0.95f;
    s.steerSpeed         = 2.8f;
    s.steerFade          = 24.0f;
    s.tractionControl    = true;
    s.engine.cylinders   = 6;
    return s;
}

// A box truck, empty: three times a car's weight on tall tyres, a slow diesel, long gearing.
VehicleSpec Truck() {
    VehicleSpec s;
    s.name  = "truck";
    s.mass  = 5600.0f;
    s.size  = {2.38f, 3.12f, 7.32f};
    s.com   = {0.0f, 1.20f, 0.0f};
    s.frontWeight = 0.50f, s.comHeight = 1.20f;
    s.groundClearance = 0.26f;
    s.inertiaScale    = {1.0f, 1.0f, 1.1f};
    s.drive = DriveLayout::Rear;
    s.diffLock = 0.3f;
    AxleSpec& f = s.axle[0];
    f.z = 1.981f, f.halfTrack = 0.886f, f.radius = 0.432f, f.width = 0.247f, f.wheelMass = 55.0f;
    f.frequency = 1.44f, f.dampingBump = 0.30f, f.dampingRebound = 0.55f, f.travelUp = 0.10f, f.travelDown = 0.12f, f.antiRoll = 0.21f;
    f.maxSteer = Radians(40.0f), f.brakeTorque = 9000.0f, f.grip = 0.85f, f.peakSlipAngle = Radians(11.0f), f.slideGrip = 0.85f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.981f, r.halfTrack = 0.830f, r.radius = 0.433f, r.width = 0.476f, r.wheelMass = 95.0f;  // twin tyres on each side
    r.frequency = 1.71f, r.antiRoll = 0.14f, r.maxSteer = 0.0f, r.brakeTorque = 7500.0f, r.handbrake = true, r.grip = 0.85f;
    s.engine.torque      = {{700, 520}, {1200, 760}, {1800, 780}, {2400, 700}, {2900, 560}};
    s.engine.idleRpm     = 650.0f;
    s.engine.redlineRpm  = 2900.0f;
    s.engine.inertia     = 0.9f;
    s.engine.brakeTorque = 260.0f;
    s.engine.launchRpm   = 1300.0f;
    s.gearbox.ratios     = {6.6f, 3.9f, 2.4f, 1.5f, 1.0f, 0.76f};
    s.gearbox.reverse    = 6.0f;
    s.gearbox.finalDrive = 4.9f;
    s.gearbox.upRpm      = 2500.0f;
    s.gearbox.downRpm    = 1150.0f;
    s.gearbox.shiftTime  = 0.5f;
    s.dragArea           = 4.6f;
    s.steerSpeed         = 1.8f;
    s.steerFade          = 18.0f;
    s.crush.depthPerMs   = 0.016f;
    s.crush.maxDepth     = 0.45f;
    s.engine.cylinders   = 6;
    s.engine.diesel      = true;
    return s;
}

// The cars of the user's pack (veiculos_fbx): wheel places, sizes and body size as the models have
// them (car_bake prints them); the rest is what such a car weighs and pulls.

// A full-size sedan: rear drive, a big six, soft springs.
VehicleSpec Sedan() {
    VehicleSpec s;
    s.name  = "sedan";
    s.slideAllow = Radians(16.0f);
    s.mass  = 1680.0f;
    s.size  = {1.93f, 1.43f, 4.98f};
    s.com   = {0.0f, 0.55f, 0.12f};
    s.frontWeight = 0.54f, s.comHeight = 0.55f;
    s.groundClearance = 0.17f;
    s.inertiaScale    = {1.0f, 1.0f, 1.05f};
    s.drive = DriveLayout::Rear;
    s.diffLock = 0.2f;
    AxleSpec& f = s.axle[0];
    f.z = 1.425f, f.halfTrack = 0.823f, f.radius = 0.353f, f.width = 0.259f, f.wheelMass = 20.0f;
    f.frequency = 1.08f, f.dampingBump = 0.28f, f.dampingRebound = 0.52f, f.travelUp = 0.10f, f.travelDown = 0.12f, f.antiRoll = 0.25f;
    f.maxSteer = Radians(34.0f), f.brakeTorque = 2700.0f, f.grip = 1.0f, f.peakSlipAngle = Radians(8.5f), f.slideGrip = 0.82f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.425f, r.frequency = 1.22f, r.antiRoll = 0.14f, r.maxSteer = 0.0f, r.brakeTorque = 1500.0f, r.handbrake = true, r.grip = 1.0f;
    s.engine.torque      = {{1000, 250}, {2500, 330}, {4200, 350}, {5600, 320}, {6400, 270}};
    s.engine.redlineRpm  = 6400.0f;
    s.engine.inertia     = 0.22f;
    s.engine.launchRpm   = 2200.0f;
    s.gearbox.ratios     = {3.8f, 2.2f, 1.45f, 1.0f, 0.78f, 0.64f};
    s.gearbox.finalDrive = 3.3f;
    s.gearbox.upRpm      = 5900.0f;
    s.gearbox.downRpm    = 1900.0f;
    s.gearbox.shiftTime  = 0.28f;
    s.dragArea           = 0.70f;
    s.steerSpeed         = 3.0f;
    s.steerFade          = 26.0f;
    s.tractionControl    = true;
    s.engine.cylinders   = 6;
    return s;
}

// A two-seat coupe: engine in front, rear drive, wider at the back, stiff and low.
VehicleSpec Coupe() {
    VehicleSpec s;
    s.name  = "coupe";
    s.slideAllow = Radians(24.0f);
    s.mass  = 1490.0f;
    s.size  = {1.94f, 1.29f, 4.47f};
    s.com   = {0.0f, 0.45f, 0.05f};
    s.frontWeight = 0.52f, s.comHeight = 0.45f;
    s.groundClearance = 0.12f;
    s.inertiaScale    = {0.9f, 0.9f, 0.9f};
    s.drive = DriveLayout::Rear;
    s.diffLock = 0.5f;
    AxleSpec& f = s.axle[0];
    f.z = 1.179f, f.halfTrack = 0.727f, f.radius = 0.339f, f.width = 0.268f, f.wheelMass = 17.0f;
    f.frequency = 1.66f, f.dampingBump = 0.34f, f.dampingRebound = 0.66f, f.travelUp = 0.075f, f.travelDown = 0.085f, f.antiRoll = 0.34f;
    f.maxSteer = Radians(31.0f), f.brakeTorque = 3200.0f, f.grip = 1.2f, f.peakSlipAngle = Radians(6.5f), f.slideGrip = 0.78f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.179f, r.halfTrack = 0.796f, r.width = 0.267f, r.frequency = 1.83f, r.antiRoll = 0.24f, r.maxSteer = 0.0f;
    r.brakeTorque = 2200.0f, r.handbrake = true, r.grip = 1.24f;
    s.engine.torque      = {{1200, 320}, {2800, 470}, {4500, 520}, {6200, 480}, {7200, 410}};
    s.engine.idleRpm     = 850.0f;
    s.engine.redlineRpm  = 7200.0f;
    s.engine.inertia     = 0.16f;
    s.engine.brakeTorque = 75.0f;
    s.engine.launchRpm   = 3600.0f;
    s.gearbox.ratios     = {3.0f, 2.0f, 1.45f, 1.12f, 0.9f, 0.74f};
    s.gearbox.finalDrive = 3.55f;
    s.gearbox.upRpm      = 6900.0f;
    s.gearbox.downRpm    = 3000.0f;
    s.gearbox.shiftTime  = 0.16f;
    s.dragArea           = 0.64f;
    s.liftArea           = 0.7f;
    s.steerSpeed         = 4.0f;
    s.steerFade          = 32.0f;
    s.crush.depthPerMs   = 0.022f;
    s.engine.cylinders   = 8;
    return s;
}

// A full-size SUV: body on frame, all-wheel drive, a big V8, tall and heavy.
VehicleSpec SuvLarge() {
    VehicleSpec s;
    s.name  = "suv_large";
    s.slideAllow = Radians(6.0f);
    s.mass  = 2550.0f;
    s.size  = {2.15f, 1.87f, 5.93f};
    s.com   = {0.0f, 0.80f, 0.12f};
    s.frontWeight = 0.53f, s.comHeight = 0.80f;
    s.groundClearance = 0.24f;
    s.inertiaScale    = {1.0f, 1.05f, 1.1f};
    s.drive = DriveLayout::All;
    s.frontShare = 0.4f, s.diffLock = 0.3f;
    AxleSpec& f = s.axle[0];
    f.z = 1.83f, f.halfTrack = 0.852f, f.radius = 0.443f, f.width = 0.30f, f.wheelMass = 34.0f;
    f.frequency = 1.03f, f.dampingBump = 0.27f, f.dampingRebound = 0.50f, f.travelUp = 0.13f, f.travelDown = 0.16f, f.antiRoll = 0.21f;
    f.maxSteer = Radians(35.0f), f.brakeTorque = 3600.0f, f.grip = 0.95f, f.peakSlipAngle = Radians(10.0f), f.slideGrip = 0.84f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.83f, r.frequency = 1.19f, r.antiRoll = 0.11f, r.maxSteer = 0.0f, r.brakeTorque = 2200.0f, r.handbrake = true, r.grip = 0.94f;
    s.engine.torque      = {{900, 380}, {2000, 540}, {4000, 570}, {5200, 520}, {5800, 450}};
    s.engine.idleRpm     = 700.0f;
    s.engine.redlineRpm  = 5800.0f;
    s.engine.inertia     = 0.32f;
    s.engine.brakeTorque = 100.0f;
    s.engine.launchRpm   = 2000.0f;
    s.gearbox.ratios     = {4.1f, 2.5f, 1.6f, 1.15f, 0.85f, 0.67f};
    s.gearbox.finalDrive = 3.4f;
    s.gearbox.upRpm      = 5300.0f;
    s.gearbox.downRpm    = 1800.0f;
    s.gearbox.shiftTime  = 0.32f;
    s.dragArea           = 1.25f;
    s.steerSpeed         = 2.6f;
    s.steerFade          = 22.0f;
    s.tractionControl    = true;
    s.crush.depthPerMs   = 0.019f;  // (a body on a frame: at 0.017 the roof and the nose gave a hair under what a car's do)
    s.crush.maxDepth     = 0.45f;
    s.engine.cylinders   = 8;
    return s;
}

// A lifted crew-cab pickup on 0.94 m tyres (the pack draws it 1.25 times life size: baked at 0.8):
// four-wheel drive, a big diesel, tall as a van.
VehicleSpec PickupLarge() {
    VehicleSpec s;
    s.name  = "pickup_large";
    s.slideAllow = Radians(8.0f);
    s.mass  = 3000.0f;
    s.size  = {1.95f, 2.02f, 5.54f};
    s.com   = {0.0f, 0.92f, 0.20f};
    s.frontWeight = 0.57f, s.comHeight = 0.92f;
    s.groundClearance = 0.34f;
    s.inertiaScale    = {1.0f, 1.0f, 1.1f};
    s.drive = DriveLayout::All;
    s.frontShare = 0.45f, s.diffLock = 0.5f;
    AxleSpec& f = s.axle[0];
    f.z = 1.754f, f.halfTrack = 0.877f, f.radius = 0.467f, f.width = 0.32f, f.wheelMass = 55.0f;
    f.frequency = 1.05f, f.dampingBump = 0.26f, f.dampingRebound = 0.48f, f.travelUp = 0.18f, f.travelDown = 0.22f, f.antiRoll = 0.26f;
    f.maxSteer = Radians(36.0f), f.brakeTorque = 6200.0f, f.grip = 0.92f, f.peakSlipAngle = Radians(11.0f), f.slideGrip = 0.86f;
    AxleSpec& r = s.axle[1];
    r = f;
    r.z = -1.755f, r.frequency = 1.25f, r.antiRoll = 0.12f, r.maxSteer = 0.0f, r.brakeTorque = 4200.0f, r.handbrake = true, r.grip = 0.92f, r.slideGrip = 0.88f;
    s.engine.torque      = {{700, 650}, {1600, 1100}, {2600, 1050}, {3300, 880}, {3600, 760}};
    s.engine.idleRpm     = 650.0f;
    s.engine.redlineRpm  = 3600.0f;
    s.engine.inertia     = 0.7f;
    s.engine.brakeTorque = 200.0f;
    s.engine.launchRpm   = 1500.0f;
    s.gearbox.ratios     = {4.7f, 2.9f, 1.85f, 1.3f, 1.0f, 0.75f};
    s.gearbox.finalDrive = 4.3f;
    s.gearbox.upRpm      = 3200.0f;
    s.gearbox.downRpm    = 1300.0f;
    s.gearbox.shiftTime  = 0.42f;
    s.dragArea           = 2.1f;
    s.steerSpeed         = 2.0f;
    s.steerFade          = 20.0f;
    s.crush.depthPerMs   = 0.014f;
    s.crush.maxDepth     = 0.5f;
    s.engine.cylinders   = 8;
    s.engine.diesel      = true;
    return s;
}

std::vector<VehicleSpec> All() { return {Hatchback(), Pickup(), Sports(), Suv(), Truck(), Sedan(), Coupe(), SuvLarge(), PickupLarge()}; }

}  // namespace VehicleLibrary

}  // namespace loco
