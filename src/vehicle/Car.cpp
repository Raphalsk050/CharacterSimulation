#include "vehicle/Car.h"

#include <unordered_map>

#include "anim/AnimSet.h"

namespace loco {

namespace {
constexpr int kLooseMask = Layer::Static | Layer::Prop | Layer::Vehicle;
}

namespace CarLibrary {
CarDef Hatchback() { return {VehicleLibrary::Hatchback(), "hatchback", {0.60f, 0.62f, 0.66f}, {0.05f, 0.05f, 0.05f}}; }
CarDef Pickup() { return {VehicleLibrary::Pickup(), "pickup", {0.10f, 0.22f, 0.42f}, {0.05f, 0.05f, 0.05f}}; }
CarDef Sports() { return {VehicleLibrary::Sports(), "sports", {0.62f, 0.03f, 0.04f}, {0.03f, 0.03f, 0.035f}}; }
CarDef Suv() { return {VehicleLibrary::Suv(), "suv", {0.06f, 0.07f, 0.08f}, {0.05f, 0.05f, 0.05f}}; }
CarDef Truck() { return {VehicleLibrary::Truck(), "truck", {0.82f, 0.82f, 0.80f}, {0.05f, 0.05f, 0.05f}}; }
CarDef Sedan() { return {VehicleLibrary::Sedan(), "sedan", {0.20f, 0.22f, 0.25f}, {0.05f, 0.05f, 0.05f}}; }
CarDef Coupe() { return {VehicleLibrary::Coupe(), "coupe", {0.85f, 0.62f, 0.08f}, {0.03f, 0.03f, 0.035f}}; }
CarDef SuvLarge() { return {VehicleLibrary::SuvLarge(), "suv_large", {0.03f, 0.03f, 0.035f}, {0.05f, 0.05f, 0.05f}}; }
CarDef PickupLarge() { return {VehicleLibrary::PickupLarge(), "pickup_large", {0.55f, 0.08f, 0.06f}, {0.05f, 0.05f, 0.05f}}; }
std::vector<CarDef> All() { return {Hatchback(), Pickup(), Sports(), Suv(), Truck(), Sedan(), Coupe(), SuvLarge(), PickupLarge()}; }
}  // namespace CarLibrary

std::shared_ptr<const VehicleModel> LoadVehicleModel(const std::string& name, std::string* error) {
    static std::unordered_map<std::string, std::shared_ptr<const VehicleModel>> cache;
    auto it = cache.find(name);
    if (it != cache.end()) return it->second;
    auto model = std::make_shared<VehicleModel>();
    if (!model->Load(AssetPath("vehicles/" + name), error)) return nullptr;
    cache[name] = model;
    return model;
}

void DispatchCarImpacts(PhysicsWorld& world, Car* const* cars, int count, double time) {
    for (const ImpactEvent& e : world.Impacts()) {
        BodyTag ta = world.Tag(e.bodyA), tb = world.Tag(e.bodyB);
        // The normal points from B to A: it pushes A's skin inwards as it is, B's the other way.
        if (ta.kind == BodyKind::Vehicle && ta.owner >= 0 && ta.owner < count) cars[ta.owner]->OnImpact(e.point, e.normal, e.impulse, e.bodyB, time, &e);
        if (tb.kind == BodyKind::Vehicle && tb.owner >= 0 && tb.owner < count) cars[tb.owner]->OnImpact(e.point, -e.normal, e.impulse, e.bodyA, time, &e);
    }
}

void FitSpecToModel(VehicleSpec& spec, const VehicleModel& model) {
    for (int a = 0; a < 2; ++a) {
        AxleSpec& ax = spec.axle[a];
        ax.z         = (model.wheelCentre[a * 2].z + model.wheelCentre[a * 2 + 1].z) * 0.5f;
        ax.halfTrack = (std::abs(model.wheelCentre[a * 2].x) + std::abs(model.wheelCentre[a * 2 + 1].x)) * 0.5f;
        ax.radius    = model.wheelRadius[a];
        ax.width     = model.wheelWidth[a];
    }
    glm::vec3 lo(1e9f), hi(-1e9f);
    for (const auto& p : model.hull) lo = glm::min(lo, p), hi = glm::max(hi, p);
    if (!model.hull.empty()) {
        spec.size            = hi - lo;
        spec.groundClearance = std::max(lo.y, 0.05f);
    }
    spec.com = {0.0f, spec.comHeight, spec.axle[1].z + spec.frontWeight * spec.Wheelbase()};
}

bool Car::Init(PhysicsWorld& world, const CarDef& d, std::shared_ptr<const VehicleModel> m, const Xform& origin, int idx) {
    Shutdown();
    world_ = &world;
    def    = d;
    model  = std::move(m);
    index  = idx;
    spawn_ = origin;
    FitSpecToModel(def.spec, *model);
    body.Init(model.get(), def.spec.crush);
    if (!vehicle.Init(world, def.spec, origin, idx, body.Hull())) return false;
    for (int& o : occupant) o = -1;
    crashes.clear();
    hasLast_ = false;
    return true;
}

void Car::Shutdown() {
    if (world_) {
        for (auto& lp : body.Parts()) {
            if (lp.looseBody >= 0) world_->RemoveBody(lp.looseBody);
            lp.looseBody = -1;
        }
    }
    vehicle.Shutdown();
    world_ = nullptr;
}

void Car::Reset(const Xform& origin) {
    PhysicsWorld*                       w = world_;
    CarDef                              d = def;
    std::shared_ptr<const VehicleModel> m = model;
    int                                 i = index;
    if (w) Init(*w, d, m, origin, i);
}

void Car::SpawnLoose(int part) {
    const CarPart& mp = model->parts[static_cast<size_t>(part)];
    LivePart&      lp = body.Parts()[static_cast<size_t>(part)];
    ShapeDesc      s;
    s.type = ShapeDesc::Box;
    s.half = glm::max(mp.half, glm::vec3(0.03f));
    Xform pose = vehicle.Origin() * lp.looseFrame * Xform{mp.centre, kQuatIdentity};
    lp.looseBody = world_->AddBody(s, pose, mp.mass, Layer::Vehicle, kLooseMask, {BodyKind::VehiclePart, index, part}, 0.6f, 0.15f);
    world_->IgnorePair(lp.looseBody, vehicle.Body(), true);
    // It leaves with the car's speed at that point, plus a shove away from the car.
    glm::vec3 out = SafeNormalize(pose.pos - vehicle.BodyPose().pos, kUp);
    world_->SetVelocity(lp.looseBody, vehicle.PointVelocity(pose.pos) + out * 1.8f + kUp * 1.2f, world_->AngularVelocity(vehicle.Body()) + out * 2.0f);
}

void Car::Update(float dt, double time) {
    (void)time;
    vehicle.Update(dt);
    // What an accelerometer bolted to the car reads, in car space: this is what throws an
    // unlatched door open under braking and lets a bonnet fall shut.
    Xform     o   = vehicle.Origin();
    glm::quat inv = glm::conjugate(o.rot);
    glm::vec3 v   = vehicle.Velocity();
    glm::vec3 a   = hasLast_ && dt > 0.0f ? (v - lastVelocity_) / dt : glm::vec3(0.0f);
    lastVelocity_ = v;
    hasLast_      = true;
    float len     = glm::length(a);
    if (len > 60.0f) a *= 60.0f / len;  // a crash is handled by the dent, not by the hinge
    body.UpdateHinges(dt, inv * (a - glm::vec3(0.0f, world_->Gravity(), 0.0f)), inv * -v, -world_->Gravity());
    if (body.TakeHullDirty()) vehicle.SetHull(body.Hull());
    for (int p : body.TakeDetached()) SpawnLoose(p);
    // The steering wheel turns about two and a half times lock to lock.
    float lock = def.spec.axle[0].maxSteer;
    float mean = (vehicle.Wheel(0).steer + vehicle.Wheel(1).steer) * 0.5f;
    steeringWheelAngle = lock > 0.0f ? mean / lock * Radians(430.0f) : 0.0f;
}

void Car::OnImpact(const glm::vec3& point, const glm::vec3& normal, float impulse, int otherBody, double time, const ImpactEvent* detail) {
    const VehicleSpec& spec = def.spec;
    float              dv   = impulse / spec.mass;
    if (dv > 0.02f) vehicle.Struck();
    if (dv < 0.35f) return;  // resting and scraping: a car lying on its roof is not being crashed
    Xform     o = vehicle.Origin();
    glm::vec3 p = o.Inverse().Apply(point), n = glm::conjugate(o.rot) * normal;
    if (time - crashTime_ > 0.25) crashSpeed_ = 0.0f;  // (a wide hit moves from corner to corner: place does not split a crash)
    const float before = crashSpeed_;
    crashSpeed_ += dv;
    crashTime_  = time;
    crashPoint_ = p;
    const float thr  = spec.crush.threshold;
    const float gain = std::max(crashSpeed_ - thr, 0.0f) - std::max(before - thr, 0.0f);  // m/s of this shove that count
    if (gain <= 0.0f) return;

    DentReport r;
    float      total = 0.0f;
    for (int k = 0; detail && k < detail->count; ++k) total += detail->share[k];
    if (detail && detail->count > 1 && total > 0.0f) {
        // Spread over the places that touched: a wall across the whole nose makes a wide dent,
        // a post makes a deep one. Each place takes the root of its share, so a hit split four
        // ways is half as deep in each place.
        for (int k = 0; k < detail->count; ++k) {
            float      part = std::sqrt(detail->share[k] / total);
            DentReport one  = body.Impact(o.Inverse().Apply(detail->points[k]), n, thr + (crashSpeed_ - thr) * part, 1.0f, thr + std::max(before - thr, 0.0f) * part);
            r.depth         = std::max(r.depth, one.depth);
        }
    } else {
        r = body.Impact(p, n, crashSpeed_, 1.0f, before);
    }
    // A rigid body takes the whole blow at the point of contact, low on the nose, and stands on
    // it. A real car folds there instead: the crumple zone spends that energy before it can
    // pitch the car over. Take most of the pitch and roll the hit put in back out (yaw stays:
    // an offset hit must still spin the car).
    {
        float     keep = 1.0f - 0.8f * Saturate(gain / 3.0f);
        glm::vec3 spin = glm::conjugate(o.rot) * world_->AngularVelocity(vehicle.Body());
        spin.x *= keep;
        spin.z *= keep;
        glm::vec3 lin = world_->LinearVelocity(vehicle.Body());
        if (lin.y > 0.0f) lin.y *= keep;  // and it is not thrown into the air either
        world_->SetVelocity(vehicle.Body(), lin, o.rot * spin);
    }
    // The engine: hits on the end of the car it sits in.
    bool engineEnd = spec.engineRear ? p.z < spec.axle[1].z + 0.5f : p.z > spec.axle[0].z - 0.5f;
    if (engineEnd) vehicle.SetEngineHealth(vehicle.EngineHealth() - spec.crush.engineHit * gain);
    // Wheels near the hit are knocked out of line; a hard enough hit bursts the tyre.
    for (int i = 0; i < 4; ++i) {
        float d = glm::distance(p, vehicle.WheelRest(i));
        if (d > 0.85f) continue;
        WheelState& ws   = vehicle.Wheel(i);
        float       sign = (static_cast<int>(std::abs(p.x * 97.0f + p.z * 31.0f)) & 1) ? 1.0f : -1.0f;
        ws.toe           = std::clamp(ws.toe + sign * spec.crush.wheelBend * gain * (1.0f - d / 0.85f) * 0.2f, -0.14f, 0.14f);
        ws.gripScale     = std::max(0.6f, ws.gripScale - 0.015f * gain);
        if (crashSpeed_ - thr > 11.0f && d < 0.6f) {
            ws.burst       = true;
            ws.radiusScale = 0.86f;
        }
    }
    if (!crashes.empty() && time - crashes.back().time < 0.25 && before > 0.0f) {
        // Still the same crash.
        crashes.back().speed = crashSpeed_;
        crashes.back().depth = std::max(crashes.back().depth, r.depth);
        crashes.back().time  = time;
        return;
    }
    CrashRecord rec;
    rec.time  = time;
    rec.speed = crashSpeed_;
    rec.depth = r.depth;
    rec.point = p;
    rec.other = otherBody;
    crashes.push_back(rec);
    if (crashes.size() > 32) crashes.erase(crashes.begin());
}

int Car::TrunkSlots() const {
    const float floor = def.spec.size.x * def.spec.size.z;
    return std::clamp(static_cast<int>(std::lround(floor * 0.75f)), 4, 14);
}

bool Car::TrunkOpen() const {
    const int part = TrunkPart();
    if (part < 0) return true;
    return body.Parts()[static_cast<size_t>(part)].angle > 0.5f * model->parts[static_cast<size_t>(part)].openAngle;
}

glm::vec3 Car::TrunkStand() const { return vehicle.ToWorld({0.0f, 0.0f, model->boundsMin.z - 0.55f}); }

glm::vec3 Car::TrunkMouth() const { return vehicle.ToWorld({0.0f, std::min(0.95f, model->boundsMax.y * 0.6f), model->boundsMin.z + 0.35f}); }

int Car::RayWheel(const glm::vec3& from, const glm::vec3& to, float* fraction) const {
    int   best  = -1;
    float bestT = 1.0f;
    for (int i = 0; i < 4; ++i) {
        if (vehicle.Wheel(i).detached) continue;
        // The tyre is a short cylinder about the axle.
        const glm::vec3 c    = vehicle.WheelCentre(i), d = to - from;
        const glm::vec3 axle = vehicle.WheelPose(i).rot * glm::vec3(1.0f, 0.0f, 0.0f);
        const float     r    = def.spec.axle[i / 2].radius * 0.97f, hw = def.spec.axle[i / 2].width * 0.5f;
        const float     da = glm::dot(d, axle), oa = glm::dot(from - c, axle);
        // Where the ray is between the two faces of the tyre.
        float t0 = 0.0f, t1 = 1.0f;
        if (std::abs(da) > 1e-6f) {
            float a0 = (-hw - oa) / da, a1 = (hw - oa) / da;
            t0 = std::max(t0, std::min(a0, a1));
            t1 = std::min(t1, std::max(a0, a1));
        } else if (std::abs(oa) > hw) {
            continue;
        }
        if (t0 > t1) continue;
        // Inside that stretch, the first point within the tyre's radius of the axle.
        const glm::vec3 dr = d - axle * da, orr = (from - c) - axle * oa;
        float           qa = glm::dot(dr, dr), qb = 2.0f * glm::dot(orr, dr), qc = glm::dot(orr, orr) - r * r;
        float           t  = t0;
        if (qa > 1e-9f) {
            float disc = qb * qb - 4.0f * qa * qc;
            if (disc < 0.0f) continue;
            float e0 = (-qb - std::sqrt(disc)) / (2.0f * qa), e1 = (-qb + std::sqrt(disc)) / (2.0f * qa);
            t        = std::max(t0, e0);
            if (t > std::min(t1, e1)) continue;
        } else if (qc > 0.0f) {
            continue;
        }
        if (t < bestT) {
            bestT = t;
            best  = i;
        }
    }
    if (fraction) *fraction = bestT;
    return best;
}

void Car::OnBullet(const glm::vec3& point, const glm::vec3& dir) {
    Xform     o = vehicle.Origin();
    glm::vec3 p = o.Inverse().Apply(point), n = glm::conjugate(o.rot) * dir;
    // A bullet is a small, sharp dent, and it goes through glass.
    body.BreakGlassNear(p, 0.06f);
    body.Impact(p, n, def.spec.crush.threshold + 2.2f, 0.34f);
}

glm::mat4 Car::PartMatrix(int part) const {
    const CarPart&  mp = model->parts[static_cast<size_t>(part)];
    const LivePart& lp = body.Parts()[static_cast<size_t>(part)];
    if (mp.kind == PartKind::Wheel) {
        const WheelState& ws = vehicle.Wheel(mp.index);
        Xform             o  = vehicle.Origin();
        float             side = 1.0f;  // meshes are modelled in place: no mirroring needed
        (void)side;
        glm::quat r = glm::angleAxis(ws.steer + ws.toe, kUp);
        if (mp.spins) r = r * glm::angleAxis(ws.spin, glm::vec3(1.0f, 0.0f, 0.0f));
        Xform x{o.Apply(vehicle.WheelRest(mp.index) + kUp * ws.travel), glm::normalize(o.rot * r)};
        glm::mat4 m = x.ToMat4();
        if (ws.radiusScale != 1.0f && mp.spins) m = m * glm::scale(glm::mat4(1.0f), glm::vec3(1.0f, ws.radiusScale, ws.radiusScale));
        return m;
    }
    if (mp.kind == PartKind::SteeringWheel) {
        Xform x = vehicle.Origin() * Xform{mp.pivot, glm::angleAxis(-steeringWheelAngle, mp.axis)};
        return x.ToMat4();
    }
    if (lp.latch == LatchState::Detached && lp.looseBody >= 0 && world_) {
        Xform x = world_->GetPose(lp.looseBody) * Xform{-mp.centre, kQuatIdentity};
        return x.ToMat4();
    }
    return (vehicle.Origin() * body.PartLocal(part)).ToMat4();
}

glm::vec3 Car::HandleWorld(int door, bool inside) const {
    const CarDoorInfo& d = model->doors[door];
    return (vehicle.Origin() * body.PartLocal(d.part)).Apply(inside ? d.handleIn : d.handleOut);
}

bool Car::DoorUsable(int door) const {
    int part = DoorPart(door);
    if (part < 0) return false;
    const LivePart& lp = body.Parts()[static_cast<size_t>(part)];
    return !(lp.jammed && lp.latch == LatchState::Latched);
}

float Car::DoorAngle(int door) const {
    int part = DoorPart(door);
    return part < 0 ? 0.0f : body.Parts()[static_cast<size_t>(part)].angle;
}

int Car::FreeSeatForDoor(int door) const {
    int best = -1;
    for (int s = 0; s < SeatCount() && s < 6; ++s) {
        if (model->seats[static_cast<size_t>(s)].door != door || occupant[s] >= 0) continue;
        if (best < 0 || model->seats[static_cast<size_t>(s)].driver) best = s;
    }
    return best;
}

int Car::NearestDoor(const glm::vec3& worldPoint, float maxDistance, bool driverFirst) const {
    int   best  = -1;
    float bestD = maxDistance;
    for (int d = 0; d < model->doorCount; ++d) {
        if (DoorPart(d) < 0) continue;
        float dist = glm::distance(Flatten(StandWorld(d)), Flatten(worldPoint));
        // The driver's door wins when it is about as close as another one.
        if (driverFirst) {
            for (const auto& s : model->seats) {
                if (s.driver && s.door == d) dist -= 0.6f;
            }
        }
        if (dist < bestD) {
            bestD = dist;
            best  = d;
        }
    }
    return best;
}

}  // namespace loco
